//! Core $C^\infty$-smooth closed-form generalized Hill / Richards sigmoid pointer & scroll physics engine.
//!
//! Derived from human motor-control ergonomics (Fitts's law precision band, ballistic mid-speed
//! ramp, and bounded flick ceiling) with zero piecewise seams:
//!
//! ```text
//! g(v) = g_min + (g_max - g_min) / (1 + (v0 / v)^p)^q
//! ```
//!
//! Includes:
//! - Normalized `0.0..=1.0` tracking speed scale (`0.0` = flat `1.0x`, `0.5` = ergonomic default,
//!   `1.0` = high-speed flick ceiling) for both trackpad and mouse pointers
//! - $C^\infty$ Hill S-curve 2-finger trackpad scroll acceleration (`0.0..=1.0`, default `0.5`)
//! - High-resolution `v120` mouse wheel acceleration (`1:1` deliberate clicks, smooth fast-spin ramp)
//! - Multi-frame sliding-window + EMA `VelocityTracker` eliminating Bluetooth packet `dt` spikes
//! - Displacement-conserving `SubpixelAccumulator` preserving sub-pixel micro-movements

use std::collections::VecDeque;

/// Reference logical display density (110 logical PPI) used to normalize physical speed to logical px.
pub const REF_LOGICAL_PPI: f64 = 110.0;

/// Default normalized trackpad pointer tracking speed (`0.0..=1.0`).
pub const DEFAULT_TRACKPAD_SPEED: f64 = 0.5;

/// Default normalized mouse pointer tracking speed (`0.0..=1.0`).
pub const DEFAULT_MOUSE_SPEED: f64 = 0.5;

/// Default normalized 2-finger trackpad scroll speed (`0.0..=1.0`).
pub const DEFAULT_TRACKPAD_SCROLL_SPEED: f64 = 0.5;

/// Default mouse wheel acceleration scale (`1:1` single clicks, smooth ramp on fast spins).
pub const DEFAULT_MOUSE_SCROLL_SPEED: f64 = 0.8;

/// Device class for selecting pointer sigmoid ergonomics.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DeviceKind {
    Trackpad,
    Mouse,
}

/// Parameters of the $C^\infty$ closed-form generalized Hill / Richards gain sigmoid:
///
/// `g(v) = g_min + (g_max - g_min) / (1 + (v0 / v)^p)^q`
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SigmoidParams {
    /// Precision low-speed gain floor as `v -> 0+`.
    pub g_min: f64,
    /// Asymptotic high-speed flick gain ceiling as `v -> inf`.
    pub g_max: f64,
    /// Characteristic transition speed in inches/second.
    pub v0: f64,
    /// Hill steepness exponent controlling transition sharpness into saturation.
    pub p: f64,
    /// Richards asymmetry exponent controlling low-speed onset (`p * q` sets onset slope).
    pub q: f64,
}

impl SigmoidParams {
    /// Evaluate the $C^\infty$ generalized Hill / Richards sigmoid at physical speed `v_ips` (in/s).
    ///
    /// Evaluates the exact algebraically equivalent form for `v < v0` vs `v >= v0` so tiny or huge
    /// speeds never overflow or lose precision.
    pub fn eval(&self, v_ips: f64) -> f64 {
        if !v_ips.is_finite() || v_ips <= 0.0 || (self.g_max - self.g_min).abs() <= 1e-15 {
            return self.g_min;
        }
        let frac = if v_ips < self.v0 {
            let u = (v_ips / self.v0).powf(self.p);
            (u / (1.0 + u)).powf(self.q)
        } else {
            let u = (self.v0 / v_ips).powf(self.p);
            (1.0 / (1.0 + u)).powf(self.q)
        };
        self.g_min + (self.g_max - self.g_min) * frac
    }
}

/// Map a standard Linux compositor sensitivity slider (`-1.0..=+1.0`) onto the
/// normalized kineticd speed range (`0.0..=1.0`).
///
/// - `-1.0` -> `0.0` (flat `1.0x`, no acceleration)
/// - `0.0`  -> `0.5` (ergonomic default)
/// - `+1.0` -> `1.0` (maximum acceleration)
pub fn sensitivity_to_speed(sens: f64) -> f64 {
    (sens.clamp(-1.0, 1.0) + 1.0) * 0.5
}

/// Compute continuous $C^\infty$ generalized Hill / Richards sigmoid parameters for a pointer
/// device at normalized tracking speed `speed` (`0.0..=1.0`).
///
/// - `speed <= 0.0`: flat `1.0x` (`g_min = g_max = 1.0`)
/// - `Trackpad`:
///   - `speed = 0.5` -> `g_min = 0.95`, `g_max = 5.80`, `v0 = 4.70`, `p = 5.40`, `q = 0.19`
///   - `speed = 1.0` -> `g_min = 1.00`, `g_max = 12.00`, `v0 = 2.80`, `p = 5.40`, `q = 0.19`
/// - `Mouse`:
///   - `speed = 0.5` -> `g_min = 0.90`, `g_max = 5.20`, `v0 = 11.80`, `p = 1.20`, `q = 1.00`
///   - `speed = 1.0` -> `g_min = 0.88`, `g_max = 11.50`, `v0 = 4.30`, `p = 3.60`, `q = 0.322`
pub fn pointer_sigmoid_params(kind: DeviceKind, speed: f64) -> SigmoidParams {
    let s = speed.clamp(0.0, 1.0);
    if s <= 0.0 {
        return match kind {
            DeviceKind::Trackpad => SigmoidParams {
                g_min: 1.0,
                g_max: 1.0,
                v0: 6.6,
                p: 5.4,
                q: 0.19,
            },
            DeviceKind::Mouse => SigmoidParams {
                g_min: 1.0,
                g_max: 1.0,
                v0: 11.8 * (1.01_f64).exp(),
                p: 0.90 + 0.30 / 9.0,
                q: 1.24 / (0.90 + 0.30 / 9.0),
            },
        };
    }

    match kind {
        DeviceKind::Trackpad => {
            let g_min = 1.0 - 0.20 * s * (1.0 - s);
            let g_max = 1.0 + 8.2 * s + 2.8 * s * s;
            let v0 = 6.6 - 3.8 * s;
            let p = 5.4;
            let q = 0.19;
            SigmoidParams {
                g_min,
                g_max,
                v0,
                p,
                q,
            }
        }
        DeviceKind::Mouse => {
            let g_min = 1.0 - 0.28 * s + 0.16 * s * s;
            let g_max = 1.0 + 6.3 * s + 4.2 * s * s;
            let v0 = 11.8 * (-2.02 * (s - 0.5)).exp();
            let p = 0.90 + 0.30 * 9.0_f64.powf(2.0 * s - 1.0);
            let q = (1.24 - 0.08 * s) / p;
            SigmoidParams {
                g_min,
                g_max,
                v0,
                p,
                q,
            }
        }
    }
}

/// Evaluate effective pointer gain (dimensionless multiplier) at physical speed `v_ips` (in/s).
pub fn eval_pointer_gain(v_ips: f64, kind: DeviceKind, speed: f64) -> f64 {
    let params = pointer_sigmoid_params(kind, speed);
    params.eval(v_ips)
}

/// Evaluate output pointer speed in logical `px/s` at physical speed `v_ips` (in/s).
pub fn eval_pointer_px_per_sec(v_ips: f64, kind: DeviceKind, speed: f64, logical_ppi: f64) -> f64 {
    if v_ips <= 0.0 {
        return 0.0;
    }
    let gain = eval_pointer_gain(v_ips, kind, speed);
    let points_to_px = logical_ppi / REF_LOGICAL_PPI;
    96.0 * (gain * v_ips) * points_to_px
}

/// Compute trackpad 2-finger scroll asymptotic gain ceiling for normalized `scroll_speed` (`0.0..=1.0`).
///
/// - `0.0` -> `1.0x` (flat 1:1 physical scrolling)
/// - `0.5` -> `4.2x` (ergonomic default)
/// - `1.0` -> `8.0x` (fast document flick ceiling)
pub fn trackpad_scroll_max_gain(scroll_speed: f64) -> f64 {
    let s = scroll_speed.clamp(0.0, 1.0);
    if s <= 0.0 {
        1.0
    } else {
        1.0 + 5.8 * s + 1.2 * s * s
    }
}

/// Compute $C^\infty$ Hill S-curve parameters for 2-finger trackpad scrolling (`0.0..=1.0`).
pub fn trackpad_scroll_sigmoid_params(scroll_speed: f64) -> SigmoidParams {
    SigmoidParams {
        g_min: 1.0,
        g_max: trackpad_scroll_max_gain(scroll_speed),
        v0: 5.5,
        p: 1.6,
        q: 1.0,
    }
}

/// Evaluate 2-finger trackpad scroll gain ($C^\infty$ Hill S-curve) at finger speed `v_ips` (in/s).
///
/// - Low speeds (`<= 1 in/s`): near 1:1 physical tracking (`base = 1.35 * logical_ppi`)
/// - Mid speeds (`2..6 in/s`): smooth S-curve ramp
/// - Fast flicks (`8..20 in/s`): smoothly saturates toward `trackpad_scroll_max_gain`
pub fn eval_trackpad_scroll_gain(v_ips: f64, scroll_speed: f64) -> f64 {
    trackpad_scroll_sigmoid_params(scroll_speed).eval(v_ips)
}

/// Evaluate 2-finger trackpad scroll speed in logical `px/s` at finger speed `v_ips` (in/s).
pub fn eval_trackpad_scroll_px_per_sec(v_ips: f64, scroll_speed: f64, logical_ppi: f64) -> f64 {
    if v_ips <= 0.0 {
        return 0.0;
    }
    let base_px_per_in = logical_ppi * 1.35;
    let gain = eval_trackpad_scroll_gain(v_ips, scroll_speed);
    v_ips * base_px_per_in * gain
}

/// Evaluate high-resolution v120 mouse wheel scroll gain at wheel speed `v120_per_sec`
/// (where 120 units = 1 discrete click).
///
/// - Deliberate clicks (`<= 4 clicks/s`): strictly `1.0x` (1:1)
/// - Rapid wheel spins (`> 4 clicks/s`): smooth exponential saturation up to `~4x`
pub fn eval_mouse_scroll_gain(v120_per_sec: f64, mouse_scroll_speed: f64) -> f64 {
    let clicks_per_sec = v120_per_sec.abs() / 120.0;
    if clicks_per_sec <= 4.0 || mouse_scroll_speed <= 0.0 {
        return 1.0;
    }
    let scale = 0.65 + 0.35 * mouse_scroll_speed;
    let excess = clicks_per_sec - 4.0;
    1.0 + 3.0 * scale * (1.0 - (-excess / 16.0).exp())
}

#[derive(Debug, Clone, Copy)]
struct MotionSample {
    t_us: u64,
    dt_us: u64,
    dx: f64,
    dy: f64,
}

/// Multi-frame sliding-window + EMA velocity estimator.
///
/// Solves `libinput`'s `filter-custom.c` single-packet `dt` spike bug: over Bluetooth
/// (for example on Bluetooth HID trackpads), coalesced HID reports can arrive 0.5–1.5 ms apart
/// instead of the nominal 11.1 ms interval, causing instantaneous `delta / dt` velocity
/// estimators to spike 5–10x on a single packet.
///
/// `VelocityTracker` integrates displacement over a sliding time window with a minimum
/// effective window floor (`min_window_us`) and blends into a time-constant EMA (`tau_us`),
/// automatically resetting across idle gaps (`idle_timeout_us`).
#[derive(Debug, Clone)]
pub struct VelocityTracker {
    samples: VecDeque<MotionSample>,
    window_us: u64,
    min_window_us: u64,
    tau_us: f64,
    idle_timeout_us: u64,
    last_t_us: Option<u64>,
    ema_velocity: f64,
}

impl VelocityTracker {
    /// Create a new tracker with explicit timing parameters (in milliseconds).
    pub fn new(window_ms: f64, min_window_ms: f64, ema_tau_ms: f64, idle_timeout_ms: f64) -> Self {
        Self {
            samples: VecDeque::with_capacity(32),
            window_us: (window_ms.max(4.0) * 1000.0) as u64,
            min_window_us: (min_window_ms.max(2.0) * 1000.0) as u64,
            tau_us: (ema_tau_ms.max(1.0)) * 1000.0,
            idle_timeout_us: (idle_timeout_ms.max(10.0) * 1000.0) as u64,
            last_t_us: None,
            ema_velocity: 0.0,
        }
    }

    /// Standard defaults tuned for 90–1000 Hz Bluetooth & USB pointing devices.
    pub fn default_pointer() -> Self {
        Self::new(32.0, 8.0, 14.0, 60.0)
    }

    /// Standard defaults tuned for mouse wheel scroll tracking (longer window for detents).
    pub fn default_wheel() -> Self {
        Self::new(120.0, 25.0, 45.0, 250.0)
    }

    /// Clear all accumulated motion history.
    pub fn reset(&mut self) {
        self.samples.clear();
        self.last_t_us = None;
        self.ema_velocity = 0.0;
    }

    /// Push a motion delta `(dx, dy)` at monotonic timestamp `t_us` (microseconds),
    /// returning the smoothed physical velocity in `units_per_inch` (e.g. `in/s`, or
    /// `v120/s` when `units_per_inch = 1.0`).
    pub fn update(&mut self, t_us: u64, dx: f64, dy: f64, units_per_inch: f64) -> f64 {
        let dt_us = match self.last_t_us {
            Some(prev) if t_us >= prev => {
                let dt = t_us - prev;
                if dt > self.idle_timeout_us {
                    self.reset();
                    None
                } else {
                    Some(dt)
                }
            }
            Some(_) => {
                // Non-monotonic timestamp: reset cleanly.
                self.reset();
                None
            }
            None => None,
        };

        let sample_dt_us = dt_us.unwrap_or(self.min_window_us);
        self.samples.push_back(MotionSample {
            t_us,
            dt_us: sample_dt_us,
            dx,
            dy,
        });
        self.last_t_us = Some(t_us);

        // Evict samples older than the sliding window while keeping at least 1 sample.
        let cutoff = t_us.saturating_sub(self.window_us);
        while self.samples.len() > 1 {
            if let Some(front) = self.samples.front() {
                if front.t_us < cutoff {
                    self.samples.pop_front();
                } else {
                    break;
                }
            } else {
                break;
            }
        }

        // Compute net displacement and exact integrated time span over the window.
        // Using net vector magnitude prevents micro-jitter oscillation from inflating speed,
        // and summing each sample's `dt_us` avoids fencepost bias while flooring at `min_window_us`.
        let (sum_dx, sum_dy, sum_dt_us) = self
            .samples
            .iter()
            .fold((0.0_f64, 0.0_f64, 0_u64), |(ax, ay, at), s| {
                (ax + s.dx, ay + s.dy, at.saturating_add(s.dt_us))
            });
        let dist_units = sum_dx.hypot(sum_dy);

        let span_us = sum_dt_us.max(self.min_window_us);
        let span_s = (span_us as f64) / 1_000_000.0;
        let window_vel = (dist_units / units_per_inch.max(1e-6)) / span_s;

        match dt_us {
            None => {
                self.ema_velocity = window_vel;
            }
            Some(dt) => {
                // Time-constant EMA: small dt packets get small weight alpha, large dt gets larger weight.
                let alpha = 1.0 - (-(dt as f64) / self.tau_us).exp();
                self.ema_velocity += alpha * (window_vel - self.ema_velocity);
            }
        }

        self.ema_velocity
    }

    /// Current smoothed velocity estimate.
    pub fn current(&self) -> f64 {
        self.ema_velocity
    }
}

/// Displacement-conserving sub-pixel fractional remainder accumulator.
///
/// Ensures slow micro-movements (where accelerated per-packet deltas are `< 1.0` count)
/// never get truncated to zero, and strictly preserves `sum(emitted) + remainder == sum(input)`.
#[derive(Debug, Clone, Default)]
pub struct SubpixelAccumulator {
    pub frac_x: f64,
    pub frac_y: f64,
    pub frac_scroll_v: f64,
    pub frac_scroll_h: f64,
    /// Coarse detent accumulator for synthesizing legacy `REL_WHEEL` from `REL_WHEEL_HI_RES`.
    pub coarse_wheel_v: i32,
    pub coarse_wheel_h: i32,
}

impl SubpixelAccumulator {
    pub fn new() -> Self {
        Self::default()
    }

    /// Accumulate a floating-point 2D pointer delta and emit exact integer counts.
    pub fn push_pointer(&mut self, dx: f64, dy: f64) -> (i32, i32) {
        let tx = self.frac_x + dx;
        let ty = self.frac_y + dy;
        let ix = tx.round() as i32;
        let iy = ty.round() as i32;
        self.frac_x = tx - ix as f64;
        self.frac_y = ty - iy as f64;
        (ix, iy)
    }

    /// Accumulate vertical high-resolution wheel delta (v120 units).
    /// Returns `(hi_res_delta, coarse_clicks)` where `coarse_clicks` fires every ±120 units.
    pub fn push_wheel_v(&mut self, dv120: f64) -> (i32, i32) {
        let t = self.frac_scroll_v + dv120;
        let hi = t.round() as i32;
        self.frac_scroll_v = t - hi as f64;

        self.coarse_wheel_v += hi;
        let coarse = self.coarse_wheel_v / 120;
        self.coarse_wheel_v %= 120;
        (hi, coarse)
    }

    /// Accumulate horizontal high-resolution wheel delta (v120 units).
    /// Returns `(hi_res_delta, coarse_clicks)` where `coarse_clicks` fires every ±120 units.
    pub fn push_wheel_h(&mut self, dh120: f64) -> (i32, i32) {
        let t = self.frac_scroll_h + dh120;
        let hi = t.round() as i32;
        self.frac_scroll_h = t - hi as f64;

        self.coarse_wheel_h += hi;
        let coarse = self.coarse_wheel_h / 120;
        self.coarse_wheel_h %= 120;
        (hi, coarse)
    }

    /// Reset all fractional remainders.
    pub fn reset(&mut self) {
        *self = Self::default();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sigmoid_is_c_infinity_smooth_strictly_monotonic_and_bounded() {
        for kind in [DeviceKind::Trackpad, DeviceKind::Mouse] {
            // Flat 1.0x at speed = 0.0
            for v in [0.0, 0.1, 0.5, 1.0, 5.0, 15.0, 50.0] {
                let g = eval_pointer_gain(v, kind, 0.0);
                assert!(
                    (g - 1.0).abs() < 1e-12,
                    "speed=0.0 must be flat 1.0x for {kind:?} at v={v}, got {g}"
                );
            }

            // Strictly monotonic in v and bounded in [g_min, g_max] for all s > 0
            for &s in &[0.1, 0.25, 0.5, 0.75, 1.0] {
                let params = pointer_sigmoid_params(kind, s);
                assert!(params.g_max > params.g_min);
                assert!((eval_pointer_gain(0.0, kind, s) - params.g_min).abs() < 1e-12);

                let mut prev_g = params.g_min;
                let mut prev_out = 0.0;
                for i in 1..=1000 {
                    let v = i as f64 * 0.05;
                    let g = eval_pointer_gain(v, kind, s);
                    let out = eval_pointer_px_per_sec(v, kind, s, REF_LOGICAL_PPI);
                    assert!(
                        g > prev_g,
                        "Gain must strictly increase for {kind:?} s={s} at v={v}: {g} <= {prev_g}"
                    );
                    assert!(
                        g < params.g_max + 1e-12,
                        "Gain must stay below asymptote g_max={} for {kind:?} s={s} at v={v}: {g}",
                        params.g_max
                    );
                    assert!(
                        out > prev_out,
                        "Output px/s must strictly increase for {kind:?} s={s} at v={v}"
                    );
                    prev_g = g;
                    prev_out = out;
                }

                // Asymptote check at very high speed
                let g_far = eval_pointer_gain(10_000.0, kind, s);
                assert!(
                    (params.g_max - g_far).abs() < 0.02,
                    "Gain should converge asymptotically toward g_max={} for {kind:?} s={s}, got {g_far}",
                    params.g_max
                );

                // Smoothness check: 1st and 2nd finite-difference derivatives match left/right everywhere
                let h = 1e-4;
                for &v in &[0.25, 1.0, 3.0, 5.0, 10.0, 20.0] {
                    let g_m2 = eval_pointer_gain(v - 2.0 * h, kind, s);
                    let g_m1 = eval_pointer_gain(v - h, kind, s);
                    let g_0 = eval_pointer_gain(v, kind, s);
                    let g_p1 = eval_pointer_gain(v + h, kind, s);
                    let g_p2 = eval_pointer_gain(v + 2.0 * h, kind, s);

                    let d1_left = (g_0 - g_m1) / h;
                    let d1_right = (g_p1 - g_0) / h;
                    assert!(
                        (d1_left - d1_right).abs() < 1e-2,
                        "C1 smoothness mismatch at v={v} {kind:?} s={s}: {d1_left} vs {d1_right}"
                    );

                    let d2_left = (g_0 - 2.0 * g_m1 + g_m2) / (h * h);
                    let d2_right = (g_p2 - 2.0 * g_p1 + g_0) / (h * h);
                    assert!(
                        (d2_left - d2_right).abs() < 5e-2,
                        "C2 smoothness mismatch at v={v} {kind:?} s={s}: {d2_left} vs {d2_right}"
                    );
                }
            }
        }
    }

    #[test]
    fn sensitivity_mapping_endpoints_and_center() {
        assert!((sensitivity_to_speed(-1.0) - 0.0).abs() < 1e-12);
        assert!((sensitivity_to_speed(0.0) - 0.5).abs() < 1e-12);
        assert!((sensitivity_to_speed(1.0) - 1.0).abs() < 1e-12);
        // Clamping out of bounds
        assert!((sensitivity_to_speed(-2.5) - 0.0).abs() < 1e-12);
        assert!((sensitivity_to_speed(4.0) - 1.0).abs() < 1e-12);
    }

    #[test]
    fn default_and_max_ceilings_match_ergonomic_targets() {
        let tp_def = pointer_sigmoid_params(DeviceKind::Trackpad, DEFAULT_TRACKPAD_SPEED);
        assert!((tp_def.g_min - 0.95).abs() < 1e-9);
        assert!((tp_def.g_max - 5.8).abs() < 1e-9);

        let tp_max = pointer_sigmoid_params(DeviceKind::Trackpad, 1.0);
        assert!((tp_max.g_max - 12.0).abs() < 1e-9);

        let ms_def = pointer_sigmoid_params(DeviceKind::Mouse, DEFAULT_MOUSE_SPEED);
        assert!((ms_def.g_min - 0.90).abs() < 1e-9);
        assert!((ms_def.g_max - 5.2).abs() < 1e-9);

        let ms_max = pointer_sigmoid_params(DeviceKind::Mouse, 1.0);
        assert!((ms_max.g_max - 11.5).abs() < 1e-9);

        assert!((trackpad_scroll_max_gain(0.0) - 1.0).abs() < 1e-9);
        assert!((trackpad_scroll_max_gain(DEFAULT_TRACKPAD_SCROLL_SPEED) - 4.2).abs() < 1e-9);
        assert!((trackpad_scroll_max_gain(1.0) - 8.0).abs() < 1e-9);
    }

    #[test]
    fn precision_low_end_and_ballistic_band_behavior() {
        // Trackpad default: calm low end, smooth mid-ramp, asymptotic 5.8x flick ceiling
        let tp_low = eval_pointer_gain(0.25, DeviceKind::Trackpad, DEFAULT_TRACKPAD_SPEED);
        let tp_mid = eval_pointer_gain(3.0, DeviceKind::Trackpad, DEFAULT_TRACKPAD_SPEED);
        let tp_hi = eval_pointer_gain(16.0, DeviceKind::Trackpad, DEFAULT_TRACKPAD_SPEED);
        assert!((1.05..=1.25).contains(&tp_low), "tp_low={tp_low}");
        assert!((3.8..=4.1).contains(&tp_mid), "tp_mid={tp_mid}");
        assert!((5.75..=5.80).contains(&tp_hi), "tp_hi={tp_hi}");

        // Mouse default: calmer precision aim at 0.25..1.0 in/s, smooth ramp through 2..8 in/s
        let ms_low = eval_pointer_gain(0.25, DeviceKind::Mouse, DEFAULT_MOUSE_SPEED);
        let ms_one = eval_pointer_gain(1.0, DeviceKind::Mouse, DEFAULT_MOUSE_SPEED);
        let ms_mid = eval_pointer_gain(5.0, DeviceKind::Mouse, DEFAULT_MOUSE_SPEED);
        let ms_hi = eval_pointer_gain(25.0, DeviceKind::Mouse, DEFAULT_MOUSE_SPEED);
        assert!((0.90..=0.98).contains(&ms_low), "ms_low={ms_low}");
        assert!((1.05..=1.18).contains(&ms_one), "ms_one={ms_one}");
        assert!((1.95..=2.15).contains(&ms_mid), "ms_mid={ms_mid}");
        assert!(ms_hi > 3.8 && ms_hi < 5.2, "ms_hi={ms_hi}");
    }

    #[test]
    fn trackpad_scroll_slow_is_near_one_to_one_and_never_exceeds_cap() {
        let speed = DEFAULT_TRACKPAD_SCROLL_SPEED;
        let cap = trackpad_scroll_max_gain(speed);

        // Slow tracking (0.5 in/s) should stay very close to 1.0x (~1.07x)
        let slow_gain = eval_trackpad_scroll_gain(0.5, speed);
        assert!(
            (1.0..1.15).contains(&slow_gain),
            "Slow scroll gain should be near 1:1, got {slow_gain}"
        );

        // Flat at speed = 0.0
        assert!((eval_trackpad_scroll_gain(10.0, 0.0) - 1.0).abs() < 1e-12);

        // Across all speeds, strictly increasing and strictly <= cap
        let mut prev = 1.0;
        for i in 1..=500 {
            let v = i as f64 * 0.1;
            let g = eval_trackpad_scroll_gain(v, speed);
            assert!(g > prev);
            assert!(g < cap + 1e-12);
            prev = g;
        }
    }

    #[test]
    fn mouse_wheel_deliberate_clicks_are_one_to_one() {
        for clicks in [0.5, 1.0, 2.0, 3.0, 4.0] {
            let g = eval_mouse_scroll_gain(clicks * 120.0, DEFAULT_MOUSE_SCROLL_SPEED);
            assert!((g - 1.0).abs() < 1e-12, "Deliberate clicks must be 1:1");
        }
        let fast = eval_mouse_scroll_gain(30.0 * 120.0, DEFAULT_MOUSE_SCROLL_SPEED);
        assert!(
            fast > 2.5 && fast < 4.5,
            "Fast spin should accelerate smoothly, got {fast}"
        );
    }

    #[test]
    fn velocity_tracker_damps_bluetooth_dt_jitter_spike() {
        let mut tracker = VelocityTracker::default_pointer();
        let dpi = 1208.4; // 47.575 units/mm trackpad sensor resolution

        // Steady motion at 2.0 in/s (~2416.8 units/s) at 90 Hz (11.11 ms per packet -> ~26.85 units/packet)
        let mut t_us: u64 = 1_000_000;
        let step_us: u64 = 11_111;
        let dx_steady = 2.0 * dpi * (step_us as f64 / 1_000_000.0);

        let mut steady_vel = 0.0;
        for _ in 0..10 {
            steady_vel = tracker.update(t_us, dx_steady, 0.0, dpi);
            t_us += step_us;
        }
        assert!(
            (steady_vel - 2.0).abs() < 0.35,
            "Steady speed should converge near 2.0 in/s, got {steady_vel}"
        );

        // Now inject a Bluetooth coalesced-packet jitter event: same dx arrives after only 0.5 ms!
        // Naive single-packet `dx / dt` would compute 2.0 * (11.11 / 0.5) = 44.4 in/s (22x spike!).
        let spike_t = t_us - step_us + 500; // 0.5 ms after previous packet
        let naive_spike = (dx_steady / dpi) / 0.0005;
        assert!(naive_spike > 40.0);

        let smoothed = tracker.update(spike_t, dx_steady, 0.0, dpi);
        assert!(
            smoothed < 4.0,
            "VelocityTracker must damp 44 in/s Bluetooth dt spike, got {smoothed}"
        );
    }

    #[test]
    fn subpixel_accumulator_conserves_total_displacement() {
        let mut acc = SubpixelAccumulator::new();
        let mut sum_in_x = 0.0;
        let mut sum_in_y = 0.0;
        let mut sum_out_x = 0_i32;
        let mut sum_out_y = 0_i32;

        // Mix of tiny positive, negative, and irrational sub-pixel steps
        for i in 0..500 {
            let dx = if i % 3 == 0 {
                0.31
            } else if i % 3 == 1 {
                0.17
            } else {
                -0.09
            };
            let dy = (i as f64 * 0.13).sin() * 0.45;
            sum_in_x += dx;
            sum_in_y += dy;
            let (ox, oy) = acc.push_pointer(dx, dy);
            sum_out_x += ox;
            sum_out_y += oy;
        }

        assert!(
            ((sum_out_x as f64 + acc.frac_x) - sum_in_x).abs() < 1e-9,
            "X displacement not conserved"
        );
        assert!(
            ((sum_out_y as f64 + acc.frac_y) - sum_in_y).abs() < 1e-9,
            "Y displacement not conserved"
        );
        assert!(acc.frac_x.abs() <= 0.5 + 1e-9);
        assert!(acc.frac_y.abs() <= 0.5 + 1e-9);

        // Verify coarse wheel synthesis from hi-res deltas
        let mut total_coarse = 0;
        let mut total_hi = 0;
        for _ in 0..10 {
            let (hi, coarse) = acc.push_wheel_v(36.0); // 10 * 36 = 360 -> 3 coarse clicks
            total_hi += hi;
            total_coarse += coarse;
        }
        assert_eq!(total_hi, 360);
        assert_eq!(total_coarse, 3);
    }
}
