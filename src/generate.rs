//! Compositor-native 64-point `libinput` custom acceleration & scroll curve generator.
//!
//! Generates ready-to-drop configs for Hyprland (`.conf` and Lua), Sway, Niri, KWin,
//! raw `libinput` points, and JSON, calibrated to detected or configured hardware
//! using kineticd's $C^\infty$ generalized Hill / Richards sigmoid physics.

use clap::ValueEnum;
use serde::Serialize;

use crate::config::Config;
use crate::physics::{
    eval_mouse_scroll_gain, eval_pointer_px_per_sec, eval_trackpad_scroll_px_per_sec, DeviceKind,
};
use crate::probe::{
    ProbeReport, ProbedDeviceKind, ProbedInputDevice, DEFAULT_TRACKPAD_UNITS_PER_MM,
    FALLBACK_RESOLUTION_SOURCE,
};

/// Number of uniform curve sample points emitted for `libinput` custom profiles.
pub const CURVE_POINTS: usize = 64;

/// Uniform speed step (units/ms) for trackpad pointer & scroll curves (`0..28.35 units/ms`).
pub const TRACKPAD_STEP: f64 = 0.45;

/// Uniform speed step (counts/ms) for mouse pointer curves (`0..40.95 counts/ms`).
pub const MOUSE_POINTER_STEP: f64 = 0.65;

/// Uniform speed step (v120/ms) for high-resolution mouse wheel curves (`0..12.6 v120/ms`).
pub const MOUSE_SCROLL_STEP: f64 = 0.20;

#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
pub enum OutputFormat {
    /// Hyprland Lua config (`hl.device({ ... })`)
    HyprlandLua,
    /// Native `hyprland.conf` `device { ... }` blocks
    Hyprland,
    /// Sway `input` configuration blocks
    Sway,
    /// Niri KDL `input` configuration snippet
    Niri,
    /// KWin (KDE Plasma) device groups for `~/.config/kcminputrc`
    Kwin,
    /// Raw libinput custom points (`step p0 p1 ... p63`)
    LibinputPoints,
    /// Machine-readable JSON payload
    Json,
}

#[derive(Debug, Clone, Serialize)]
pub struct CurveProfile {
    pub step: f64,
    pub points: Vec<f64>,
}

impl CurveProfile {
    /// Format as `step p0 p1 ... p63` (`%.6f`).
    pub fn format_points(&self) -> String {
        let mut parts = Vec::with_capacity(self.points.len() + 1);
        parts.push(format!("{:.6}", self.step));
        for &p in &self.points {
            parts.push(format!("{p:.6}"));
        }
        parts.join(" ")
    }

    /// Format as `step:p0,p1,...,p63`, the form KWin stores in `kcminputrc`.
    pub fn format_kwin_points(&self) -> String {
        let points: Vec<String> = self.points.iter().map(|p| format!("{p:.6}")).collect();
        format!("{:.6}:{}", self.step, points.join(","))
    }

    /// Format as `custom <step> <p0> <p1> ... <p63>`.
    pub fn format_custom_accel(&self) -> String {
        format!("custom {}", self.format_points())
    }
}

/// Curves of one input device for KWin, which configures each device on its own.
#[derive(Debug, Clone)]
pub struct KwinDevice {
    /// Group in `kcminputrc`.
    pub group: String,
    /// Resolution that the curves of a trackpad are for.
    pub units_per_mm: Option<f64>,
    pub pointer: CurveProfile,
    pub scroll: CurveProfile,
}

#[derive(Debug, Clone, Serialize)]
pub struct GeneratedProfiles {
    pub logical_ppi: f64,
    pub trackpad_units_per_mm: f64,
    pub trackpad_tracking_speed: f64,
    pub trackpad_scroll_speed: f64,
    pub trackpad_devices: Vec<String>,
    pub trackpad_pointer: CurveProfile,
    pub trackpad_scroll: CurveProfile,
    pub mouse_dpi: f64,
    pub mouse_tracking_speed: f64,
    pub mouse_scroll_speed: f64,
    pub mouse_devices: Vec<String>,
    pub mouse_pointer: CurveProfile,
    pub mouse_scroll: CurveProfile,
    /// Every probed touchpad and mouse.
    #[serde(skip)]
    pub kwin_devices: Vec<KwinDevice>,
}

fn sample_curve(step: f64, npoints: usize, eval: impl Fn(f64) -> f64) -> CurveProfile {
    let mut points = Vec::with_capacity(npoints);
    for i in 0..npoints {
        let speed_in = (i as f64) * step;
        let speed_out = if i == 0 { 0.0 } else { eval(speed_in) };
        points.push(speed_out);
    }
    CurveProfile { step, points }
}

/// Build all 64-point trackpad and mouse pointer/scroll profiles calibrated to `cfg` + `probe`.
pub fn build_profiles(cfg: &Config, probe: &ProbeReport) -> GeneratedProfiles {
    let logical_ppi = cfg
        .display
        .configured_ppi()
        .unwrap_or(probe.effective_logical_ppi);

    let trackpad_units_per_mm = cfg
        .trackpad
        .units_per_mm
        .or_else(|| {
            // One profile serves all selected pads. Do not let an earlier
            // uncalibrated input hide a real resolution on another pad.
            let names = &cfg.trackpad.device_names;
            probe
                .touchpads
                .iter()
                .filter(|t| names.is_empty() || names.contains(&t.hyprland_name))
                .filter(|t| t.resolution_source.as_deref() != Some(FALLBACK_RESOLUTION_SOURCE))
                .find_map(|t| t.units_per_mm)
        })
        .unwrap_or(DEFAULT_TRACKPAD_UNITS_PER_MM);

    let tp_speed = cfg.trackpad.tracking_speed;
    let tp_scroll_speed = cfg.trackpad.scroll_speed;
    let ms_dpi = cfg.mouse.dpi.max(100.0);
    let ms_speed = cfg.mouse.tracking_speed;
    let ms_scroll = cfg.mouse.scroll_speed;

    let trackpad_curves = |units_per_mm: f64| {
        let units_per_in = units_per_mm * 25.4;
        let pointer = sample_curve(TRACKPAD_STEP, CURVE_POINTS, |speed_in| {
            let v_ips = (speed_in * 1000.0) / units_per_in;
            eval_pointer_px_per_sec(v_ips, DeviceKind::Trackpad, tp_speed, logical_ppi) / 1000.0
        });
        let scroll = sample_curve(TRACKPAD_STEP, CURVE_POINTS, |speed_in| {
            let v_ips = (speed_in * 1000.0) / units_per_in;
            eval_trackpad_scroll_px_per_sec(v_ips, tp_scroll_speed, logical_ppi) / 1000.0
        });
        (pointer, scroll)
    };
    let (trackpad_pointer, trackpad_scroll) = trackpad_curves(trackpad_units_per_mm);

    let mouse_pointer = sample_curve(MOUSE_POINTER_STEP, CURVE_POINTS, |speed_in| {
        let v_ips = (speed_in * 1000.0) / ms_dpi;
        eval_pointer_px_per_sec(v_ips, DeviceKind::Mouse, ms_speed, logical_ppi) / 1000.0
    });

    let mouse_scroll = sample_curve(MOUSE_SCROLL_STEP, CURVE_POINTS, |speed_in| {
        let v120_per_sec = speed_in * 1000.0;
        let gain = eval_mouse_scroll_gain(v120_per_sec, ms_scroll);
        speed_in * gain
    });

    let trackpad_devices = if !cfg.trackpad.device_names.is_empty() {
        cfg.trackpad.device_names.clone()
    } else if !probe.touchpads.is_empty() {
        dedup_strings(probe.touchpads.iter().map(|d| d.hyprland_name.clone()))
    } else {
        vec!["touchpad".to_string()]
    };

    let mouse_devices = if !cfg.mouse.device_names.is_empty() {
        cfg.mouse.device_names.clone()
    } else if !probe.mice.is_empty() {
        dedup_strings(probe.mice.iter().map(|d| d.hyprland_name.clone()))
    } else {
        vec!["mouse".to_string()]
    };

    let mut kwin_devices: Vec<KwinDevice> = Vec::new();
    for dev in probe.touchpads.iter().chain(&probe.mice) {
        let group = kwin_group(dev);
        if kwin_devices.iter().any(|d| d.group == group) {
            continue;
        }
        kwin_devices.push(if dev.kind == ProbedDeviceKind::Touchpad {
            let units_per_mm = cfg
                .trackpad
                .units_per_mm
                .or(dev.units_per_mm)
                .unwrap_or(DEFAULT_TRACKPAD_UNITS_PER_MM);
            let (pointer, scroll) = trackpad_curves(units_per_mm);
            KwinDevice {
                group,
                units_per_mm: Some(units_per_mm),
                pointer,
                scroll,
            }
        } else {
            KwinDevice {
                group,
                units_per_mm: None,
                pointer: mouse_pointer.clone(),
                scroll: mouse_scroll.clone(),
            }
        });
    }

    GeneratedProfiles {
        logical_ppi,
        trackpad_units_per_mm,
        trackpad_tracking_speed: tp_speed,
        trackpad_scroll_speed: tp_scroll_speed,
        trackpad_devices,
        trackpad_pointer,
        trackpad_scroll,
        mouse_dpi: ms_dpi,
        mouse_tracking_speed: ms_speed,
        mouse_scroll_speed: ms_scroll,
        mouse_devices,
        mouse_pointer,
        mouse_scroll,
        kwin_devices,
    }
}

/// `kcminputrc` group of an input device: `[Libinput][<vendor>][<product>][<name>]`, with the ids
/// in decimal. KConfig escapes backslashes and brackets inside a group name.
fn kwin_group(dev: &ProbedInputDevice) -> String {
    let name = dev
        .name
        .replace('\\', "\\\\")
        .replace('[', "\\x5b")
        .replace(']', "\\x5d");
    format!("[Libinput][{}][{}][{name}]", dev.vendor, dev.product)
}

fn dedup_strings(iter: impl Iterator<Item = String>) -> Vec<String> {
    let mut out = Vec::new();
    for item in iter {
        if !out.contains(&item) {
            out.push(item);
        }
    }
    out
}

/// Render generated profiles in the requested compositor/output format.
pub fn render_profiles(
    profiles: &GeneratedProfiles,
    format: OutputFormat,
) -> Result<String, String> {
    match format {
        OutputFormat::HyprlandLua => Ok(render_hyprland_lua(profiles)),
        OutputFormat::Hyprland => Ok(render_hyprland_conf(profiles)),
        OutputFormat::Sway => Ok(render_sway(profiles)),
        OutputFormat::Niri => Ok(render_niri(profiles)),
        OutputFormat::Kwin => Ok(render_kwin(profiles)),
        OutputFormat::LibinputPoints => Ok(render_libinput_points(profiles)),
        OutputFormat::Json => serde_json::to_string_pretty(profiles)
            .map_err(|e| format!("Failed to serialize JSON: {e}")),
    }
}

fn render_hyprland_lua(p: &GeneratedProfiles) -> String {
    let mut out = String::new();
    out.push_str("-- Generated by kineticd (C∞ generalized Hill/Richards sigmoid curves)\n");
    out.push_str(&format!(
        "-- Calibration: logical_ppi={:.2}, trackpad={:.3} units/mm (speed={:.2}, scroll={:.2}), mouse={} DPI (speed={:.2}, scroll={:.2})\n\n",
        p.logical_ppi,
        p.trackpad_units_per_mm,
        p.trackpad_tracking_speed,
        p.trackpad_scroll_speed,
        p.mouse_dpi,
        p.mouse_tracking_speed,
        p.mouse_scroll_speed,
    ));

    out.push_str(&format!(
        "local trackpad_pointer_profile = \"{}\"\n",
        p.trackpad_pointer.format_custom_accel()
    ));
    out.push_str(&format!(
        "local trackpad_scroll_points   = \"{}\"\n\n",
        p.trackpad_scroll.format_points()
    ));

    for dev in &p.trackpad_devices {
        out.push_str(&format!(
            "hl.device({{\n  name          = \"{dev}\",\n  accel_profile = trackpad_pointer_profile,\n  scroll_points = trackpad_scroll_points,\n  scroll_factor = 1.0,\n}})\n\n"
        ));
    }

    out.push_str(&format!(
        "local mouse_pointer_profile = \"{}\"\n",
        p.mouse_pointer.format_custom_accel()
    ));
    out.push_str(&format!(
        "local mouse_scroll_points   = \"{}\"\n\n",
        p.mouse_scroll.format_points()
    ));

    for dev in &p.mouse_devices {
        out.push_str(&format!(
            "hl.device({{\n  name          = \"{dev}\",\n  accel_profile = mouse_pointer_profile,\n  scroll_points = mouse_scroll_points,\n  scroll_factor = 1.0,\n}})\n\n"
        ));
    }

    out
}

fn render_hyprland_conf(p: &GeneratedProfiles) -> String {
    let mut out = String::new();
    out.push_str("# Generated by kineticd (C∞ generalized Hill/Richards sigmoid curves)\n");
    out.push_str(&format!(
        "# Calibration: logical_ppi={:.2}, trackpad={:.3} units/mm (speed={:.2}, scroll={:.2}), mouse={} DPI (speed={:.2}, scroll={:.2})\n\n",
        p.logical_ppi,
        p.trackpad_units_per_mm,
        p.trackpad_tracking_speed,
        p.trackpad_scroll_speed,
        p.mouse_dpi,
        p.mouse_tracking_speed,
        p.mouse_scroll_speed,
    ));

    let tp_accel = p.trackpad_pointer.format_custom_accel();
    let tp_scroll = p.trackpad_scroll.format_points();
    for dev in &p.trackpad_devices {
        out.push_str(&format!(
            "device {{\n    name = {dev}\n    accel_profile = {tp_accel}\n    scroll_points = {tp_scroll}\n    scroll_factor = 1.0\n}}\n\n"
        ));
    }

    let ms_accel = p.mouse_pointer.format_custom_accel();
    let ms_scroll = p.mouse_scroll.format_points();
    for dev in &p.mouse_devices {
        out.push_str(&format!(
            "device {{\n    name = {dev}\n    accel_profile = {ms_accel}\n    scroll_points = {ms_scroll}\n    scroll_factor = 1.0\n}}\n\n"
        ));
    }

    out
}

fn render_sway(p: &GeneratedProfiles) -> String {
    let mut out = String::new();
    out.push_str("# Generated by kineticd (C∞ generalized Hill/Richards sigmoid curves)\n");
    out.push_str(&format!(
        "# Calibration: logical_ppi={:.2}, trackpad={:.3} units/mm (speed={:.2}), mouse={} DPI (speed={:.2})\n",
        p.logical_ppi,
        p.trackpad_units_per_mm,
        p.trackpad_tracking_speed,
        p.mouse_dpi,
        p.mouse_tracking_speed,
    ));
    out.push_str("# Note: Sway 1.10+ supports `accel_profile` flat/adaptive; for full custom\n");
    out.push_str(
        "# 64-point sigmoid curves + multi-frame velocity smoothing on Sway, use `kineticd daemon`\n",
    );
    out.push_str("# with `accel_profile flat` on the virtual pointer below.\n\n");

    out.push_str("input \"type:touchpad\" {\n");
    out.push_str("    natural_scroll enabled\n");
    out.push_str(&format!(
        "    # libinput custom accel points (step={:.2}, 64 pts): {}\n",
        p.trackpad_pointer.step,
        p.trackpad_pointer.format_points()
    ));
    out.push_str(&format!(
        "    # libinput custom scroll points (step={:.2}, 64 pts): {}\n",
        p.trackpad_scroll.step,
        p.trackpad_scroll.format_points()
    ));
    out.push_str("}\n\n");

    out.push_str("input \"*kineticd*\" {\n");
    out.push_str("    accel_profile flat\n");
    out.push_str("    pointer_accel 0.0\n");
    out.push_str("}\n");

    out
}

fn render_niri(p: &GeneratedProfiles) -> String {
    let mut out = String::new();
    out.push_str("// Generated by kineticd (C∞ generalized Hill/Richards sigmoid curves)\n");
    out.push_str(&format!(
        "// Calibration: logical_ppi={:.2}, trackpad={:.3} units/mm (speed={:.2}), mouse={} DPI (speed={:.2})\n",
        p.logical_ppi,
        p.trackpad_units_per_mm,
        p.trackpad_tracking_speed,
        p.mouse_dpi,
        p.mouse_tracking_speed,
    ));
    out.push_str(
        "// Niri delegates pointer acceleration to libinput; set `accel-profile \"flat\"`\n",
    );
    out.push_str("// when using `kineticd daemon` so kineticd applies sigmoid acceleration\n");
    out.push_str("// without double-acceleration.\n\n");

    out.push_str("input {\n");
    out.push_str("    touchpad {\n");
    out.push_str("        natural-scroll\n");
    out.push_str(&format!(
        "        // trackpad pointer custom points: {}\n",
        p.trackpad_pointer.format_points()
    ));
    out.push_str(&format!(
        "        // trackpad scroll custom points:  {}\n",
        p.trackpad_scroll.format_points()
    ));
    out.push_str("    }\n\n");
    out.push_str("    mouse {\n");
    out.push_str("        // Use flat profile when running `kineticd daemon`:\n");
    out.push_str("        accel-profile \"flat\"\n");
    out.push_str("        accel-speed 0.0\n");
    out.push_str(&format!(
        "        // mouse pointer custom points: {}\n",
        p.mouse_pointer.format_points()
    ));
    out.push_str(&format!(
        "        // mouse scroll custom points:  {}\n",
        p.mouse_scroll.format_points()
    ));
    out.push_str("    }\n");
    out.push_str("}\n");

    out
}

fn render_kwin(p: &GeneratedProfiles) -> String {
    let mut out = String::new();
    out.push_str("# Generated by kineticd (C∞ generalized Hill/Richards sigmoid curves)\n");
    out.push_str(&format!(
        "# Calibration: logical_ppi={:.2}, trackpad (speed={:.2}, scroll={:.2}), mouse={} DPI (speed={:.2}, scroll={:.2})\n",
        p.logical_ppi,
        p.trackpad_tracking_speed,
        p.trackpad_scroll_speed,
        p.mouse_dpi,
        p.mouse_tracking_speed,
        p.mouse_scroll_speed,
    ));
    out.push_str(
        "# Append to ~/.config/kcminputrc and log in again. Only for a KWin with custom\n",
    );
    out.push_str("# acceleration profiles (plasma/kwin!6937). Any other KWin takes the profile\n");
    out.push_str("# without the curves, and the pointer is many times too fast.\n");

    for dev in &p.kwin_devices {
        out.push('\n');
        if let Some(units_per_mm) = dev.units_per_mm {
            out.push_str(&format!("# trackpad={units_per_mm:.3} units/mm\n"));
        }
        // 4 = LIBINPUT_CONFIG_ACCEL_PROFILE_CUSTOM
        out.push_str(&format!(
            "{}\nPointerAccelerationProfile=4\nPointerAccelerationCustomPointsMotion={}\nPointerAccelerationCustomPointsScroll={}\nScrollFactor=1\n",
            dev.group,
            dev.pointer.format_kwin_points(),
            dev.scroll.format_kwin_points(),
        ));
    }

    out
}

fn render_libinput_points(p: &GeneratedProfiles) -> String {
    format!(
        "# kineticd calibrated libinput custom profiles (logical_ppi={:.2}, trackpad={:.3} u/mm, mouse={} DPI)\n\
         trackpad_pointer_accel={}\n\
         trackpad_scroll_points={}\n\
         mouse_pointer_accel={}\n\
         mouse_scroll_points={}\n",
        p.logical_ppi,
        p.trackpad_units_per_mm,
        p.mouse_dpi,
        p.trackpad_pointer.format_custom_accel(),
        p.trackpad_scroll.format_points(),
        p.mouse_pointer.format_custom_accel(),
        p.mouse_scroll.format_points(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn test_probe() -> ProbeReport {
        ProbeReport {
            touchpads: Vec::new(),
            mice: Vec::new(),
            displays: Vec::new(),
            effective_logical_ppi: 104.502857,
        }
    }

    #[test]
    fn generated_profiles_have_64_valid_monotonic_points() {
        let cfg = Config::default();
        let profiles = build_profiles(&cfg, &test_probe());

        for (label, curve) in [
            ("trackpad_pointer", &profiles.trackpad_pointer),
            ("trackpad_scroll", &profiles.trackpad_scroll),
            ("mouse_pointer", &profiles.mouse_pointer),
            ("mouse_scroll", &profiles.mouse_scroll),
        ] {
            assert_eq!(curve.points.len(), 64, "{label} must have 64 points");
            assert_eq!(curve.points[0], 0.0, "{label} point[0] must be 0.0");

            let mut prev = 0.0;
            for (idx, &val) in curve.points.iter().enumerate() {
                assert!(val.is_finite(), "{label}[{idx}] must be finite");
                assert!(val >= 0.0, "{label}[{idx}] must be non-negative");
                assert!(
                    val >= prev - 1e-9,
                    "{label}[{idx}] must be monotonic: {val} < {prev}"
                );
                prev = val;
            }

            // Formatted string must have 1 step + 64 points = 65 tokens
            let formatted = curve.format_points();
            let tokens: Vec<&str> = formatted.split_whitespace().collect();
            assert_eq!(tokens.len(), 65, "{label} formatted points count");
            for tok in tokens {
                assert!(tok.parse::<f64>().is_ok(), "invalid number token: {tok}");
            }
        }
    }

    #[test]
    fn all_output_formats_render_cleanly() {
        let cfg = Config::default();
        let profiles = build_profiles(&cfg, &test_probe());
        for fmt in [
            OutputFormat::HyprlandLua,
            OutputFormat::Hyprland,
            OutputFormat::Sway,
            OutputFormat::Niri,
            OutputFormat::Kwin,
            OutputFormat::LibinputPoints,
            OutputFormat::Json,
        ] {
            let rendered = render_profiles(&profiles, fmt).expect("render must succeed");
            assert!(!rendered.is_empty());
        }

        // JSON must round-trip cleanly
        let json_str = render_profiles(&profiles, OutputFormat::Json).unwrap();
        let parsed: serde_json::Value = serde_json::from_str(&json_str).unwrap();
        assert_eq!(
            parsed["trackpad_pointer"]["points"]
                .as_array()
                .unwrap()
                .len(),
            64
        );
    }
    fn test_device(name: &str, kind: ProbedDeviceKind) -> ProbedInputDevice {
        ProbedInputDevice {
            event_node: "/dev/input/event0".into(),
            name: name.to_string(),
            hyprland_name: name.to_lowercase(),
            vendor: 0x05ac,
            product: 0x035c,
            kind,
            units_per_mm: None,
            units_per_inch: None,
            resolution_source: None,
            has_hi_res_wheel: false,
            has_wheel: false,
            is_buttonpad: false,
            readable: false,
        }
    }

    #[test]
    fn kwin_curves_fit_the_resolution_of_each_trackpad() {
        let mut built_in = test_device("Built-in", ProbedDeviceKind::Touchpad);
        built_in.units_per_mm = Some(99.0);
        let mut magic = test_device("Magic Trackpad", ProbedDeviceKind::Touchpad);
        magic.units_per_mm = Some(47.575);
        let unknown = test_device("Unknown", ProbedDeviceKind::Touchpad);
        let mut probe = test_probe();
        // The same device twice, as with two event nodes, is one group.
        probe.touchpads = vec![built_in, magic.clone(), magic, unknown];

        let mut cfg = Config::default();
        let units = |cfg: &Config| -> Vec<Option<f64>> {
            let profiles = build_profiles(cfg, &probe);
            profiles
                .kwin_devices
                .iter()
                .map(|d| d.units_per_mm)
                .collect()
        };
        assert_eq!(
            units(&cfg),
            [
                Some(99.0),
                Some(47.575),
                Some(DEFAULT_TRACKPAD_UNITS_PER_MM)
            ]
        );

        // Every curve is the one that its device gets as the only one.
        let all = build_profiles(&cfg, &probe).kwin_devices;
        for (dev, probed) in all.iter().zip([0, 1, 3]) {
            let mut alone = test_probe();
            alone.touchpads = vec![probe.touchpads[probed].clone()];
            let alone = build_profiles(&cfg, &alone);
            assert_eq!(dev.pointer.points, alone.trackpad_pointer.points);
            assert_eq!(dev.scroll.points, alone.trackpad_scroll.points);
        }
        assert_ne!(all[0].pointer.points, all[1].pointer.points);

        cfg.trackpad.units_per_mm = Some(60.0);
        assert_eq!(units(&cfg), [Some(60.0); 3]);
    }

    #[test]
    fn kwin_output_has_one_group_per_probed_device() {
        let mut probe = test_probe();
        probe.touchpads = vec![test_device("Some Touchpad", ProbedDeviceKind::Touchpad)];
        probe.mice = vec![test_device("Mouse [2\\4]", ProbedDeviceKind::Mouse)];
        let profiles = build_profiles(&Config::default(), &probe);
        let rendered = render_profiles(&profiles, OutputFormat::Kwin).unwrap();

        let groups: Vec<&str> = rendered.lines().filter(|l| l.starts_with('[')).collect();
        assert_eq!(
            groups,
            [
                "[Libinput][1452][860][Some Touchpad]",
                "[Libinput][1452][860][Mouse \\x5b2\\\\4\\x5d]",
            ]
        );

        // KWin splits at ':' into the step and the points, and the points at ','.
        let motion: Vec<&str> = rendered
            .lines()
            .filter_map(|l| l.strip_prefix("PointerAccelerationCustomPointsMotion="))
            .collect();
        assert_eq!(motion.len(), 2);
        let (step, points) = motion[0].split_once(':').unwrap();
        assert_eq!(step.parse::<f64>().unwrap(), TRACKPAD_STEP);
        let points: Vec<f64> = points.split(',').map(|p| p.parse().unwrap()).collect();
        assert_eq!(points.len(), CURVE_POINTS);
        for (point, expected) in points.iter().zip(&profiles.trackpad_pointer.points) {
            assert!((point - expected).abs() < 1e-6);
        }

        // Without a probed device there is no group to write to.
        let empty = build_profiles(&Config::default(), &test_probe());
        let empty = render_profiles(&empty, OutputFormat::Kwin).unwrap();
        assert!(empty.lines().all(|l| l.starts_with('#')));
    }
}
