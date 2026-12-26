//! Compositor-agnostic userspace `evdev -> uinput` acceleration daemon.
//!
//! Works across KWin, GNOME/Mutter, COSMIC, Sway, Niri, Hyprland, and X11.
//! Intercepts explicitly matched pointer devices (NEVER keyboards or unknown devices),
//! runs multi-frame `VelocityTracker` smoothing, $C^\infty$ sigmoid acceleration,
//! and displacement-conserving `SubpixelAccumulator`, emitting accelerated events via
//! a virtual `uinput` pointer device.

use std::fs::OpenOptions;
use std::os::fd::AsRawFd;
use std::os::unix::fs::OpenOptionsExt;
use std::sync::atomic::{AtomicBool, Ordering};

use crate::config::Config;
use crate::evdev_sys::{
    evdev_grab, poll_fds, read_event, InputEvent, VirtualPointer, EV_KEY, EV_REL, EV_SYN,
    REL_HWHEEL, REL_HWHEEL_HI_RES, REL_WHEEL, REL_WHEEL_HI_RES, REL_X, REL_Y, SYN_REPORT,
};
use crate::physics::{
    eval_mouse_scroll_gain, eval_pointer_gain, DeviceKind, SubpixelAccumulator, VelocityTracker,
    REF_LOGICAL_PPI,
};
use crate::probe::{probe_input_devices, run_probe, ProbedDeviceKind, ProbedInputDevice};

static SHUTDOWN_REQUESTED: AtomicBool = AtomicBool::new(false);

extern "C" fn handle_shutdown_signal(_sig: libc::c_int) {
    SHUTDOWN_REQUESTED.store(true, Ordering::SeqCst);
}

fn install_signal_handlers() {
    SHUTDOWN_REQUESTED.store(false, Ordering::SeqCst);
    // SAFETY: Standard async-signal-safe handler storing an `AtomicBool`.
    unsafe {
        libc::signal(
            libc::SIGINT,
            handle_shutdown_signal as *const () as libc::sighandler_t,
        );
        libc::signal(
            libc::SIGTERM,
            handle_shutdown_signal as *const () as libc::sighandler_t,
        );
    }
}

/// RAII wrapper ensuring an open `evdev` device is always ungrabbed on drop.
struct ManagedDevice {
    info: ProbedInputDevice,
    file: std::fs::File,
    grabbed: bool,
    pointer_tracker: VelocityTracker,
    wheel_v_tracker: VelocityTracker,
    wheel_h_tracker: VelocityTracker,
    acc: SubpixelAccumulator,
    // Pending frame deltas accumulated until `EV_SYN / SYN_REPORT`
    frame_dx: i32,
    frame_dy: i32,
    frame_wheel_v_hires: i32,
    frame_wheel_h_hires: i32,
    frame_wheel_v_coarse: i32,
    frame_wheel_h_coarse: i32,
    frame_buttons: Vec<(u16, i32)>,
}

impl ManagedDevice {
    fn open(info: ProbedInputDevice, cfg: &Config, grab: bool) -> Result<Self, String> {
        let file = OpenOptions::new()
            .read(true)
            .custom_flags(libc::O_NONBLOCK)
            .open(&info.event_node)
            .map_err(|e| format!("Failed to open {}: {e}", info.event_node.display()))?;

        if grab {
            evdev_grab(&file, true).map_err(|e| {
                format!(
                    "Failed to grab {} ({}): {e}",
                    info.event_node.display(),
                    info.name
                )
            })?;
        }

        let d = &cfg.daemon;
        Ok(Self {
            info,
            file,
            grabbed: grab,
            pointer_tracker: VelocityTracker::new(
                d.velocity_window_ms,
                d.min_window_ms,
                d.velocity_ema_tau_ms,
                d.idle_timeout_ms,
            ),
            wheel_v_tracker: VelocityTracker::default_wheel(),
            wheel_h_tracker: VelocityTracker::default_wheel(),
            acc: SubpixelAccumulator::new(),
            frame_dx: 0,
            frame_dy: 0,
            frame_wheel_v_hires: 0,
            frame_wheel_h_hires: 0,
            frame_wheel_v_coarse: 0,
            frame_wheel_h_coarse: 0,
            frame_buttons: Vec::new(),
        })
    }

    fn flush_frame(
        &mut self,
        t_us: u64,
        cfg: &Config,
        logical_ppi: f64,
        dry_run: bool,
    ) -> Vec<InputEvent> {
        let mut out = Vec::new();
        let points_to_px = logical_ppi / REF_LOGICAL_PPI;

        // 1. Forward button events untouched
        for (code, val) in self.frame_buttons.drain(..) {
            out.push(InputEvent::new(EV_KEY, code, val));
        }

        // 2. Pointer relative motion -> VelocityTracker -> C∞ sigmoid gain -> SubpixelAccumulator
        if self.frame_dx != 0 || self.frame_dy != 0 {
            let raw_dx = self.frame_dx as f64;
            let raw_dy = self.frame_dy as f64;
            self.frame_dx = 0;
            self.frame_dy = 0;

            let dpi = cfg.mouse.dpi.max(100.0);
            let v_ips = self.pointer_tracker.update(t_us, raw_dx, raw_dy, dpi);
            let gain = eval_pointer_gain(v_ips, DeviceKind::Mouse, cfg.mouse.tracking_speed);

            // Convert hardware counts -> physical inches -> accelerated logical px -> uinput counts
            let scale = (96.0 * gain * points_to_px * cfg.daemon.output_scale) / dpi;
            let out_dx = raw_dx * scale;
            let out_dy = raw_dy * scale;
            let (ix, iy) = self.acc.push_pointer(out_dx, out_dy);

            if dry_run {
                eprintln!(
                    "[dry-run] {} ptr raw=({:.0},{:.0}) v={:.2} in/s gain={:.2}x -> out=({},{})",
                    self.info.name, raw_dx, raw_dy, v_ips, gain, ix, iy
                );
            }

            if ix != 0 {
                out.push(InputEvent::new(EV_REL, REL_X, ix));
            }
            if iy != 0 {
                out.push(InputEvent::new(EV_REL, REL_Y, iy));
            }
        }

        // 3. Vertical scroll (prefer hi-res v120 if present, otherwise promote coarse clicks to v120)
        let raw_v120 = if self.frame_wheel_v_hires != 0 {
            self.frame_wheel_v_hires
        } else if self.frame_wheel_v_coarse != 0 {
            self.frame_wheel_v_coarse * 120
        } else {
            0
        };
        self.frame_wheel_v_hires = 0;
        self.frame_wheel_v_coarse = 0;

        if raw_v120 != 0 {
            let v120_per_sec = self.wheel_v_tracker.update(t_us, raw_v120 as f64, 0.0, 1.0);
            let gain = eval_mouse_scroll_gain(v120_per_sec, cfg.mouse.scroll_speed);
            let (hi, coarse) = self.acc.push_wheel_v((raw_v120 as f64) * gain);

            if dry_run {
                eprintln!(
                    "[dry-run] {} wheel_v raw={} v={:.1} clicks/s gain={:.2}x -> hi={} coarse={}",
                    self.info.name,
                    raw_v120,
                    v120_per_sec / 120.0,
                    gain,
                    hi,
                    coarse
                );
            }

            if hi != 0 {
                out.push(InputEvent::new(EV_REL, REL_WHEEL_HI_RES, hi));
            }
            if coarse != 0 {
                out.push(InputEvent::new(EV_REL, REL_WHEEL, coarse));
            }
        }

        // 4. Horizontal scroll
        let raw_h120 = if self.frame_wheel_h_hires != 0 {
            self.frame_wheel_h_hires
        } else if self.frame_wheel_h_coarse != 0 {
            self.frame_wheel_h_coarse * 120
        } else {
            0
        };
        self.frame_wheel_h_hires = 0;
        self.frame_wheel_h_coarse = 0;

        if raw_h120 != 0 {
            let h120_per_sec = self.wheel_h_tracker.update(t_us, raw_h120 as f64, 0.0, 1.0);
            let gain = eval_mouse_scroll_gain(h120_per_sec, cfg.mouse.scroll_speed);
            let (hi, coarse) = self.acc.push_wheel_h((raw_h120 as f64) * gain);

            if hi != 0 {
                out.push(InputEvent::new(EV_REL, REL_HWHEEL_HI_RES, hi));
            }
            if coarse != 0 {
                out.push(InputEvent::new(EV_REL, REL_HWHEEL, coarse));
            }
        }

        out
    }
}

impl Drop for ManagedDevice {
    fn drop(&mut self) {
        if self.grabbed {
            let _ = evdev_grab(&self.file, false);
            self.grabbed = false;
        }
    }
}

/// Filter probed devices to ONLY explicitly matched relative-motion pointer devices.
///
/// Keyboards, touchscreens, audio jacks, and non-matched devices are strictly excluded.
pub fn select_daemon_devices(
    matchers: &[String],
    probed: &[ProbedInputDevice],
) -> Vec<ProbedInputDevice> {
    if matchers.is_empty() {
        return Vec::new();
    }

    let mut matched = Vec::new();
    for dev in probed {
        // Safety invariant: daemon only intercepts relative pointer/mouse devices.
        // Touchpads with multitouch gestures stay handled by libinput unless explicitly bridged.
        if dev.kind != ProbedDeviceKind::Mouse {
            continue;
        }

        let dev_path = dev.event_node.to_string_lossy();
        let name_lower = dev.name.to_lowercase();
        let slug_lower = dev.hyprland_name.to_lowercase();

        let is_match = matchers.iter().any(|m| {
            let m_trim = m.trim();
            if m_trim.is_empty() {
                return false;
            }
            if m_trim.starts_with("/dev/input/") {
                dev_path == m_trim
            } else {
                let needle = m_trim.to_lowercase();
                name_lower.contains(&needle) || slug_lower.contains(&needle)
            }
        });

        if is_match {
            matched.push(dev.clone());
        }
    }

    matched
}

/// Run the userspace `evdev -> uinput` acceleration daemon until `SIGINT`/`SIGTERM`.
pub fn run_daemon(cfg: &Config, cli_devices: &[String], dry_run: bool) -> Result<(), String> {
    let matchers: Vec<String> = if !cli_devices.is_empty() {
        cli_devices.to_vec()
    } else {
        cfg.daemon.devices.clone()
    };

    if matchers.is_empty() {
        return Err(
            "No target devices specified.\n\
             For safety, `kineticd daemon` NEVER grabs devices implicitly.\n\
             Pass `--device <name-substring-or-/dev/input/eventN>` or set `[daemon] devices = [...]` in config.toml.\n\
             Run `kineticd probe` to list available pointer devices."
                .to_string(),
        );
    }

    let probe = run_probe(cfg.display.configured_ppi());
    let logical_ppi = cfg
        .display
        .configured_ppi()
        .unwrap_or(probe.effective_logical_ppi);

    let all_probed = probe_input_devices();
    let targets = select_daemon_devices(&matchers, &all_probed);
    if targets.is_empty() {
        return Err(format!(
            "No safe pointer/mouse devices matched {:?}. Run `kineticd probe` to inspect detected devices.",
            matchers
        ));
    }

    install_signal_handlers();

    let mut managed = Vec::with_capacity(targets.len());
    for dev in targets {
        eprintln!(
            "kineticd: {} {} ({}) [vid={:04x} pid={:04x}]",
            if dry_run {
                "observing (dry-run)"
            } else {
                "grabbing"
            },
            dev.event_node.display(),
            dev.name,
            dev.vendor,
            dev.product,
        );
        managed.push(ManagedDevice::open(dev, cfg, !dry_run)?);
    }

    let mut vptr = if dry_run {
        None
    } else {
        let vp = VirtualPointer::create(&cfg.daemon.virtual_device_name, &[]).map_err(|e| {
            format!(
                "Failed to create virtual uinput pointer (/dev/uinput): {e}\n\
                 Hint: install contrib/99-kineticd.rules and add your user to the `input` group."
            )
        })?;
        eprintln!(
            "kineticd: created virtual pointer '{}' (logical_ppi={:.2}, mouse_dpi={:.0}, speed={:.2})",
            cfg.daemon.virtual_device_name, logical_ppi, cfg.mouse.dpi, cfg.mouse.tracking_speed
        );
        Some(vp)
    };

    eprintln!("kineticd: running (press Ctrl-C to stop cleanly)");

    while !SHUTDOWN_REQUESTED.load(Ordering::SeqCst) {
        let fds: Vec<i32> = managed.iter().map(|d| d.file.as_raw_fd()).collect();
        let ready = poll_fds(&fds, 200).map_err(|e| format!("poll failed: {e}"))?;

        for (idx, is_ready) in ready.into_iter().enumerate() {
            if !is_ready {
                continue;
            }
            let dev = &mut managed[idx];
            loop {
                match read_event(&mut dev.file) {
                    Ok(Some(ev)) => match ev.type_ {
                        EV_REL => match ev.code {
                            REL_X => dev.frame_dx += ev.value,
                            REL_Y => dev.frame_dy += ev.value,
                            REL_WHEEL_HI_RES => dev.frame_wheel_v_hires += ev.value,
                            REL_HWHEEL_HI_RES => dev.frame_wheel_h_hires += ev.value,
                            REL_WHEEL => dev.frame_wheel_v_coarse += ev.value,
                            REL_HWHEEL => dev.frame_wheel_h_coarse += ev.value,
                            _ => {}
                        },
                        EV_KEY => {
                            dev.frame_buttons.push((ev.code, ev.value));
                        }
                        EV_SYN if ev.code == SYN_REPORT => {
                            let events =
                                dev.flush_frame(ev.timestamp_us(), cfg, logical_ppi, dry_run);
                            if let Some(ref mut vp) = vptr {
                                if let Err(e) = vp.emit_batch(&events) {
                                    eprintln!("kineticd: uinput write error: {e}");
                                }
                            }
                        }
                        _ => {}
                    },
                    Ok(None) => break,
                    Err(e) => {
                        eprintln!(
                            "kineticd: read error on {}: {e}",
                            dev.info.event_node.display()
                        );
                        break;
                    }
                }
            }
        }
    }

    eprintln!("kineticd: shutting down cleanly, releasing devices...");
    drop(vptr);
    drop(managed);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    #[test]
    fn select_daemon_devices_never_selects_non_mice_or_unmatched() {
        let probed = vec![
            ProbedInputDevice {
                event_node: PathBuf::from("/dev/input/event26"),
                name: "Apple Inc. Magic Trackpad".to_string(),
                hyprland_name: "apple-inc.-magic-trackpad".to_string(),
                vendor: 0x004c,
                product: 0x0324,
                kind: ProbedDeviceKind::Touchpad,
                units_per_mm: Some(47.575),
                units_per_inch: Some(1208.405),
                resolution_source: Some("hardware-db".to_string()),
                has_hi_res_wheel: false,
                has_wheel: false,
                is_buttonpad: true,
                readable: false,
            },
            ProbedInputDevice {
                event_node: PathBuf::from("/dev/input/event4"),
                name: "Razer Razer Basilisk V3 X HyperSpeed".to_string(),
                hyprland_name: "razer-razer-basilisk-v3-x-hyperspeed".to_string(),
                vendor: 0x1532,
                product: 0x00b9,
                kind: ProbedDeviceKind::Mouse,
                units_per_mm: None,
                units_per_inch: None,
                resolution_source: None,
                has_hi_res_wheel: true,
                has_wheel: true,
                is_buttonpad: false,
                readable: true,
            },
        ];

        // Empty matcher returns nothing (safe default)
        assert!(select_daemon_devices(&[], &probed).is_empty());

        // Matching substring "apple" skips touchpad in relative daemon mode
        assert!(select_daemon_devices(&["apple".to_string()], &probed).is_empty());

        // Matching substring "basilisk" matches the mouse
        let m = select_daemon_devices(&["basilisk".to_string()], &probed);
        assert_eq!(m.len(), 1);
        assert_eq!(m[0].event_node, PathBuf::from("/dev/input/event4"));

        // Exact event node match works
        let m2 = select_daemon_devices(&["/dev/input/event4".to_string()], &probed);
        assert_eq!(m2.len(), 1);
    }
}
