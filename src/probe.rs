//! Non-invasive hardware auto-probing for Linux input devices and displays.
//!
//! - Input devices: reads `/sys/class/input/event*/device/*` (world-readable without root)
//!   and optionally issues read-only `EVIOCGABS` ioctls (never grabbing devices) to obtain
//!   exact kernel touchpad `units/mm` resolution.
//! - Display logical PPI: queries active compositor (`hyprctl`, `swaymsg`, `niri`,
//!   `kscreen-doctor`) or parses connected `/sys/class/drm/*/edid` descriptors, with safe
//!   fallback to config / 110 PPI.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use serde::Serialize;

use crate::evdev_sys::{
    query_abs_info, ABS_MT_POSITION_X, ABS_X, BTN_LEFT, BTN_TOOL_FINGER, INPUT_PROP_BUTTONPAD,
    INPUT_PROP_DIRECT, INPUT_PROP_POINTER, REL_WHEEL, REL_WHEEL_HI_RES, REL_X, REL_Y,
};

/// Default fallback touchpad resolution (units/mm) if neither kernel ioctl nor known-device table matches.
pub const DEFAULT_TRACKPAD_UNITS_PER_MM: f64 = 47.575;

pub(crate) const FALLBACK_RESOLUTION_SOURCE: &str =
    "fallback (add user to 'input' group for live EVIOCGABS)";

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum ProbedDeviceKind {
    Touchpad,
    Mouse,
}

#[derive(Debug, Clone, Serialize)]
pub struct ProbedInputDevice {
    pub event_node: PathBuf,
    pub name: String,
    pub hyprland_name: String,
    pub vendor: u16,
    pub product: u16,
    pub kind: ProbedDeviceKind,
    /// Physical sensor resolution in units/mm (for touchpads).
    pub units_per_mm: Option<f64>,
    /// Physical sensor resolution in units/inch (for touchpads).
    pub units_per_inch: Option<f64>,
    /// How `units_per_mm` was determined (e.g. `"evdev-ioctl"`, `"hardware-db"`, `"fallback"`).
    pub resolution_source: Option<String>,
    pub has_hi_res_wheel: bool,
    pub has_wheel: bool,
    pub is_buttonpad: bool,
    pub readable: bool,
}

#[derive(Debug, Clone, Serialize)]
pub struct ProbedDisplay {
    pub name: String,
    pub description: String,
    pub logical_width_px: f64,
    pub logical_height_px: f64,
    pub physical_width_mm: f64,
    pub physical_height_mm: f64,
    pub scale: f64,
    pub logical_ppi: f64,
    pub focused: bool,
    pub source: String,
}

#[derive(Debug, Clone, Serialize)]
pub struct ProbeReport {
    pub touchpads: Vec<ProbedInputDevice>,
    pub mice: Vec<ProbedInputDevice>,
    pub displays: Vec<ProbedDisplay>,
    pub effective_logical_ppi: f64,
}

/// Ask the running KWin whether it has custom acceleration curves. `None` if there is no answer.
pub fn kwin_has_custom_curves(probe: &ProbeReport) -> Option<bool> {
    let has_property = |event: &str, property: &str| {
        Command::new("busctl")
            .args(["--user", "get-property", "org.kde.KWin"])
            .arg(format!("/org/kde/KWin/InputDevice/{event}"))
            .args(["org.kde.KWin.InputDevice", property])
            .output()
            .is_ok_and(|out| out.status.success())
    };
    probe.touchpads.iter().chain(&probe.mice).find_map(|dev| {
        let event = dev.event_node.file_name()?.to_str()?;
        // Without the curves, KWin knows the device but not this property.
        has_property(event, "name")
            .then(|| has_property(event, "supportsPointerAccelerationProfileCustom"))
    })
}

/// Convert a hardware input device name into Hyprland's normalized `device[name]` slug.
///
/// Matches Hyprland's `normalizeName`: trims, lowercases, and replaces spaces with `-`.
pub fn hyprland_device_slug(name: &str) -> String {
    let mut out = String::with_capacity(name.len());
    let mut prev_dash = false;
    for ch in name.trim().chars() {
        if ch.is_whitespace() {
            if !prev_dash {
                out.push('-');
                prev_dash = true;
            }
        } else {
            for lc in ch.to_lowercase() {
                out.push(lc);
            }
            prev_dash = false;
        }
    }
    out
}

/// Parse a Linux sysfs hex bitmask string (space-separated `usize`-width hex words,
/// most-significant word first) and test whether bit `bit` is set.
pub fn sysfs_bitmask_has_bit(mask_str: &str, bit: usize) -> bool {
    let words: Vec<u64> = mask_str
        .split_whitespace()
        .filter_map(|w| u64::from_str_radix(w, 16).ok())
        .collect();
    if words.is_empty() {
        return false;
    }
    let word_bits = usize::BITS as usize;
    let word_idx_from_lsb = bit / word_bits;
    let bit_in_word = bit % word_bits;
    if word_idx_from_lsb >= words.len() {
        return false;
    }
    let word = words[words.len() - 1 - word_idx_from_lsb];
    ((word >> bit_in_word) & 1) != 0
}

/// Check if a device's `capabilities/key` bitmask includes standard alphabetic keyboard keys
/// (`KEY_Q` = 16 through `KEY_P` = 25). Used to ensure keyboards and combo keyboard interfaces
/// are NEVER misclassified as mice or grabbed by `kineticd daemon`.
pub fn has_keyboard_alpha_keys(key_mask: &str) -> bool {
    // KEY_Q (16) .. KEY_P (25) — any real keyboard has all of these.
    let mut count = 0;
    for code in 16..=25 {
        if sysfs_bitmask_has_bit(key_mask, code) {
            count += 1;
        }
    }
    count >= 8
}

/// Known exact physical resolutions (units/mm) for popular touchpads where Linux kernel
/// `input_abs_set_res` either rounds to an integer or `/dev/input/eventN` is unreadable.
fn known_touchpad_resolution(vendor: u16, product: u16) -> Option<(f64, &'static str)> {
    match (vendor, product) {
        // Apple Magic Trackpad 2 (Lightning 0x0265 & USB-C 0x0324):
        // Linux `hid-magicmouse.c`: TRACKPAD2_RES_X = 7612 / 160.0 mm = 47.575 units/mm.
        (0x004c, 0x0265) | (0x004c, 0x0324) | (0x05ac, 0x0265) | (0x05ac, 0x0324) => {
            Some((47.575, "hardware-db (Apple Magic Trackpad 2)"))
        }
        // Apple Magic Trackpad 1
        (0x004c, 0x030e) | (0x05ac, 0x030e) => Some((45.0, "hardware-db (Apple Magic Trackpad 1)")),
        // MacBook Air 15-inch (M5): `hid-magicmouse.c` reports 99 units/mm on X.
        (0x05ac, 0x035c) => Some((99.0, "hardware-db (MacBook Air 15-inch, M5)")),
        _ => None,
    }
}

fn read_trimmed(path: &Path) -> Option<String> {
    fs::read_to_string(path).ok().map(|s| s.trim().to_string())
}

fn read_hex_u16(path: &Path) -> u16 {
    read_trimmed(path)
        .and_then(|s| u16::from_str_radix(s.trim_start_matches("0x"), 16).ok())
        .unwrap_or(0)
}

/// Scan `/sys/class/input/event*` for touchpads and mice without grabbing any device.
pub fn probe_input_devices() -> Vec<ProbedInputDevice> {
    probe_input_devices_in(Path::new("/sys/class/input"), Path::new("/dev/input"))
}

fn probe_input_devices_in(sys: &Path, input: &Path) -> Vec<ProbedInputDevice> {
    let mut entries: Vec<(u32, PathBuf)> = Vec::new();
    let Ok(dir) = fs::read_dir(sys) else {
        return Vec::new();
    };

    for entry in dir.flatten() {
        let fname = entry.file_name();
        let Some(name_str) = fname.to_str() else {
            continue;
        };
        if let Some(num_str) = name_str.strip_prefix("event") {
            if let Ok(num) = num_str.parse::<u32>() {
                entries.push((num, entry.path()));
            }
        }
    }
    entries.sort_by_key(|(num, _)| *num);

    let mut result = Vec::new();
    for (num, sys_path) in entries {
        let dev_dir = sys_path.join("device");
        let Some(name) = read_trimmed(&dev_dir.join("name")) else {
            continue;
        };
        if name.is_empty() || name.starts_with("kineticd ") {
            // Never probe our own virtual uinput device.
            continue;
        }

        let vendor = read_hex_u16(&dev_dir.join("id/vendor"));
        let product = read_hex_u16(&dev_dir.join("id/product"));
        let props = read_trimmed(&dev_dir.join("properties")).unwrap_or_default();
        let abs_mask = read_trimmed(&dev_dir.join("capabilities/abs")).unwrap_or_default();
        let rel_mask = read_trimmed(&dev_dir.join("capabilities/rel")).unwrap_or_default();
        let key_mask = read_trimmed(&dev_dir.join("capabilities/key")).unwrap_or_default();

        let is_direct = sysfs_bitmask_has_bit(&props, INPUT_PROP_DIRECT);
        let is_pointer = sysfs_bitmask_has_bit(&props, INPUT_PROP_POINTER);
        let is_buttonpad = sysfs_bitmask_has_bit(&props, INPUT_PROP_BUTTONPAD);

        let has_mt_xy = sysfs_bitmask_has_bit(&abs_mask, ABS_MT_POSITION_X as usize)
            && sysfs_bitmask_has_bit(&abs_mask, 0x36); // ABS_MT_POSITION_Y
        let has_abs_xy = sysfs_bitmask_has_bit(&abs_mask, ABS_X as usize)
            && sysfs_bitmask_has_bit(&abs_mask, 0x01); // ABS_Y
        let has_finger = sysfs_bitmask_has_bit(&key_mask, BTN_TOOL_FINGER as usize);

        let has_rel_xy = sysfs_bitmask_has_bit(&rel_mask, REL_X as usize)
            && sysfs_bitmask_has_bit(&rel_mask, REL_Y as usize);
        let has_btn_left = sysfs_bitmask_has_bit(&key_mask, BTN_LEFT as usize);
        let has_wheel = sysfs_bitmask_has_bit(&rel_mask, REL_WHEEL as usize);
        let has_hi_res_wheel = sysfs_bitmask_has_bit(&rel_mask, REL_WHEEL_HI_RES as usize);
        let has_kbd_keys = has_keyboard_alpha_keys(&key_mask);

        // Bolt advertises a complete touchpad on the generic receiver even
        // with only a mouse paired (#4). Its mouse shares the USB ID.
        const LOGITECH_BOLT: (u16, u16) = (0x046d, 0xc548);
        if (vendor, product) == LOGITECH_BOLT && name == "Logitech USB Receiver" && !has_rel_xy {
            continue;
        }

        let kind = if (has_mt_xy || (has_abs_xy && has_finger)) && (!is_direct || is_pointer) {
            ProbedDeviceKind::Touchpad
        } else if has_rel_xy && has_btn_left && !has_kbd_keys {
            ProbedDeviceKind::Mouse
        } else {
            continue;
        };

        let event_node = input.join(format!("event{num}"));
        let readable = fs::File::open(&event_node).is_ok();

        let (units_per_mm, resolution_source) = if kind == ProbedDeviceKind::Touchpad {
            probe_touchpad_resolution(&event_node, vendor, product)
        } else {
            (None, None)
        };

        result.push(ProbedInputDevice {
            event_node,
            hyprland_name: hyprland_device_slug(&name),
            name,
            vendor,
            product,
            kind,
            units_per_mm,
            units_per_inch: units_per_mm.map(|u| u * 25.4),
            resolution_source,
            has_hi_res_wheel,
            has_wheel,
            is_buttonpad,
            readable,
        });
    }

    result
}

fn probe_touchpad_resolution(
    event_node: &Path,
    vendor: u16,
    product: u16,
) -> (Option<f64>, Option<String>) {
    // 1. Try read-only EVIOCGABS ioctl first (exact kernel values when readable).
    let ioctl_res = query_abs_info(event_node, ABS_MT_POSITION_X)
        .or_else(|_| query_abs_info(event_node, ABS_X))
        .ok()
        .and_then(|info| {
            if info.resolution > 0 {
                Some(info.resolution as f64)
            } else {
                None
            }
        });

    // For devices with known sub-integer exact spec (e.g. Magic Trackpad 2 = 47.575 vs kernel int 48),
    // prefer the exact float spec if kernel reports the rounded integer, otherwise trust kernel ioctl.
    if let Some((known_res, known_src)) = known_touchpad_resolution(vendor, product) {
        if let Some(k_res) = ioctl_res {
            if (k_res - known_res).abs() <= 1.0 {
                return (Some(known_res), Some(format!("evdev-ioctl+{known_src}")));
            }
            return (Some(k_res), Some("evdev-ioctl".to_string()));
        }
        return (Some(known_res), Some(known_src.to_string()));
    }

    if let Some(k_res) = ioctl_res {
        return (Some(k_res), Some("evdev-ioctl".to_string()));
    }

    (
        Some(DEFAULT_TRACKPAD_UNITS_PER_MM),
        Some(FALLBACK_RESOLUTION_SOURCE.to_string()),
    )
}

/// Probe active displays via compositor IPC (`hyprctl`, `swaymsg`, `niri`, `kscreen-doctor`) or
/// DRM EDID.
pub fn probe_displays() -> Vec<ProbedDisplay> {
    if let Some(displays) = probe_hyprland_monitors() {
        if !displays.is_empty() {
            return displays;
        }
    }
    if let Some(displays) = probe_sway_outputs() {
        if !displays.is_empty() {
            return displays;
        }
    }
    if let Some(displays) = probe_niri_outputs() {
        if !displays.is_empty() {
            return displays;
        }
    }
    if let Some(displays) = probe_kscreen_outputs() {
        if !displays.is_empty() {
            return displays;
        }
    }
    probe_drm_edid_displays()
}

fn probe_hyprland_monitors() -> Option<Vec<ProbedDisplay>> {
    let out = Command::new("hyprctl")
        .args(["monitors", "-j"])
        .output()
        .ok()?;
    if !out.status.success() {
        return None;
    }
    let val: serde_json::Value = serde_json::from_slice(&out.stdout).ok()?;
    let arr = val.as_array()?;
    let mut displays = Vec::new();
    for m in arr {
        if m.get("disabled").and_then(|v| v.as_bool()).unwrap_or(false) {
            continue;
        }
        let width = m.get("width").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let height = m.get("height").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let scale = m
            .get("scale")
            .and_then(|v| v.as_f64())
            .unwrap_or(1.0)
            .max(0.1);
        let phys_w = m
            .get("physicalWidth")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let phys_h = m
            .get("physicalHeight")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        if width <= 0.0 || phys_w <= 0.0 {
            continue;
        }
        let logical_w = width / scale;
        let logical_h = height / scale;
        let logical_ppi = logical_w / (phys_w / 25.4);
        let name = m
            .get("name")
            .and_then(|v| v.as_str())
            .unwrap_or("unknown")
            .to_string();
        let description = m
            .get("description")
            .and_then(|v| v.as_str())
            .unwrap_or(&name)
            .to_string();
        let focused = m.get("focused").and_then(|v| v.as_bool()).unwrap_or(false);

        displays.push(ProbedDisplay {
            name,
            description,
            logical_width_px: logical_w,
            logical_height_px: logical_h,
            physical_width_mm: phys_w,
            physical_height_mm: phys_h,
            scale,
            logical_ppi,
            focused,
            source: "hyprctl".to_string(),
        });
    }
    Some(displays)
}

fn probe_sway_outputs() -> Option<Vec<ProbedDisplay>> {
    let out = Command::new("swaymsg")
        .args(["-t", "get_outputs"])
        .output()
        .ok()?;
    if !out.status.success() {
        return None;
    }
    let val: serde_json::Value = serde_json::from_slice(&out.stdout).ok()?;
    let arr = val.as_array()?;
    let mut displays = Vec::new();
    for m in arr {
        if !m.get("active").and_then(|v| v.as_bool()).unwrap_or(false) {
            continue;
        }
        let rect = m.get("rect")?;
        let logical_w = rect.get("width").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let logical_h = rect.get("height").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let scale = m
            .get("scale")
            .and_then(|v| v.as_f64())
            .unwrap_or(1.0)
            .max(0.1);
        let name = m
            .get("name")
            .and_then(|v| v.as_str())
            .unwrap_or("unknown")
            .to_string();
        // Sway outputs don't always expose physical mm; check DRM EDID by connector name if missing.
        let phys_w = find_drm_connector_width_mm(&name).unwrap_or(0.0);
        if logical_w <= 0.0 || phys_w <= 0.0 {
            continue;
        }
        let logical_ppi = logical_w / (phys_w / 25.4);
        let focused = m.get("focused").and_then(|v| v.as_bool()).unwrap_or(false);
        let make = m.get("make").and_then(|v| v.as_str()).unwrap_or("");
        let model = m.get("model").and_then(|v| v.as_str()).unwrap_or("");
        let description = format!("{make} {model}").trim().to_string();

        displays.push(ProbedDisplay {
            name,
            description,
            logical_width_px: logical_w,
            logical_height_px: logical_h,
            physical_width_mm: phys_w,
            physical_height_mm: 0.0,
            scale,
            logical_ppi,
            focused,
            source: "swaymsg+edid".to_string(),
        });
    }
    Some(displays)
}

fn probe_niri_outputs() -> Option<Vec<ProbedDisplay>> {
    let out = Command::new("niri")
        .args(["msg", "-j", "outputs"])
        .output()
        .ok()?;
    if !out.status.success() {
        return None;
    }
    let val: serde_json::Value = serde_json::from_slice(&out.stdout).ok()?;
    let obj = val.as_object()?;
    let mut displays = Vec::new();
    for (name, m) in obj {
        let logical = match m.get("logical") {
            Some(l) if !l.is_null() => l,
            _ => continue,
        };
        let logical_w = logical.get("width").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let logical_h = logical
            .get("height")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let scale = logical
            .get("scale")
            .and_then(|v| v.as_f64())
            .unwrap_or(1.0)
            .max(0.1);
        let phys = m.get("physical_size").and_then(|v| v.as_array());
        let phys_w = phys
            .and_then(|a| a.first())
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let phys_h = phys
            .and_then(|a| a.get(1))
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        if logical_w <= 0.0 || phys_w <= 0.0 {
            continue;
        }
        let logical_ppi = logical_w / (phys_w / 25.4);
        let make = m.get("make").and_then(|v| v.as_str()).unwrap_or("");
        let model = m.get("model").and_then(|v| v.as_str()).unwrap_or("");
        let description = format!("{make} {model}").trim().to_string();

        displays.push(ProbedDisplay {
            name: name.clone(),
            description,
            logical_width_px: logical_w,
            logical_height_px: logical_h,
            physical_width_mm: phys_w,
            physical_height_mm: phys_h,
            scale,
            logical_ppi,
            focused: displays.is_empty(),
            source: "niri".to_string(),
        });
    }
    Some(displays)
}

fn probe_kscreen_outputs() -> Option<Vec<ProbedDisplay>> {
    let out = Command::new("kscreen-doctor").arg("-j").output().ok()?;
    if !out.status.success() {
        return None;
    }
    parse_kscreen_outputs(&serde_json::from_slice(&out.stdout).ok()?)
}

/// Parse `kscreen-doctor -j` (KDE Plasma). Modes and physical sizes are both given for the
/// unrotated panel. The primary output has priority 1.
fn parse_kscreen_outputs(val: &serde_json::Value) -> Option<Vec<ProbedDisplay>> {
    let number = |v: &serde_json::Value, key: &str| v.get(key).and_then(|v| v.as_f64());
    let mut displays = Vec::new();
    for o in val.get("outputs")?.as_array()? {
        let flag = |key: &str| o.get(key).and_then(|v| v.as_bool()).unwrap_or(false);
        if !flag("enabled") || !flag("connected") {
            continue;
        }
        let mode_id = o.get("currentModeId");
        let mode_size = o
            .get("modes")
            .and_then(|v| v.as_array())
            .and_then(|modes| modes.iter().find(|m| m.get("id") == mode_id))
            .and_then(|m| m.get("size"));
        let (Some(mode_size), Some(size_mm)) = (mode_size, o.get("sizeMM")) else {
            continue;
        };
        let width = number(mode_size, "width").unwrap_or(0.0);
        let height = number(mode_size, "height").unwrap_or(0.0);
        let phys_w = number(size_mm, "width").unwrap_or(0.0);
        let phys_h = number(size_mm, "height").unwrap_or(0.0);
        if width <= 0.0 || phys_w <= 0.0 {
            continue;
        }
        let scale = number(o, "scale").unwrap_or(1.0).max(0.1);
        let logical_w = width / scale;
        let name = o
            .get("name")
            .and_then(|v| v.as_str())
            .unwrap_or("unknown")
            .to_string();

        displays.push(ProbedDisplay {
            description: name.clone(),
            name,
            logical_width_px: logical_w,
            logical_height_px: height / scale,
            physical_width_mm: phys_w,
            physical_height_mm: phys_h,
            scale,
            logical_ppi: logical_w / (phys_w / 25.4),
            focused: number(o, "priority") == Some(1.0),
            source: "kscreen-doctor".to_string(),
        });
    }
    Some(displays)
}

/// Parse a 128-byte base EDID block into `(native_w_px, native_h_px, width_mm, height_mm)`.
pub fn parse_edid_geometry(edid: &[u8]) -> Option<(f64, f64, f64, f64)> {
    if edid.len() < 128 {
        return None;
    }
    // Check standard EDID header magic
    if edid[0..8] != [0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00] {
        return None;
    }

    // First Detailed Timing Descriptor (bytes 54..72)
    let dtd = &edid[54..72];
    let pixel_clock = u16::from_le_bytes([dtd[0], dtd[1]]);
    let (h_active, v_active, dtd_w_mm, dtd_h_mm) = if pixel_clock != 0 {
        let h_act = (dtd[2] as u16) | (((dtd[4] as u16) & 0xf0) << 4);
        let v_act = (dtd[5] as u16) | (((dtd[7] as u16) & 0xf0) << 4);
        let w_mm = (dtd[12] as u16) | (((dtd[14] as u16) & 0xf0) << 4);
        let h_mm = (dtd[13] as u16) | (((dtd[14] as u16) & 0x0f) << 8);
        (h_act as f64, v_act as f64, w_mm as f64, h_mm as f64)
    } else {
        (0.0, 0.0, 0.0, 0.0)
    };

    // Fallback physical dimensions from basic display params (cm -> mm)
    let width_mm = if dtd_w_mm > 50.0 {
        dtd_w_mm
    } else {
        (edid[21] as f64) * 10.0
    };
    let height_mm = if dtd_h_mm > 50.0 {
        dtd_h_mm
    } else {
        (edid[22] as f64) * 10.0
    };

    if h_active > 0.0 && width_mm > 0.0 {
        Some((h_active, v_active, width_mm, height_mm))
    } else {
        None
    }
}

fn find_drm_connector_width_mm(connector_suffix: &str) -> Option<f64> {
    let dir = fs::read_dir("/sys/class/drm").ok()?;
    for entry in dir.flatten() {
        let fname = entry.file_name();
        let Some(name) = fname.to_str() else {
            continue;
        };
        if !name.ends_with(connector_suffix) {
            continue;
        }
        let edid = fs::read(entry.path().join("edid")).ok()?;
        if let Some((_, _, w_mm, _)) = parse_edid_geometry(&edid) {
            return Some(w_mm);
        }
    }
    None
}

fn probe_drm_edid_displays() -> Vec<ProbedDisplay> {
    let mut displays = Vec::new();
    let Ok(dir) = fs::read_dir("/sys/class/drm") else {
        return displays;
    };

    for entry in dir.flatten() {
        let path = entry.path();
        let status = read_trimmed(&path.join("status")).unwrap_or_default();
        if status != "connected" {
            continue;
        }
        let Ok(edid) = fs::read(path.join("edid")) else {
            continue;
        };
        let Some((w_px, h_px, w_mm, h_mm)) = parse_edid_geometry(&edid) else {
            continue;
        };
        let name = entry.file_name().to_string_lossy().to_string();
        let logical_ppi = w_px / (w_mm / 25.4);
        displays.push(ProbedDisplay {
            description: name.clone(),
            name,
            logical_width_px: w_px,
            logical_height_px: h_px,
            physical_width_mm: w_mm,
            physical_height_mm: h_mm,
            scale: 1.0,
            logical_ppi,
            focused: displays.is_empty(),
            source: "drm-edid".to_string(),
        });
    }

    displays
}

/// Run a complete hardware probe and compute effective logical PPI (with fallback).
pub fn run_probe(configured_ppi: Option<f64>) -> ProbeReport {
    let all = probe_input_devices();
    let mut touchpads = Vec::new();
    let mut mice = Vec::new();
    for dev in all {
        match dev.kind {
            ProbedDeviceKind::Touchpad => touchpads.push(dev),
            ProbedDeviceKind::Mouse => mice.push(dev),
        }
    }

    let displays = probe_displays();
    let probed_ppi = displays
        .iter()
        .find(|d| d.focused)
        .or_else(|| displays.first())
        .map(|d| d.logical_ppi);

    let effective_logical_ppi = configured_ppi
        .or(probed_ppi)
        .unwrap_or(crate::physics::REF_LOGICAL_PPI);

    ProbeReport {
        touchpads,
        mice,
        displays,
        effective_logical_ppi,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bolt_receiver_does_not_supply_a_trackpad_profile() {
        use crate::{config::Config, generate::build_profiles};

        // The generic receiver exposes MT axes and BTN_TOOL_FINGER
        // even with only a mouse paired. Keep real event devices out of this test.
        let root = std::env::temp_dir().join(format!("kineticd-input-{}", std::process::id()));
        fs::create_dir(&root).unwrap();
        let bolt = ("046d", "c548");
        let mt = ("6e0800001000003", "0", "e520 10000 0 0 0 0");
        let mouse = ("0", "1943", "1f0000 0 0 0 0");
        let pad = ("673800001000003", "0", "0");
        let nodes = [
            ("Logitech USB Receiver", bolt, mt),
            ("Logitech USB Receiver Mouse", bolt, mouse),
            ("Apple MTP multi-touch", ("05ac", "035c"), pad),
            ("Other touchpad", ("1234", "abcd"), mt),
        ];
        for (event, (name, (vendor, product), (abs, rel, key))) in nodes.into_iter().enumerate() {
            let dir = root.join(format!("event{event}/device"));
            fs::create_dir_all(dir.join("id")).unwrap();
            fs::create_dir(dir.join("capabilities")).unwrap();
            for (file, value) in [
                ("name", name),
                ("id/vendor", vendor),
                ("id/product", product),
                ("capabilities/abs", abs),
                ("capabilities/rel", rel),
                ("capabilities/key", key),
            ] {
                fs::write(dir.join(file), value).unwrap();
            }
        }

        let devices = probe_input_devices_in(&root, &root.join("input"));
        fs::remove_dir_all(&root).unwrap();
        let (touchpads, mice) = devices
            .into_iter()
            .partition(|d| d.kind == ProbedDeviceKind::Touchpad);
        let mut report = ProbeReport {
            touchpads,
            mice,
            displays: vec![],
            effective_logical_ppi: 110.0,
        };
        let mut cfg = Config::default();
        let profiles = build_profiles(&cfg, &report);
        assert_eq!(
            profiles.trackpad_devices,
            ["apple-mtp-multi-touch", "other-touchpad"]
        );
        assert_eq!(profiles.mouse_devices, ["logitech-usb-receiver-mouse"]);
        assert_eq!(profiles.kwin_devices.len(), 3);
        assert!(profiles
            .kwin_devices
            .iter()
            .all(|d| !d.group.ends_with("[Logitech USB Receiver]")));
        assert_eq!(profiles.trackpad_units_per_mm, 99.0);
        report.touchpads.reverse();
        assert_eq!(build_profiles(&cfg, &report).trackpad_units_per_mm, 99.0);
        report.touchpads.reverse();
        cfg.trackpad.device_names = vec!["other-touchpad".into()];
        assert_eq!(
            build_profiles(&cfg, &report).trackpad_units_per_mm,
            DEFAULT_TRACKPAD_UNITS_PER_MM
        );
        cfg.trackpad.units_per_mm = Some(75.0);
        assert_eq!(build_profiles(&cfg, &report).trackpad_units_per_mm, 75.0);
    }

    #[test]
    fn known_resolutions_cover_unreadable_event_nodes() {
        let known = |product| known_touchpad_resolution(0x05ac, product).map(|(res, _)| res);
        assert_eq!(known(0x0324), Some(47.575));
        assert_eq!(known(0x035c), Some(99.0));
        assert_eq!(known(0xffff), None);
    }

    #[test]
    fn bitmask_parses_real_sysfs_values() {
        // Real sysfs values observed on Linux for Apple Magic Trackpad 2 (event26):
        let tp_abs = "673800001000003";
        assert!(sysfs_bitmask_has_bit(tp_abs, ABS_X as usize));
        assert!(sysfs_bitmask_has_bit(tp_abs, ABS_MT_POSITION_X as usize));
        assert!(sysfs_bitmask_has_bit(tp_abs, 0x36)); // ABS_MT_POSITION_Y

        // Real sysfs values for Razer Basilisk mouse (event4):
        let ms_rel = "1943";
        assert!(sysfs_bitmask_has_bit(ms_rel, REL_X as usize));
        assert!(sysfs_bitmask_has_bit(ms_rel, REL_Y as usize));
        assert!(sysfs_bitmask_has_bit(ms_rel, REL_WHEEL as usize));
        assert!(sysfs_bitmask_has_bit(ms_rel, REL_WHEEL_HI_RES as usize));

        let ms_key = "1f0000 0 0 0 0";
        assert!(sysfs_bitmask_has_bit(ms_key, BTN_LEFT as usize));
        assert!(!has_keyboard_alpha_keys(ms_key));

        // Real sysfs values for Razer Keyboard interface (event5):
        let kbd_key =
            "733eff 0 0 483ffff17aff32d bfd4444600000000 1 130c730b17c007 ffbf7bfad941dfff febeffdfffefffff fffffffffffffffe";
        assert!(has_keyboard_alpha_keys(kbd_key));
    }

    #[test]
    fn hyprland_slug_matches_hyprctl() {
        assert_eq!(
            hyprland_device_slug("Apple Inc. Magic Trackpad"),
            "apple-inc.-magic-trackpad"
        );
        assert_eq!(
            hyprland_device_slug("Razer Razer Basilisk V3 X HyperSpeed"),
            "razer-razer-basilisk-v3-x-hyperspeed"
        );
        assert_eq!(
            hyprland_device_slug("Razer Razer Basilisk V3 X HyperSpeed Mouse"),
            "razer-razer-basilisk-v3-x-hyperspeed-mouse"
        );
    }

    #[test]
    fn edid_parser_extracts_dtd_dimensions() {
        let mut edid = [0u8; 128];
        edid[0..8].copy_from_slice(&[0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00]);
        // DTD at 54..72: pixel clock non-zero, 3840x2160, 700x400 mm
        edid[54] = 0x01;
        edid[55] = 0x02;
        // h_active = 3840 = 0x0F00
        edid[56] = 0x00;
        edid[58] = 0xF0;
        // v_active = 2160 = 0x0870
        edid[59] = 0x70;
        edid[61] = 0x80;
        // w_mm = 700 = 0x2BC, h_mm = 400 = 0x190
        edid[66] = 0xBC;
        edid[67] = 0x90;
        edid[68] = 0x21;

        let (w, h, w_mm, h_mm) = parse_edid_geometry(&edid).expect("valid EDID");
        assert!((w - 3840.0).abs() < 1e-6);
        assert!((h - 2160.0).abs() < 1e-6);
        assert!((w_mm - 700.0).abs() < 1e-6);
        assert!((h_mm - 400.0).abs() < 1e-6);
    }

    #[test]
    fn kscreen_outputs_use_the_scale_and_skip_disabled_ones() {
        let val = serde_json::json!({ "outputs": [
            { "name": "eDP-1", "enabled": true, "connected": true, "scale": 1.5, "priority": 1,
              "sizeMM": { "width": 326, "height": 211 }, "currentModeId": "1",
              "modes": [
                  { "id": "0", "size": { "width": 1920, "height": 1200 } },
                  { "id": "1", "size": { "width": 2880, "height": 1864 } } ] },
            { "name": "DP-1", "enabled": false, "connected": true, "scale": 1.0, "priority": 0,
              "sizeMM": { "width": 600, "height": 340 }, "currentModeId": "0",
              "modes": [ { "id": "0", "size": { "width": 2560, "height": 1440 } } ] },
            { "name": "DP-2", "enabled": true, "connected": true, "scale": 1.0, "priority": 2,
              "sizeMM": { "width": 0, "height": 0 }, "currentModeId": "0",
              "modes": [ { "id": "0", "size": { "width": 2560, "height": 1440 } } ] }
        ] });
        let displays = parse_kscreen_outputs(&val).unwrap();
        assert_eq!(displays.len(), 1);
        assert_eq!(displays[0].name, "eDP-1");
        assert!(displays[0].focused);
        assert_eq!(displays[0].logical_width_px, 1920.0);
        assert!((displays[0].logical_ppi - 149.595).abs() < 0.01);

        assert!(parse_kscreen_outputs(&serde_json::json!({})).is_none());
    }
}
