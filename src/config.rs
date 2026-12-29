//! Configuration loading, defaults, and serialization for `kineticd`.

use std::fs;
use std::io;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

use crate::physics::{
    DEFAULT_MOUSE_SCROLL_SPEED, DEFAULT_MOUSE_SPEED, DEFAULT_TRACKPAD_SCROLL_SPEED,
    DEFAULT_TRACKPAD_SPEED, REF_LOGICAL_PPI,
};

/// Top-level `kineticd` configuration (`~/.config/kineticd/config.toml`).
#[derive(Debug, Clone, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct Config {
    pub display: DisplayConfig,
    pub trackpad: TrackpadConfig,
    pub mouse: MouseConfig,
    pub daemon: DaemonConfig,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct DisplayConfig {
    /// Override logical screen width in pixels (auto-detected if omitted).
    pub logical_width_px: Option<f64>,
    /// Override physical screen width in millimeters (auto-detected if omitted).
    pub width_mm: Option<f64>,
    /// Override logical display PPI directly (takes precedence over `logical_width_px` / `width_mm`).
    /// Pin this (or `logical_width_px` + `width_mm`) on multi-monitor setups with differing PPIs
    /// so generated curves do not shift based on monitor selection. Applies to both mouse and trackpad.
    pub logical_ppi: Option<f64>,
}

impl DisplayConfig {
    /// Resolve configured logical PPI, if manually specified.
    pub fn configured_ppi(&self) -> Option<f64> {
        if let Some(ppi) = self.logical_ppi {
            if ppi > 10.0 {
                return Some(ppi);
            }
        }
        if let (Some(w_px), Some(w_mm)) = (self.logical_width_px, self.width_mm) {
            if w_px > 0.0 && w_mm > 0.0 {
                return Some(w_px / (w_mm / 25.4));
            }
        }
        None
    }

    /// Fallback logical PPI when neither config nor hardware probing succeeds.
    pub fn fallback_ppi(&self) -> f64 {
        self.configured_ppi().unwrap_or(REF_LOGICAL_PPI)
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct TrackpadConfig {
    /// Normalized trackpad pointer tracking speed (`0.0..=1.0`, default `0.5`).
    pub tracking_speed: f64,
    /// Normalized 2-finger trackpad scroll speed (`0.0..=1.0`, default `0.5`).
    pub scroll_speed: f64,
    /// Override physical trackpad sensor resolution in units/mm (auto-detected if omitted).
    pub units_per_mm: Option<f64>,
    /// Optional explicit compositor device names (auto-detected if empty).
    pub device_names: Vec<String>,
}

impl Default for TrackpadConfig {
    fn default() -> Self {
        Self {
            tracking_speed: DEFAULT_TRACKPAD_SPEED,
            scroll_speed: DEFAULT_TRACKPAD_SCROLL_SPEED,
            units_per_mm: None,
            device_names: Vec::new(),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct MouseConfig {
    /// Physical mouse hardware DPI (counts per inch). Not auto-detected; default `1600`.
    /// `kineticd` divides counts by `dpi` to convert counts into physical inches, so setting `dpi`
    /// higher than the mouse's actual hardware DPI slows pointer movement and lower speeds it up.
    pub dpi: f64,
    /// Normalized mouse pointer tracking speed (`0.0..=1.0`, default `0.5`).
    pub tracking_speed: f64,
    /// High-resolution mouse wheel scroll acceleration scale (`0.0..=2.0`, default `0.8`).
    pub scroll_speed: f64,
    /// Optional explicit compositor device names (auto-detected if empty).
    pub device_names: Vec<String>,
}

impl Default for MouseConfig {
    fn default() -> Self {
        Self {
            dpi: 1600.0,
            tracking_speed: DEFAULT_MOUSE_SPEED,
            scroll_speed: DEFAULT_MOUSE_SCROLL_SPEED,
            device_names: Vec::new(),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct DaemonConfig {
    /// Explicit device matchers (event node path like `/dev/input/event4` or case-insensitive
    /// substring of the device name). Only matched pointer devices are ever intercepted;
    /// keyboards and unknown devices are always ignored.
    pub devices: Vec<String>,
    /// Virtual uinput device name exposed to the compositor.
    pub virtual_device_name: String,
    /// Sliding velocity integration window in milliseconds (default `32.0`).
    pub velocity_window_ms: f64,
    /// Minimum effective window floor in milliseconds to suppress Bluetooth `dt` spikes (default `8.0`).
    pub min_window_ms: f64,
    /// Exponential moving average time constant in milliseconds (default `14.0`).
    pub velocity_ema_tau_ms: f64,
    /// Idle gap in milliseconds after which velocity history resets (default `60.0`).
    pub idle_timeout_ms: f64,
    /// Output scaling factor (`1.0` matches 1 uinput count = 1 logical px under compositor `flat` profile).
    pub output_scale: f64,
}

impl Default for DaemonConfig {
    fn default() -> Self {
        Self {
            devices: Vec::new(),
            virtual_device_name: "kineticd Virtual Pointer".to_string(),
            velocity_window_ms: 32.0,
            min_window_ms: 8.0,
            velocity_ema_tau_ms: 14.0,
            idle_timeout_ms: 60.0,
            output_scale: 1.0,
        }
    }
}

impl Config {
    /// Default XDG config path: `$XDG_CONFIG_HOME/kineticd/config.toml` or `~/.config/kineticd/config.toml`.
    pub fn default_path() -> PathBuf {
        if let Ok(xdg) = std::env::var("XDG_CONFIG_HOME") {
            if !xdg.is_empty() {
                return PathBuf::from(xdg).join("kineticd").join("config.toml");
            }
        }
        if let Ok(home) = std::env::var("HOME") {
            if !home.is_empty() {
                return PathBuf::from(home)
                    .join(".config")
                    .join("kineticd")
                    .join("config.toml");
            }
        }
        PathBuf::from("kineticd.toml")
    }

    /// Load configuration from a TOML file, returning defaults if `path` is `None`
    /// and the default config file does not exist yet.
    pub fn load(path: Option<&Path>) -> Result<Self, String> {
        let target = match path {
            Some(p) => p.to_path_buf(),
            None => {
                let def = Self::default_path();
                if !def.exists() {
                    return Ok(Self::default());
                }
                def
            }
        };

        let raw = fs::read_to_string(&target)
            .map_err(|e| format!("Failed to read config {}: {e}", target.display()))?;
        toml::from_str::<Config>(&raw)
            .map_err(|e| format!("Failed to parse TOML config {}: {e}", target.display()))
    }

    /// Return a richly documented default `config.toml` template.
    pub fn example_toml() -> &'static str {
        include_str!("../config/kineticd.toml.example")
    }

    /// Write the documented example config to `path`, creating parent directories as needed.
    pub fn write_example(path: &Path, force: bool) -> io::Result<()> {
        if path.exists() && !force {
            return Err(io::Error::new(
                io::ErrorKind::AlreadyExists,
                format!(
                    "Config already exists at {} (pass --force to overwrite)",
                    path.display()
                ),
            ));
        }
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent)?;
        }
        fs::write(path, Self::example_toml())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn example_toml_matches_config_file() {
        assert_eq!(
            Config::example_toml(),
            include_str!("../config/kineticd.toml.example")
        );
        let _: Config = toml::from_str(Config::example_toml()).unwrap();
    }

    #[test]
    fn example_toml_parses_cleanly() {
        let cfg: Config = toml::from_str(Config::example_toml()).expect("example TOML must parse");
        assert!((cfg.trackpad.tracking_speed - 0.5).abs() < 1e-9);
        assert!((cfg.trackpad.scroll_speed - 0.5).abs() < 1e-9);
        assert!((cfg.mouse.tracking_speed - 0.5).abs() < 1e-9);
        assert!((cfg.mouse.dpi - 1600.0).abs() < 1e-9);
        assert!((cfg.mouse.scroll_speed - 0.8).abs() < 1e-9);
        assert_eq!(cfg.daemon.virtual_device_name, "kineticd Virtual Pointer");
    }

    #[test]
    fn partial_toml_fills_defaults() {
        let raw = r#"
[display]
logical_width_px = 2880
width_mm = 700

[mouse]
dpi = 800
"#;
        let cfg: Config = toml::from_str(raw).expect("partial TOML must parse");
        let ppi = cfg.display.configured_ppi().expect("PPI should compute");
        assert!((ppi - 104.502857).abs() < 1e-3);
        assert!((cfg.mouse.dpi - 800.0).abs() < 1e-9);
        assert!((cfg.trackpad.tracking_speed - DEFAULT_TRACKPAD_SPEED).abs() < 1e-9);
    }
}
