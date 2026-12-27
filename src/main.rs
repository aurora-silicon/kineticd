use std::path::PathBuf;
use std::process::ExitCode;

use clap::{Parser, Subcommand, ValueEnum};

use kineticd::config::Config;
use kineticd::daemon::run_daemon;
use kineticd::generate::{build_profiles, render_profiles, OutputFormat};
use kineticd::physics::{
    eval_mouse_scroll_gain, eval_pointer_gain, eval_pointer_px_per_sec, eval_trackpad_scroll_gain,
    eval_trackpad_scroll_px_per_sec, pointer_sigmoid_params, trackpad_scroll_sigmoid_params,
    DeviceKind, DEFAULT_MOUSE_SCROLL_SPEED, DEFAULT_MOUSE_SPEED, DEFAULT_TRACKPAD_SCROLL_SPEED,
    DEFAULT_TRACKPAD_SPEED,
};
use kineticd::probe::{kwin_has_custom_curves, run_probe};

#[derive(Debug, Parser)]
#[command(
    name = "kineticd",
    version,
    about = "Compositor-agnostic C∞ sigmoid parametric pointer, scroll, and trackpad acceleration for Linux"
)]
struct Cli {
    #[command(subcommand)]
    command: Commands,
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum PreviewDeviceType {
    Trackpad,
    Mouse,
}

#[derive(Debug, Subcommand)]
enum Commands {
    /// Detect connected touchpads, mice (with physical resolution), and display logical PPI.
    Probe {
        /// Optional path to kineticd config.toml
        #[arg(long)]
        config: Option<PathBuf>,
        /// Output probe report as JSON
        #[arg(long)]
        json: bool,
    },

    /// Print velocity -> gain -> screen speed tables for any normalized tracking/scroll speed.
    Preview {
        /// Device type to preview
        #[arg(long, value_enum, default_value_t = PreviewDeviceType::Trackpad)]
        device_type: PreviewDeviceType,
        /// Normalized pointer tracking speed (0.0..=1.0, default 0.5)
        #[arg(long)]
        speed: Option<f64>,
        /// Normalized trackpad scroll speed (0.0..=1.0, default 0.5) or mouse wheel scale (default 0.8)
        #[arg(long)]
        scroll_speed: Option<f64>,
        /// Override logical display PPI (auto-detected if omitted)
        #[arg(long)]
        ppi: Option<f64>,
        /// Override logical display width in px for screens/s calculation
        #[arg(long)]
        screen_width_px: Option<f64>,
    },

    /// Generate calibrated 64-point libinput acceleration & scroll configs for your compositor.
    Generate {
        /// Output format
        #[arg(long, value_enum, default_value_t = OutputFormat::HyprlandLua)]
        format: OutputFormat,
        /// Optional path to kineticd config.toml
        #[arg(long)]
        config: Option<PathBuf>,
        /// Override normalized trackpad pointer speed (0.0..=1.0)
        #[arg(long)]
        trackpad_speed: Option<f64>,
        /// Override normalized trackpad scroll speed (0.0..=1.0)
        #[arg(long)]
        trackpad_scroll_speed: Option<f64>,
        /// Override normalized mouse pointer speed (0.0..=1.0)
        #[arg(long)]
        mouse_speed: Option<f64>,
        /// Override mouse hardware DPI
        #[arg(long)]
        mouse_dpi: Option<f64>,
    },

    /// Write a documented ~/.config/kineticd/config.toml configuration template.
    InitConfig {
        /// Destination path (defaults to ~/.config/kineticd/config.toml)
        #[arg(long)]
        path: Option<PathBuf>,
        /// Overwrite existing config file
        #[arg(long)]
        force: bool,
    },

    /// Run the compositor-agnostic evdev -> uinput userspace acceleration daemon.
    Daemon {
        /// Optional path to kineticd config.toml
        #[arg(long)]
        config: Option<PathBuf>,
        /// Explicit pointer device(s) to intercept (event path or name substring)
        #[arg(long = "device", short = 'd')]
        devices: Vec<String>,
        /// Observe events without grabbing devices or creating /dev/uinput
        #[arg(long)]
        dry_run: bool,
    },
}

fn main() -> ExitCode {
    let cli = Cli::parse();
    let res = match cli.command {
        Commands::Probe { config, json } => cmd_probe(config.as_deref(), json),
        Commands::Preview {
            device_type,
            speed,
            scroll_speed,
            ppi,
            screen_width_px,
        } => cmd_preview(device_type, speed, scroll_speed, ppi, screen_width_px),
        Commands::Generate {
            format,
            config,
            trackpad_speed,
            trackpad_scroll_speed,
            mouse_speed,
            mouse_dpi,
        } => cmd_generate(
            format,
            config.as_deref(),
            trackpad_speed,
            trackpad_scroll_speed,
            mouse_speed,
            mouse_dpi,
        ),
        Commands::InitConfig { path, force } => cmd_init_config(path, force),
        Commands::Daemon {
            config,
            devices,
            dry_run,
        } => cmd_daemon(config.as_deref(), &devices, dry_run),
    };

    match res {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("error: {err}");
            ExitCode::FAILURE
        }
    }
}

fn cmd_probe(config_path: Option<&std::path::Path>, json: bool) -> Result<(), String> {
    let cfg = Config::load(config_path)?;
    let report = run_probe(cfg.display.configured_ppi());

    if json {
        let s = serde_json::to_string_pretty(&report)
            .map_err(|e| format!("Failed to serialize probe report: {e}"))?;
        println!("{s}");
        return Ok(());
    }

    println!("=== Displays ===");
    if report.displays.is_empty() {
        println!(
            "  (none detected; fallback logical PPI = {:.2})",
            report.effective_logical_ppi
        );
    } else {
        for d in &report.displays {
            let focus_tag = if d.focused { " [focused]" } else { "" };
            println!(
                "  {}{} ({}): {:.0}x{:.0} logical px @ scale {:.2}x, {:.0}x{:.0} mm -> {:.2} logical PPI [{}]",
                d.name,
                focus_tag,
                d.description,
                d.logical_width_px,
                d.logical_height_px,
                d.scale,
                d.physical_width_mm,
                d.physical_height_mm,
                d.logical_ppi,
                d.source,
            );
        }
    }
    println!(
        "  Effective logical PPI: {:.2}\n",
        report.effective_logical_ppi
    );

    println!("=== Touchpads ({}) ===", report.touchpads.len());
    if report.touchpads.is_empty() {
        println!("  (none detected)");
    } else {
        for tp in &report.touchpads {
            let res_str = match (tp.units_per_mm, tp.units_per_inch) {
                (Some(mm), Some(inch)) => format!("{mm:.3} units/mm ({inch:.1} units/in)"),
                _ => "unknown".to_string(),
            };
            let src = tp.resolution_source.as_deref().unwrap_or("unknown");
            let perms = if tp.readable {
                "readable"
            } else {
                "no-read-perm"
            };
            println!(
                "  {}  {}  [{:04x}:{:04x}]  slug={}",
                tp.event_node.display(),
                tp.name,
                tp.vendor,
                tp.product,
                tp.hyprland_name,
            );
            println!("    resolution: {res_str} [{src}]  ({perms})");
        }
    }
    println!();

    println!("=== Mice ({}) ===", report.mice.len());
    if report.mice.is_empty() {
        println!("  (none detected)");
    } else {
        for ms in &report.mice {
            let wheel = if ms.has_hi_res_wheel {
                "hi-res v120 wheel"
            } else if ms.has_wheel {
                "standard wheel"
            } else {
                "no wheel"
            };
            let perms = if ms.readable {
                "readable"
            } else {
                "no-read-perm"
            };
            println!(
                "  {}  {}  [{:04x}:{:04x}]  slug={}",
                ms.event_node.display(),
                ms.name,
                ms.vendor,
                ms.product,
                ms.hyprland_name,
            );
            println!("    capabilities: {wheel}  ({perms})");
        }
    }

    Ok(())
}

fn cmd_preview(
    device_type: PreviewDeviceType,
    speed_arg: Option<f64>,
    scroll_speed_arg: Option<f64>,
    ppi_arg: Option<f64>,
    screen_width_arg: Option<f64>,
) -> Result<(), String> {
    let probe = run_probe(ppi_arg);
    let logical_ppi = ppi_arg.unwrap_or(probe.effective_logical_ppi);
    let screen_width_px = screen_width_arg
        .or_else(|| {
            probe
                .displays
                .iter()
                .find(|d| d.focused)
                .or_else(|| probe.displays.first())
                .map(|d| d.logical_width_px)
        })
        .unwrap_or(2560.0);

    let (kind, default_speed, label) = match device_type {
        PreviewDeviceType::Trackpad => (DeviceKind::Trackpad, DEFAULT_TRACKPAD_SPEED, "Trackpad"),
        PreviewDeviceType::Mouse => (DeviceKind::Mouse, DEFAULT_MOUSE_SPEED, "Mouse"),
    };
    let speed = speed_arg.unwrap_or(default_speed).clamp(0.0, 1.0);
    let sp = pointer_sigmoid_params(kind, speed);

    println!(
        "=== {label} Pointer Curve (speed = {speed:.2}, g_min = {:.2}x, g_max = {:.2}x, v0 = {:.2} in/s, p = {:.2}, q = {:.2}) ===",
        sp.g_min, sp.g_max, sp.v0, sp.p, sp.q
    );
    println!(
        "Display calibration: {:.2} logical PPI, {:.0} logical px wide\n",
        logical_ppi, screen_width_px
    );
    println!(
        "{:>10} | {:>10} | {:>12} | {:>11}",
        "Speed in/s", "Gain", "Output px/s", "Screens/s"
    );
    println!("{}", "-".repeat(53));

    for v_ips in [0.25, 0.5, 1.0, 2.0, 3.0, 5.0, 8.0, 12.0, 16.0, 20.0, 25.0] {
        let gain = eval_pointer_gain(v_ips, kind, speed);
        let px_s = eval_pointer_px_per_sec(v_ips, kind, speed, logical_ppi);
        let screens_s = px_s / screen_width_px;
        println!(
            "{:>10.2} | {:>9.2}x | {:>12.1} | {:>10.2}x",
            v_ips, gain, px_s, screens_s
        );
    }

    println!();
    match device_type {
        PreviewDeviceType::Trackpad => {
            let s_speed = scroll_speed_arg
                .unwrap_or(DEFAULT_TRACKPAD_SCROLL_SPEED)
                .clamp(0.0, 1.0);
            let ss = trackpad_scroll_sigmoid_params(s_speed);
            println!(
                "=== Trackpad 2-Finger Scroll Curve (scroll_speed = {s_speed:.2}, g_min = {:.2}x, g_max = {:.2}x, v0 = {:.2} in/s, p = {:.2}, q = {:.2}) ===\n",
                ss.g_min, ss.g_max, ss.v0, ss.p, ss.q
            );
            println!(
                "{:>10} | {:>10} | {:>12}",
                "Speed in/s", "Gain", "Scroll px/s"
            );
            println!("{}", "-".repeat(39));
            for v_ips in [0.25, 0.5, 1.0, 2.0, 4.0, 6.0, 10.0, 15.0, 20.0] {
                let g = eval_trackpad_scroll_gain(v_ips, s_speed);
                let px_s = eval_trackpad_scroll_px_per_sec(v_ips, s_speed, logical_ppi);
                println!("{:>10.2} | {:>9.2}x | {:>12.1}", v_ips, g, px_s);
            }
        }
        PreviewDeviceType::Mouse => {
            let s_speed = scroll_speed_arg.unwrap_or(DEFAULT_MOUSE_SCROLL_SPEED);
            println!("=== Mouse High-Res v120 Wheel Curve (scroll_speed = {s_speed:.2}) ===\n");
            println!(
                "{:>12} | {:>10} | {:>14}",
                "Clicks/sec", "Gain", "Eff. clicks/s"
            );
            println!("{}", "-".repeat(43));
            for clicks in [1.0, 2.0, 4.0, 6.0, 10.0, 16.0, 25.0, 40.0] {
                let g = eval_mouse_scroll_gain(clicks * 120.0, s_speed);
                println!("{:>12.1} | {:>9.2}x | {:>14.1}", clicks, g, clicks * g);
            }
        }
    }

    Ok(())
}

fn cmd_generate(
    format: OutputFormat,
    config_path: Option<&std::path::Path>,
    trackpad_speed: Option<f64>,
    trackpad_scroll_speed: Option<f64>,
    mouse_speed: Option<f64>,
    mouse_dpi: Option<f64>,
) -> Result<(), String> {
    let mut cfg = Config::load(config_path)?;
    if let Some(v) = trackpad_speed {
        cfg.trackpad.tracking_speed = v;
    }
    if let Some(v) = trackpad_scroll_speed {
        cfg.trackpad.scroll_speed = v;
    }
    if let Some(v) = mouse_speed {
        cfg.mouse.tracking_speed = v;
    }
    if let Some(v) = mouse_dpi {
        cfg.mouse.dpi = v;
    }

    let probe = run_probe(cfg.display.configured_ppi());
    let profiles = build_profiles(&cfg, &probe);
    let rendered = render_profiles(&profiles, format)?;
    print!("{rendered}");
    if format == OutputFormat::Kwin && kwin_has_custom_curves(&probe) == Some(false) {
        eprintln!(
            "Warning: the running KWin has no custom acceleration curves (plasma/kwin!6937).\n\
             Do not add this to kcminputrc: it would take the profile without the curves, and\n\
             the pointer would be many times too fast."
        );
    }
    Ok(())
}

fn cmd_init_config(path: Option<PathBuf>, force: bool) -> Result<(), String> {
    let target = path.unwrap_or_else(Config::default_path);
    Config::write_example(&target, force).map_err(|e| e.to_string())?;
    println!("Wrote kineticd config to {}", target.display());
    Ok(())
}

fn cmd_daemon(
    config_path: Option<&std::path::Path>,
    devices: &[String],
    dry_run: bool,
) -> Result<(), String> {
    let cfg = Config::load(config_path)?;
    run_daemon(&cfg, devices, dry_run)
}
