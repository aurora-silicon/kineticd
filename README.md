# kineticd

**Clean-room, $C^\infty$-smooth sigmoid pointer, scroll, and trackpad acceleration for any Linux desktop.**

`kineticd` is a lightweight, compositor-agnostic Rust CLI & userspace daemon that brings smooth, closed-form $C^\infty$ generalized Hill / Richards sigmoid pointer and scroll physics to Linux Wayland and X11 desktops (Hyprland, Niri, Sway, KWin, GNOME/Mutter, COSMIC, X11).

---

## First-Principles Motor-Control Physics

Two structural differences make stock Linux pointer and trackpad input feel abrupt or inconsistent compared to ergonomically tuned acceleration curves:

1. **Piecewise bilinear `libinput` vs. a single $C^\infty$ generalized Hill / Richards sigmoid**
   Stock `libinput` uses a piecewise-linear ramp with an abrupt slope knee. `kineticd` derives pointer and scroll gain directly from human motor-control ergonomics (Fitts's law target acquisition) in physical inches per second ($v$) with **zero piecewise seams**:

   $$g(v) = g_{\min}(s) + \frac{g_{\max}(s) - g_{\min}(s)}{\left(1 + \left(v_0(s) / v\right)^{p(s)}\right)^{q(s)}}$$

   Across the normalized speed range $s \in [0.0, 1.0]$ ($s = 0.0$ is flat $1.0\times$, $s = 0.5$ is the ergonomic default, $s = 1.0$ is the maximum ceiling), this single infinitely differentiable ($C^\infty$) transfer function naturally produces all three ergonomic motion regimes without any stitched segments:
   - **Precision aiming band ($v \ll v_0$):** calm low-speed floor $g_{\min}(s)$ (~`0.95x` trackpad / `0.90x` mouse at default $s = 0.5$) with gentle onset exponent $p \cdot q \approx 1.0\text{–}1.2$ for confident pixel-accurate targeting.
   - **Ballistic travel ramp ($v \sim v_0$):** smooth, strictly monotonic S-curve ramp across mid-range hand/finger velocities (`1–8 in/s`) for effortless across-window and across-monitor traversal.
   - **Bounded flick ceiling ($v \gg v_0$):** smooth asymptotic saturation toward $g_{\max}(s)$ (`5.8x` default trackpad / `5.2x` default mouse at $s = 0.5$; `12.0x` trackpad / `11.5x` mouse at $s = 1.0$), eliminating overshoot on fast flicks and naturally bounding high-velocity outliers.

   2-finger trackpad scrolling uses the same $C^\infty$ Hill S-curve (`g_min = 1.0x`, `v0 = 5.5 in/s`, `p = 1.6`, `q = 1.0`, saturating to `4.2x` at default `scroll_speed = 0.5` and `8.0x` at `1.0`), while high-resolution `v120` mouse wheels stay strictly `1:1` for deliberate clicks ($\le 4\text{ clicks/s}$) and ramp smoothly on rapid spins.

2. **`libinput`'s `filter-custom.c` lacks velocity averaging**
   `libinput`'s `LIBINPUT_CONFIG_ACCEL_PROFILE_CUSTOM` evaluates instantaneous per-packet velocity ($\Delta d / \Delta t$). Over Bluetooth (for example, on Magic Trackpad 2), coalesced HID reports frequently arrive 0.5–1.5 ms apart instead of the nominal 11.1 ms interval—producing 5–10x single-packet velocity spikes.
   - In **`generate` mode**, `kineticd`'s bounded asymptotic ceiling $g_{\max}(s)$ calibrated to your display's exact logical PPI and sensor `units/mm` prevents runaway gain spikes.
   - In **`daemon` mode**, `kineticd` goes further: it runs a **multi-frame sliding-window + EMA `VelocityTracker`** with a minimum integration window floor (`8 ms`) and a **displacement-conserving `SubpixelAccumulator`**, completely eliminating Bluetooth `dt` spikes while preserving sub-pixel micro-movements.

---

## Two Operating Modes

| Mode | Command | How It Works | Best For |
| :--- | :--- | :--- | :--- |
| **Mode A: Native Curve Generator** | `kineticd generate` | Auto-probes your display PPI & trackpad `units/mm` and emits exact 64-point `libinput` custom pointer & scroll curves. Zero daemon, zero latency. | Hyprland (`.conf` / Lua), custom `libinput` setups, JSON tooling |
| **Mode B: Userspace Daemon** | `kineticd daemon` | Intercepts explicitly matched pointer devices via `evdev`, applies multi-frame `VelocityTracker` + $C^\infty$ sigmoid physics + sub-pixel accumulation, and emits to a virtual `uinput` pointer. | KWin, GNOME/Mutter, COSMIC, Sway, Niri, X11, or mice needing multi-frame smoothing |

---

## Quickstart

### 1. Build & Install

```bash
cargo build --release
sudo install -Dm755 target/release/kineticd /usr/local/bin/kineticd
```

Or on Arch Linux using the included [PKGBUILD](packaging/PKGBUILD):

```bash
cd packaging && makepkg -si
```

### 2. Probe Your Hardware

`kineticd probe` non-invasively inspects `/sys/class/input`, read-only `EVIOCGABS` (never grabbing devices), and your active compositor / DRM EDID:

```bash
kineticd probe
```

### 3. Preview the Acceleration & Scroll Curves

Inspect exact velocity (`in/s`), effective gain (`x`), output speed (`px/s`), and `screens/s` for any normalized speed (`0.0..=1.0`):

```bash
kineticd preview --device-type trackpad --speed 0.5 --scroll-speed 0.5
kineticd preview --device-type mouse --speed 0.5
```

### 4. Mode A — Generate Compositor Config (Zero-Daemon)

```bash
# Hyprland Lua (hl.device)
kineticd generate --format hyprland-lua > ~/.config/hypr/kineticd-input.lua

# Native hyprland.conf device blocks
kineticd generate --format hyprland > ~/.config/hypr/kineticd.conf

# KDE Plasma: device groups with the custom curves, then log in again.
# Only for a KWin with custom acceleration profiles (plasma/kwin!6937). Any other KWin takes
# the profile without the curves, and the pointer is many times too fast.
kineticd generate --format kwin >> ~/.config/kcminputrc

# Sway / Niri / raw libinput points / JSON
kineticd generate --format sway
kineticd generate --format niri
kineticd generate --format libinput-points
kineticd generate --format json
```

### 5. Mode B — Userspace `evdev -> uinput` Daemon

First initialize your config and install the udev rule so your user can access `/dev/input/event*` and `/dev/uinput` without running as root:

```bash
kineticd init-config
sudo install -Dm644 contrib/99-kineticd.rules /etc/udev/rules.d/99-kineticd.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
sudo usermod -aG input "$USER"
# Log out and back in for the `input` group to apply
```

Test safely without grabbing any device (`--dry-run`):

```bash
kineticd daemon --device "basilisk" --dry-run
```

Then configure `[daemon] devices = ["basilisk"]` in `~/.config/kineticd/config.toml` and set your compositor's acceleration profile for `kineticd Virtual Pointer` to **`flat`** (speed `0.0`) so `libinput` does not double-accelerate.

Enable as a systemd user service:

```bash
install -Dm644 contrib/kineticd.service ~/.config/systemd/user/kineticd.service
systemctl --user enable --now kineticd.service
```

> **Safety Guarantee:** `kineticd daemon` **never** grabs devices implicitly and **never** grabs keyboards, combo keyboard interfaces, or unmatched devices. All grabbed devices are released cleanly on `SIGINT`/`SIGTERM` or process exit via RAII drop guards.

---

## Configuration Reference

See [`config/kineticd.toml.example`](config/kineticd.toml.example) or run `kineticd init-config`.

Pointer `tracking_speed` and trackpad `scroll_speed` use a continuous normalized `0.0..=1.0` scale:
- `0.0` — flat `1.0x` (no acceleration)
- `0.5` — ergonomic default (`5.8x` trackpad pointer ceiling, `5.2x` mouse pointer ceiling, `4.2x` trackpad scroll ceiling)
- `1.0` — high-speed flick ceiling (`12.0x` trackpad pointer, `11.5x` mouse pointer, `8.0x` trackpad scroll)

### Mouse DPI (`[mouse] dpi`)

Mouse hardware DPI is **not** auto-detected (defaults to `1600.0`). Set `[mouse] dpi` to match your mouse's actual hardware DPI. `kineticd` divides raw mouse counts by `dpi` to convert counts into physical inches, so setting `dpi` higher than your mouse's actual hardware DPI slows pointer movement, while setting it lower speeds pointer movement up.

### Multi-Monitor Logical PPI (`[display] logical_ppi`)

When `[display]` overrides are left commented out, `kineticd` auto-detects logical PPI from your compositor or DRM EDID. On multi-monitor setups where displays have differing logical PPIs, pin `[display] logical_ppi` (or both `logical_width_px` and `width_mm`) to a consistent value so generated curves do not shift based on which monitor is selected. Because `[display]` applies to both mouse and trackpad curves, adjust `[trackpad] tracking_speed` if the pinned PPI changes trackpad speed from what you prefer.

---

## Clean-Room Notice & Trademarks

`kineticd` is an independent, clean-room implementation written from scratch in Rust under the MIT License. Its $C^\infty$ sigmoid transfer functions, continuous parameter laws, velocity tracker, and sub-pixel accumulator are original code derived from first-principles motor-control ergonomics and contain no third-party proprietary source code, tables, or binary assets.

`kineticd` is not affiliated with, endorsed by, or sponsored by Apple Inc. `macOS` and `Magic Trackpad` are trademarks of Apple Inc., mentioned solely for factual hardware compatibility and ergonomic reference.

---

## License

MIT — see [LICENSE](LICENSE).
