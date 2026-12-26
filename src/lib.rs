//! `kineticd`: Compositor-agnostic $C^\infty$ sigmoid parametric pointer,
//! scroll, and trackpad acceleration engine for Linux.

pub mod config;
pub mod daemon;
pub mod evdev_sys;
pub mod generate;
pub mod physics;
pub mod probe;
