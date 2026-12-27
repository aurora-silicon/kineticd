//! Minimal, safe Linux `evdev` and `uinput` ioctl & event wrappers.
//!
//! Avoids heavy external binding generators while giving exact, audited control over
//! read-only `EVIOCGABS` probing, explicit `EVIOCGRAB`, virtual pointer `uinput` setup,
//! and clean `SIGINT`/`SIGTERM` shutdown.

use std::fs::{File, OpenOptions};
use std::io::{self, Read, Write};
use std::os::fd::AsRawFd;
use std::path::Path;

// Linux evdev event types (`linux/input-event-codes.h`)
pub const EV_SYN: u16 = 0x00;
pub const EV_KEY: u16 = 0x01;
pub const EV_REL: u16 = 0x02;
pub const EV_ABS: u16 = 0x03;

pub const SYN_REPORT: u16 = 0x00;

// Relative axes
pub const REL_X: u16 = 0x00;
pub const REL_Y: u16 = 0x01;
pub const REL_HWHEEL: u16 = 0x06;
pub const REL_WHEEL: u16 = 0x08;
pub const REL_WHEEL_HI_RES: u16 = 0x0b;
pub const REL_HWHEEL_HI_RES: u16 = 0x0c;

// Absolute axes
pub const ABS_X: u32 = 0x00;
pub const ABS_Y: u32 = 0x01;
pub const ABS_MT_POSITION_X: u32 = 0x35;
pub const ABS_MT_POSITION_Y: u32 = 0x36;

// Common pointer buttons (`BTN_MOUSE..BTN_TASK` = 0x110..=0x117)
pub const BTN_LEFT: u16 = 0x110;
pub const BTN_RIGHT: u16 = 0x111;
pub const BTN_MIDDLE: u16 = 0x112;
pub const BTN_SIDE: u16 = 0x113;
pub const BTN_EXTRA: u16 = 0x114;
pub const BTN_FORWARD: u16 = 0x115;
pub const BTN_BACK: u16 = 0x116;
pub const BTN_TASK: u16 = 0x117;

pub const BTN_TOUCH: u16 = 0x14a;
pub const BTN_TOOL_FINGER: u16 = 0x145;

// Input device properties (`INPUT_PROP_*`)
pub const INPUT_PROP_POINTER: usize = 0x00;
pub const INPUT_PROP_DIRECT: usize = 0x01;
pub const INPUT_PROP_BUTTONPAD: usize = 0x02;

// Bus type for virtual uinput devices
pub const BUS_VIRTUAL: u16 = 0x06;

// Linux ioctl direction/size encoding (`asm-generic/ioctl.h`)
const IOC_NRBITS: u32 = 8;
const IOC_TYPEBITS: u32 = 8;
const IOC_SIZEBITS: u32 = 14;
const IOC_NRSHIFT: u32 = 0;
const IOC_TYPESHIFT: u32 = IOC_NRSHIFT + IOC_NRBITS;
const IOC_SIZESHIFT: u32 = IOC_TYPESHIFT + IOC_TYPEBITS;
const IOC_DIRSHIFT: u32 = IOC_SIZESHIFT + IOC_SIZEBITS;

const IOC_NONE: u32 = 0;
const IOC_WRITE: u32 = 1;
const IOC_READ: u32 = 2;

const fn ioc(dir: u32, ty: u8, nr: u8, size: usize) -> libc::Ioctl {
    ((dir << IOC_DIRSHIFT)
        | ((ty as u32) << IOC_TYPESHIFT)
        | ((nr as u32) << IOC_NRSHIFT)
        | ((size as u32) << IOC_SIZESHIFT)) as libc::Ioctl
}

const fn io_none(ty: u8, nr: u8) -> libc::Ioctl {
    ioc(IOC_NONE, ty, nr, 0)
}

const fn ior<T>(ty: u8, nr: u8) -> libc::Ioctl {
    ioc(IOC_READ, ty, nr, std::mem::size_of::<T>())
}

const fn iow<T>(ty: u8, nr: u8) -> libc::Ioctl {
    ioc(IOC_WRITE, ty, nr, std::mem::size_of::<T>())
}

/// `struct input_absinfo` from `<linux/input.h>`.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct InputAbsInfo {
    pub value: i32,
    pub minimum: i32,
    pub maximum: i32,
    pub fuzz: i32,
    pub flat: i32,
    pub resolution: i32,
}

/// `struct input_id` from `<linux/input.h>`.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct InputId {
    pub bustype: u16,
    pub vendor: u16,
    pub product: u16,
    pub version: u16,
}

/// `struct uinput_setup` from `<linux/uinput.h>`.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct UinputSetup {
    pub id: InputId,
    pub name: [u8; 80],
    pub ff_effects_max: u32,
}

/// `struct input_event` from `<linux/input.h>`.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct InputEvent {
    pub time: libc::timeval,
    pub type_: u16,
    pub code: u16,
    pub value: i32,
}

impl InputEvent {
    pub fn new(type_: u16, code: u16, value: i32) -> Self {
        Self {
            time: libc::timeval {
                tv_sec: 0,
                tv_usec: 0,
            },
            type_,
            code,
            value,
        }
    }

    pub fn syn() -> Self {
        Self::new(EV_SYN, SYN_REPORT, 0)
    }

    /// Event timestamp in microseconds.
    pub fn timestamp_us(&self) -> u64 {
        (self.time.tv_sec as u64)
            .saturating_mul(1_000_000)
            .saturating_add(self.time.tv_usec as u64)
    }
}

const fn eviocgabs(abs: u32) -> libc::Ioctl {
    ior::<InputAbsInfo>(b'E', (0x40 + abs) as u8)
}

const EVIOCGRAB: libc::Ioctl = iow::<libc::c_int>(b'E', 0x90);

const UI_DEV_CREATE: libc::Ioctl = io_none(b'U', 1);
const UI_DEV_DESTROY: libc::Ioctl = io_none(b'U', 2);
const UI_DEV_SETUP: libc::Ioctl = iow::<UinputSetup>(b'U', 3);
const UI_SET_EVBIT: libc::Ioctl = iow::<libc::c_int>(b'U', 100);
const UI_SET_KEYBIT: libc::Ioctl = iow::<libc::c_int>(b'U', 101);
const UI_SET_RELBIT: libc::Ioctl = iow::<libc::c_int>(b'U', 102);

/// Non-invasively query `EVIOCGABS(abs)` on an input event device without grabbing it.
pub fn query_abs_info(dev_path: &Path, abs_code: u32) -> io::Result<InputAbsInfo> {
    let file = OpenOptions::new().read(true).open(dev_path)?;
    let mut info = InputAbsInfo::default();
    // SAFETY: `info` is a valid `#[repr(C)]` `input_absinfo` struct matching Linux ABI.
    let rc = unsafe { libc::ioctl(file.as_raw_fd(), eviocgabs(abs_code), &mut info) };
    if rc < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(info)
    }
}

/// Grab or release exclusive access to an open `evdev` file descriptor.
pub fn evdev_grab(file: &File, grab: bool) -> io::Result<()> {
    let flag: libc::c_int = if grab { 1 } else { 0 };
    // SAFETY: `EVIOCGRAB` expects an integer argument (1 = grab, 0 = ungrab).
    let rc = unsafe { libc::ioctl(file.as_raw_fd(), EVIOCGRAB, flag) };
    if rc < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(())
    }
}

/// Read one `InputEvent` from an evdev device, returning `Ok(None)` on `WouldBlock`.
pub fn read_event(file: &mut File) -> io::Result<Option<InputEvent>> {
    let mut buf = [0u8; std::mem::size_of::<InputEvent>()];
    match file.read_exact(&mut buf) {
        Ok(()) => {
            // SAFETY: `InputEvent` is `#[repr(C)]` plain old data with exact buffer size.
            let ev = unsafe { std::ptr::read_unaligned(buf.as_ptr() as *const InputEvent) };
            Ok(Some(ev))
        }
        Err(e) if e.kind() == io::ErrorKind::WouldBlock => Ok(None),
        Err(e) => Err(e),
    }
}

/// Wait up to `timeout_ms` for readable evdev events. A disconnected device ends the poll.
pub fn poll_fds(fds: &[i32], timeout_ms: i32) -> io::Result<Vec<bool>> {
    let mut pfds: Vec<libc::pollfd> = fds
        .iter()
        .map(|&fd| libc::pollfd {
            fd,
            events: libc::POLLIN,
            revents: 0,
        })
        .collect();

    // SAFETY: `pfds` is a valid contiguous slice of `libc::pollfd`.
    let rc = unsafe { libc::poll(pfds.as_mut_ptr(), pfds.len() as libc::nfds_t, timeout_ms) };
    if rc < 0 {
        let err = io::Error::last_os_error();
        if err.kind() == io::ErrorKind::Interrupted {
            return Ok(vec![false; fds.len()]);
        }
        return Err(err);
    }

    // A removed evdev node keeps reporting HUP and ERR, even with unread
    // events. Reading it returns ENODEV forever. End the session so the
    // daemon releases its grabs and the shared virtual pointer.
    if pfds
        .iter()
        .any(|p| p.revents & (libc::POLLHUP | libc::POLLERR) != 0)
    {
        return Err(io::Error::from_raw_os_error(libc::ENODEV));
    }

    Ok(pfds.iter().map(|p| p.revents & libc::POLLIN != 0).collect())
}

/// Virtual `uinput` pointer device emitting accelerated relative motion, hi-res scroll,
/// and forwarded mouse buttons.
pub struct VirtualPointer {
    file: File,
}

impl VirtualPointer {
    /// Create a virtual pointer device via `/dev/uinput`.
    pub fn create(name: &str, extra_buttons: &[u16]) -> io::Result<Self> {
        let file = OpenOptions::new().write(true).open("/dev/uinput")?;
        let fd = file.as_raw_fd();

        let ioctl_int = |req: libc::Ioctl, val: i32| -> io::Result<()> {
            // SAFETY: `UI_SET_*BIT` takes a single `int` value.
            let rc = unsafe { libc::ioctl(fd, req, val as libc::c_int) };
            if rc < 0 {
                Err(io::Error::last_os_error())
            } else {
                Ok(())
            }
        };

        ioctl_int(UI_SET_EVBIT, EV_KEY as i32)?;
        ioctl_int(UI_SET_EVBIT, EV_REL as i32)?;
        ioctl_int(UI_SET_EVBIT, EV_SYN as i32)?;

        for rel in [
            REL_X,
            REL_Y,
            REL_WHEEL,
            REL_HWHEEL,
            REL_WHEEL_HI_RES,
            REL_HWHEEL_HI_RES,
        ] {
            ioctl_int(UI_SET_RELBIT, rel as i32)?;
        }

        // Standard mouse buttons
        for btn in [
            BTN_LEFT,
            BTN_RIGHT,
            BTN_MIDDLE,
            BTN_SIDE,
            BTN_EXTRA,
            BTN_FORWARD,
            BTN_BACK,
            BTN_TASK,
        ] {
            ioctl_int(UI_SET_KEYBIT, btn as i32)?;
        }

        for &btn in extra_buttons {
            let _ = ioctl_int(UI_SET_KEYBIT, btn as i32);
        }

        let mut name_buf = [0u8; 80];
        let bytes = name.as_bytes();
        let n = bytes.len().min(79);
        name_buf[..n].copy_from_slice(&bytes[..n]);

        let setup = UinputSetup {
            id: InputId {
                bustype: BUS_VIRTUAL,
                vendor: 0x1d6b, // Linux Foundation virtual vendor ID
                product: 0x0104,
                version: 1,
            },
            name: name_buf,
            ff_effects_max: 0,
        };

        // SAFETY: `setup` matches `struct uinput_setup` layout.
        let rc = unsafe { libc::ioctl(fd, UI_DEV_SETUP, &setup) };
        if rc < 0 {
            return Err(io::Error::last_os_error());
        }

        // SAFETY: `UI_DEV_CREATE` takes no arguments.
        let rc = unsafe { libc::ioctl(fd, UI_DEV_CREATE) };
        if rc < 0 {
            return Err(io::Error::last_os_error());
        }

        Ok(Self { file })
    }

    /// Emit a batch of events followed automatically by `SYN_REPORT`.
    pub fn emit_batch(&mut self, events: &[InputEvent]) -> io::Result<()> {
        if events.is_empty() {
            return Ok(());
        }
        let mut buf = Vec::with_capacity((events.len() + 1) * std::mem::size_of::<InputEvent>());
        for ev in events {
            let bytes = unsafe {
                std::slice::from_raw_parts(
                    (ev as *const InputEvent) as *const u8,
                    std::mem::size_of::<InputEvent>(),
                )
            };
            buf.extend_from_slice(bytes);
        }
        let syn = InputEvent::syn();
        let syn_bytes = unsafe {
            std::slice::from_raw_parts(
                (&syn as *const InputEvent) as *const u8,
                std::mem::size_of::<InputEvent>(),
            )
        };
        buf.extend_from_slice(syn_bytes);
        self.file.write_all(&buf)
    }
}

impl Drop for VirtualPointer {
    fn drop(&mut self) {
        // SAFETY: Cleanly destroys the virtual uinput device before closing fd.
        unsafe {
            let _ = libc::ioctl(self.file.as_raw_fd(), UI_DEV_DESTROY);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unplug_ends_poll_even_with_another_mouse_ready() {
        use std::os::unix::net::UnixStream;

        // A closed peer supplies a real POLLHUP without opening input devices.
        let (mouse, peer) = UnixStream::pair().unwrap();
        let (other, mut writer) = UnixStream::pair().unwrap();
        let fds = [mouse.as_raw_fd(), other.as_raw_fd()];

        assert_eq!(poll_fds(&fds, 0).unwrap(), [false, false]);
        writer.write_all(b"x").unwrap();
        assert_eq!(poll_fds(&fds, 0).unwrap(), [false, true]);

        drop(peer);
        for inputs in [&fds[..1], &fds[..]] {
            let err = poll_fds(inputs, 0).unwrap_err();
            assert_eq!(err.raw_os_error(), Some(libc::ENODEV));
        }
    }

    #[test]
    fn abi_struct_sizes_match_linux_headers() {
        assert_eq!(std::mem::size_of::<InputAbsInfo>(), 24);
        assert_eq!(std::mem::size_of::<InputId>(), 8);
        assert_eq!(std::mem::size_of::<UinputSetup>(), 92);
    }
}
