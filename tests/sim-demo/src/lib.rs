//! A simulated vendor library, for a vendor that doesn't exist.
//!
//! It proves `canbus::ffi` and `sim-core` on every system, and is the pattern for the
//! simulators of real libraries: a C API over `sim-core`, exported from a `cdylib`, and
//! tested from `tests/` by opening a real backend with `library` set to it.
//!
//! The API is in the style of real ones: numbered handles, status codes, a struct per
//! frame, and an event for received frames.
#![allow(unsafe_code)]
// Called from C, which has no use for Rust's safety documentation.
#![allow(clippy::missing_safety_doc)]

use std::collections::BTreeMap;
use std::ffi::{CStr, c_char};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::UNIX_EPOCH;

use canbus_core::{DataFrame, FdFrame, Frame, IdExt as _, Protocol, RemoteFrame, id};
use sim_core::{Port, PortConfig, Refused};

/// Success.
pub const DEMO_OK: i32 = 0;
/// No frame is waiting.
pub const DEMO_EMPTY: i32 = 1;
/// An argument was invalid, such as an FD frame on a classic channel.
pub const DEMO_PARAMETER: i32 = -1;
/// There is no such handle.
pub const DEMO_HANDLE: i32 = -2;
/// Frames were lost. Reported once, by a read that returns no frame.
pub const DEMO_OVERRUN: i32 = -3;
/// The controller is bus-off.
pub const DEMO_BUS_OFF: i32 = -4;

/// [`demo_open`]: a CAN FD channel.
pub const DEMO_OPEN_FD: u32 = 1;
/// [`demo_open`]: receive own frames, marked [`DEMO_FLAG_OWN`].
pub const DEMO_OPEN_ECHO: u32 = 2;

/// [`DemoFrame::flags`]: a 29-bit identifier.
pub const DEMO_FLAG_EXTENDED: u32 = 1;
/// [`DemoFrame::flags`]: a remote frame.
pub const DEMO_FLAG_REMOTE: u32 = 2;
/// [`DemoFrame::flags`]: a CAN FD frame.
pub const DEMO_FLAG_FD: u32 = 4;
/// [`DemoFrame::flags`]: bit rate switching.
pub const DEMO_FLAG_BRS: u32 = 8;
/// [`DemoFrame::flags`]: the error state indicator.
pub const DEMO_FLAG_ESI: u32 = 16;
/// [`DemoFrame::flags`]: a frame this handle sent.
pub const DEMO_FLAG_OWN: u32 = 32;
/// [`DemoFrame::flags`]: not a frame, but a form error on the bus.
pub const DEMO_FLAG_ERROR: u32 = 64;

/// How many received frames the simulated driver keeps.
pub const DEMO_QUEUE_SIZE: usize = 4096;

/// A frame.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct DemoFrame {
    /// The identifier.
    pub id: u32,
    /// `DEMO_FLAG_*`.
    pub flags: u32,
    /// Microseconds since 1970.
    pub time_us: u64,
    /// The number of data bytes; for a remote frame, the number asked for.
    pub len: u8,
    /// The data.
    pub data: [u8; 64],
}

struct Handles {
    next: i32,
    open: BTreeMap<i32, Arc<Port>>,
}

static HANDLES: Mutex<Handles> = Mutex::new(Handles {
    next: 1,
    open: BTreeMap::new(),
});

fn handles() -> MutexGuard<'static, Handles> {
    HANDLES.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Calls `f` with the port of a handle, without holding the lock.
fn with(handle: i32, f: impl FnOnce(&Port) -> i32) -> i32 {
    let port = handles().open.get(&handle).cloned();
    port.map_or(DEMO_HANDLE, |port| f(&port))
}

/// Opens a channel. Returns its handle, which is positive, or an error.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn demo_open(channel: *const c_char, flags: u32) -> i32 {
    if channel.is_null() {
        return DEMO_PARAMETER;
    }
    // SAFETY: the caller passes a C string.
    let Ok(channel) = unsafe { CStr::from_ptr(channel) }.to_str() else {
        return DEMO_PARAMETER;
    };
    let config = PortConfig {
        protocol: if flags & DEMO_OPEN_FD != 0 {
            Protocol::Fd
        } else {
            Protocol::Classic
        },
        queue_size: DEMO_QUEUE_SIZE,
        echo: flags & DEMO_OPEN_ECHO != 0,
        node: None,
    };
    let Ok(port) = Port::open(channel, config) else {
        return DEMO_PARAMETER;
    };
    let mut handles = handles();
    let handle = handles.next;
    handles.next += 1;
    handles.open.insert(handle, Arc::new(port));
    handle
}

/// Closes a channel.
#[unsafe(no_mangle)]
pub extern "system" fn demo_close(handle: i32) -> i32 {
    let port = handles().open.remove(&handle);
    port.map_or(DEMO_HANDLE, |_| DEMO_OK)
}

/// Sends a frame.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn demo_write(handle: i32, frame: *const DemoFrame) -> i32 {
    // SAFETY: the caller passes a frame or null.
    let Some(frame) = (unsafe { frame.as_ref() }) else {
        return DEMO_PARAMETER;
    };
    let Some(frame) = from_c(frame) else {
        return DEMO_PARAMETER;
    };
    with(handle, |port| match port.send(&frame) {
        Ok(()) => DEMO_OK,
        Err(Refused::Protocol | Refused::Offline) => DEMO_PARAMETER,
        Err(Refused::BusOff) => DEMO_BUS_OFF,
    })
}

/// Takes a received frame, if there is one.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn demo_read(handle: i32, frame: *mut DemoFrame) -> i32 {
    if frame.is_null() {
        return DEMO_PARAMETER;
    }
    with(handle, |port| {
        if port.take_overrun() {
            return DEMO_OVERRUN;
        }
        let Some(received) = port.read() else {
            return DEMO_EMPTY;
        };
        let mut result = to_c(&received.frame);
        if received.own {
            result.flags |= DEMO_FLAG_OWN;
        }
        let since_1970 = received.time.duration_since(UNIX_EPOCH).unwrap_or_default();
        result.time_us = u64::try_from(since_1970.as_micros()).unwrap_or(u64::MAX);
        // SAFETY: not null, so the caller passes room for a frame.
        unsafe { frame.write(result) };
        DEMO_OK
    })
}

/// The event that is signalled while frames are waiting: a handle on Windows, a file
/// descriptor elsewhere. It belongs to the library.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn demo_event(handle: i32, event: *mut isize) -> i32 {
    if event.is_null() {
        return DEMO_PARAMETER;
    }
    with(handle, |port| {
        // SAFETY: not null, so the caller passes room for it.
        unsafe { event.write(port.event().raw() as isize) };
        DEMO_OK
    })
}

/// Puts the controller in bus-off (1) or out of it (0). A real driver has no such
/// function.
#[unsafe(no_mangle)]
pub extern "system" fn demo_set_bus_off(handle: i32, bus_off: i32) -> i32 {
    with(handle, |port| {
        port.set_bus_off(bus_off != 0);
        DEMO_OK
    })
}

fn from_c(frame: &DemoFrame) -> Option<Frame> {
    let has = |flag| frame.flags & flag != 0;
    let id = if has(DEMO_FLAG_EXTENDED) {
        id::extended(frame.id)
    } else {
        id::standard(u16::try_from(frame.id).ok()?)
    }
    .ok()?;
    if has(DEMO_FLAG_REMOTE) {
        return Some(RemoteFrame::new(id, frame.len).ok()?.into());
    }
    let data = frame.data.get(..frame.len.into())?;
    if has(DEMO_FLAG_FD) {
        let fd = FdFrame::new(id, data).ok()?;
        // A driver that is given a length CAN FD doesn't have refuses it.
        (fd.len() == data.len()).then(|| {
            fd.with_brs(has(DEMO_FLAG_BRS))
                .with_esi(has(DEMO_FLAG_ESI))
                .into()
        })
    } else {
        Some(DataFrame::new(id, data).ok()?.into())
    }
}

fn to_c(frame: &Frame) -> DemoFrame {
    let mut result = DemoFrame {
        id: 0,
        flags: 0,
        time_us: 0,
        len: u8::try_from(frame.len()).unwrap_or(0),
        data: [0; 64],
    };
    if let Some(id) = frame.id() {
        result.id = id.as_raw();
        if id.is_extended() {
            result.flags |= DEMO_FLAG_EXTENDED;
        }
    }
    match frame {
        Frame::Remote(f) => {
            result.flags |= DEMO_FLAG_REMOTE;
            result.len = f.dlc();
        }
        Frame::Fd(f) => {
            result.flags |= DEMO_FLAG_FD;
            if f.brs() {
                result.flags |= DEMO_FLAG_BRS;
            }
            if f.esi() {
                result.flags |= DEMO_FLAG_ESI;
            }
        }
        Frame::Error(_) => result.flags |= DEMO_FLAG_ERROR,
        _ => {}
    }
    result.data[..frame.len()].copy_from_slice(frame.data());
    result
}
