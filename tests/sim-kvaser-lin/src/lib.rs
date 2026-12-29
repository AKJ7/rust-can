//! A simulated Kvaser `LINlib`, written from Kvaser's own Python declarations of it.
//!
//! Its channels 0 to 3 have LIN and are on one cable. Functions that start with `sim_` are
//! for tests; the real library has nothing like them.
//!
//! Structs are read and written as bytes at their documented offsets, so that a wrong
//! declaration in the backend can't be repeated here.
#![allow(unsafe_code)]
// Called from C, which has no use for Rust's safety documentation.
#![allow(clippy::missing_safety_doc)]
// A simulator may give up when a test misuses it.
#![allow(clippy::missing_panics_doc)]
// The library's own names.
#![allow(non_snake_case)]

use std::collections::BTreeMap;
use std::ffi::{c_int, c_uint, c_ulong, c_void};
use std::sync::{Mutex, MutexGuard, PoisonError};
use std::time::UNIX_EPOCH;

use canbus_core::lin::{Checksum, LinError, LinErrorKind, LinEvent, LinFrame, LinId};
use sim_core::lin::LinNode;

const OK: c_int = 0;
const NOMSG: c_int = -1;
const NOTRUNNING: c_int = -3;
const RUNNING: c_int = -4;
const MASTERONLY: c_int = -5;
const SLAVEONLY: c_int = -6;
const PARAM: c_int = -7;
const NOCHANNELS: c_int = -10;
const NOTINITIALIZED: c_int = -12;
const INVHANDLE: c_int = -14;
const NOCARD: c_int = -20;

struct Channel {
    node: LinNode,
    master: bool,
    on_bus: bool,
    checksum: Checksum,
}

#[derive(Default)]
struct Driver {
    initialized: bool,
    next: c_int,
    open: BTreeMap<c_int, Channel>,
    unplugged: bool,
}

static DRIVER: Mutex<Option<Driver>> = Mutex::new(None);

fn driver() -> MutexGuard<'static, Option<Driver>> {
    let mut driver = DRIVER.lock().unwrap_or_else(PoisonError::into_inner);
    driver.get_or_insert_default();
    driver
}

/// Calls `f` with a handle's channel.
fn with(handle: c_int, f: impl FnOnce(&mut Channel) -> c_int) -> c_int {
    let mut driver = driver();
    let driver = driver.as_mut().unwrap();
    if driver.unplugged {
        return NOCARD;
    }
    driver.open.get_mut(&handle).map_or(INVHANDLE, f)
}

/// The same if it is on the bus.
fn running(handle: c_int, f: impl FnOnce(&mut Channel) -> c_int) -> c_int {
    with(handle, |c| if c.on_bus { f(c) } else { NOTRUNNING })
}

/// Must be called first.
#[unsafe(no_mangle)]
pub extern "system" fn linInitializeLibrary() {
    driver().as_mut().unwrap().initialized = true;
}

/// Opens a channel as master (1) or slave (2).
#[unsafe(no_mangle)]
pub extern "system" fn linOpenChannel(channel: c_int, flags: c_int) -> c_int {
    let mut driver = driver();
    let driver = driver.as_mut().unwrap();
    if !driver.initialized {
        return NOTINITIALIZED;
    }
    if !(0..4).contains(&channel) {
        return NOCHANNELS;
    }
    let Ok(node) = LinNode::open("cable", 1024) else {
        return NOCHANNELS;
    };
    if !(1..=2).contains(&flags) {
        return PARAM;
    }
    node.set_online(false);
    let handle = driver.next;
    driver.next += 1;
    let channel = Channel {
        node,
        master: flags == 1,
        on_bus: false,
        checksum: Checksum::Classic,
    };
    driver.open.insert(handle, channel);
    handle
}

/// Closes a handle.
#[unsafe(no_mangle)]
pub extern "system" fn linClose(handle: c_int) -> c_int {
    let removed = driver().as_mut().unwrap().open.remove(&handle);
    removed.map_or(INVHANDLE, |_| OK)
}

/// Sets the baud rate. Only off the bus.
#[unsafe(no_mangle)]
pub extern "system" fn linSetBitrate(handle: c_int, bitrate: c_uint) -> c_int {
    with(handle, |c| match (c.on_bus, bitrate) {
        (true, _) => RUNNING,
        (_, 1000..=20000) => OK,
        _ => PARAM,
    })
}

/// Goes on the bus.
#[unsafe(no_mangle)]
pub extern "system" fn linBusOn(handle: c_int) -> c_int {
    with(handle, |c| {
        c.on_bus = true;
        c.node.set_online(true);
        OK
    })
}

/// Goes off the bus.
#[unsafe(no_mangle)]
pub extern "system" fn linBusOff(handle: c_int) -> c_int {
    with(handle, |c| {
        c.on_bus = false;
        c.node.set_online(false);
        OK
    })
}

/// Chooses the enhanced checksum (1) and variable lengths (2).
#[unsafe(no_mangle)]
pub extern "system" fn linSetupLIN(handle: c_int, flags: c_uint, _bitrate: c_uint) -> c_int {
    running(handle, |c| {
        c.checksum = if flags & 1 != 0 {
            Checksum::Enhanced
        } else {
            Checksum::Classic
        };
        if flags & 2 == 0 { PARAM } else { OK }
    })
}

/// The frame that a call passes.
unsafe fn frame(id: c_uint, data: *const c_void, len: c_uint) -> Option<LinFrame> {
    let len = usize::try_from(len).ok().filter(|n| (1..=8).contains(n))?;
    if data.is_null() {
        return None;
    }
    // SAFETY: not null, so the caller passes as many bytes as it says.
    let data = unsafe { std::slice::from_raw_parts(data.cast::<u8>(), len) };
    LinFrame::new(LinId::new(u8::try_from(id).ok()?).ok()?, data).ok()
}

/// Master: sends a header and its response.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn linWriteMessage(
    handle: c_int,
    id: c_uint,
    data: *const c_void,
    len: c_uint,
) -> c_int {
    // SAFETY: passed on.
    let Some(frame) = (unsafe { frame(id, data, len) }) else {
        return PARAM;
    };
    running(handle, |c| {
        if !c.master {
            return MASTERONLY;
        }
        c.node.publish(frame.with_checksum(c.checksum));
        OK
    })
}

/// Master: sends a header.
#[unsafe(no_mangle)]
pub extern "system" fn linRequestMessage(handle: c_int, id: c_uint) -> c_int {
    let Some(id) = u8::try_from(id).ok().and_then(|id| LinId::new(id).ok()) else {
        return PARAM;
    };
    running(handle, |c| {
        if !c.master {
            return MASTERONLY;
        }
        c.node.header(id);
        OK
    })
}

/// Slave: sets a response.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn linUpdateMessage(
    handle: c_int,
    id: c_uint,
    data: *const c_void,
    len: c_uint,
) -> c_int {
    // SAFETY: passed on.
    let Some(frame) = (unsafe { frame(id, data, len) }) else {
        return PARAM;
    };
    running(handle, |c| {
        if c.master {
            return SLAVEONLY;
        }
        c.node.set_response(frame.with_checksum(c.checksum));
        OK
    })
}

/// The next message. This one never waits.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn linReadMessageWait(
    handle: c_int,
    id: *mut c_uint,
    data: *mut u8,
    len: *mut c_uint,
    flags: *mut c_uint,
    info: *mut c_ulong,
    timeout: c_ulong,
) -> c_int {
    if id.is_null() || data.is_null() || len.is_null() || flags.is_null() || timeout != 0 {
        return PARAM;
    }
    running(handle, |c| {
        let Some(received) = c.node.read() else {
            return NOMSG;
        };
        let mut bytes = Vec::new();
        let set = match &received.event {
            LinEvent::Frame(f) => {
                bytes = f.data().to_vec();
                if received.own { 1 } else { 2 }
            }
            LinEvent::NoResponse(_) => 8,
            LinEvent::Error(e) => {
                bytes = e.data().to_vec();
                match e.kind() {
                    LinErrorKind::Checksum => 16 | 2,
                    LinErrorKind::Parity => 32,
                    LinErrorKind::Sync => 64,
                    _ => 128,
                }
            }
            _ => 4,
        };
        let time = received.time.duration_since(UNIX_EPOCH).unwrap();
        #[allow(clippy::cast_possible_truncation)] // it wraps
        let time = time.as_millis() as u32;
        // SAFETY: none is null, so the caller passes room for them, and there are at most
        // 8 bytes of data. The time is the first field of the information.
        unsafe {
            id.write(received.event.id().map_or(0, |id| id.as_raw().into()));
            std::ptr::copy_nonoverlapping(bytes.as_ptr(), data, bytes.len());
            len.write(c_uint::try_from(bytes.len()).unwrap());
            flags.write(set);
            if !info.is_null() {
                #[allow(clippy::useless_conversion)] // not where `unsigned long` has 64 bits
                info.write(time.into());
            }
        }
        OK
    })
}

/// Lets every channel see an error, by its flag, or a wake-up (4).
#[unsafe(no_mangle)]
pub extern "system" fn sim_event(flag: c_uint) {
    let kind = match flag {
        16 => LinErrorKind::Checksum,
        32 => LinErrorKind::Parity,
        64 => LinErrorKind::Sync,
        _ => LinErrorKind::Bit,
    };
    let error = LinError::new(kind).with_id(LinId::from_low_bits(0x15));
    let event = match flag {
        4 => LinEvent::WakeUp,
        _ => error.into(),
    };
    for channel in driver().as_ref().unwrap().open.values() {
        channel.node.inject(event);
    }
}

/// Unplugs the adapter.
#[unsafe(no_mangle)]
pub extern "system" fn sim_unplug() {
    driver().as_mut().unwrap().unplugged = true;
}

/// How many handles are open.
#[unsafe(no_mangle)]
pub extern "system" fn sim_open_count() -> u32 {
    u32::try_from(driver().as_ref().unwrap().open.len()).unwrap()
}
