//! A simulated `usbcan64.dll`, written from what python-can knows of it: two modules with the
//! numbers 0 and 1 and two channels each, on one cable.
//!
//! Functions that start with `sim_` are for tests; the real library has nothing like them.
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
use std::ffi::c_void;
use std::sync::{Mutex, MutexGuard, PoisonError};
use std::time::UNIX_EPOCH;

use canbus_core::Protocol;
use sim_core::raw::Raw;
use sim_core::{Port, PortConfig};

sim_core::controls!();

const OK: u8 = 0;
const IN_USE: u8 = 0x03;
const NO_HARDWARE: u8 = 0x05;
const ILLEGAL_HANDLE: u8 = 0x06;
const ILLEGAL_PARAMETER: u8 = 0x07;
const TRANSMIT_FULL: u8 = 0x0B;
const NOT_INITIALIZED: u8 = 0x0D;
const DISCONNECTED: u8 = 0x0E;
const ILLEGAL_CHANNEL: u8 = 0x10;
const BUSY_CONTROLLER: u8 = 0x49;
const NO_DATA: u8 = 0x80;
const LIBRARY_OVERRUN: u8 = 0x82;

/// How many frames a channel keeps.
pub const QUEUE_SIZE: usize = 256;

type Channels = BTreeMap<u8, Port>;

/// The channels of the open modules, by number. The handle is 10 more.
static MODULES: Mutex<BTreeMap<u8, Channels>> = Mutex::new(BTreeMap::new());

fn modules() -> MutexGuard<'static, BTreeMap<u8, Channels>> {
    MODULES.lock().unwrap_or_else(PoisonError::into_inner)
}

fn with(handle: u8, channel: u8, f: impl FnOnce(&Port) -> u8) -> u8 {
    let modules = modules();
    let Some(channels) = handle.checked_sub(10).and_then(|n| modules.get(&n)) else {
        return ILLEGAL_HANDLE;
    };
    channels.get(&channel).map_or(NOT_INITIALIZED, f)
}

fn information(number: u8) -> [u8; 38] {
    let mut info = [0; 38];
    info[..4].copy_from_slice(&38_u32.to_ne_bytes());
    info[4..6].copy_from_slice(&[number + 10, number]);
    info[6..10].copy_from_slice(&(1000 + u32::from(number)).to_ne_bytes());
    // USB-CANmodul2 G4.
    info[14..18].copy_from_slice(&0x1121_u32.to_ne_bytes());
    info
}

/// Calls a function for each module.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn UcanEnumerateHardware(
    found: unsafe extern "system" fn(u32, i32, *const [u8; 38], *const c_void, *mut c_void),
    argument: *mut c_void,
    also_used: i32,
    first_number: u8,
    last_number: u8,
    _first_serial: u32,
    _last_serial: u32,
    _first_product: u32,
    _last_product: u32,
) -> u32 {
    let mut count = 0;
    for number in (0..2).filter(|n| (first_number..=last_number).contains(n)) {
        let used = modules().contains_key(&number);
        if used && also_used == 0 {
            continue;
        }
        let info = information(number);
        // SAFETY: as the caller promises.
        unsafe {
            found(
                count,
                used.into(),
                &raw const info,
                std::ptr::null(),
                argument,
            );
        };
        count += 1;
    }
    count
}

/// Opens a module, or with 255 the first that is free.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn UcanInitHardwareEx(
    handle: *mut u8,
    number: u8,
    event: *const c_void,
    _argument: *mut c_void,
) -> u8 {
    assert!(event.is_null());
    let mut modules = modules();
    let number = match number {
        255 => (0..2).find(|n| !modules.contains_key(n)),
        number => Some(number).filter(|n| *n < 2),
    };
    let Some(number) = number else {
        return NO_HARDWARE;
    };
    if modules.contains_key(&number) {
        return IN_USE;
    }
    modules.insert(number, BTreeMap::new());
    CONTROLS.add("open", 1);
    // SAFETY: the caller passes room for it.
    unsafe { handle.write(number + 10) };
    OK
}

/// Closes a module.
#[unsafe(no_mangle)]
pub extern "system" fn UcanDeinitHardware(handle: u8) -> u8 {
    let removed = handle.checked_sub(10).and_then(|n| modules().remove(&n));
    if removed.is_none() {
        return ILLEGAL_HANDLE;
    }
    CONTROLS.add("open", -1);
    OK
}

/// What a module is.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn UcanGetHardwareInfoEx2(
    handle: u8,
    info: *mut [u8; 38],
    _channel0: *mut c_void,
    _channel1: *mut c_void,
) -> u8 {
    // SAFETY: the caller passes room for it, and the size at the start.
    unsafe {
        assert_eq!(info.read_unaligned()[..4], 38_u32.to_ne_bytes());
        info.write(information(handle - 10));
    }
    OK
}

/// Opens a channel.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn UcanInitCanEx2(
    handle: u8,
    channel: u8,
    parameters: *const [u8; 24],
) -> u8 {
    // SAFETY: the caller passes that many bytes.
    let p = unsafe { parameters.read_unaligned() };
    if p[..4] != 24_u32.to_ne_bytes() || p[8..12] != [0xFF; 4] {
        return ILLEGAL_PARAMETER;
    }
    if channel > 1 {
        return ILLEGAL_CHANNEL;
    }
    let mut modules = modules();
    let Some(channels) = handle.checked_sub(10).and_then(|n| modules.get_mut(&n)) else {
        return ILLEGAL_HANDLE;
    };
    if channels.contains_key(&channel) {
        return BUSY_CONTROLLER;
    }
    CONTROLS.set("btr", u16::from_be_bytes([p[5], p[6]]));
    CONTROLS.set("listen_only", p[4] & 1);
    CONTROLS.set("receive", u16::from_ne_bytes([p[20], p[21]]));
    CONTROLS.set("transmit", u16::from_ne_bytes([p[22], p[23]]));
    let config = PortConfig {
        protocol: Protocol::Classic,
        queue_size: QUEUE_SIZE,
        echo: p[4] & 2 != 0,
        node: None,
    };
    channels.insert(channel, Port::open("cable", config).unwrap());
    OK
}

/// Closes a channel.
#[unsafe(no_mangle)]
pub extern "system" fn UcanDeinitCanEx(handle: u8, channel: u8) -> u8 {
    let mut modules = modules();
    let channels = handle.checked_sub(10).and_then(|n| modules.get_mut(&n));
    let removed = channels.and_then(|c| c.remove(&channel));
    removed.map_or(NOT_INITIALIZED, |_| OK)
}

/// Takes a message.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn UcanReadCanMsgEx(
    handle: u8,
    channel: *mut u8,
    messages: *mut [u8; 18],
    count: *mut u32,
) -> u8 {
    if CONTROLS.unplugged() {
        return DISCONNECTED;
    }
    // SAFETY: the caller passes a channel.
    with(handle, unsafe { channel.read() }, |port| {
        let Some(received) = port.read() else {
            return NO_DATA;
        };
        let raw = Raw::new(&received.frame).expect("nothing injects errors");
        let mut m = [0; 18];
        m[..4].copy_from_slice(&raw.id.to_ne_bytes());
        let own = u8::from(received.own) << 5;
        m[4] = own | u8::from(raw.remote) << 6 | u8::from(raw.extended) << 7;
        m[5] = raw.dlc;
        let data = received.frame.data();
        m[6..6 + data.len()].copy_from_slice(data);
        let time = received.time.duration_since(UNIX_EPOCH).unwrap();
        #[allow(clippy::cast_possible_truncation)] // as the module does
        let time = time.as_millis() as u32;
        m[14..].copy_from_slice(&time.to_ne_bytes());
        // SAFETY: the caller passes room for one.
        unsafe {
            messages.write_unaligned(m);
            count.write(1);
        }
        if port.take_overrun() {
            LIBRARY_OVERRUN
        } else {
            OK
        }
    })
}

/// Sends a message.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn UcanWriteCanMsgEx(
    handle: u8,
    channel: u8,
    messages: *const [u8; 18],
    count: *mut u32,
) -> u8 {
    if CONTROLS.tx_full() {
        return TRANSMIT_FULL;
    }
    // SAFETY: the caller passes one message.
    let m = unsafe {
        assert_eq!(count.read(), 1);
        messages.read_unaligned()
    };
    let raw = Raw {
        id: u32::from_ne_bytes(m[..4].try_into().unwrap()),
        extended: m[4] & 0x80 != 0,
        remote: m[4] & 0x40 != 0,
        dlc: m[5],
        ..Raw::default()
    };
    with(handle, channel, |port| match raw.frame(&m[6..14]) {
        Some(frame) if port.send(&frame).is_ok() => OK,
        _ => ILLEGAL_PARAMETER,
    })
}

/// The state of a channel's controller.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn UcanGetStatusEx(
    handle: u8,
    channel: u8,
    status: *mut [u16; 2],
) -> u8 {
    with(handle, channel, |port| {
        let can = if port.is_bus_off() { 0x10 } else { 0 };
        // SAFETY: the caller passes room for it.
        unsafe { status.write_unaligned([can, 0]) };
        OK
    })
}

/// Resets a channel, or parts of it.
#[unsafe(no_mangle)]
pub extern "system" fn UcanResetCanEx(handle: u8, channel: u8, flags: u32) -> u8 {
    CONTROLS.set("reset", flags);
    with(handle, channel, |port| {
        if flags & 2 == 0 {
            port.set_bus_off(false);
        }
        OK
    })
}

/// Makes a channel bus-off.
#[unsafe(no_mangle)]
pub extern "system" fn sim_bus_off(number: u8, channel: u8) {
    modules()[&number][&channel].set_bus_off(true);
}
