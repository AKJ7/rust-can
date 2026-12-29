//! A simulated isCAN driver, written from what python-can knows of it: four devices on one
//! cable.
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
use std::sync::{Mutex, MutexGuard, PoisonError};

use canbus_core::Protocol;
use sim_core::raw::Raw;
use sim_core::{Port, PortConfig, Refused};

sim_core::controls!();

const OK: u8 = 0;
const NOT_FOUND: u8 = 2;
const INVALID: u8 = 4;
const TRANSMITTING: u8 = 7;
const NO_MESSAGE: u8 = 8;
const NOT_INITIALIZED: u8 = 12;
const IN_USE: u8 = 15;
const BUS_OFF: u8 = 17;
const DATA_OVERRUN: u8 = 19;

/// How many frames a device keeps.
pub const QUEUE_SIZE: usize = 256;

static DEVICES: Mutex<BTreeMap<u8, Port>> = Mutex::new(BTreeMap::new());

fn devices() -> MutexGuard<'static, BTreeMap<u8, Port>> {
    DEVICES.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Opens a device.
#[unsafe(no_mangle)]
pub extern "C" fn isCAN_DeviceInitEx(device: u8, baudrate: u8) -> u8 {
    let mut devices = devices();
    match (device, baudrate) {
        (4.., _) => return NOT_FOUND,
        (_, 10..) => return INVALID,
        _ if devices.contains_key(&device) => return IN_USE,
        _ => {}
    }
    let config = PortConfig {
        protocol: Protocol::Classic,
        queue_size: QUEUE_SIZE,
        echo: false,
        node: None,
    };
    CONTROLS.set("baudrate", baudrate);
    CONTROLS.add("open", 1);
    devices.insert(device, Port::open("cable", config).unwrap());
    OK
}

/// Takes a message.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn isCAN_ReceiveMessageEx(device: u8, message: *mut [u8; 16]) -> u8 {
    if CONTROLS.unplugged() {
        return NOT_FOUND;
    }
    let devices = devices();
    let Some(port) = devices.get(&device) else {
        return NOT_INITIALIZED;
    };
    if port.take_overrun() {
        return DATA_OVERRUN;
    }
    let Some(received) = port.read() else {
        return if port.is_bus_off() {
            BUS_OFF
        } else {
            NO_MESSAGE
        };
    };
    let raw = Raw::new(&received.frame).expect("nothing injects errors");
    let mut m = [0; 16];
    m[..4].copy_from_slice(&raw.id.to_ne_bytes());
    m[4..7].copy_from_slice(&[raw.extended.into(), raw.remote.into(), raw.dlc]);
    let data = received.frame.data();
    m[7..7 + data.len()].copy_from_slice(data);
    // SAFETY: the caller passes room for it.
    unsafe { message.write_unaligned(m) };
    OK
}

/// Sends a message.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn isCAN_TransmitMessageEx(device: u8, message: *const [u8; 16]) -> u8 {
    if CONTROLS.tx_full() {
        return TRANSMITTING;
    }
    // SAFETY: the caller passes that many bytes.
    let m = unsafe { message.read_unaligned() };
    let raw = Raw {
        id: u32::from_ne_bytes(m[..4].try_into().unwrap()),
        extended: m[4] == 1,
        remote: m[5] == 1,
        dlc: m[6],
        ..Raw::default()
    };
    match (devices().get(&device), raw.frame(&m[7..15])) {
        (Some(port), Some(frame)) => match port.send(&frame) {
            Err(Refused::BusOff) => BUS_OFF,
            sent => sent.map_or(INVALID, |()| OK),
        },
        (None, _) => NOT_INITIALIZED,
        _ => INVALID,
    }
}

/// Closes a device.
#[unsafe(no_mangle)]
pub extern "C" fn isCAN_CloseDevice(device: u8) -> u8 {
    if devices().remove(&device).is_none() {
        return NOT_INITIALIZED;
    }
    CONTROLS.add("open", -1);
    OK
}

/// Makes a device bus-off.
#[unsafe(no_mangle)]
pub extern "C" fn sim_bus_off(device: u8) {
    devices()[&device].set_bus_off(true);
}
