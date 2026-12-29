//! A simulated `usb2can.dll`, written from what python-can knows of it: four adapters with the
//! serial numbers `ED000000` to `ED000003` on one cable.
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
use std::ffi::{CStr, c_char};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::Duration;

use canbus_core::Protocol;
use sim_core::raw::Raw;
use sim_core::{Port, PortConfig};

sim_core::controls!();

const OK: i32 = 0;
const MESSAGE: i32 = 6;
const FIFO_EMPTY: i32 = 8;
const FIFO_FULL: i32 = 9;
const OVERRUN: i32 = 18;
const TIMEOUT: i32 = 32;
const NOT_OPEN: i32 = 33;
const COMMUNICATION: i32 = 37;

/// How many frames an adapter keeps.
pub const QUEUE_SIZE: usize = 256;

struct Adapter {
    port: Port,
    /// The next code that receiving returns.
    code: Mutex<Option<i32>>,
}

static ADAPTERS: Mutex<BTreeMap<i32, Arc<Adapter>>> = Mutex::new(BTreeMap::new());

fn adapters() -> MutexGuard<'static, BTreeMap<i32, Arc<Adapter>>> {
    ADAPTERS.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Opens `SERIAL;KBAUD` or `SERIAL;0;TSEG1;TSEG2;SJW;BRP`.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn CanalOpen(config: *const c_char, flags: u32) -> i32 {
    // SAFETY: the caller passes a C string.
    let config = unsafe { CStr::from_ptr(config) }.to_str().unwrap();
    let (serial, speed) = config.split_once(';').unwrap();
    let numbers: Vec<i64> = speed.split(';').map(|n| n.parse().unwrap()).collect();
    let bitrate = match numbers[..] {
        [kbaud @ 1..=1000] => kbaud * 1000,
        [0, tseg1, tseg2, _sjw, brp] => 32_000_000 / brp / (1 + tseg1 + tseg2),
        _ => return 0,
    };
    let Some(handle @ 0..=3) = serial.strip_prefix("ED").and_then(|n| n.parse().ok()) else {
        return -1;
    };
    let config = PortConfig {
        protocol: Protocol::Classic,
        queue_size: QUEUE_SIZE,
        echo: false,
        node: None,
    };
    let mut adapters = adapters();
    if adapters.contains_key(&(handle + 1)) {
        return 0;
    }
    let adapter = Adapter {
        port: Port::open("cable", config).unwrap(),
        code: Mutex::new(None),
    };
    adapters.insert(handle + 1, Arc::new(adapter));
    CONTROLS.set("bitrate", bitrate);
    CONTROLS.set("flags", flags);
    CONTROLS.add("open", 1);
    handle + 1
}

/// Closes an adapter.
#[unsafe(no_mangle)]
pub extern "system" fn CanalClose(handle: i32) -> i32 {
    if adapters().remove(&handle).is_none() {
        return NOT_OPEN;
    }
    CONTROLS.add("open", -1);
    OK
}

/// Sends a message.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn CanalSend(handle: i32, message: *const [u8; 28]) -> i32 {
    if CONTROLS.tx_full() {
        return FIFO_FULL;
    }
    // SAFETY: the caller passes that many bytes.
    let m = unsafe { message.read_unaligned() };
    let number = |at: usize| u32::from_ne_bytes(m[at..at + 4].try_into().unwrap());
    let raw = Raw {
        id: number(8),
        extended: number(0) & 1 != 0,
        remote: number(0) & 2 != 0,
        dlc: m[12],
        ..Raw::default()
    };
    let adapter = adapters().get(&handle).cloned();
    match (adapter, raw.frame(&m[13..21])) {
        (Some(a), Some(frame)) if number(0) >> 31 == 1 && a.port.send(&frame).is_ok() => OK,
        (None, _) => NOT_OPEN,
        _ => MESSAGE,
    }
}

/// Takes a message.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn CanalReceive(handle: i32, message: *mut [u8; 28]) -> i32 {
    // SAFETY: as the caller promises.
    match unsafe { receive(handle, message, Duration::ZERO) } {
        TIMEOUT => FIFO_EMPTY,
        code => code,
    }
}

/// Waits for a message; with 0, forever.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn CanalBlockingReceive(
    handle: i32,
    message: *mut [u8; 28],
    millis: u32,
) -> i32 {
    assert_ne!(millis, 0);
    // SAFETY: as the caller promises.
    unsafe { receive(handle, message, Duration::from_millis(millis.into())) }
}

unsafe fn receive(handle: i32, message: *mut [u8; 28], wait: Duration) -> i32 {
    let Some(adapter) = adapters().get(&handle).cloned() else {
        return NOT_OPEN;
    };
    if let Some(code) = adapter.code.lock().unwrap().take() {
        return code;
    }
    if adapter.port.take_overrun() {
        return OVERRUN;
    }
    adapter.port.wait(wait);
    if CONTROLS.unplugged() {
        return COMMUNICATION;
    }
    let Some(received) = adapter.port.read() else {
        return TIMEOUT;
    };
    let raw = Raw::new(&received.frame).expect("nothing injects errors");
    let mut m = [0; 28];
    m[0] = u8::from(raw.extended) | u8::from(raw.remote) << 1;
    m[8..12].copy_from_slice(&raw.id.to_ne_bytes());
    m[12] = raw.dlc;
    let data = received.frame.data();
    m[13..13 + data.len()].copy_from_slice(data);
    // SAFETY: the caller passes room for it.
    unsafe { message.write_unaligned(m) };
    OK
}

/// What the first adapter returns next.
#[unsafe(no_mangle)]
pub extern "system" fn sim_code(code: i32) {
    *adapters()[&1].code.lock().unwrap() = Some(code);
}
