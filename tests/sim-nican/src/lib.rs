//! A simulated `nican.dll`, written from what python-can knows of it: `CAN0` to `CAN3` on one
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
use std::ffi::{CStr, c_char};
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, UNIX_EPOCH};

use canbus_core::{ErrorClass, ErrorFrame, Protocol};
use sim_core::raw::Raw;
use sim_core::{Port, PortConfig};

sim_core::controls!();

const OK: i32 = 0;
const TIMEOUT: i32 = error(1);
const NOT_THERE: i32 = error(4);
const INVALID: i32 = error(5);
const OVERFLOW: i32 = error(8);
const UNPLUGGED: i32 = error(6);

const fn error(number: u32) -> i32 {
    i32::from_ne_bytes((0xBFF6_2000 | number).to_ne_bytes())
}

#[derive(Default)]
struct Driver {
    /// What `ncConfig` set, by name.
    configured: BTreeMap<String, BTreeMap<u32, u32>>,
    open: BTreeMap<u32, Arc<Object>>,
}

struct Object {
    name: String,
    port: Port,
    /// How many threads are in `ncWaitForState`.
    waiting: AtomicU32,
}

static DRIVER: Mutex<Driver> = Mutex::new(Driver {
    configured: BTreeMap::new(),
    open: BTreeMap::new(),
});

fn driver() -> MutexGuard<'static, Driver> {
    DRIVER.lock().unwrap_or_else(PoisonError::into_inner)
}

fn object(handle: u32) -> Option<Arc<Object>> {
    driver().open.get(&handle).cloned()
}

/// Sets attributes for when an object opens.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn ncConfig(
    name: *const c_char,
    count: u32,
    attributes: *const u32,
    values: *const u32,
) -> i32 {
    // SAFETY: the caller passes a C string, and as many of both as it says.
    let (name, attributes, values) = unsafe {
        (
            CStr::from_ptr(name).to_str().unwrap(),
            std::slice::from_raw_parts(attributes, count as usize),
            std::slice::from_raw_parts(values, count as usize),
        )
    };
    if !["CAN0", "CAN1", "CAN2", "CAN3"].contains(&name) {
        return NOT_THERE;
    }
    let settings: BTreeMap<_, _> = attributes
        .iter()
        .copied()
        .zip(values.iter().copied())
        .collect();
    for (attribute, value) in &settings {
        CONTROLS.set(&format!("{attribute:08X}"), *value);
    }
    driver().configured.insert(name.to_owned(), settings);
    OK
}

/// Opens an object, and starts it.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn ncOpenObject(name: *const c_char, handle: *mut u32) -> i32 {
    // SAFETY: the caller passes a C string.
    let name = unsafe { CStr::from_ptr(name) }.to_str().unwrap();
    let mut driver = driver();
    let configured = driver.configured.get(name);
    if configured.and_then(|c| c.get(&0x8000_0006)) != Some(&1) {
        return INVALID;
    }
    if driver.open.values().any(|o| o.name == name) {
        return INVALID;
    }
    let config = PortConfig {
        protocol: Protocol::Classic,
        queue_size: 1024,
        echo: false,
        node: None,
    };
    let object = Object {
        name: name.to_owned(),
        port: Port::open("cable", config).unwrap(),
        waiting: AtomicU32::new(0),
    };
    let new = 1 + driver.open.last_key_value().map_or(0, |(last, _)| *last);
    driver.open.insert(new, Arc::new(object));
    CONTROLS.add("open", 1);
    // SAFETY: the caller passes room for it.
    unsafe { handle.write(new) };
    OK
}

/// Closes an object.
#[unsafe(no_mangle)]
pub extern "system" fn ncCloseObject(handle: u32) -> i32 {
    if driver().open.remove(&handle).is_none() {
        return INVALID;
    }
    CONTROLS.add("open", -1);
    OK
}

/// Starts (1), stops (2) or resets (3) an object.
#[unsafe(no_mangle)]
pub extern "system" fn ncAction(handle: u32, operation: u32, _parameter: u32) -> i32 {
    let Some(object) = object(handle) else {
        return INVALID;
    };
    match operation {
        0x8000_0001 => object.port.set_online(true),
        0x8000_0002 => object.port.set_online(false),
        0x8000_0003 => {
            object.port.set_online(false);
            object.port.set_bus_off(false);
            while object.port.read().is_some() {}
        }
        _ => return INVALID,
    }
    OK
}

/// Waits for a message, for one thread at a time.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn ncWaitForState(
    handle: u32,
    desired: u32,
    millis: u32,
    state: *mut u32,
) -> i32 {
    let Some(object) = object(handle).filter(|_| desired == 1) else {
        return INVALID;
    };
    assert_eq!(object.waiting.fetch_add(1, Ordering::SeqCst), 0);
    let arrived = object.port.wait(Duration::from_millis(millis.into()));
    object.waiting.fetch_sub(1, Ordering::SeqCst);
    if CONTROLS.unplugged() {
        return UNPLUGGED;
    }
    if !arrived {
        return TIMEOUT;
    }
    // SAFETY: the caller passes room for it.
    unsafe { state.write(1) };
    OK
}

/// Takes a message.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn ncRead(handle: u32, size: u32, data: *mut [u8; 22]) -> i32 {
    let (Some(object), 22) = (object(handle), size) else {
        return INVALID;
    };
    let Some(received) = object.port.read() else {
        return TIMEOUT;
    };
    let mut m = [0; 22];
    let time = received.time.duration_since(UNIX_EPOCH).unwrap();
    let time = u64::try_from(time.as_nanos() / 100).unwrap() + 116_444_736_000_000_000;
    m[..8].copy_from_slice(&time.to_ne_bytes());
    if let Some(raw) = Raw::new(&received.frame) {
        let id = raw.id | u32::from(raw.extended) << 29;
        m[8..12].copy_from_slice(&id.to_ne_bytes());
        m[12..14].copy_from_slice(&[raw.remote.into(), raw.dlc]);
        let bytes = received.frame.data();
        m[14..14 + bytes.len()].copy_from_slice(bytes);
    } else {
        m[8..13].copy_from_slice(&[1, 0, 0, 0, 2]);
    }
    // SAFETY: the caller passes room for it.
    unsafe { data.write_unaligned(m) };
    OK
}

/// Sends a message.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn ncWrite(handle: u32, size: u32, data: *const [u8; 14]) -> i32 {
    if CONTROLS.tx_full() {
        return OVERFLOW;
    }
    // SAFETY: the caller passes that many bytes.
    let m = unsafe { data.read_unaligned() };
    let id = u32::from_ne_bytes(m[..4].try_into().unwrap());
    let raw = Raw {
        id: id & 0x1FFF_FFFF,
        extended: id >> 29 & 1 != 0,
        remote: m[4] == 1,
        dlc: m[5],
        ..Raw::default()
    };
    match (object(handle), raw.frame(&m[6..])) {
        (Some(o), Some(frame)) if size == 16 && o.port.send(&frame).is_ok() => OK,
        _ => INVALID,
    }
}

/// The text of a status.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn ncStatusToString(status: i32, size: u32, text: *mut c_char) {
    let known = match status {
        TIMEOUT => c"timeout",
        NOT_THERE => c"there is no such interface",
        UNPLUGGED => c"the interface is gone",
        _ => c"invalid parameter",
    };
    let bytes = known.to_bytes_with_nul();
    assert!(size as usize >= bytes.len());
    // SAFETY: the caller passes as much room as it says.
    unsafe { text.copy_from_nonoverlapping(bytes.as_ptr().cast(), bytes.len()) };
}

/// Lets every object see an error.
#[unsafe(no_mangle)]
pub extern "system" fn sim_error() {
    for object in driver().open.values() {
        object.port.inject(ErrorFrame::new(ErrorClass::BUS_ERROR));
    }
}

/// Makes an object bus-off.
#[unsafe(no_mangle)]
pub extern "system" fn sim_bus_off(handle: u32) {
    object(handle).unwrap().port.set_bus_off(true);
}
