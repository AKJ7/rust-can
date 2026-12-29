//! A simulated NI-XNET, written from NI's Python package for it: the interfaces `CAN1` to
//! `CAN4` on one cable.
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
use std::time::UNIX_EPOCH;

use canbus_core::{ErrorClass, ErrorFrame, Protocol};
use sim_core::raw::Raw;
use sim_core::{Port, PortConfig, Received};

sim_core::controls!();

const OK: i32 = 0;
const OUTPUT_FULL: i32 = error(0x008);
const INPUT_LOST: i32 = error(0x00B);
const INVALID: i32 = error(0x100);
const NOT_THERE: i32 = error(0x101);
const UNPLUGGED: i32 = error(0x102);

const SYSTEM: u32 = 77;
/// The reference of `CAN1`, before those of the others.
const INTERFACES: u32 = 200;

/// How many frames an interface keeps.
pub const QUEUE_SIZE: usize = 512;

const fn error(number: u32) -> i32 {
    i32::from_ne_bytes((0xBFF6_3000 | number).to_ne_bytes())
}

struct Session {
    interface: u32,
    input: bool,
    started: bool,
}

struct Interface {
    port: Arc<Port>,
    baud_rate: Option<u64>,
}

#[derive(Default)]
struct Driver {
    last: u32,
    sessions: BTreeMap<u32, Session>,
    interfaces: BTreeMap<u32, Interface>,
}

static DRIVER: Mutex<Driver> = Mutex::new(Driver {
    last: 0,
    sessions: BTreeMap::new(),
    interfaces: BTreeMap::new(),
});

fn driver() -> MutexGuard<'static, Driver> {
    DRIVER.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Creates a session: 6 is to receive, and 9 to send.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nxCreateSession(
    database: *const c_char,
    cluster: *const c_char,
    list: *const c_char,
    interface: *const c_char,
    mode: u32,
    session: *mut u32,
) -> i32 {
    // SAFETY: the caller passes C strings.
    let [database, cluster, list, interface] = [database, cluster, list, interface]
        .map(|text| unsafe { CStr::from_ptr(text) }.to_str().unwrap());
    let protocol = match (database, cluster, list, mode) {
        (":memory:", "", "", 6 | 9) => Protocol::Classic,
        (":can_fd_brs:", "", "", 6 | 9) => Protocol::Fd,
        _ => return INVALID,
    };
    let number = interface.strip_prefix("CAN").and_then(|n| n.parse().ok());
    let Some(interface @ 1..=4) = number else {
        return NOT_THERE;
    };
    let mut driver = driver();
    let input = mode == 6;
    let mut others = driver.sessions.values();
    if others.any(|s| s.interface == interface && s.input == input) {
        return INVALID;
    }
    driver.interfaces.entry(interface).or_insert_with(|| {
        let config = PortConfig {
            protocol,
            queue_size: QUEUE_SIZE,
            echo: false,
            node: None,
        };
        let port = Port::open("cable", config).unwrap();
        port.set_online(false);
        Interface {
            port: Arc::new(port),
            baud_rate: None,
        }
    });
    driver.last += 1;
    let new = driver.last;
    let started = false;
    driver.sessions.insert(
        new,
        Session {
            interface,
            input,
            started,
        },
    );
    CONTROLS.add("open", 1);
    // SAFETY: the caller passes room for it.
    unsafe { session.write(new) };
    OK
}

/// Ends a session.
#[unsafe(no_mangle)]
pub extern "C" fn nxClear(session: u32) -> i32 {
    let mut driver = driver();
    let Some(old) = driver.sessions.remove(&session) else {
        return INVALID;
    };
    let mut others = driver.sessions.values();
    if !others.any(|s| s.interface == old.interface) {
        driver.interfaces.remove(&old.interface);
    }
    CONTROLS.add("open", -1);
    OK
}

/// Sets a property of a session's interface, before it starts.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nxSetProperty(
    session: u32,
    property: u32,
    size: u32,
    value: *const u8,
) -> i32 {
    let expected = match property >> 24 {
        0 => 4,
        2 => 1,
        9 => 8,
        _ => return INVALID,
    };
    if size != expected {
        return INVALID;
    }
    let mut bytes = [0; 8];
    // SAFETY: the caller passes as many bytes as it says.
    unsafe {
        bytes
            .as_mut_ptr()
            .copy_from_nonoverlapping(value, size as usize);
    };
    let number = u64::from_le_bytes(bytes);
    let mut driver = driver();
    let interface = match driver.sessions.get(&session) {
        Some(s) if !s.started => s.interface,
        _ => return INVALID,
    };
    let interface = driver.interfaces.get_mut(&interface).unwrap();
    let name = match property {
        0x0210_0010 => {
            interface.port.set_echo(number == 1);
            "echo"
        }
        0x0210_0015 => "errors",
        0x0210_0022 => "listen_only",
        0x0010_0025 => "termination",
        0x0010_0016 | 0x0910_0016 => {
            interface.baud_rate = Some(number);
            "bitrate"
        }
        0x0010_0027 | 0x0910_0027 => "data_bitrate",
        _ => return INVALID,
    };
    CONTROLS.set(name, i64::try_from(number).unwrap());
    OK
}

fn session(reference: u32, f: impl FnOnce(&mut Session, &Interface) -> i32) -> i32 {
    let mut driver = driver();
    let Driver {
        sessions,
        interfaces,
        ..
    } = &mut *driver;
    match sessions.get_mut(&reference) {
        Some(session) => {
            let interface = &interfaces[&session.interface];
            f(session, interface)
        }
        None => INVALID,
    }
}

/// Starts a session. The interface starts with the one that receives.
#[unsafe(no_mangle)]
pub extern "C" fn nxStart(reference: u32, _scope: u32) -> i32 {
    session(reference, |session, interface| {
        if interface.baud_rate.is_none() {
            return INVALID;
        }
        session.started = true;
        if session.input {
            interface.port.set_online(true);
        }
        OK
    })
}

/// Stops a session.
#[unsafe(no_mangle)]
pub extern "C" fn nxStop(reference: u32, _scope: u32) -> i32 {
    session(reference, |session, interface| {
        session.started = false;
        interface.port.set_online(false);
        interface.port.set_bus_off(false);
        OK
    })
}

/// Empties a queue.
#[unsafe(no_mangle)]
pub extern "C" fn nxFlush(reference: u32) -> i32 {
    session(reference, |session, interface| {
        while session.input && interface.port.read().is_some() {}
        OK
    })
}

/// Reads whole frames, as many as there is room for.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nxReadFrame(
    reference: u32,
    buffer: *mut u8,
    size: u32,
    timeout: f64,
    read: *mut u32,
) -> i32 {
    assert!(timeout.abs() < f64::EPSILON);
    if CONTROLS.unplugged() {
        return UNPLUGGED;
    }
    session(reference, |session, interface| {
        if !session.input || !session.started {
            return INVALID;
        }
        if interface.port.take_overrun() {
            return INPUT_LOST;
        }
        let mut all = Vec::new();
        // As if every frame were a long one.
        while all.len() + 80 <= size as usize {
            let Some(received) = interface.port.read() else {
                break;
            };
            all.extend(frame(&received));
        }
        // SAFETY: the caller passes as much room as it says, and some for the number.
        unsafe {
            buffer.copy_from_nonoverlapping(all.as_ptr(), all.len());
            read.write(u32::try_from(all.len()).unwrap());
        }
        OK
    })
}

fn frame(received: &Received) -> Vec<u8> {
    let time = received.time.duration_since(UNIX_EPOCH).unwrap();
    let time = u64::try_from(time.as_nanos() / 100).unwrap() + 116_444_736_000_000_000;
    let mut bytes = time.to_ne_bytes().to_vec();
    if let Some(raw) = Raw::new(&received.frame) {
        let id = raw.id | u32::from(raw.extended) << 29;
        let kind = match (raw.remote, raw.fd, raw.brs) {
            (true, ..) => 1,
            (_, true, true) => 0x18,
            (_, true, false) => 0x10,
            _ => 0,
        };
        bytes.extend(id.to_ne_bytes());
        let len = u8::try_from(raw.len()).unwrap();
        bytes.extend([kind, u8::from(received.own) << 7, 0, len]);
        bytes.extend(received.frame.data());
    } else {
        bytes.extend([0, 0, 0, 0, 2, 0, 0, 5]);
    }
    bytes.resize(bytes.len().max(24).next_multiple_of(8), 0);
    bytes
}

/// Sends one frame.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nxWriteFrame(
    reference: u32,
    buffer: *const u8,
    size: u32,
    _timeout: f64,
) -> i32 {
    if CONTROLS.tx_full() {
        return OUTPUT_FULL;
    }
    // SAFETY: the caller passes as many bytes as it says.
    let bytes = unsafe { std::slice::from_raw_parts(buffer, size as usize) };
    let id = u32::from_ne_bytes(bytes[8..12].try_into().unwrap());
    let len = usize::from(bytes[15]);
    if bytes.len() != 16 + len.max(8).next_multiple_of(8) {
        return INVALID;
    }
    let raw = Raw {
        id: id & 0x1FFF_FFFF,
        extended: id >> 29 & 1 != 0,
        remote: bytes[12] == 1,
        fd: bytes[12] & 0x10 != 0,
        brs: bytes[12] == 0x18,
        esi: false,
        dlc: Raw::dlc_of(len).unwrap(),
    };
    let Some(frame) = raw.frame(&bytes[16..]) else {
        return INVALID;
    };
    session(reference, |session, interface| {
        let ready = !session.input && session.started;
        if ready && interface.port.send(&frame).is_ok() {
            OK
        } else {
            INVALID
        }
    })
}

/// Reads the state of the CAN controller.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nxReadState(
    reference: u32,
    state: u32,
    size: u32,
    value: *mut u32,
    fault: *mut i32,
) -> i32 {
    if (state, size) != (0x0013_0010, 4) {
        return INVALID;
    }
    session(reference, |_, interface| {
        // SAFETY: the caller passes room for both. The upper bits are for the counters.
        unsafe {
            value.write(0x0102_0000 | (u32::from(interface.port.is_bus_off()) * 2));
            fault.write(0);
        }
        OK
    })
}

/// Opens the list of what there is.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nxSystemOpen(system: *mut u32) -> i32 {
    // SAFETY: the caller passes room for it.
    unsafe { system.write(SYSTEM) };
    OK
}

/// Closes it.
#[unsafe(no_mangle)]
pub extern "C" fn nxSystemClose(system: u32) -> i32 {
    if system == SYSTEM { OK } else { INVALID }
}

fn property(object: u32, property: u32) -> Option<Vec<u8>> {
    match (object, property) {
        (SYSTEM, 0x0611_0004) => {
            let references = (0..4).map(|i| INTERFACES + i);
            Some(references.flat_map(u32::to_ne_bytes).collect())
        }
        (INTERFACES..204, 0x0313_0002) => {
            Some(format!("CAN{}\0", object - INTERFACES + 1).into_bytes())
        }
        _ => None,
    }
}

/// How many bytes a property has.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nxGetPropertySize(object: u32, number: u32, size: *mut u32) -> i32 {
    property(object, number).map_or(INVALID, |value| {
        // SAFETY: the caller passes room for it.
        unsafe { size.write(u32::try_from(value.len()).unwrap()) };
        OK
    })
}

/// The bytes of a property.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nxGetProperty(object: u32, number: u32, size: u32, value: *mut u8) -> i32 {
    match property(object, number) {
        Some(bytes) if bytes.len() == size as usize => {
            // SAFETY: the caller passes as much room as it says.
            unsafe { value.copy_from_nonoverlapping(bytes.as_ptr(), bytes.len()) };
            OK
        }
        _ => INVALID,
    }
}

/// The text of a status.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nxStatusToString(status: i32, size: u32, text: *mut c_char) {
    let known = match status {
        NOT_THERE => c"there is no such interface",
        UNPLUGGED => c"the interface is gone",
        _ => c"invalid",
    };
    let bytes = known.to_bytes_with_nul();
    assert!(size as usize >= bytes.len());
    // SAFETY: the caller passes as much room as it says.
    unsafe { text.copy_from_nonoverlapping(bytes.as_ptr().cast(), bytes.len()) };
}

/// Lets every interface see an error.
#[unsafe(no_mangle)]
pub extern "C" fn sim_error() {
    for interface in driver().interfaces.values() {
        interface
            .port
            .inject(ErrorFrame::new(ErrorClass::BUS_ERROR));
    }
}

/// Makes an interface bus-off.
#[unsafe(no_mangle)]
pub extern "C" fn sim_bus_off(interface: u32) {
    driver().interfaces[&interface].port.set_bus_off(true);
}
