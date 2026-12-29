//! A simulated TMC RP1210 driver, written from the open descriptions of the API that
//! `CANExplorer`'s backend names.
//!
//! Every client is another device on one cable. A client is only on it
//! once all its filters pass. Functions that start with `sim_` are for tests; a real driver has nothing
//! like them.
#![allow(unsafe_code)]
// Called from C, which has no use for Rust's safety documentation.
#![allow(clippy::missing_safety_doc)]
// The API's own names.
#![allow(non_snake_case)]

use std::collections::BTreeMap;
use std::ffi::{CStr, c_char};
use std::sync::{LazyLock, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, SystemTime};

use canbus_core::{DataFrame, Frame, IdExt as _, Protocol, id};
use sim_core::{Port, PortConfig};

const OK: i16 = 0;
const INVALID_CLIENT_ID: i16 = 129;
const INVALID_DEVICE: i16 = 134;
const INVALID_PROTOCOL: i16 = 136;
const TX_QUEUE_FULL: i16 = 137;
const RX_QUEUE_FULL: i16 = 139;
const HARDWARE_NOT_RESPONDING: i16 = 142;
const INVALID_COMMAND: i16 = 144;
const CLIENT_DISCONNECTED: i16 = 148;
const MESSAGE_NOT_SENT: i16 = 159;

/// How many received messages a client's queue has.
pub const QUEUE_SIZE: usize = 1024;

struct Client {
    port: Port,
}

#[derive(Default)]
struct Driver {
    clients: BTreeMap<i16, Client>,
    unplugged: bool,
    full: u32,
}

static DRIVER: LazyLock<Mutex<Driver>> = LazyLock::new(Mutex::default);
static START: LazyLock<SystemTime> = LazyLock::new(|| SystemTime::now() - Duration::from_secs(100));

fn driver() -> MutexGuard<'static, Driver> {
    DRIVER.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Calls `f` with a client, if it is connected.
fn with(client: i16, f: impl FnOnce(&mut Client) -> i16) -> i16 {
    let mut driver = driver();
    if driver.unplugged {
        return CLIENT_DISCONNECTED;
    }
    driver.clients.get_mut(&client).map_or(INVALID_CLIENT_ID, f)
}

/// Connects a client to a device, of which there are 1 and 2.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn RP1210_ClientConnect(
    _window: isize,
    device: i16,
    protocol: *const c_char,
    _tx_size: i32,
    _rx_size: i32,
    _packetize: i16,
) -> i16 {
    LazyLock::force(&START);
    if protocol.is_null() {
        return INVALID_PROTOCOL;
    }
    // SAFETY: not null, so the caller passes a C string.
    let protocol = unsafe { CStr::from_ptr(protocol) }.to_string_lossy();
    let Some(baud) = protocol.strip_prefix("CAN:Baud=") else {
        return INVALID_PROTOCOL;
    };
    if !["125", "250", "500", "1000"].contains(&baud) {
        return INVALID_PROTOCOL;
    }
    if !(1..=2).contains(&device) {
        return INVALID_DEVICE;
    }
    let mut driver = driver();
    if driver.unplugged {
        return HARDWARE_NOT_RESPONDING;
    }
    let config = PortConfig {
        protocol: Protocol::Classic,
        queue_size: QUEUE_SIZE,
        echo: false,
        node: None,
    };
    let Ok(port) = Port::open("cable", config) else {
        return HARDWARE_NOT_RESPONDING;
    };
    port.set_online(false);
    let free = (0..128).find(|c| !driver.clients.contains_key(c));
    let Some(client) = free else {
        return 131;
    };
    driver.clients.insert(client, Client { port });
    client
}

/// Disconnects a client.
#[unsafe(no_mangle)]
pub extern "system" fn RP1210_ClientDisconnect(client: i16) -> i16 {
    let removed = driver().clients.remove(&client);
    removed.map_or(INVALID_CLIENT_ID, |_| OK)
}

/// Sends a message: the kind of identifier, the identifier and the data.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn RP1210_SendMessage(
    client: i16,
    message: *const c_char,
    size: i16,
    notify: i16,
    block: i16,
) -> i16 {
    let Ok(size) = usize::try_from(size) else {
        return MESSAGE_NOT_SENT;
    };
    if message.is_null() || notify != 0 || block != 0 {
        return MESSAGE_NOT_SENT;
    }
    // SAFETY: not null, so the caller passes as many bytes as it says.
    let message = unsafe { std::slice::from_raw_parts(message.cast::<u8>(), size) };
    let Some(frame) = frame(message) else {
        return MESSAGE_NOT_SENT;
    };
    {
        let mut driver = driver();
        if driver.full > 0 {
            driver.full -= 1;
            return TX_QUEUE_FULL;
        }
    }
    with(client, |c| match c.port.send(&frame) {
        Ok(()) => OK,
        Err(_) => MESSAGE_NOT_SENT,
    })
}

fn frame(message: &[u8]) -> Option<Frame> {
    let (id, data) = match message {
        [0, a, b, data @ ..] => (id::standard(u16::from_be_bytes([*a, *b])).ok()?, data),
        [1, a, b, c, d, data @ ..] => (
            id::extended(u32::from_be_bytes([*a, *b, *c, *d])).ok()?,
            data,
        ),
        _ => return None,
    };
    Some(DataFrame::new(id, data).ok()?.into())
}

/// Takes a received message, which starts with a timestamp in ticks of 10 µs. Errors are
/// negative here.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn RP1210_ReadMessage(
    client: i16,
    message: *mut c_char,
    size: i16,
    block: i16,
) -> i16 {
    if message.is_null() || block != 0 {
        return -INVALID_COMMAND;
    }
    let mut code = 0;
    let read = with(client, |c| {
        if c.port.take_overrun() {
            code = RX_QUEUE_FULL;
            return 0;
        }
        let Some((id, received)) = c.port.read().and_then(|r| Some((r.frame.id()?, r))) else {
            return 0;
        };
        let time = received.time.duration_since(*START).unwrap_or_default();
        let ticks = u32::try_from(time.as_micros() / 10).unwrap_or(0);
        let mut bytes = ticks.to_be_bytes().to_vec();
        bytes.push(id.is_extended().into());
        let raw = id.as_raw().to_be_bytes();
        bytes.extend(if id.is_extended() {
            &raw[..]
        } else {
            &raw[2..]
        });
        bytes.extend(received.frame.data());
        let len = i16::try_from(bytes.len()).unwrap_or(0);
        if len > size {
            return -MESSAGE_NOT_SENT;
        }
        // SAFETY: not null, and the caller has room for as many bytes as it says.
        unsafe { std::ptr::copy_nonoverlapping(bytes.as_ptr(), message.cast(), bytes.len()) };
        len
    });
    match (code, read) {
        (0, INVALID_CLIENT_ID | CLIENT_DISCONNECTED) => -read,
        (0, read) => read,
        (code, _) => -code,
    }
}

/// Commands, of which this driver knows the one that makes all filters pass.
#[unsafe(no_mangle)]
pub extern "system" fn RP1210_SendCommand(
    command: i16,
    client: i16,
    _data: *const c_char,
    size: i16,
) -> i16 {
    with(client, |c| {
        if command != 3 || size != 0 {
            return INVALID_COMMAND;
        }
        c.port.set_online(true);
        OK
    })
}

/// The text of an error.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn RP1210_GetErrorMsg(code: i16, text: *mut c_char) -> i16 {
    let message = match code {
        INVALID_DEVICE => c"Invalid device",
        INVALID_PROTOCOL => c"Invalid protocol",
        CLIENT_DISCONNECTED => c"Client disconnected",
        _ => return 154,
    };
    if text.is_null() {
        return 154;
    }
    let bytes = message.to_bytes_with_nul();
    // SAFETY: the caller passes room for 80 characters.
    unsafe { std::ptr::copy_nonoverlapping(bytes.as_ptr().cast(), text, bytes.len()) };
    OK
}

/// Disconnects every client.
#[unsafe(no_mangle)]
pub extern "system" fn sim_unplug() {
    driver().unplugged = true;
}

/// Makes the next `count` transmissions find the queue full.
#[unsafe(no_mangle)]
pub extern "system" fn sim_tx_full(count: u32) {
    driver().full = count;
}

/// How many clients are connected.
#[unsafe(no_mangle)]
pub extern "system" fn sim_client_count() -> u32 {
    u32::try_from(driver().clients.len()).unwrap_or(u32::MAX)
}
