//! A simulated SAE J2534-1 (04.04) driver, written from the standard's API as `CANExplorer`
//! declares it.
//!
//! Every `PassThruOpen` is another device on one cable. As the standard says, a channel
//! receives nothing without a filter. Functions that start with `sim_` are for tests; a real
//! driver has nothing like them.
//!
//! Messages are written and read as bytes at their documented offsets, so that a wrong
//! declaration in the backend can't be repeated here.
#![allow(unsafe_code)]
// Called from C, which has no use for Rust's safety documentation.
#![allow(clippy::missing_safety_doc)]
// The API's own names.
#![allow(non_snake_case)]

use std::collections::BTreeMap;
use std::ffi::{c_char, c_void};
use std::sync::{LazyLock, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, SystemTime};

use canbus_core::{DataFrame, Frame, IdExt as _, Protocol, id};
use sim_core::{Port, PortConfig, Refused};

const OK: i32 = 0x00;
const INVALID_CHANNEL_ID: i32 = 0x02;
const INVALID_PROTOCOL_ID: i32 = 0x03;
const NULL_PARAMETER: i32 = 0x04;
const INVALID_FLAGS: i32 = 0x06;
const DEVICE_NOT_CONNECTED: i32 = 0x08;
const TIMEOUT: i32 = 0x09;
const INVALID_MSG: i32 = 0x0A;
const INVALID_IOCTL_ID: i32 = 0x0F;
const BUFFER_EMPTY: i32 = 0x10;
const BUFFER_FULL: i32 = 0x11;
const BUFFER_OVERFLOW: i32 = 0x12;
const CHANNEL_IN_USE: i32 = 0x14;
const INVALID_BAUDRATE: i32 = 0x19;
const INVALID_DEVICE_ID: i32 = 0x1A;

const CAN: u32 = 5;
const ID_29BIT: u32 = 0x100;
const ID_BOTH: u32 = 0x800;
/// The size of a `PASSTHRU_MSG`.
const MSG: usize = 4152;
/// How many received messages a channel keeps.
pub const QUEUE_SIZE: usize = 1024;

struct Channel {
    device: u32,
    port: Port,
    flags: u32,
    /// For standard and extended identifiers.
    filters: [bool; 2],
}

#[derive(Default)]
struct Driver {
    next: u32,
    devices: Vec<u32>,
    channels: BTreeMap<u32, Channel>,
    last_bitrate: u32,
    unplugged: bool,
    standard_only: bool,
    no_loopback: bool,
    full: u32,
}

static DRIVER: LazyLock<Mutex<Driver>> = LazyLock::new(Mutex::default);
/// When the devices' clocks were 0: they start again soon after the driver was loaded.
static START: LazyLock<SystemTime> =
    LazyLock::new(|| SystemTime::now() - Duration::from_micros((1 << 32) - 300_000));

fn driver() -> MutexGuard<'static, Driver> {
    DRIVER.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Calls `f` with a channel, if it is open and its device is connected.
fn with(channel: u32, f: impl FnOnce(&mut Channel) -> i32) -> i32 {
    let mut driver = driver();
    if driver.unplugged {
        return DEVICE_NOT_CONNECTED;
    }
    driver
        .channels
        .get_mut(&channel)
        .map_or(INVALID_CHANNEL_ID, f)
}

/// Opens another device. The name isn't used.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn PassThruOpen(_name: *const c_void, device: *mut u32) -> i32 {
    LazyLock::force(&START);
    let mut driver = driver();
    if device.is_null() {
        return NULL_PARAMETER;
    }
    if driver.unplugged {
        return DEVICE_NOT_CONNECTED;
    }
    driver.next += 1;
    let number = driver.next;
    driver.devices.push(number);
    // SAFETY: not null, so the caller passes room for it.
    unsafe { device.write(number) };
    OK
}

/// Closes a device and its channels.
#[unsafe(no_mangle)]
pub extern "system" fn PassThruClose(device: u32) -> i32 {
    let mut driver = driver();
    let before = driver.devices.len();
    driver.devices.retain(|d| *d != device);
    driver.channels.retain(|_, c| c.device != device);
    if driver.devices.len() == before {
        INVALID_DEVICE_ID
    } else {
        OK
    }
}

/// Connects a device to the bus.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn PassThruConnect(
    device: u32,
    protocol: u32,
    flags: u32,
    bitrate: u32,
    channel: *mut u32,
) -> i32 {
    let mut driver = driver();
    if channel.is_null() {
        return NULL_PARAMETER;
    }
    if !driver.devices.contains(&device) {
        return INVALID_DEVICE_ID;
    }
    if protocol != CAN {
        return INVALID_PROTOCOL_ID;
    }
    if flags & !(ID_29BIT | ID_BOTH) != 0 || (driver.standard_only && flags != 0) {
        return INVALID_FLAGS;
    }
    if ![125_000, 250_000, 500_000, 1_000_000].contains(&bitrate) {
        return INVALID_BAUDRATE;
    }
    if driver.channels.values().any(|c| c.device == device) {
        return CHANNEL_IN_USE;
    }
    let config = PortConfig {
        protocol: Protocol::Classic,
        queue_size: QUEUE_SIZE,
        echo: false,
        node: None,
    };
    let Ok(port) = Port::open("cable", config) else {
        return DEVICE_NOT_CONNECTED;
    };
    driver.next += 1;
    let number = driver.next;
    driver.last_bitrate = bitrate;
    let new = Channel {
        device,
        port,
        flags,
        filters: [false; 2],
    };
    driver.channels.insert(number, new);
    // SAFETY: not null, so the caller passes room for it.
    unsafe { channel.write(number) };
    OK
}

/// Closes a channel.
#[unsafe(no_mangle)]
pub extern "system" fn PassThruDisconnect(channel: u32) -> i32 {
    let removed = driver().channels.remove(&channel);
    removed.map_or(INVALID_CHANNEL_ID, |_| OK)
}

fn number(bytes: &[u8], at: usize) -> u32 {
    u32::from_ne_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]])
}

/// The bytes of a message; `None` if it is null.
unsafe fn bytes(msg: *const c_void) -> Option<[u8; MSG]> {
    // SAFETY: the caller passes a message or null.
    (!msg.is_null()).then(|| unsafe { msg.cast::<[u8; MSG]>().read_unaligned() })
}

/// Adds a filter. This driver only knows pass filters for everything.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn PassThruStartMsgFilter(
    channel: u32,
    kind: u32,
    mask: *const c_void,
    pattern: *const c_void,
    flow_control: *const c_void,
    filter: *mut u32,
) -> i32 {
    // SAFETY: the caller passes messages or null.
    let (Some(mask), Some(pattern)) = (unsafe { (bytes(mask), bytes(pattern)) }) else {
        return NULL_PARAMETER;
    };
    if filter.is_null() || !flow_control.is_null() {
        return NULL_PARAMETER;
    }
    let everything = |m: &[u8]| number(m, 0) == CAN && number(m, 16) == 4 && m[24..28] == [0; 4];
    let flags = number(&mask, 8);
    if kind != 1 || !everything(&mask) || !everything(&pattern) || number(&pattern, 8) != flags {
        return INVALID_MSG;
    }
    with(channel, |c| {
        let extended = flags & ID_29BIT != 0;
        if extended && c.flags & (ID_BOTH | ID_29BIT) == 0 {
            return INVALID_MSG;
        }
        c.filters[usize::from(extended)] = true;
        // SAFETY: not null, so the caller passes room for it.
        unsafe { filter.write(u32::from(extended) + 1) };
        OK
    })
}

/// Settings: loopback, and emptying the receive buffer.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn PassThruIoctl(
    channel: u32,
    id: u32,
    input: *const c_void,
    output: *const c_void,
) -> i32 {
    const SET_CONFIG: u32 = 2;
    const CLEAR_RX_BUFFER: u32 = 8;
    const LOOPBACK: u32 = 3;
    #[repr(C)]
    struct List {
        count: u32,
        list: *const [u32; 2],
    }

    let no_loopback = driver().no_loopback;
    with(channel, |c| match id {
        CLEAR_RX_BUFFER if input.is_null() && output.is_null() => {
            while c.port.read().is_some() {}
            OK
        }
        SET_CONFIG if !input.is_null() && output.is_null() => {
            // SAFETY: for this one, the caller passes a list.
            let list = unsafe { input.cast::<List>().read() };
            if list.count != 1 || list.list.is_null() {
                return NULL_PARAMETER;
            }
            // SAFETY: it has one entry, as it says.
            let [parameter, value] = unsafe { list.list.read() };
            if parameter != LOOPBACK || no_loopback {
                return INVALID_IOCTL_ID;
            }
            c.port.set_echo(value != 0);
            OK
        }
        _ => INVALID_IOCTL_ID,
    })
}

unsafe fn put_text(buffer: *mut c_char, text: &str) {
    // SAFETY: the caller has room for 80 characters.
    unsafe {
        std::ptr::copy_nonoverlapping(text.as_ptr().cast(), buffer, text.len());
        buffer.add(text.len()).write(0);
    }
}

/// The versions of the firmware, the driver and the API.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn PassThruReadVersion(
    device: u32,
    firmware: *mut c_char,
    dll: *mut c_char,
    api: *mut c_char,
) -> i32 {
    if !driver().devices.contains(&device) {
        return INVALID_DEVICE_ID;
    }
    if firmware.is_null() || dll.is_null() || api.is_null() {
        return NULL_PARAMETER;
    }
    // SAFETY: the caller passes room for 80 characters each.
    unsafe {
        put_text(firmware, "1.17");
        put_text(dll, "3.02");
        put_text(api, "04.04");
    }
    OK
}

/// More about the last error.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn PassThruGetLastError(text: *mut c_char) -> i32 {
    if text.is_null() {
        return NULL_PARAMETER;
    }
    // SAFETY: the caller passes room for 80 characters.
    unsafe { put_text(text, "simulated") };
    OK
}

/// Takes received messages, waiting for the first.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn PassThruReadMsgs(
    channel: u32,
    messages: *mut c_void,
    count: *mut u32,
    timeout: u32,
) -> i32 {
    if messages.is_null() || count.is_null() {
        return NULL_PARAMETER;
    }
    // SAFETY: not null, so the caller passes a number.
    let room = unsafe { count.read() } as usize;
    let mut read = 0;
    let status = with(channel, |c| {
        c.port.wait(Duration::from_millis(timeout.into()));
        while read < room {
            let Some(received) = c.port.read() else { break };
            let Some(id) = received.frame.id() else {
                continue;
            };
            if !c.filters[usize::from(id.is_extended())] {
                continue;
            }
            let time = received.time.duration_since(*START).unwrap_or_default();
            #[allow(clippy::cast_possible_truncation)] // as the device's counter
            let time = time.as_micros() as u32;
            let status = u32::from(received.own) | if id.is_extended() { ID_29BIT } else { 0 };
            let data = [&id.as_raw().to_be_bytes(), received.frame.data()].concat();
            let size = u32::try_from(data.len()).unwrap_or(0);
            let mut msg = [0u8; MSG];
            for (at, value) in [(0, CAN), (4, status), (12, time), (16, size)] {
                msg[at..at + 4].copy_from_slice(&value.to_ne_bytes());
            }
            msg[24..24 + data.len()].copy_from_slice(&data);
            // SAFETY: the caller passes room for as many as `count` says.
            unsafe {
                messages.cast::<[u8; MSG]>().add(read).write_unaligned(msg);
            }
            read += 1;
        }
        if c.port.take_overrun() {
            BUFFER_OVERFLOW
        } else if read == 0 {
            BUFFER_EMPTY
        } else if read < room && timeout > 0 {
            TIMEOUT
        } else {
            OK
        }
    });
    #[allow(clippy::cast_possible_truncation)] // at most `count`
    // SAFETY: not null, so the caller passes room for it.
    unsafe {
        count.write(read as u32);
    }
    status
}

/// Sends a message.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn PassThruWriteMsgs(
    channel: u32,
    messages: *const c_void,
    count: *mut u32,
    _timeout: u32,
) -> i32 {
    // SAFETY: the caller passes messages or null, and a number.
    let Some(msg) = (unsafe { bytes(messages) }).filter(|_| !count.is_null()) else {
        return NULL_PARAMETER;
    };
    // SAFETY: not null, so the caller passes a number.
    if unsafe { count.read() } != 1 {
        return INVALID_MSG;
    }
    {
        let mut driver = driver();
        if driver.full > 0 {
            driver.full -= 1;
            return BUFFER_FULL;
        }
    }
    let Some(frame) = frame(&msg) else {
        return INVALID_MSG;
    };
    with(channel, |c| match c.port.send(&frame) {
        Ok(()) => OK,
        Err(Refused::Protocol) => INVALID_MSG,
        Err(Refused::BusOff | Refused::Offline) => TIMEOUT,
    })
}

fn frame(msg: &[u8; MSG]) -> Option<Frame> {
    let (protocol, flags, size) = (number(msg, 0), number(msg, 8), number(msg, 16) as usize);
    if protocol != CAN || !(4..=12).contains(&size) {
        return None;
    }
    let raw = u32::from_be_bytes([msg[24], msg[25], msg[26], msg[27]]);
    let id = if flags & ID_29BIT != 0 {
        id::extended(raw)
    } else {
        id::standard(u16::try_from(raw).ok()?)
    };
    Some(DataFrame::new(id.ok()?, &msg[28..24 + size]).ok()?.into())
}

/// Disconnects every device.
#[unsafe(no_mangle)]
pub extern "system" fn sim_unplug() {
    driver().unplugged = true;
}

/// Makes the devices unable to receive both kinds of identifiers at once.
#[unsafe(no_mangle)]
pub extern "system" fn sim_standard_only() {
    driver().standard_only = true;
}

/// Takes away the devices' loopback.
#[unsafe(no_mangle)]
pub extern "system" fn sim_no_loopback() {
    driver().no_loopback = true;
}

/// Makes the next `count` transmissions find the buffer full.
#[unsafe(no_mangle)]
pub extern "system" fn sim_tx_full(count: u32) {
    driver().full = count;
}

/// The bitrate that was connected with last.
#[unsafe(no_mangle)]
pub extern "system" fn sim_bitrate() -> u32 {
    driver().last_bitrate
}

/// How many devices and channels are open.
#[unsafe(no_mangle)]
pub extern "system" fn sim_open_count() -> u32 {
    let driver = driver();
    u32::try_from(driver.devices.len() + driver.channels.len()).unwrap_or(u32::MAX)
}
