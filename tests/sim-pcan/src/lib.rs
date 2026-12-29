//! A simulated PCAN-Basic library, written from its documentation.
//!
//! It has eight PCAN-USB FD adapters, `PCAN_USBBUS1` to `PCAN_USBBUS8`, with their numbers
//! as device IDs, all on one cable. Functions that start with `sim_` are for tests; the
//! real library has nothing like them. With `SIM_PCAN_CRASH` in the environment, asking which
//! channels there are takes the process down.
#![allow(unsafe_code)]
// Called from C, which has no use for Rust's safety documentation.
#![allow(clippy::missing_safety_doc)]
// The library's own names.
#![allow(non_snake_case)]

use std::collections::BTreeMap;
use std::ffi::{CStr, c_char, c_void};
use std::sync::{Arc, LazyLock, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, SystemTime};

use canbus_core::frame::{dlc_to_len, len_to_dlc};
use canbus_core::{
    BitTiming, BitTimingFd, DataFrame, ErrorClass, ErrorFrame, FdFrame, Frame, IdExt as _,
    Protocol, RemoteFrame, Segments, id,
};
use sim_core::{Port, PortConfig, Received, Refused};

const OK: u32 = 0;
const BUS_OFF: u32 = 0x10;
const RX_EMPTY: u32 = 0x20;
const RX_OVERRUN: u32 = 0x40;
const TX_FULL: u32 = 0x80;
const ILLEGAL_HARDWARE: u32 = 0x1400;
const ILLEGAL_PARAMETER_TYPE: u32 = 0x4000;
const ILLEGAL_PARAMETER_VALUE: u32 = 0x8000;
const ILLEGAL_DATA: u32 = 0x2_0000;
const INITIALIZE: u32 = 0x400_0000;
const ILLEGAL_OPERATION: u32 = 0x800_0000;

const RTR: u8 = 0x01;
const EXTENDED: u8 = 0x02;
const FD: u8 = 0x04;
const BRS: u8 = 0x08;
const ESI: u8 = 0x10;
const ECHO: u8 = 0x20;
const ERROR: u8 = 0x40;
const STATUS: u8 = 0x80;

/// How many received frames the simulated driver keeps.
pub const QUEUE_SIZE: usize = 4096;
const ADAPTERS: std::ops::RangeInclusive<u16> = 0x51..=0x58;

/// `TPCANMsg` (with 8 bytes) and `TPCANMsgFD` (with 64).
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct Msg<const N: usize> {
    /// The identifier.
    pub id: u32,
    /// The message type flags.
    pub msgtype: u8,
    /// `LEN` in bytes, or `DLC` as a code.
    pub len: u8,
    /// The data.
    pub data: [u8; N],
}

/// `TPCANTimestamp`.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct Timestamp {
    /// Milliseconds.
    pub millis: u32,
    /// How often they started again from 0.
    pub millis_overflow: u16,
    /// Microseconds, below 1000.
    pub micros: u16,
}

struct Channel {
    port: Port,
    fd: bool,
    bitrate: u32,
    data_bitrate: u32,
    /// An error message that was announced and comes next.
    announced: Mutex<Option<Received>>,
}

#[derive(Default)]
struct Driver {
    open: BTreeMap<u16, Arc<Channel>>,
    /// Kept while the channel is closed, as it may be set before it is opened.
    listen_only: BTreeMap<u16, bool>,
    /// How often writing will say that the queue is full.
    full: u32,
}

static DRIVER: LazyLock<Mutex<Driver>> = LazyLock::new(Mutex::default);
/// When the counter was 0: some time before the library was loaded.
static START: LazyLock<SystemTime> =
    LazyLock::new(|| SystemTime::now() - Duration::from_secs(5_000_000));

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

fn find(channel: u16) -> Result<Arc<Channel>, u32> {
    if !ADAPTERS.contains(&channel) {
        return Err(ILLEGAL_HARDWARE);
    }
    lock(&DRIVER).open.get(&channel).cloned().ok_or(INITIALIZE)
}

fn with(channel: u16, f: impl FnOnce(&Channel) -> u32) -> u32 {
    find(channel).map_or_else(|e| e, |c| f(&c))
}

fn initialize(channel: u16, fd: bool, bitrate: u32, data_bitrate: u32) -> u32 {
    if !ADAPTERS.contains(&channel) {
        return ILLEGAL_HARDWARE;
    }
    let mut driver = lock(&DRIVER);
    if driver.open.contains_key(&channel) {
        return INITIALIZE;
    }
    let config = PortConfig {
        protocol: if fd { Protocol::Fd } else { Protocol::Classic },
        queue_size: QUEUE_SIZE,
        echo: false,
        node: None,
    };
    let Ok(port) = Port::open("cable", config) else {
        return ILLEGAL_OPERATION;
    };
    let new = Channel {
        port,
        fd,
        bitrate,
        data_bitrate,
        announced: Mutex::default(),
    };
    driver.open.insert(channel, Arc::new(new));
    OK
}

/// Opens a channel for classic CAN.
#[unsafe(no_mangle)]
pub extern "system" fn CAN_Initialize(
    channel: u16,
    btr0btr1: u16,
    _hw_type: u8,
    _io_port: u32,
    _interrupt: u16,
) -> u32 {
    let [btr0, btr1] = btr0btr1.to_be_bytes();
    match BitTiming::from_registers(8_000_000, btr0, btr1) {
        Ok(t) => initialize(channel, false, t.bitrate(), 0),
        Err(_) => ILLEGAL_PARAMETER_VALUE,
    }
}

/// Opens a channel for CAN FD.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn CAN_InitializeFD(channel: u16, bitrate: *const c_char) -> u32 {
    if bitrate.is_null() {
        return ILLEGAL_PARAMETER_VALUE;
    }
    // SAFETY: the caller passes a C string.
    let text = unsafe { CStr::from_ptr(bitrate) };
    match text.to_str().ok().and_then(parse_bitrate) {
        Some(t) => initialize(channel, true, t.nom_bitrate(), t.data_bitrate()),
        None => ILLEGAL_PARAMETER_VALUE,
    }
}

/// Parses `f_clock=80000000,nom_brp=2,…`. Every value must be there and in range.
fn parse_bitrate(text: &str) -> Option<BitTimingFd> {
    let values: BTreeMap<&str, u32> = text
        .split(',')
        .map(|pair| {
            let (key, value) = pair.split_once('=')?;
            Some((key.trim(), value.trim().parse().ok()?))
        })
        .collect::<Option<_>>()?;
    let get = |key: String, max| {
        let value = *values.get(key.as_str())?;
        (1..=max).contains(&value).then_some(value)
    };
    let phase = |name, tseg1, tseg2| {
        Some(Segments {
            brp: get(format!("{name}_brp"), 1024)?,
            tseg1: get(format!("{name}_tseg1"), tseg1)?,
            tseg2: get(format!("{name}_tseg2"), tseg2)?,
            sjw: get(format!("{name}_sjw"), tseg2)?,
        })
    };
    let clock = get("f_clock".into(), 80_000_000)?;
    if ![20, 24, 30, 40, 60, 80].contains(&(clock / 1_000_000)) {
        return None;
    }
    BitTimingFd::new(clock, phase("nom", 256, 128)?, phase("data", 32, 16)?).ok()
}

/// Closes a channel.
#[unsafe(no_mangle)]
pub extern "system" fn CAN_Uninitialize(channel: u16) -> u32 {
    let mut driver = lock(&DRIVER);
    driver.listen_only.remove(&channel);
    let removed = driver.open.remove(&channel);
    drop(driver);
    removed.map_or(INITIALIZE, |_| OK)
}

/// The state of a channel.
#[unsafe(no_mangle)]
pub extern "system" fn CAN_GetStatus(channel: u16) -> u32 {
    with(channel, |c| if c.port.is_bus_off() { BUS_OFF } else { OK })
}

fn read<const N: usize>(channel: u16, fd: bool, message: *mut Msg<N>) -> Result<SystemTime, u32> {
    let channel = find(channel)?;
    if channel.fd != fd || message.is_null() {
        return Err(ILLEGAL_OPERATION);
    }
    if channel.port.take_overrun() {
        return Err(RX_OVERRUN);
    }
    let mut announced = lock(&channel.announced);
    let received = match announced.take() {
        Some(received) => received,
        None => match channel.port.read() {
            Some(received) => {
                let class = |e: &ErrorFrame| e.class.contains(ErrorClass::PROTOCOL);
                if matches!(&received.frame, Frame::Error(e) if class(e)) {
                    *announced = Some(received);
                    return Err(ILLEGAL_DATA);
                }
                received
            }
            None if channel.port.is_bus_off() => return Err(BUS_OFF | RX_EMPTY),
            None => return Err(RX_EMPTY),
        },
    };
    let mut result = to_c(&received.frame, fd);
    if received.own {
        result.msgtype |= ECHO;
    }
    // SAFETY: not null, so the caller passes room for a message.
    unsafe { message.write(result) };
    Ok(received.time)
}

fn micros(time: SystemTime) -> u64 {
    let since = time.duration_since(*START).unwrap_or_default();
    u64::try_from(since.as_micros()).unwrap_or(u64::MAX)
}

/// Takes a received message from a classic channel.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn CAN_Read(
    channel: u16,
    message: *mut Msg<8>,
    time: *mut Timestamp,
) -> u32 {
    match read(channel, false, message) {
        Ok(at) => {
            let (millis, rest) = (micros(at) / 1000, micros(at) % 1000);
            #[allow(clippy::cast_possible_truncation)] // the upper half has its own field
            let result = Timestamp {
                millis: millis as u32,
                millis_overflow: (millis >> 32) as u16,
                micros: rest as u16,
            };
            if !time.is_null() {
                // SAFETY: not null, so the caller passes room for it.
                unsafe { time.write(result) };
            }
            OK
        }
        Err(status) => status,
    }
}

/// Takes a received message from a CAN FD channel.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn CAN_ReadFD(
    channel: u16,
    message: *mut Msg<64>,
    time: *mut u64,
) -> u32 {
    match read(channel, true, message) {
        Ok(at) => {
            if !time.is_null() {
                // SAFETY: not null, so the caller passes room for it.
                unsafe { time.write(micros(at)) };
            }
            OK
        }
        Err(status) => status,
    }
}

unsafe fn write<const N: usize>(channel: u16, fd: bool, message: *const Msg<N>) -> u32 {
    // SAFETY: the caller passes a message or null.
    let Some(message) = (unsafe { message.as_ref() }) else {
        return ILLEGAL_PARAMETER_VALUE;
    };
    let Some(frame) = from_c(message, fd) else {
        return ILLEGAL_DATA;
    };
    {
        let mut driver = lock(&DRIVER);
        if driver.listen_only.get(&channel) == Some(&true) {
            return ILLEGAL_OPERATION;
        }
        if driver.full > 0 {
            driver.full -= 1;
            return TX_FULL;
        }
    }
    with(channel, |c| {
        if c.fd != fd {
            return ILLEGAL_OPERATION;
        }
        match c.port.send(&frame) {
            Ok(()) => OK,
            Err(Refused::BusOff) => BUS_OFF,
            Err(Refused::Protocol | Refused::Offline) => ILLEGAL_DATA,
        }
    })
}

/// Sends a message on a classic channel.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn CAN_Write(channel: u16, message: *const Msg<8>) -> u32 {
    // SAFETY: passed on to the caller.
    unsafe { write(channel, false, message) }
}

/// Sends a message on a CAN FD channel.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn CAN_WriteFD(channel: u16, message: *const Msg<64>) -> u32 {
    // SAFETY: passed on to the caller.
    unsafe { write(channel, true, message) }
}

/// Reads a parameter.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn CAN_GetValue(
    channel: u16,
    parameter: u8,
    buffer: *mut c_void,
    size: u32,
) -> u32 {
    let text = match parameter {
        0x05 => Some("4, 9, 0, 0"),
        0x0E if ADAPTERS.contains(&channel) => Some("PCAN-USB FD"),
        0x29 if ADAPTERS.contains(&channel) => Some("3.4.2"),
        _ => None,
    };
    if let Some(text) = text {
        if buffer.is_null() || text.len() >= size as usize {
            return ILLEGAL_PARAMETER_VALUE;
        }
        // SAFETY: there is room for the text and the 0 after it.
        unsafe {
            std::ptr::copy_nonoverlapping(text.as_ptr(), buffer.cast(), text.len());
            buffer.cast::<u8>().add(text.len()).write(0);
        }
        return OK;
    }
    let value = match parameter {
        // The channel's condition: 1 is available, 2 is occupied. Kinds of adapters that
        // aren't connected are 0.
        0x0D => {
            if std::env::var_os("SIM_PCAN_CRASH").is_some() {
                std::process::abort();
            }
            let open = lock(&DRIVER).open.contains_key(&channel);
            Ok(if !ADAPTERS.contains(&channel) {
                0
            } else if open {
                2
            } else {
                1
            })
        }
        // The device ID can be read from closed channels too.
        0x01 if ADAPTERS.contains(&channel) => Ok(u32::from(channel - 0x50)),
        #[cfg(unix)]
        0x03 => find(channel).map(|c| u32::try_from(c.port.event().raw()).unwrap_or(0)),
        0x08 => {
            find(channel).map(|_| u32::from(lock(&DRIVER).listen_only.get(&channel) == Some(&true)))
        }
        0x1A => find(channel).map(|c| c.bitrate),
        0x1B => find(channel).map(|c| c.data_bitrate),
        _ if ADAPTERS.contains(&channel) => Err(ILLEGAL_PARAMETER_TYPE),
        _ => Err(ILLEGAL_HARDWARE),
    };
    match value {
        Ok(_) if buffer.is_null() || size < 4 => ILLEGAL_PARAMETER_VALUE,
        Ok(value) => {
            // SAFETY: there is room for it.
            unsafe { buffer.cast::<u32>().write_unaligned(value) };
            OK
        }
        Err(status) => status,
    }
}

/// Changes a parameter.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn CAN_SetValue(
    channel: u16,
    parameter: u8,
    buffer: *mut c_void,
    size: u32,
) -> u32 {
    if buffer.is_null() || size < 4 {
        return ILLEGAL_PARAMETER_VALUE;
    }
    #[cfg(windows)]
    if parameter == 0x03 {
        if (size as usize) < size_of::<isize>() {
            return ILLEGAL_PARAMETER_VALUE;
        }
        // SAFETY: there is a handle in the buffer.
        let event = unsafe { buffer.cast::<isize>().read_unaligned() };
        return with(channel, |c| {
            c.port.set_program_event(event);
            OK
        });
    }
    // SAFETY: there are at least four bytes.
    let on = unsafe { buffer.cast::<u32>().read_unaligned() } != 0;
    match parameter {
        0x08 if ADAPTERS.contains(&channel) => {
            lock(&DRIVER).listen_only.insert(channel, on);
            OK
        }
        0x2C => with(channel, |c| {
            c.port.set_echo(on);
            OK
        }),
        0x03 | 0x07 | 0x20 => with(channel, |_| OK),
        _ => ILLEGAL_PARAMETER_TYPE,
    }
}

/// The text of one error.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn CAN_GetErrorText(
    error: u32,
    _language: u16,
    buffer: *mut c_char,
) -> u32 {
    let text = match error {
        OK => c"No Error",
        BUS_OFF => c"The CAN controller is in bus-off state",
        RX_EMPTY => c"The receive queue is empty",
        RX_OVERRUN => c"The receive queue was read too late",
        TX_FULL => c"The transmit queue is full",
        ILLEGAL_HARDWARE => c"The hardware handle is invalid",
        ILLEGAL_DATA => c"Invalid data, function, or action",
        INITIALIZE => c"The channel is not initialized",
        _ => return ILLEGAL_PARAMETER_VALUE,
    };
    let bytes = text.to_bytes_with_nul();
    // SAFETY: the documentation asks for 256 bytes, which is more.
    unsafe { std::ptr::copy_nonoverlapping(bytes.as_ptr().cast(), buffer, bytes.len()) };
    OK
}

/// Puts the controller in bus-off, which is reported with a status message.
#[unsafe(no_mangle)]
pub extern "system" fn sim_bus_off(channel: u16) -> u32 {
    with(channel, |c| {
        c.port.inject(ErrorFrame::new(ErrorClass::BUS_OFF));
        c.port.set_bus_off(true);
        OK
    })
}

/// Makes the next `count` writes find the transmit queue full.
#[unsafe(no_mangle)]
pub extern "system" fn sim_tx_full(count: u32) {
    lock(&DRIVER).full = count;
}

/// Unplugs an adapter.
#[unsafe(no_mangle)]
pub extern "system" fn sim_unplug(channel: u16) {
    lock(&DRIVER).open.remove(&channel);
}

fn from_c<const N: usize>(message: &Msg<N>, fd: bool) -> Option<Frame> {
    let has = |flag| message.msgtype & flag != 0;
    let id = if has(EXTENDED) {
        id::extended(message.id)
    } else {
        id::standard(u16::try_from(message.id).ok()?)
    }
    .ok()?;
    if has(RTR) {
        return Some(RemoteFrame::new(id, message.len).ok()?.into());
    }
    let len = if fd {
        dlc_to_len(message.len)?
    } else {
        message.len.into()
    };
    let data = message.data.get(..len)?;
    if has(FD) {
        let frame = FdFrame::new(id, data).ok()?;
        return Some(frame.with_brs(has(BRS)).with_esi(has(ESI)).into());
    }
    Some(DataFrame::new(id, data).ok()?.into())
}

fn to_c<const N: usize>(frame: &Frame, fd: bool) -> Msg<N> {
    let mut result = Msg {
        id: 0,
        msgtype: 0,
        len: len_to_dlc(frame.len()).unwrap_or(0),
        data: [0; N],
    };
    result.data[..frame.len()].copy_from_slice(frame.data());
    if let Some(id) = frame.id() {
        result.id = id.as_raw();
        result.msgtype |= if id.is_extended() { EXTENDED } else { 0 };
    }
    match frame {
        Frame::Remote(f) => {
            result.msgtype |= RTR;
            result.len = f.dlc();
        }
        Frame::Fd(f) if fd => {
            result.msgtype |= FD;
            result.msgtype |= if f.brs() { BRS } else { 0 };
            result.msgtype |= if f.esi() { ESI } else { 0 };
        }
        Frame::Error(e) if e.class.contains(ErrorClass::BUS_OFF) => {
            result.msgtype = STATUS;
            result.len = 4;
            result.data[..4].copy_from_slice(&BUS_OFF.to_be_bytes());
        }
        Frame::Error(_) => {
            // A form error while receiving, with the counters at 1 and 0.
            result.msgtype = ERROR;
            result.id = 2;
            result.len = 4;
            result.data[..4].copy_from_slice(&[1, 0x18, 1, 0]);
        }
        _ => {}
    }
    result
}
