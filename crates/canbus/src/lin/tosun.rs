//! TOSUN's LIN adapters, through `libTSCAN`.
//!
//! The library comes with `TSMaster`, or in TOSUN's Python package `tscan.lib`. A slave can
//! only listen: no source that TOSUN publishes shows how one sets its response.
#![allow(unsafe_code)]

use std::collections::BTreeMap;
use std::env;
use std::ffi::{CStr, CString, c_char};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use super::{
    Checksum, Driver, LinBus, LinChannel, LinError, LinErrorKind, LinEvent, LinFrame, LinId,
    LinInfo, LinMessage, LinMode, Settings, padded, response,
};
use crate::clock::DeviceClock;
use crate::detect::{self, DetectOptions, Detected};
use crate::vendor::{Reading, lock, nothing_yet};
use crate::{BusConfig, Error, ErrorKind, Result, Timestamp};

const OK: i32 = 0;
/// `tscan_connect` returns this if the device was connected already.
const ALREADY_CONNECTED: i32 = 5;

const NODE_MASTER: u8 = 0;
const NODE_MONITOR: u8 = 2;
const PROTOCOL_13: i32 = 0;
const PROTOCOL_21: i32 = 2;
const PROPERTY_TX: u8 = 1;
/// Receive sent frames too.
const READ_TX_RX: i32 = 1;

const ENV: &str = "RUST_CAN_TOSUN_LIBRARY";

/// `TLIBLIN`.
#[repr(C, packed)]
#[derive(Clone, Copy, Default)]
struct Lin {
    channel: u8,
    error: u8,
    properties: u8,
    len: u8,
    id: u8,
    checksum: u8,
    status: u8,
    /// In microseconds.
    time: i64,
    data: [u8; 8],
}

crate::vendor_library! {
    struct Api("TOSUN's libTSCAN") {
        env: "RUST_CAN_TOSUN_LIBRARY",
        names: ["libTSCAN.dll", "libTSCANApiOnLinux.so"],
        locations: [],
        abi: "system",
        required {
            fn initialize_lib_tscan(fifo: bool, error_frames: bool, hardware_time: bool);
            fn tscan_get_error_description(code: i32, text: *mut *const c_char) -> i32;
            fn tscan_connect(serial: *const c_char, handle: *mut usize) -> i32;
            fn tscan_disconnect_by_handle(handle: usize) -> i32;
            fn tscan_scan_devices(count: *mut i32) -> i32;
            fn tscan_get_device_info(
                index: usize, manufacturer: *mut *const c_char, product: *mut *const c_char,
                serial: *mut *const c_char,
            ) -> i32;
            fn tscan_get_lin_channel_count(handle: usize, count: *mut i32) -> i32;
            fn tslin_config_baudrate(
                handle: usize, channel: i32, kbaud: f64, protocol: i32,
            ) -> i32;
            fn tslin_transmit_lin_async(handle: usize, frame: *const Lin) -> i32;
            fn tsfifo_receive_lin_msgs(
                handle: usize, buffer: *mut Lin, count: *mut i32, channel: i32, own: i32,
            ) -> i32;
        }
        optional {
            fn tslin_set_node_functiontype(handle: usize, channel: i32, kind: u8) -> i32;
            // As some versions spell it.
            fn tslin_set_node_funtiontype(handle: usize, channel: i32, kind: u8) -> i32;
        }
    }
}

/// The text at a pointer that the library gave; empty if it is null.
///
/// # Safety
///
/// Otherwise, it must be a C string.
unsafe fn text(pointer: *const c_char) -> String {
    if pointer.is_null() {
        return String::new();
    }
    // SAFETY: the caller says so.
    let text = unsafe { CStr::from_ptr(pointer) };
    text.to_string_lossy().trim().to_owned()
}

impl Api {
    fn error(&self, kind: ErrorKind, doing: &str, code: i32) -> Error {
        let mut pointer = std::ptr::null();
        // SAFETY: there is room for the pointer, which is then null or a C string.
        let why = unsafe {
            if (self.tscan_get_error_description)(code, &raw mut pointer) == OK {
                text(pointer)
            } else {
                String::new()
            }
        };
        let message = if why.is_empty() {
            format!("{doing}: error {code}")
        } else {
            format!("{doing}: {why}")
        };
        Error::new(kind, message).with_code(code.into())
    }

    fn checked(&self, kind: ErrorKind, doing: &str, code: i32) -> Result<()> {
        if code == OK {
            Ok(())
        } else {
            Err(self.error(kind, doing, code))
        }
    }
}

/// Loads the libraries that TOSUN's own loader loads first, if they are next to it.
#[cfg(unix)]
fn load_companions(library: &Path) {
    use libloading::os::unix::{Library, RTLD_GLOBAL, RTLD_NOW};
    let Some(directory) = library.parent() else {
        return;
    };
    for name in ["libTSH.so", "libTSDevBase.so"] {
        let path = directory.join(name);
        if !path.is_file() {
            continue;
        }
        // SAFETY: they are part of the library that the user asked for.
        match unsafe { Library::open(Some(&path), RTLD_NOW | RTLD_GLOBAL) } {
            // Never unloaded, as the library isn't either.
            Ok(library) => std::mem::forget(library),
            Err(e) => log::debug!("tosun_lin: can't load {}: {e}", path.display()),
        }
    }
}

#[cfg(windows)]
fn load_companions(_: &Path) {}

/// The connected devices, by library and serial number. Those of several channels share one
/// connection, and the last to close ends it.
static DEVICES: Mutex<BTreeMap<Key, Shared>> = Mutex::new(BTreeMap::new());

type Key = (PathBuf, String);

struct Shared {
    users: usize,
    handle: usize,
    /// Held for each call with the handle.
    calls: Arc<Mutex<()>>,
}

/// A use of a connected device.
struct Device {
    api: &'static Api,
    key: Key,
    handle: usize,
    calls: Arc<Mutex<()>>,
}

impl Drop for Device {
    fn drop(&mut self) {
        // Held to the end, so that nobody connects in between and is then disconnected.
        let mut devices = lock(&DEVICES);
        let Some(shared) = devices.get_mut(&self.key) else {
            return;
        };
        shared.users -= 1;
        if shared.users == 0 {
            devices.remove(&self.key);
            // SAFETY: the handle is not used again.
            unsafe { (self.api.tscan_disconnect_by_handle)(self.handle) };
        }
    }
}

impl Device {
    fn load(library: Option<&Path>) -> Result<&'static Api> {
        /// Those that are initialized, which is done once.
        static INITIALIZED: Mutex<Vec<PathBuf>> = Mutex::new(Vec::new());
        let chosen = library
            .map(Path::to_owned)
            .or_else(|| env::var_os(ENV).map(PathBuf::from));
        if let Some(path) = chosen {
            load_companions(&path);
        }
        let api = Api::load(library)?;
        let path = api.library.path().to_owned();
        let mut initialized = lock(&INITIALIZED);
        if !initialized.contains(&path) {
            // SAFETY: plain values.
            unsafe { (api.initialize_lib_tscan)(true, true, true) };
            initialized.push(path);
        }
        Ok(api)
    }

    /// Connects to the device with a serial number, or to the first.
    fn connect(api: &'static Api, serial: &str) -> Result<Self> {
        let key = (api.library.path().to_owned(), serial.to_owned());
        let mut devices = lock(&DEVICES);
        if let Some(shared) = devices.get_mut(&key) {
            shared.users += 1;
            return Ok(Self {
                api,
                key,
                handle: shared.handle,
                calls: Arc::clone(&shared.calls),
            });
        }
        let text = CString::new(serial)
            .map_err(|_| Error::new(ErrorKind::InvalidInput, "a serial number has no 0 bytes"))?;
        let mut handle = 0;
        // SAFETY: the serial number is a C string, and there is room for the handle.
        let code = unsafe { (api.tscan_connect)(text.as_ptr(), &raw mut handle) };
        if !matches!(code, OK | ALREADY_CONNECTED) || handle == 0 {
            let doing = match serial {
                "" => "can't connect to a TOSUN device".to_owned(),
                serial => format!("can't connect to the TOSUN device {serial}"),
            };
            return Err(api.error(ErrorKind::Initialization, &doing, code));
        }
        let calls = Arc::<Mutex<()>>::default();
        let shared = Shared {
            users: 1,
            handle,
            calls: Arc::clone(&calls),
        };
        devices.insert(key.clone(), shared);
        Ok(Self {
            api,
            key,
            handle,
            calls,
        })
    }

    /// `None` if it doesn't say.
    fn channels(&self) -> Option<i32> {
        let mut count = 0;
        let _calls = lock(&self.calls);
        // SAFETY: there is room for the count.
        let code = unsafe { (self.api.tscan_get_lin_channel_count)(self.handle, &raw mut count) };
        (code == OK).then_some(count)
    }
}

/// `[SERIAL:]CHANNEL`. A serial number alone means its first channel.
fn parse_channel(text: &str) -> Result<(&str, i32)> {
    let (serial, number) = match text.rsplit_once(':') {
        Some((serial, number)) => (serial, number),
        None if text.len() <= 2 => ("", text),
        None => (text, "0"),
    };
    let number = if number.is_empty() { "0" } else { number };
    match number.parse::<u8>() {
        Ok(number) => Ok((serial.trim(), number.into())),
        Err(_) => Err(Error::new(
            ErrorKind::InvalidInput,
            format!("`{text}` is not a TOSUN channel; use NUMBER or SERIAL:NUMBER"),
        )),
    }
}

struct TosunLin {
    device: Device,
    channel: i32,
    info: LinInfo,
    clock: Mutex<DeviceClock>,
}

pub(super) fn open(settings: &Settings) -> Result<Box<dyn LinBus>> {
    let info = &settings.info;
    let (serial, channel) = parse_channel(&info.channel)?;
    let api = Device::load(settings.library.as_deref())?;
    let set_node = api
        .tslin_set_node_functiontype
        .or(api.tslin_set_node_funtiontype)
        .ok_or_else(|| {
            let what = "this version of libTSCAN can't choose between master and slave";
            Error::new(ErrorKind::Unavailable, what)
        })?;
    let device = Device::connect(api, serial)?;
    if let Some(count) = device.channels().filter(|count| channel >= *count) {
        return Err(Error::new(
            ErrorKind::Initialization,
            format!("the TOSUN device has {count} LIN channels, and {channel} is not one of them"),
        ));
    }
    let kind = match info.mode {
        LinMode::Master => NODE_MASTER,
        LinMode::Slave => NODE_MONITOR,
    };
    let protocol = match info.checksum {
        Checksum::Classic => PROTOCOL_13,
        Checksum::Enhanced => PROTOCOL_21,
    };
    {
        let _calls = lock(&device.calls);
        let failed = ErrorKind::Initialization;
        // In the order of TOSUN's example.
        // SAFETY: plain numbers.
        let code = unsafe { set_node(device.handle, channel, kind) };
        api.checked(failed, "can't choose between master and slave", code)?;
        let kbaud = f64::from(info.baudrate) / 1000.0;
        // SAFETY: plain numbers.
        let code = unsafe { (api.tslin_config_baudrate)(device.handle, channel, kbaud, protocol) };
        api.checked(failed, "can't set the baud rate", code)?;
    }
    let driver = TosunLin {
        device,
        channel,
        info: info.clone(),
        clock: Mutex::new(DeviceClock::new(1000, u64::MAX)),
    };
    Ok(Box::new(LinChannel::new(settings, driver)))
}

impl TosunLin {
    fn transmit(&self, id: LinId, properties: u8, len: u8, data: [u8; 8]) -> Result<()> {
        let frame = Lin {
            channel: self.channel.to_le_bytes()[0],
            properties,
            len,
            id: id.as_raw(),
            data,
            ..Lin::default()
        };
        let _calls = lock(&self.device.calls);
        let api = self.device.api;
        // SAFETY: the device is connected, and the frame is only read.
        let code = unsafe { (api.tslin_transmit_lin_async)(self.device.handle, &raw const frame) };
        api.checked(ErrorKind::Operation, "can't send", code)
    }
}

impl Driver for TosunLin {
    const CHECKSUM_PER_FRAME: bool = false;

    fn publish(&self, frame: &LinFrame) -> Result<()> {
        let (data, len) = padded(frame);
        self.transmit(frame.id(), PROPERTY_TX, len, data)
    }

    fn send_header(&self, id: LinId, len: Option<u8>) -> Result<()> {
        // It needs a length.
        self.transmit(id, 0, len.unwrap_or(8), [0; 8])
    }

    fn set_response(&self, _: &LinFrame) -> Result<()> {
        Err(Error::new(
            ErrorKind::Unsupported,
            "a TOSUN slave only listens: TOSUN doesn't document how it sets a response",
        ))
    }

    fn read(&self, wait: Duration) -> Result<Reading<LinMessage>> {
        let mut frame = Lin::default();
        let mut count = 1;
        let api = self.device.api;
        let code = {
            let _calls = lock(&self.device.calls);
            // SAFETY: the device is connected, and there is room for one frame, as `count`
            // says.
            unsafe {
                (api.tsfifo_receive_lin_msgs)(
                    self.device.handle,
                    &raw mut frame,
                    &raw mut count,
                    self.channel,
                    READ_TX_RX,
                )
            }
        };
        api.checked(ErrorKind::Operation, "can't receive", code)?;
        if count < 1 {
            return Ok(nothing_yet(wait));
        }
        let time = u64::try_from(frame.time).unwrap_or(0);
        let time = lock(&self.clock).time(time, Timestamp::now());
        let own = frame.properties & PROPERTY_TX != 0;
        let event = event(&frame, self.info.checksum);
        Ok(Reading::Message(super::message(
            &self.info, event, time, own,
        )))
    }
}

fn event(frame: &Lin, checksum: Checksum) -> LinEvent {
    let id = LinId::from_low_bits(frame.id);
    let data = &frame.data[..usize::from(frame.len).min(8)];
    if frame.error != 0 {
        // There is no list of the codes.
        let kind = LinErrorKind::Other(Some(frame.error.into()));
        return LinError::new(kind).with_id(id).with_data(data).into();
    }
    response(id, data, checksum)
}

/// The LIN channels of the connected devices. This connects to each for a moment.
pub(crate) fn detect(_: &DetectOptions) -> Result<Vec<Detected>> {
    let api = Device::load(None)?;
    let mut count = 0;
    // SAFETY: there is room for the count.
    let code = unsafe { (api.tscan_scan_devices)(&raw mut count) };
    api.checked(ErrorKind::Operation, "can't look for devices", code)?;
    let mut detected = Vec::new();
    for index in 0..usize::try_from(count).unwrap_or(0) {
        let [mut manufacturer, mut product, mut serial] = [std::ptr::null(); 3];
        // SAFETY: there is room for the pointers, which are then null or C strings.
        let (product, serial) = unsafe {
            let code = (api.tscan_get_device_info)(
                index,
                &raw mut manufacturer,
                &raw mut product,
                &raw mut serial,
            );
            if code != OK {
                continue;
            }
            (text(product), text(serial))
        };
        let channels = match Device::connect(api, &serial) {
            Ok(device) => device.channels().unwrap_or(0),
            Err(e) => {
                log::debug!("tosun_lin: {e}");
                0
            }
        };
        for channel in 0..channels {
            detected.push(Detected::new(
                BusConfig::new("tosun_lin", format!("{serial}:{channel}")),
                format!("TOSUN {product} {serial}, LIN {}", channel + 1),
            ));
        }
    }
    Ok(detected)
}

/// The library.
pub(crate) fn check() -> Result<String> {
    Ok(detect::library(Device::load(None)?.library.path(), ""))
}

#[cfg(test)]
mod tests {
    use std::mem::offset_of;

    use super::*;

    /// As in TOSUN's `TSStructure.py`.
    #[test]
    fn layout() {
        assert_eq!(size_of::<Lin>(), 23);
        assert_eq!(offset_of!(Lin, time), 7);
        assert_eq!(offset_of!(Lin, data), 15);
    }

    #[test]
    fn channels() {
        assert_eq!(parse_channel("").unwrap(), ("", 0));
        assert_eq!(parse_channel("1").unwrap(), ("", 1));
        assert_eq!(parse_channel("A1B2C3").unwrap(), ("A1B2C3", 0));
        assert_eq!(parse_channel("A1B2C3:3").unwrap(), ("A1B2C3", 3));
        assert!(parse_channel("A1B2C3:x").is_err());
    }
}
