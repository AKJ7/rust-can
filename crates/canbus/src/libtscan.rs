//! TOSUN's `libTSCAN`, which the backends for CAN and for LIN share. A device has one
//! connection for all of its channels.
#![allow(unsafe_code)]

use std::collections::BTreeMap;
use std::env;
use std::ffi::{CStr, CString, c_char};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

use crate::vendor::lock;
use crate::{Error, ErrorKind, Result};

pub(crate) const OK: i32 = 0;
/// `tscan_connect` returns this if the device was connected already.
const ALREADY_CONNECTED: i32 = 5;
/// Receive sent frames too.
pub(crate) const READ_TX_RX: i32 = 1;

const ENV: &str = "RUST_CAN_TOSUN_LIBRARY";

/// `TLIBLIN`.
#[cfg_attr(not(feature = "tosun_lin"), allow(dead_code))]
#[repr(C, packed)]
#[derive(Clone, Copy, Default)]
pub(crate) struct Lin {
    pub(crate) channel: u8,
    pub(crate) error: u8,
    pub(crate) properties: u8,
    pub(crate) len: u8,
    pub(crate) id: u8,
    pub(crate) checksum: u8,
    pub(crate) status: u8,
    /// In microseconds.
    pub(crate) time: i64,
    pub(crate) data: [u8; 8],
}

/// `TLIBCANFD`, which holds classic frames too.
#[cfg(feature = "tosun")]
#[repr(C, packed)]
#[derive(Clone, Copy)]
pub(crate) struct Can {
    pub(crate) channel: u8,
    pub(crate) properties: u8,
    pub(crate) dlc: u8,
    pub(crate) fd_properties: u8,
    pub(crate) id: i32,
    /// In microseconds.
    pub(crate) time: u64,
    pub(crate) data: [u8; 64],
}

/// `TLIBCAN`: the same with eight bytes.
#[cfg(feature = "tosun")]
#[repr(C, packed)]
#[derive(Clone, Copy)]
pub(crate) struct ClassicCan {
    pub(crate) channel: u8,
    pub(crate) properties: u8,
    pub(crate) dlc: u8,
    pub(crate) reserved: u8,
    pub(crate) id: i32,
    pub(crate) time: i64,
    pub(crate) data: [u8; 8],
}

crate::vendor_library! {
    pub(crate) struct Api("TOSUN's libTSCAN") {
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
            #[cfg(feature = "tosun")]
            fn tscan_get_can_channel_count(handle: usize, count: *mut i32, fd: *mut bool) -> i32;
            #[cfg(feature = "tosun")]
            fn tscan_config_can_by_baudrate(
                handle: usize, channel: i32, kbaud: f64, termination: bool,
            ) -> i32;
            #[cfg(feature = "tosun")]
            fn tscan_config_canfd_by_baudrate(
                handle: usize, channel: i32, kbaud: f64, data_kbaud: f64, controller: i32, mode: i32,
                termination: bool,
            ) -> i32;
            #[cfg(feature = "tosun")]
            fn tscan_transmit_can_async(handle: usize, frame: *const ClassicCan) -> i32;
            #[cfg(feature = "tosun")]
            fn tscan_transmit_canfd_async(handle: usize, frame: *const Can) -> i32;
            #[cfg(feature = "tosun")]
            fn tsfifo_receive_canfd_msgs(
                handle: usize, buffer: *mut Can, count: *mut i32, channel: i32, own: i32,
            ) -> i32;
            #[cfg(feature = "tosun_lin")]
            fn tscan_get_lin_channel_count(handle: usize, count: *mut i32) -> i32;
            #[cfg(feature = "tosun_lin")]
            fn tslin_config_baudrate(
                handle: usize, channel: i32, kbaud: f64, protocol: i32,
            ) -> i32;
            #[cfg(feature = "tosun_lin")]
            fn tslin_transmit_lin_async(handle: usize, frame: *const Lin) -> i32;
            #[cfg(feature = "tosun_lin")]
            fn tsfifo_receive_lin_msgs(
                handle: usize, buffer: *mut Lin, count: *mut i32, channel: i32, own: i32,
            ) -> i32;
        }
        optional {
            #[cfg(feature = "tosun_lin")]
            fn tslin_set_node_functiontype(handle: usize, channel: i32, kind: u8) -> i32;
            // As some versions spell it.
            #[cfg(feature = "tosun_lin")]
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
    pub(crate) fn error(&self, kind: ErrorKind, doing: &str, code: i32) -> Error {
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

    pub(crate) fn checked(&self, kind: ErrorKind, doing: &str, code: i32) -> Result<()> {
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
            Err(e) => log::debug!("tosun: can't load {}: {e}", path.display()),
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
pub(crate) struct Device {
    pub(crate) api: &'static Api,
    key: Key,
    pub(crate) handle: usize,
    pub(crate) calls: Arc<Mutex<()>>,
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
    pub(crate) fn load(library: Option<&Path>) -> Result<&'static Api> {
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
    pub(crate) fn connect(api: &'static Api, serial: &str) -> Result<Self> {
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
}

/// `[SERIAL:]CHANNEL`. A serial number alone means its first channel.
pub(crate) fn parse_channel(text: &str) -> Result<(&str, i32)> {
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

/// The connected devices: what each is, and its serial number.
pub(crate) fn devices(api: &'static Api) -> Result<Vec<(String, String)>> {
    let mut count = 0;
    // SAFETY: there is room for the count.
    let code = unsafe { (api.tscan_scan_devices)(&raw mut count) };
    api.checked(ErrorKind::Operation, "can't look for devices", code)?;
    let mut devices = Vec::new();
    for index in 0..usize::try_from(count).unwrap_or(0) {
        let [mut manufacturer, mut product, mut serial] = [std::ptr::null(); 3];
        // SAFETY: there is room for the pointers, which are then null or C strings.
        unsafe {
            let code = (api.tscan_get_device_info)(
                index,
                &raw mut manufacturer,
                &raw mut product,
                &raw mut serial,
            );
            if code == OK {
                devices.push((text(product), text(serial)));
            }
        }
    }
    Ok(devices)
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
        #[cfg(feature = "tosun")]
        {
            assert_eq!(size_of::<ClassicCan>(), 24);
            assert_eq!(offset_of!(ClassicCan, id), 4);
            assert_eq!(offset_of!(ClassicCan, time), 8);
            assert_eq!(offset_of!(ClassicCan, data), 16);
            assert_eq!(size_of::<Can>(), 80);
            assert_eq!(offset_of!(Can, fd_properties), 3);
            assert_eq!(offset_of!(Can, id), 4);
            assert_eq!(offset_of!(Can, time), 8);
            assert_eq!(offset_of!(Can, data), 16);
        }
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
