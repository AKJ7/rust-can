//! Intrepid Control Systems' adapters (neoVI, `ValueCAN`, RAD), through their `icsneo40` library
//! or the open `libicsneo`, which has the same functions.
//!
//! `icsneo40.dll` comes with the adapter's driver for Windows. For Linux and macOS, there is
//! `libicsneolegacy`, which Intrepid's Python package has too.
//!
//! The interface name is `neovi`. The channel is a network of the adapter, by its name or
//! number: `HSCAN` (the default), `MSCAN`, `HSCAN2` to `HSCAN7`, `SWCAN`, `LSFTCAN`, `DWCAN_09`
//! and so on. Several, with commas between them, are received on one bus, which then can't
//! send. These options are read from [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `serial` | | the adapter's serial number, if there are several |
//! | `type_filter` | | only adapters of the type with this number |
//! | `use_system_timestamp` | false | the computer's times, not the adapter's |
//! | `override_library_name` | | the path of the library, as python-can calls it |
//! | `library` | | the same; else `RUST_CAN_NEOVI_LIBRARY` |
//!
//! - **Bitrates** stay as they are set in the adapter, if the configuration has none. An exact
//!   timing can't be set.
//! - **Listen-only mode** can't be set.
//!
//! Ported from python-can's `neovi` and the Python package `python_ics` that it uses, with
//! these differences:
//!
//! - python-can waits until a frame is sent if there is a timeout. Here, sending only hands it
//!   over, as with all other adapters.
//! - python-can's system times are not since 1970, and it reads "own messages" as true if the
//!   configuration doesn't say.
//! - python-can uses a lock file to keep programs from opening adapters at the same time, which
//!   Intrepid's server has a problem with. Here, only one bus of this program opens at a time.
#![allow(unsafe_code)]

use std::collections::VecDeque;
use std::ffi::{CStr, c_char, c_int, c_uint, c_ulong, c_void};
use std::path::PathBuf;
use std::ptr;
use std::sync::Mutex;
use std::time::Duration;

use crate::detect::{self, DetectOptions, Detected};
use crate::vendor::{Basics, Driver, DriverBus, Outgoing, RawFrame, Reading, flags, lock};
use crate::{
    Bus, BusConfig, Capabilities, Direction, Error, ErrorClass, ErrorFrame, ErrorKind, Frame,
    Message, Options, Result, Timestamp, TimestampSource,
};

/// The networks with CAN. Some have two names.
const NETWORKS: &[(&str, u16)] = &[
    ("HSCAN", 1),
    ("MSCAN", 2),
    ("SWCAN", 3),
    ("LSFTCAN", 4),
    ("HSCAN2", 42),
    ("HSCAN3", 44),
    ("HSCAN4", 61),
    ("HSCAN5", 62),
    ("SWCAN2", 68),
    ("HSCAN6", 96),
    ("HSCAN7", 97),
    ("LSFTCAN2", 99),
    ("DWCAN_01", 1),
    ("DWCAN_02", 42),
    ("DWCAN_03", 44),
    ("DWCAN_04", 61),
    ("DWCAN_05", 62),
    ("DWCAN_06", 96),
    ("DWCAN_07", 97),
    ("DWCAN_08", 2),
    ("DWCAN_09", 534),
    ("DWCAN_10", 535),
    ("DWCAN_11", 536),
    ("DWCAN_12", 537),
    ("DWCAN_13", 538),
    ("DWCAN_14", 539),
    ("DWCAN_15", 540),
    ("DWCAN_16", 541),
];

const GLOBAL_ERROR: u32 = 0x01;
const TX: u32 = 0x02;
const EXTENDED: u32 = 0x04;
const REMOTE: u32 = 0x08;
/// In the second field.
const ERROR_FRAME: u32 = 0x0002_0000;
/// In the third.
const ESI: u32 = 0x01;
const BRS: u32 = 0x10;

const PROTOCOL_CAN: u8 = 1;
const PROTOCOL_FD: u8 = 30;

/// How many messages `icsneoGetMessages` may write.
const BUFFER: usize = 20_000;
const MAX_DEVICES: usize = 255;
/// From 1970 to 2007, where the adapters' time starts, in seconds.
const EPOCH: f64 = 1_167_609_600.0;

/// `icsSpyMessage`.
#[repr(C)]
#[derive(Clone, Copy)]
struct SpyMessage {
    status: u32,
    status2: u32,
    time_hardware: [u32; 2],
    time_system: [u32; 2],
    time_hardware_id: u8,
    time_system_id: u8,
    network: u8,
    node: u8,
    protocol: u8,
    piece: u8,
    extra_data_enabled: u8,
    header_len: u8,
    data_len: u8,
    /// The upper eight bits of the network.
    network2: u8,
    description: i16,
    id: u32,
    data: [u8; 8],
    status3: u32,
    status4: u32,
    extra_data: *const u8,
    misc: u8,
    reserved: [u8; 3],
}

impl SpyMessage {
    const EMPTY: Self = Self {
        status: 0,
        status2: 0,
        time_hardware: [0; 2],
        time_system: [0; 2],
        time_hardware_id: 0,
        time_system_id: 0,
        network: 0,
        node: 0,
        protocol: 0,
        piece: 0,
        extra_data_enabled: 0,
        header_len: 0,
        data_len: 0,
        network2: 0,
        description: 0,
        id: 0,
        data: [0; 8],
        status3: 0,
        status4: 0,
        extra_data: ptr::null(),
        misc: 0,
        reserved: [0; 3],
    };
}

// SAFETY: the pointer is only followed right after the library set it, by who has the buffer.
unsafe impl Send for SpyMessage {}

/// `NeoDeviceEx`.
#[repr(C)]
#[derive(Clone, Copy)]
struct NeoDevice {
    kind: u32,
    handle: i32,
    clients: i32,
    serial: i32,
    max_clients: i32,
    firmware: [u32; 2],
    status: u32,
    options: u32,
    wifi_network: *mut c_void,
    wifi_interface: *mut c_void,
    is_ethernet: c_int,
    mac_address: [u8; 6],
    hardware_revision: u16,
    reserved: u16,
    ip_address: [u32; 4],
    port: u16,
    reserved2: u16,
    reserved3: u32,
}

impl NeoDevice {
    const EMPTY: Self = Self {
        kind: 0,
        handle: 0,
        clients: 0,
        serial: 0,
        max_clients: 0,
        firmware: [0; 2],
        status: 0,
        options: 0,
        wifi_network: ptr::null_mut(),
        wifi_interface: ptr::null_mut(),
        is_ethernet: 0,
        mac_address: [0; 6],
        hardware_revision: 0,
        reserved: 0,
        ip_address: [0; 4],
        port: 0,
        reserved2: 0,
        reserved3: 0,
    };

    /// As it is printed on the adapter: most have letters in it.
    fn serial(&self) -> String {
        const DIGITS: &[u8; 36] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ";
        // 0A0000 and ZZZZZZ, without them.
        let Some(mut rest @ 16_796_161..2_176_782_335) = u32::try_from(self.serial).ok() else {
            return self.serial.to_string();
        };
        let mut text = Vec::new();
        while rest > 0 {
            text.push(char::from(DIGITS[(rest % 36) as usize]));
            rest /= 36;
        }
        text.iter().rev().collect()
    }
}

crate::vendor_library! {
    struct Api("Intrepid's icsneo40") {
        env: "RUST_CAN_NEOVI_LIBRARY",
        names: ["icsneo40.dll", "libicsneolegacy.so", "libicsneolegacy.dylib"],
        locations: [],
        abi: "system",
        required {
            fn icsneoFindDevices(
                devices: *mut NeoDevice, count: *mut c_int, types: *const c_uint,
                type_count: c_uint, options: *const c_void, reserved: *mut c_uint,
            ) -> c_int;
            fn icsneoOpenDevice(
                device: *mut NeoDevice, handle: *mut *mut c_void, networks: *mut u8,
                read_config: c_int, flags: c_int, options: *const c_void, reserved: c_ulong,
            ) -> c_int;
            fn icsneoClosePort(handle: *mut c_void, errors: *mut c_int) -> c_int;
            fn icsneoFreeObject(handle: *mut c_void);
            fn icsneoGetMessages(
                handle: *mut c_void, messages: *mut SpyMessage, count: *mut c_int,
                errors: *mut c_int,
            ) -> c_int;
            fn icsneoTxMessages(
                handle: *mut c_void, messages: *mut SpyMessage, network: c_int, count: c_int,
            ) -> c_int;
            fn icsneoWaitForRxMessagesWithTimeOut(handle: *mut c_void, millis: c_uint) -> c_int;
            fn icsneoGetTimeStampForMsg(
                handle: *mut c_void, message: *mut SpyMessage, seconds: *mut f64,
            ) -> c_int;
            fn icsneoSetBitRate(handle: *mut c_void, bitrate: c_int, network: c_int) -> c_int;
            fn icsneoSetFDBitRate(handle: *mut c_void, bitrate: c_int, network: c_int) -> c_int;
            fn icsneoGetLastAPIError(handle: *mut c_void, error: *mut c_ulong) -> c_int;
            fn icsneoGetErrorInfo(
                error: c_int, short: *mut c_char, long: *mut c_char, short_size: *mut c_int,
                long_size: *mut c_int, severity: *mut c_int, restart: *mut c_int,
            ) -> c_int;
        }
    }
}

/// One at a time, as Intrepid's server has a problem with more.
static OPENING: Mutex<()> = Mutex::new(());

fn find(api: &Api, kind: Option<u32>) -> Result<Vec<NeoDevice>> {
    let mut devices = vec![NeoDevice::EMPTY; MAX_DEVICES];
    let mut count = c_int::try_from(MAX_DEVICES).unwrap_or(0);
    let types = kind.as_ref().map_or(ptr::null(), ptr::from_ref);
    // SAFETY: there is room for as many devices as it says, and at most one type.
    let done = unsafe {
        (api.icsneoFindDevices)(
            devices.as_mut_ptr(),
            &raw mut count,
            types,
            kind.is_some().into(),
            ptr::null(),
            ptr::null_mut(),
        )
    };
    if done == 0 {
        let message = "the library can't look for adapters";
        return Err(Error::new(ErrorKind::Initialization, message));
    }
    devices.truncate(usize::try_from(count).unwrap_or(0));
    Ok(devices)
}

struct Neovi {
    api: &'static Api,
    handle: *mut c_void,
    /// The numbers of the networks, with their names.
    networks: Vec<(u16, String)>,
    own_messages: bool,
    system_time: bool,
    queue: Mutex<Queue>,
}

// SAFETY: the library locks what a handle stands for by itself: python-can receives in one
// thread and sends in another too.
unsafe impl Send for Neovi {}
// SAFETY: as above. Only one thread at a time receives.
unsafe impl Sync for Neovi {}

struct Queue {
    buffer: Vec<SpyMessage>,
    /// Read, but not returned yet.
    messages: VecDeque<Message>,
}

fn parse_networks(text: &str) -> Result<Vec<(u16, String)>> {
    let text = match text.trim() {
        "" => "HSCAN",
        text => text,
    };
    let networks = text.split(',').map(str::trim).map(|network| {
        let name = network.to_ascii_uppercase();
        let known = NETWORKS.iter().find(|(n, _)| *n == name);
        let number = known.map(|(_, number)| *number);
        let number = number.or_else(|| network.parse().ok()).ok_or_else(|| {
            let message = format!("`{network}` is no network of Intrepid's adapters with CAN");
            Error::new(ErrorKind::InvalidInput, message)
        })?;
        Ok((number, network.to_owned()))
    });
    networks.collect()
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    let mut options = Options::new(config);
    let basics = Basics::new(config, &mut options)?;
    let serial = options.string("serial").filter(|s| !s.is_empty());
    let kind: Option<u32> = options.int("type_filter")?;
    let system_time = options.bool("use_system_timestamp")?.unwrap_or(false);
    let library = options.string("override_library_name").map(PathBuf::from);
    options.finish();
    basics.refuse("Intrepid's library", false, true, true)?;
    let networks = parse_networks(&config.channel)?;
    let rate = |bitrate: Option<u32>| {
        let rate = bitrate.map(c_int::try_from).transpose();
        rate.map_err(|_| Error::new(ErrorKind::InvalidInput, "the bitrate is too large"))
    };
    let bitrate = rate(config.nominal_bitrate())?;
    let data_bitrate = rate(basics.data_bitrate.filter(|_| basics.fd))?;

    let api = Api::load(basics.library.as_deref().or(library.as_deref()))?;
    let opening = lock(&OPENING);
    let mut found = find(api, kind)?.into_iter();
    let mut device = found
        .find(|d| {
            serial
                .as_ref()
                .is_none_or(|s| d.serial().eq_ignore_ascii_case(s))
        })
        .ok_or_else(|| {
            let which = serial.as_ref().map_or(String::new(), |s| format!(" {s}"));
            let message = format!("Intrepid's adapter{which} is not connected");
            Error::new(ErrorKind::Initialization, message)
        })?;
    let mut handle = ptr::null_mut();
    // SAFETY: there is room for the handle. Null and 0 stand for the usual.
    let opened = unsafe {
        (api.icsneoOpenDevice)(
            &raw mut device,
            &raw mut handle,
            ptr::null_mut(),
            1,
            0,
            ptr::null(),
            0,
        )
    };
    drop(opening);
    let description = format!("Intrepid adapter {}", device.serial());
    if opened == 0 || handle.is_null() {
        let message = format!("can't open the {description}: is another program using it?");
        return Err(Error::new(ErrorKind::Initialization, message));
    }

    let mut capabilities =
        Capabilities::OWN_MESSAGES | Capabilities::ERROR_FRAMES | Capabilities::CONFIGURE;
    capabilities.set(Capabilities::HARDWARE_TIMESTAMPS, !system_time);
    let names: Vec<&str> = networks.iter().map(|(_, name)| &**name).collect();
    let mut info = basics.info("neovi", names.join(","), capabilities);
    info.bitrate = config.nominal_bitrate();
    info.data_bitrate = basics.data_bitrate.filter(|_| basics.fd);
    info.device = Some(description);
    let driver = Neovi {
        api,
        handle,
        networks,
        own_messages: basics.own_messages,
        system_time,
        queue: Mutex::new(Queue {
            buffer: vec![SpyMessage::EMPTY; BUFFER],
            messages: VecDeque::new(),
        }),
    };
    for (network, _) in &driver.networks {
        let network = c_int::from(*network);
        for (rate, set) in [
            (bitrate, api.icsneoSetBitRate),
            (data_bitrate, api.icsneoSetFDBitRate),
        ] {
            let Some(rate) = rate else { continue };
            // SAFETY: the adapter is open.
            if unsafe { set(handle, rate, network) } == 0 {
                let doing = format!("can't set {rate} bit/s");
                return Err(driver.error(ErrorKind::Initialization, &doing));
            }
        }
    }
    Ok(Box::new(DriverBus::new(info, false, driver)))
}

impl Neovi {
    /// With the text of the library's last error.
    fn error(&self, kind: ErrorKind, doing: &str) -> Error {
        let mut code = 0;
        // SAFETY: the adapter is open, and there is room for the code.
        let known = unsafe { (self.api.icsneoGetLastAPIError)(self.handle, &raw mut code) };
        let Some(code) = i32::try_from(code).ok().filter(|_| known != 0) else {
            return Error::new(kind, doing.to_owned());
        };
        let (mut short, mut long) = ([0_u8; 256], [0_u8; 256]);
        // So that both end with a 0.
        let (mut short_size, mut long_size) = (255, 255);
        let (mut severity, mut restart) = (0, 0);
        // SAFETY: there is as much room as it says.
        unsafe {
            (self.api.icsneoGetErrorInfo)(
                code,
                short.as_mut_ptr().cast(),
                long.as_mut_ptr().cast(),
                &raw mut short_size,
                &raw mut long_size,
                &raw mut severity,
                &raw mut restart,
            );
        }
        let [short, long] = [&short, &long].map(|text| {
            let text = CStr::from_bytes_until_nul(text).unwrap_or_default();
            text.to_string_lossy().trim().to_owned()
        });
        let text = if long.is_empty() { short } else { long };
        Error::new(kind, format!("{doing}: {text}")).with_code(code.into())
    }

    /// `None` if it isn't for this bus.
    ///
    /// # Safety
    ///
    /// The message must be from the last call of `icsneoGetMessages`.
    unsafe fn message(&self, m: &mut SpyMessage) -> Result<Option<Message>> {
        let network = u16::from_le_bytes([m.network, m.network2]);
        let sent = m.status & TX != 0;
        // Of one that couldn't be sent.
        let failed = sent && m.status & GLOBAL_ERROR != 0;
        let name = self.networks.iter().find(|(number, _)| *number == network);
        let Some((_, name)) = name.filter(|_| !failed && (!sent || self.own_messages)) else {
            return Ok(None);
        };
        let fd = m.protocol == PROTOCOL_FD;
        let len = usize::from(m.data_len);
        let extra = m.extra_data_enabled != 0 && !m.extra_data.is_null();
        let frame: Frame = if m.status2 & ERROR_FRAME != 0 {
            ErrorFrame::new(ErrorClass::BUS_ERROR).into()
        } else {
            let data = if fd && extra {
                // SAFETY: the library has all bytes there, until it is asked for more.
                unsafe { std::slice::from_raw_parts(m.extra_data, len) }
            } else {
                &m.data
            };
            RawFrame {
                id: m.id,
                extended: m.status & EXTENDED != 0,
                remote: m.status & REMOTE != 0,
                fd,
                brs: m.status3 & BRS != 0,
                esi: m.status3 & ESI != 0,
                len,
                data,
            }
            .build()?
        };
        let mut seconds = 0.0;
        // SAFETY: the adapter is open, and there is room for the time.
        let known = !self.system_time
            && unsafe { (self.api.icsneoGetTimeStampForMsg)(self.handle, m, &raw mut seconds) }
                != 0;
        let time = if known {
            Timestamp::from_secs_f64(seconds + EPOCH, TimestampSource::Hardware)
        } else {
            Timestamp::now()
        };
        let direction = if sent { Direction::Tx } else { Direction::Rx };
        let message = Message::new(frame, time).with_direction(direction);
        Ok(Some(message.with_channel(name.as_str())))
    }
}

impl Driver for Neovi {
    fn write(&self, frame: &Outgoing) -> Result<bool> {
        let [(network, _)] = self.networks[..] else {
            let message = "a bus with several networks can't send; open one for that network";
            return Err(Error::new(ErrorKind::Unsupported, message));
        };
        let [low, high] = network.to_le_bytes();
        let long = frame.fd && frame.len > 8;
        let mut message = SpyMessage {
            status: flags(&[(frame.extended, EXTENDED), (frame.remote, REMOTE)]),
            status3: flags(&[(frame.brs, BRS), (frame.esi, ESI)]),
            network: low,
            network2: high,
            protocol: if frame.fd { PROTOCOL_FD } else { PROTOCOL_CAN },
            id: frame.id,
            data_len: frame.len,
            data: frame.classic_data(),
            extra_data_enabled: long.into(),
            extra_data: if long {
                frame.data.as_ptr()
            } else {
                ptr::null()
            },
            ..SpyMessage::EMPTY
        };
        // SAFETY: the adapter is open, and the message and its data live until it returns.
        let sent = unsafe {
            (self.api.icsneoTxMessages)(self.handle, &raw mut message, network.into(), 1)
        };
        // Which error means that the queue is full is not documented.
        if sent == 0 {
            return Err(self.error(ErrorKind::Operation, "can't send"));
        }
        Ok(true)
    }

    fn read(&self, wait: Duration) -> Result<Reading> {
        let mut queue = lock(&self.queue);
        let Queue { buffer, messages } = &mut *queue;
        if messages.is_empty() {
            let millis = c_uint::try_from(wait.as_micros().div_ceil(1000)).unwrap_or(c_uint::MAX);
            if millis > 0 {
                // Whatever it says, looking for messages tells more.
                // SAFETY: the adapter is open.
                unsafe { (self.api.icsneoWaitForRxMessagesWithTimeOut)(self.handle, millis) };
            }
            let mut count = c_int::try_from(buffer.len()).unwrap_or(0);
            let mut errors = 0;
            // SAFETY: there is room for as many messages as the library ever writes.
            let done = unsafe {
                (self.api.icsneoGetMessages)(
                    self.handle,
                    buffer.as_mut_ptr(),
                    &raw mut count,
                    &raw mut errors,
                )
            };
            if done == 0 {
                return Err(self.error(ErrorKind::Operation, "can't receive"));
            }
            if errors > 0 {
                log::warn!("neovi: the library reports {errors} errors");
            }
            let count = usize::try_from(count).unwrap_or(0).min(buffer.len());
            for message in &mut buffer[..count] {
                // SAFETY: they are from the call above.
                messages.extend(unsafe { self.message(message) }?);
            }
        }
        Ok(match messages.pop_front() {
            Some(message) => Reading::Message(message),
            // Perhaps only messages of other networks came.
            None if wait.is_zero() => Reading::Empty,
            None => Reading::Skip,
        })
    }
}

impl Drop for Neovi {
    fn drop(&mut self) {
        let mut errors = 0;
        // SAFETY: the handle is not used again.
        unsafe {
            (self.api.icsneoClosePort)(self.handle, &raw mut errors);
            (self.api.icsneoFreeObject)(self.handle);
        }
    }
}

/// The connected adapters, each with its first network.
pub(crate) fn detect(_: &DetectOptions) -> Result<Vec<Detected>> {
    let devices = find(Api::load(None)?, None)?;
    let detected = devices.iter().map(|device| {
        let serial = device.serial();
        let description = format!("Intrepid adapter {serial}, HSCAN");
        let config = BusConfig::new("neovi", "HSCAN").with_extra("serial", serial);
        Detected::new(config, description)
    });
    Ok(detected.collect())
}

/// The library.
pub(crate) fn check() -> Result<String> {
    Ok(detect::library(Api::load(None)?.library.path(), ""))
}

#[cfg(test)]
mod tests {
    #[cfg(target_pointer_width = "64")]
    use std::mem::offset_of;

    use super::*;

    /// As in Intrepid's Python package.
    #[cfg(target_pointer_width = "64")]
    #[test]
    fn layout() {
        assert_eq!(size_of::<SpyMessage>(), 72);
        assert_eq!(offset_of!(SpyMessage, network), 26);
        assert_eq!(offset_of!(SpyMessage, data_len), 32);
        assert_eq!(offset_of!(SpyMessage, id), 36);
        assert_eq!(offset_of!(SpyMessage, data), 40);
        assert_eq!(offset_of!(SpyMessage, status3), 48);
        assert_eq!(offset_of!(SpyMessage, extra_data), 56);
        assert_eq!(size_of::<NeoDevice>(), 96);
        assert_eq!(offset_of!(NeoDevice, serial), 12);
        assert_eq!(offset_of!(NeoDevice, wifi_network), 40);
        assert_eq!(offset_of!(NeoDevice, mac_address), 60);
        assert_eq!(offset_of!(NeoDevice, ip_address), 72);
        assert_eq!(offset_of!(NeoDevice, reserved3), 92);
    }

    #[test]
    fn serial_numbers() {
        let serial = |serial| {
            NeoDevice {
                serial,
                ..NeoDevice::EMPTY
            }
            .serial()
        };
        assert_eq!(serial(12345), "12345");
        assert_eq!(serial(16_796_160), "16796160");
        assert_eq!(serial(16_796_161), "A0001");
        assert_eq!(serial(604_661_760), "A00000");
    }

    #[test]
    fn networks() {
        let numbers = |text| -> Vec<u16> {
            let networks = parse_networks(text).unwrap().into_iter();
            networks.map(|(number, _)| number).collect()
        };
        assert_eq!(numbers(""), [1]);
        assert_eq!(numbers("hscan2, MSCAN,534"), [42, 2, 534]);
        assert!(parse_networks("LIN").is_err());
    }
}
