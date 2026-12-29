//! SYS TEC electronic's USB-CANmodul adapters, through `usbcan64.dll` or `usbcan32.dll`.
//!
//! The library is for Windows and comes with the adapter's driver. On Linux, the driver makes
//! network interfaces; use `socketcan`.
//!
//! The interface name is `systec`, and the channel is that of the module: `0` (the default) or
//! `1`. These options are read from [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `device_number` | 255 | which module, by the number that is set in it; 255 for any |
//! | `listen_only` | false | acknowledge nothing; `state` = `passive` is the same |
//! | `rx_buffer_entries` | 4096 | how many frames the library keeps for the program |
//! | `tx_buffer_entries` | 4096 | and how many for the adapter |
//! | `library` | | the path of the library; else `RUST_CAN_SYSTEC_LIBRARY` |
//!
//! - **Bitrates** are 10, 20, 50, 100, 125, 250, 500 (the default), 800 and 1000 kbit/s. An
//!   exact timing is for a clock of 8 MHz.
//! - **Times** have a resolution of 1 ms.
//! - **Setting the state** to active resets the controller, as after bus-off.
//!
//! Ported from python-can's `systec`, with these differences:
//!
//! - Buses for both channels of a module share it. In python-can, the second one can't open.
//! - python-can gives a single filter to the adapter, but in another format than the adapter's.
//!   Here, all filters work in this library.
//! - python-can's timeout of sending is also one for the adapter, which then drops frames for a
//!   while. Here, it is only how long to wait for room in the queue.
#![allow(unsafe_code)]

use std::collections::BTreeMap;
use std::ffi::c_void;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use crate::clock::DeviceClock;
use crate::detect::{self, DetectOptions, Detected};
use crate::vendor::{
    Basics, Driver, DriverBus, Outgoing, RawFrame, Reading, classic_timing, flags, listed, lock,
    nothing_yet,
};
use crate::{
    Bus, BusConfig, BusState, Capabilities, Direction, Error, ErrorKind, Message, Options, Result,
    Timestamp, Timing,
};

/// The registers BTR0 and BTR1 for bitrates.
const BITRATES: &[(u32, u16)] = &[
    (1_000_000, 0x0014),
    (800_000, 0x0016),
    (500_000, 0x001C),
    (250_000, 0x011C),
    (125_000, 0x031C),
    (100_000, 0x432F),
    (50_000, 0x472F),
    (20_000, 0x532F),
    (10_000, 0x672F),
];
const CLOCK: u32 = 8_000_000;

const ANY_MODULE: u8 = 255;
const MODE_LISTEN_ONLY: u8 = 1;
const MODE_ECHO: u8 = 2;
/// For the oldest modules; the others don't care.
const OUTPUT_CONTROL: u8 = 0x1A;
const BUFFER_ENTRIES: u16 = 4096;

const ECHO: u8 = 0x20;
const REMOTE: u8 = 0x40;
const EXTENDED: u8 = 0x80;

const OK: u8 = 0;
const ILLEGAL_HANDLE: u8 = 0x06;
const TRANSMIT_FULL: u8 = 0x0B;
const DISCONNECTED: u8 = 0x0E;
/// From here on, the call was successful.
const WARNINGS: u8 = 0x80;
const NO_DATA: u8 = 0x80;
const SYSTEM_OVERRUN: u8 = 0x81;
const LIBRARY_OVERRUN: u8 = 0x82;
const FIRMWARE_OVERRUN: u8 = 0x86;
const TRANSMIT_LIMIT: u8 = 0x91;

const STATUS_LIGHT: u16 = 0x04;
const STATUS_HEAVY: u16 = 0x08;
const STATUS_BUS_OFF: u16 = 0x10;

const RESET_ALL: u32 = 0;
/// All bits are parts to leave alone. These are the ones for frames to send, and their
/// counter.
const RESET_ONLY_TRANSMIT: u32 = 0xFFFF & !(0x04 | 0x10 | 0x20 | 0x40 | 0x80);

/// `tCanMsgStruct`.
#[repr(C, packed)]
#[derive(Clone, Copy, Default)]
struct RawMessage {
    id: u32,
    format: u8,
    len: u8,
    data: [u8; 8],
    /// In milliseconds.
    time: u32,
}

/// `tUcanInitCanParam`.
#[repr(C, packed)]
#[derive(Clone, Copy)]
struct InitCan {
    size: u32,
    mode: u8,
    btr0: u8,
    btr1: u8,
    output_control: u8,
    acceptance_mask: u32,
    acceptance_code: u32,
    /// 0 is to use the registers.
    baudrate: u32,
    receive_entries: u16,
    transmit_entries: u16,
}

/// `tUcanHardwareInfoEx`.
#[repr(C, packed)]
#[derive(Clone, Copy, Default)]
struct HardwareInfo {
    size: u32,
    handle: u8,
    number: u8,
    serial: u32,
    firmware: u32,
    product: u32,
    unique_id: [u32; 4],
    flags: u32,
}

/// `tStatusStruct`.
#[repr(C, packed)]
#[derive(Clone, Copy, Default)]
struct Status {
    can: u16,
    usb: u16,
}

type FoundFn =
    unsafe extern "system" fn(u32, i32, *const HardwareInfo, *const c_void, *mut Vec<HardwareInfo>);

crate::vendor_library! {
    struct Api("SYS TEC's USB-CAN") {
        env: "RUST_CAN_SYSTEC_LIBRARY",
        // One is for 64-bit programs and one for 32-bit ones.
        names: ["usbcan64.dll", "usbcan32.dll"],
        locations: [],
        abi: "system",
        required {
            fn UcanEnumerateHardware(
                found: FoundFn, argument: *mut Vec<HardwareInfo>, also_used: i32,
                first_number: u8, last_number: u8, first_serial: u32, last_serial: u32,
                first_product: u32, last_product: u32,
            ) -> u32;
            // The function would be called for events, and can be null.
            fn UcanInitHardwareEx(
                handle: *mut u8, number: u8, event: *const c_void, argument: *mut c_void,
            ) -> u8;
            fn UcanGetHardwareInfoEx2(
                handle: u8, info: *mut HardwareInfo, channel0: *mut c_void, channel1: *mut c_void,
            ) -> u8;
            fn UcanInitCanEx2(handle: u8, channel: u8, parameters: *const InitCan) -> u8;
            fn UcanReadCanMsgEx(
                handle: u8, channel: *mut u8, messages: *mut RawMessage, count: *mut u32,
            ) -> u8;
            fn UcanWriteCanMsgEx(
                handle: u8, channel: u8, messages: *const RawMessage, count: *mut u32,
            ) -> u8;
            fn UcanGetStatusEx(handle: u8, channel: u8, status: *mut Status) -> u8;
            fn UcanResetCanEx(handle: u8, channel: u8, flags: u32) -> u8;
            fn UcanDeinitCanEx(handle: u8, channel: u8) -> u8;
            fn UcanDeinitHardware(handle: u8) -> u8;
        }
    }
}

fn failed(kind: ErrorKind, doing: &str, code: u8) -> Error {
    let why = match code {
        0x01 => "the library is out of resources",
        0x02 => "too many modules are open",
        0x03 => "another program is using the module",
        0x04 => "the versions of the driver and the library don't match",
        0x05 | 0x0F => "no such module is connected",
        ILLEGAL_HANDLE => "the module is not open",
        0x07 => "invalid parameter",
        0x08 => "the module is busy",
        0x09 => "the module doesn't answer",
        0x0A => "talking to the driver failed",
        TRANSMIT_FULL => "the transmit queue is full",
        0x0C => "too many programs are using the library",
        0x0D => "the CAN channel is not initialized",
        DISCONNECTED => "the module was disconnected",
        0x10 => "the module has no such channel",
        0x12 => "the module can't do this",
        0x47 => "the module can't do this bitrate",
        0x48 => "the CAN controller is not initialized",
        0x49 => "the CAN controller is in use",
        0x40..WARNINGS => "the module's firmware reports an error",
        _ => "unknown error",
    };
    Error::new(kind, format!("{doing}: {why}")).with_code(code.into())
}

/// Warnings are for the log.
fn checked(kind: ErrorKind, doing: &str, code: u8) -> Result<()> {
    if code >= WARNINGS {
        log::warn!("systec: {doing}: warning {code:#x}");
    }
    match code {
        OK | WARNINGS.. => Ok(()),
        ILLEGAL_HANDLE | DISCONNECTED if kind == ErrorKind::Operation => {
            Err(failed(ErrorKind::Closed, doing, code))
        }
        code => Err(failed(kind, doing, code)),
    }
}

impl HardwareInfo {
    fn new() -> Self {
        Self {
            size: size_u32::<Self>(),
            ..Self::default()
        }
    }

    fn name(&self) -> &'static str {
        match self.product & 0xFFFF {
            0x1100 => "GW-001",
            0x1102 => "GW-002",
            0x1103 => "Multiport CAN-to-USB G3",
            0x1104 => "USB-CANmodul1 G3",
            0x1105 => "USB-CANmodul2 G3",
            0x1107 => "USB-CANmodul8 G3",
            0x1109 => "USB-CANmodul16 G3",
            0x1121 => "USB-CANmodul2 G4",
            0x1122 => "USB-CANmodul1 G4",
            _ => "USB-CANmodul",
        }
    }

    fn channels(&self) -> u8 {
        let product = self.product & 0xFFFF;
        if product >= 0x1103 && product & 1 != 0 {
            2
        } else {
            1
        }
    }

    fn describe(&self) -> String {
        format!("SYS TEC {}, S/N {}", self.name(), { self.serial })
    }
}

fn size_u32<T>() -> u32 {
    u32::try_from(size_of::<T>()).unwrap_or(0)
}

type Key = (PathBuf, u8);

/// The open modules, by library and the number in the configuration. The buses on their
/// channels share them, and the last to close closes the module.
static OPEN: Mutex<BTreeMap<Key, Shared>> = Mutex::new(BTreeMap::new());

struct Shared {
    users: usize,
    handle: u8,
    /// Held for each call with the handle.
    calls: Arc<Mutex<()>>,
}

/// A use of an open module.
struct Module {
    api: &'static Api,
    key: Key,
    handle: u8,
    calls: Arc<Mutex<()>>,
}

impl Module {
    fn open(api: &'static Api, number: u8) -> Result<Self> {
        let key = (api.library.path().to_owned(), number);
        let mut open = lock(&OPEN);
        if !open.contains_key(&key) {
            let mut handle = 0;
            let null = std::ptr::null_mut();
            // SAFETY: there is room for the handle, and without a function, it calls none.
            let code = unsafe { (api.UcanInitHardwareEx)(&raw mut handle, number, null, null) };
            let doing = match number {
                ANY_MODULE => "can't open a USB-CANmodul".to_owned(),
                number => format!("can't open the USB-CANmodul with the number {number}"),
            };
            checked(ErrorKind::Initialization, &doing, code)?;
            let shared = Shared {
                users: 0,
                handle,
                calls: Arc::default(),
            };
            open.insert(key.clone(), shared);
        }
        let shared = open.get_mut(&key).expect("it is open");
        shared.users += 1;
        Ok(Self {
            api,
            key,
            handle: shared.handle,
            calls: Arc::clone(&shared.calls),
        })
    }
}

impl Drop for Module {
    fn drop(&mut self) {
        // Held to the end, so that nobody opens it in between.
        let mut open = lock(&OPEN);
        let Some(shared) = open.get_mut(&self.key) else {
            return;
        };
        shared.users -= 1;
        if shared.users == 0 {
            open.remove(&self.key);
            // SAFETY: the handle is not used again.
            unsafe { (self.api.UcanDeinitHardware)(self.handle) };
        }
    }
}

struct Systec {
    module: Module,
    channel: u8,
    clock: Mutex<DeviceClock>,
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    let mut options = Options::new(config);
    let mut basics = Basics::new(config, &mut options)?;
    let number: u8 = options.int("device_number")?.unwrap_or(ANY_MODULE);
    let receive_entries = options.int("rx_buffer_entries")?.unwrap_or(BUFFER_ENTRIES);
    let transmit_entries = options.int("tx_buffer_entries")?.unwrap_or(BUFFER_ENTRIES);
    options.finish();
    basics.refuse("a USB-CANmodul", true, false, false)?;
    let text = match config.channel.trim() {
        "" => "0",
        channel => channel,
    };
    let channel = text.parse().ok().filter(|c| *c <= 1).ok_or_else(|| {
        let message = format!("`{text}` is not a channel of a USB-CANmodul; use 0 or 1");
        Error::new(ErrorKind::InvalidInput, message)
    })?;
    let [btr0, btr1] = if let Some(Timing::Classic(t)) = &basics.timing {
        let t = classic_timing(Some(t), basics.bitrate, CLOCK)?;
        basics.bitrate = t.bitrate();
        [t.btr0(), t.btr1()]
    } else {
        listed(BITRATES, basics.bitrate)?.to_be_bytes()
    };

    let api = Api::load(basics.library.as_deref())?;
    let module = Module::open(api, number)?;
    let parameters = InitCan {
        size: size_u32::<InitCan>(),
        mode: flags(&[
            (basics.listen_only, MODE_LISTEN_ONLY),
            (basics.own_messages, MODE_ECHO),
        ]),
        btr0,
        btr1,
        output_control: OUTPUT_CONTROL,
        // Everything.
        acceptance_mask: u32::MAX,
        acceptance_code: 0,
        baudrate: 0,
        receive_entries,
        transmit_entries,
    };
    let mut hardware = HardwareInfo::new();
    {
        let _calls = lock(&module.calls);
        // SAFETY: the module is open, and the parameters are only read.
        let code = unsafe { (api.UcanInitCanEx2)(module.handle, channel, &raw const parameters) };
        let doing = format!("can't open channel {channel}");
        checked(ErrorKind::Initialization, &doing, code)?;
        let null = std::ptr::null_mut();
        // SAFETY: there is room for what the size says, and the rest isn't wanted.
        unsafe {
            (api.UcanGetHardwareInfoEx2)(module.handle, &raw mut hardware, null, null);
        }
    }

    let capabilities = Capabilities::HARDWARE_TIMESTAMPS
        | Capabilities::LISTEN_ONLY
        | Capabilities::OWN_MESSAGES
        | Capabilities::CONFIGURE;
    let mut info = basics.info("systec", text, capabilities);
    info.device = Some(hardware.describe());
    let version = hardware.firmware;
    let (major, minor) = (version & 0xFF, version >> 8 & 0xFF);
    info.firmware = Some(format!("{major}.{minor}.{}", version >> 16));
    let driver = Systec {
        module,
        channel,
        clock: Mutex::new(DeviceClock::new(1_000_000, 1 << 32)),
    };
    Ok(Box::new(DriverBus::new(info, basics.listen_only, driver)))
}

impl Systec {
    fn reset(&self, flags: u32) -> Result<()> {
        let Module { api, handle, .. } = self.module;
        let _calls = lock(&self.module.calls);
        // SAFETY: the channel is open.
        let code = unsafe { (api.UcanResetCanEx)(handle, self.channel, flags) };
        checked(ErrorKind::Operation, "can't reset the channel", code)
    }
}

impl Driver for Systec {
    const TELLS_LOSSES: bool = true;

    fn write(&self, frame: &Outgoing) -> Result<bool> {
        let message = RawMessage {
            id: frame.id,
            format: flags(&[(frame.extended, EXTENDED), (frame.remote, REMOTE)]),
            len: frame.len,
            data: frame.classic_data(),
            time: 0,
        };
        let mut count = 1;
        let Module { api, handle, .. } = self.module;
        let code = {
            let _calls = lock(&self.module.calls);
            // SAFETY: the channel is open, and there is the one message.
            unsafe {
                (api.UcanWriteCanMsgEx)(handle, self.channel, &raw const message, &raw mut count)
            }
        };
        if matches!(code, TRANSMIT_FULL | TRANSMIT_LIMIT) {
            return Ok(false);
        }
        checked(ErrorKind::Operation, "can't send", code)?;
        Ok(true)
    }

    fn read(&self, wait: Duration) -> Result<Reading> {
        let mut m = RawMessage::default();
        let (mut channel, mut count) = (self.channel, 1);
        let Module { api, handle, .. } = self.module;
        let code = {
            let _calls = lock(&self.module.calls);
            // SAFETY: the channel is open, and there is room for one message.
            unsafe { (api.UcanReadCanMsgEx)(handle, &raw mut channel, &raw mut m, &raw mut count) }
        };
        if code == NO_DATA {
            return Ok(nothing_yet(wait));
        }
        let lost = matches!(code, SYSTEM_OVERRUN | LIBRARY_OVERRUN | FIRMWARE_OVERRUN);
        if !lost {
            checked(ErrorKind::Operation, "can't receive", code)?;
        }
        let frame = RawFrame {
            id: m.id,
            extended: m.format & EXTENDED != 0,
            remote: m.format & REMOTE != 0,
            fd: false,
            brs: false,
            esi: false,
            len: m.len.into(),
            data: &{ m.data },
        };
        let time = lock(&self.clock).time(u64::from(m.time), Timestamp::now());
        let direction = if m.format & ECHO != 0 {
            Direction::Tx
        } else {
            Direction::Rx
        };
        let message = Message::new(frame.build()?, time).with_direction(direction);
        Ok(if lost {
            Reading::AfterLoss(message)
        } else {
            Reading::Message(message)
        })
    }

    fn state(&self) -> Result<BusState> {
        let mut status = Status::default();
        let Module { api, handle, .. } = self.module;
        let _calls = lock(&self.module.calls);
        // SAFETY: the channel is open, and there is room for the status.
        let code = unsafe { (api.UcanGetStatusEx)(handle, self.channel, &raw mut status) };
        checked(ErrorKind::Operation, "can't read the status", code)?;
        let has = |bit| status.can & bit != 0;
        Ok(if has(STATUS_BUS_OFF) {
            BusState::BusOff
        } else if has(STATUS_HEAVY) {
            BusState::Passive
        } else if has(STATUS_LIGHT) {
            BusState::Warning
        } else {
            BusState::Active
        })
    }

    fn set_state(&self, state: BusState) -> Result<()> {
        if state != BusState::Active {
            let message = "an open USB-CANmodul can only be made active";
            return Err(Error::new(ErrorKind::Unsupported, message));
        }
        self.reset(RESET_ALL)
    }

    fn flush(&self) -> Result<()> {
        self.reset(RESET_ONLY_TRANSMIT)
    }
}

impl Drop for Systec {
    fn drop(&mut self) {
        let _calls = lock(&self.module.calls);
        // SAFETY: the channel is not used again. The module closes after this.
        unsafe { (self.module.api.UcanDeinitCanEx)(self.module.handle, self.channel) };
    }
}

unsafe extern "system" fn found(
    _index: u32,
    _used: i32,
    info: *const HardwareInfo,
    _init: *const c_void,
    all: *mut Vec<HardwareInfo>,
) {
    if info.is_null() || all.is_null() {
        return;
    }
    // SAFETY: the library passes the module it found, and the list that `detect` gave it.
    unsafe { (*all).push(info.read_unaligned()) };
}

/// The channels of the modules that no program uses.
pub(crate) fn detect(_: &DetectOptions) -> Result<Vec<Detected>> {
    let api = Api::load(None)?;
    let mut all: Vec<HardwareInfo> = Vec::new();
    // SAFETY: the list lives until it returns, and it only calls the function before.
    unsafe {
        (api.UcanEnumerateHardware)(found, &raw mut all, 0, 0, u8::MAX, 0, u32::MAX, 0, u32::MAX);
    }
    let channels = all
        .iter()
        .flat_map(|hardware| (0..hardware.channels()).map(move |channel| (hardware, channel)));
    let detected = channels.map(|(hardware, channel)| {
        let config = BusConfig::new("systec", channel.to_string())
            .with_extra("device_number", i64::from(hardware.number));
        Detected::new(
            config,
            format!("{}, channel {channel}", hardware.describe()),
        )
    });
    Ok(detected.collect())
}

/// The library.
pub(crate) fn check() -> Result<String> {
    Ok(detect::library(Api::load(None)?.library.path(), ""))
}

#[cfg(test)]
mod tests {
    use std::mem::offset_of;

    use super::*;
    use crate::BitTiming;

    /// As python-can declares them, without padding.
    #[test]
    fn layout() {
        assert_eq!(size_of::<RawMessage>(), 18);
        assert_eq!(offset_of!(RawMessage, data), 6);
        assert_eq!(offset_of!(RawMessage, time), 14);
        assert_eq!(size_of::<InitCan>(), 24);
        assert_eq!(offset_of!(InitCan, acceptance_mask), 8);
        assert_eq!(offset_of!(InitCan, receive_entries), 20);
        assert_eq!(size_of::<HardwareInfo>(), 38);
        assert_eq!(offset_of!(HardwareInfo, serial), 6);
        assert_eq!(offset_of!(HardwareInfo, product), 14);
        assert_eq!(size_of::<Status>(), 4);
        assert_eq!(RESET_ONLY_TRANSMIT, 0xFF0B);
    }

    #[test]
    fn registers_are_for_the_bitrates() {
        for (bitrate, registers) in BITRATES {
            let [btr0, btr1] = registers.to_be_bytes();
            let timing = BitTiming::from_registers(CLOCK, btr0, btr1).unwrap();
            // The one for 800 kbit/s is the nearest that there is.
            assert!(
                timing.bitrate().abs_diff(*bitrate) <= bitrate / 50,
                "{bitrate}"
            );
        }
    }
}
