//! TOSUN's CAN and CAN FD adapters, through `libTSCAN`.
//!
//! The library comes with `TSMaster`, or in TOSUN's Python package `tscan.lib`. There is one
//! for Windows and one for Linux.
//!
//! The interface name is `tosun`. The channel is `[SERIAL:]CHANNEL`: `0` (the default) is the
//! first channel of the first device, and `A1B2C3D4:1` the second channel of the one with that
//! serial number. Several buses can use one device, also along with `tosun_lin`. These options
//! are read from [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `listen_only` | false | acknowledge nothing; `state` = `passive` is the same |
//! | `termination` | true | the adapter's own resistor of 120 Ω |
//! | `fd_non_iso` | false | CAN FD as it was before the ISO standard |
//! | `library` | | the path of the library; else `RUST_CAN_TOSUN_LIBRARY` |
//!
//! - **Bitrates** default to 500 kbit/s, and to 2 Mbit/s for data. An exact timing can't be
//!   set.
//! - **Listen-only mode** is what TOSUN calls "ACK off": sending is refused here, not by the
//!   adapter.
//! - **Errors** have no details, as TOSUN doesn't document any. Nor does it say how to tell the
//!   state of the controller.
//!
//! Ported from `CANExplorer`, which was written from TOSUN's Python binding. Neither was tried
//! on a device.
#![allow(unsafe_code)]

use std::sync::Mutex;
use std::time::Duration;

use crate::clock::DeviceClock;
use crate::detect::{self, DetectOptions, Detected};
use crate::frame::dlc_to_len;
use crate::libtscan::{self, Can, ClassicCan, Device, OK, READ_TX_RX, parse_channel};
use crate::vendor::{
    Basics, Driver, DriverBus, Outgoing, RawFrame, Reading, flags, lock, nothing_yet,
};
use crate::{
    Bus, BusConfig, Capabilities, Direction, Error, ErrorClass, ErrorFrame, ErrorKind, Message,
    Options, Result, Timestamp,
};

const DEFAULT_DATA_BITRATE: u32 = 2_000_000;

const CONTROLLER_CAN: i32 = 0;
const CONTROLLER_ISO_FD: i32 = 1;
const CONTROLLER_NON_ISO_FD: i32 = 2;
const MODE_NORMAL: i32 = 0;
const MODE_ACK_OFF: i32 = 1;
const READ_RX: i32 = 0;

const TX: u8 = 0x01;
const REMOTE: u8 = 0x02;
const EXTENDED: u8 = 0x04;
const ERROR: u8 = 0x80;
const FD: u8 = 0x01;
const BRS: u8 = 0x02;
const ESI: u8 = 0x04;

struct Tosun {
    device: Device,
    channel: i32,
    own_messages: bool,
    clock: Mutex<DeviceClock>,
}

/// How many CAN channels a device has, and whether they have CAN FD. `None` if it doesn't say.
fn channels(device: &Device) -> Option<(i32, bool)> {
    let (mut count, mut fd) = (0, false);
    let _calls = lock(&device.calls);
    // SAFETY: there is room for both.
    let code = unsafe {
        (device.api.tscan_get_can_channel_count)(device.handle, &raw mut count, &raw mut fd)
    };
    (code == OK).then_some((count, fd))
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    let mut options = Options::new(config);
    let mut basics = Basics::new(config, &mut options)?;
    let termination = options.bool("termination")?.unwrap_or(true);
    let non_iso = options.bool("fd_non_iso")?.unwrap_or(false);
    options.finish();
    basics.refuse("libTSCAN", false, true, false)?;
    basics.data_bitrate.get_or_insert(DEFAULT_DATA_BITRATE);
    let (serial, channel) = parse_channel(&config.channel)?;

    let api = Device::load(basics.library.as_deref())?;
    let device = Device::connect(api, serial)?;
    if let Some((count, fd)) = channels(&device) {
        let missing = |what: String| Err(Error::new(ErrorKind::Initialization, what));
        if channel >= count {
            return missing(format!(
                "the TOSUN device has {count} CAN channels, and {channel} is not one of them"
            ));
        }
        if basics.fd && !fd {
            return missing("the TOSUN device has no CAN FD".to_owned());
        }
    }
    let kbaud = f64::from(basics.bitrate) / 1000.0;
    let code = if basics.fd || basics.listen_only {
        // Only this function has the mode, also for classic CAN.
        let (controller, data_bitrate) = match (basics.fd, non_iso) {
            (false, _) => (CONTROLLER_CAN, basics.bitrate),
            (true, false) => (CONTROLLER_ISO_FD, basics.data_bitrate.unwrap_or_default()),
            (true, true) => (
                CONTROLLER_NON_ISO_FD,
                basics.data_bitrate.unwrap_or_default(),
            ),
        };
        let mode = if basics.listen_only {
            MODE_ACK_OFF
        } else {
            MODE_NORMAL
        };
        let _calls = lock(&device.calls);
        // SAFETY: plain values.
        unsafe {
            (api.tscan_config_canfd_by_baudrate)(
                device.handle,
                channel,
                kbaud,
                f64::from(data_bitrate) / 1000.0,
                controller,
                mode,
                termination,
            )
        }
    } else {
        let _calls = lock(&device.calls);
        // SAFETY: plain values.
        unsafe { (api.tscan_config_can_by_baudrate)(device.handle, channel, kbaud, termination) }
    };
    api.checked(ErrorKind::Initialization, "can't set the bitrate", code)?;

    let capabilities = Capabilities::HARDWARE_TIMESTAMPS
        | Capabilities::LISTEN_ONLY
        | Capabilities::OWN_MESSAGES
        | Capabilities::ERROR_FRAMES
        | Capabilities::CONFIGURE;
    let info = basics.info("tosun", config.channel.as_str(), capabilities);
    let driver = Tosun {
        device,
        channel,
        own_messages: basics.own_messages,
        clock: Mutex::new(DeviceClock::new(1000, u64::MAX)),
    };
    Ok(Box::new(DriverBus::new(info, basics.listen_only, driver)))
}

impl Driver for Tosun {
    fn write(&self, frame: &Outgoing) -> Result<bool> {
        let channel = self.channel.to_le_bytes()[0];
        let properties = flags(&[(frame.remote, REMOTE), (frame.extended, EXTENDED)]) | TX;
        let id = i32::try_from(frame.id).unwrap_or(0);
        let api = self.device.api;
        let _calls = lock(&self.device.calls);
        let code = if frame.fd {
            let message = Can {
                channel,
                properties,
                dlc: frame.dlc,
                fd_properties: flags(&[(true, FD), (frame.brs, BRS), (frame.esi, ESI)]),
                id,
                time: 0,
                data: frame.data,
            };
            // SAFETY: the device is connected, and the frame is only read.
            unsafe { (api.tscan_transmit_canfd_async)(self.device.handle, &raw const message) }
        } else {
            let message = ClassicCan {
                channel,
                properties,
                dlc: frame.dlc,
                reserved: 0,
                id,
                time: 0,
                data: frame.classic_data(),
            };
            // SAFETY: as above.
            unsafe { (api.tscan_transmit_can_async)(self.device.handle, &raw const message) }
        };
        // Which code means that the queue is full is not documented.
        api.checked(ErrorKind::Operation, "can't send", code)?;
        Ok(true)
    }

    fn read(&self, wait: Duration) -> Result<Reading> {
        let mut message = Can {
            channel: 0,
            properties: 0,
            dlc: 0,
            fd_properties: 0,
            id: 0,
            time: 0,
            data: [0; 64],
        };
        let mut count = 1;
        let api = self.device.api;
        let own = if self.own_messages {
            READ_TX_RX
        } else {
            READ_RX
        };
        let code = {
            let _calls = lock(&self.device.calls);
            // SAFETY: the device is connected, and there is room for one frame, as `count`
            // says.
            unsafe {
                (api.tsfifo_receive_canfd_msgs)(
                    self.device.handle,
                    &raw mut message,
                    &raw mut count,
                    self.channel,
                    own,
                )
            }
        };
        api.checked(ErrorKind::Operation, "can't receive", code)?;
        if count < 1 {
            return Ok(nothing_yet(wait));
        }
        let has = |bit| message.properties & bit != 0;
        if has(TX) && !self.own_messages {
            return Ok(Reading::Skip);
        }
        let fd = message.fd_properties & FD != 0;
        let frame = if has(ERROR) {
            ErrorFrame::new(ErrorClass::BUS_ERROR).into()
        } else {
            RawFrame {
                id: u32::from_ne_bytes({ message.id }.to_ne_bytes()),
                extended: has(EXTENDED),
                remote: has(REMOTE),
                fd,
                brs: message.fd_properties & BRS != 0,
                esi: message.fd_properties & ESI != 0,
                len: dlc_to_len(message.dlc).unwrap_or(64),
                data: &{ message.data },
            }
            .build()?
        };
        let time = lock(&self.clock).time(message.time, Timestamp::now());
        let direction = if has(TX) {
            Direction::Tx
        } else {
            Direction::Rx
        };
        Ok(Reading::Message(
            Message::new(frame, time).with_direction(direction),
        ))
    }
}

/// The CAN channels of the connected devices. This connects to each for a moment.
pub(crate) fn detect(_: &DetectOptions) -> Result<Vec<Detected>> {
    let api = Device::load(None)?;
    let mut detected = Vec::new();
    for (product, serial) in libtscan::devices(api)? {
        let device = Device::connect(api, &serial);
        let count = match &device {
            Ok(device) => channels(device).map_or(0, |(count, _)| count),
            Err(e) => {
                log::debug!("tosun: {e}");
                0
            }
        };
        for channel in 0..count {
            detected.push(Detected::new(
                BusConfig::new("tosun", format!("{serial}:{channel}")),
                format!("TOSUN {product} {serial}, CAN {}", channel + 1),
            ));
        }
    }
    Ok(detected)
}

/// The library.
pub(crate) fn check() -> Result<String> {
    Ok(detect::library(Device::load(None)?.library.path(), ""))
}
