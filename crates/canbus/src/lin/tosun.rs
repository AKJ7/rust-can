//! TOSUN's LIN adapters, through `libTSCAN`.
//!
//! The library comes with `TSMaster`, or in TOSUN's Python package `tscan.lib`. A slave can
//! only listen: no source that TOSUN publishes shows how one sets its response.
#![allow(unsafe_code)]

use std::sync::Mutex;
use std::time::Duration;

use super::{
    Checksum, Driver, LinBus, LinChannel, LinError, LinErrorKind, LinEvent, LinFrame, LinId,
    LinInfo, LinMessage, LinMode, Settings, padded, response,
};
use crate::clock::DeviceClock;
use crate::detect::{self, DetectOptions, Detected};
use crate::libtscan::{self, Device, Lin, OK, READ_TX_RX, parse_channel};
use crate::vendor::{Reading, lock, nothing_yet};
use crate::{BusConfig, Error, ErrorKind, Result, Timestamp};

const NODE_MASTER: u8 = 0;
const NODE_MONITOR: u8 = 2;
const PROTOCOL_13: i32 = 0;
const PROTOCOL_21: i32 = 2;
const PROPERTY_TX: u8 = 1;
/// How many LIN channels a device has. `None` if it doesn't say.
fn channels(device: &Device) -> Option<i32> {
    let mut count = 0;
    let _calls = lock(&device.calls);
    // SAFETY: there is room for the count.
    let code = unsafe { (device.api.tscan_get_lin_channel_count)(device.handle, &raw mut count) };
    (code == OK).then_some(count)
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
    if let Some(count) = channels(&device).filter(|count| channel >= *count) {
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
    let mut detected = Vec::new();
    for (product, serial) in libtscan::devices(api)? {
        let channels = match Device::connect(api, &serial) {
            Ok(device) => channels(&device).unwrap_or(0),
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
