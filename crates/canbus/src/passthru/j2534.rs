//! Adapters with an SAE J2534-1 (version 04.04) driver: Drew Technologies' Mongoose and
//! `CarDAQ`, the Tactrix `OpenPort` 2.0, and the J2534 drivers of Bosch, Autel, Kvaser, PEAK,
//! Intrepid and others.
//!
//! Opened through [`open`](crate::open), the interface name is `j2534`. The channel is the
//! name under which the device is registered in Windows, or the path of a J2534 library.
//! These options are read from [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `bridge` | | the program that runs the driver, instead of this one; see [`passthru`](crate::passthru) |
//!
//! - **Bitrate:** 500 kbit/s by default. Which others work depends on the adapter.
//! - **Sending** succeeds once the driver has taken the frame, not when it was acknowledged.
//! - **Own messages** are reported by the adapter if it can, and otherwise by this backend
//!   when the driver has taken them.
//! - **Receiving:** J2534 has no event for waiting frames, so the driver is asked every
//!   millisecond.
//! - **Identifiers:** adapters that can't receive both kinds at once receive only standard
//!   ones, with a warning in the log.

mod registered;
mod sys;

use std::path::{Path, PathBuf};
use std::sync::Mutex;
use std::time::Duration;

use serde_json::{Value as Json, json};

use super::bridge::{self, Arguments, Bridge, Place};
use super::{Batch, Inbox, Raw, common_options, parts};
use crate::detect::{DetectOptions, Detected};
use crate::vendor::{self, DEFAULT_BITRATE, lock};
use crate::{
    Bus, BusConfig, BusInfo, BusStats, Capabilities, Error, ErrorKind, Filter, Frame, Message,
    Options, Protocol, Result, SoftwareFilters,
};
use registered::Device;
pub(super) use sys::PassThru;
use sys::RawMessage;

/// How many messages to take from the driver at once.
const BATCH: u32 = 64;

/// How to open a [`J2534Bus`].
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct J2534Config {
    /// The device's name as it is registered in Windows, or the path of its library.
    pub channel: String,
    /// The bitrate.
    pub bitrate: u32,
    /// Whether to receive the frames this bus sends.
    pub receive_own_messages: bool,
    /// The program to run the driver in. `None` uses one only for drivers that need it.
    pub bridge: Option<PathBuf>,
}

impl J2534Config {
    /// A bus at 500 kbit/s.
    pub fn new(channel: impl Into<String>) -> Self {
        Self {
            channel: channel.into(),
            bitrate: DEFAULT_BITRATE,
            receive_own_messages: false,
            bridge: None,
        }
    }
}

impl TryFrom<&BusConfig> for J2534Config {
    type Error = Error;

    fn try_from(config: &BusConfig) -> Result<Self> {
        let mut options = Options::new(config);
        let bridge = common_options(config, &mut options)?;
        options.finish();
        Ok(Self {
            bitrate: config.bitrate.unwrap_or(DEFAULT_BITRATE),
            receive_own_messages: config.receive_own_messages,
            bridge,
            ..Self::new(&config.channel)
        })
    }
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    Ok(Box::new(J2534Bus::open(&config.try_into()?)?))
}

/// The driver, in this process or in a bridge.
#[derive(Debug)]
enum Driver {
    Here(PassThru),
    Bridge(Bridge),
}

/// What a call returns, as it is in the bridge's answer.
trait Answer: Sized {
    fn parse(json: &Json) -> Option<Self>;
}

impl Answer for i32 {
    fn parse(json: &Json) -> Option<Self> {
        json.as_i64()?.try_into().ok()
    }
}

impl Answer for u32 {
    fn parse(json: &Json) -> Option<Self> {
        json.as_i64()?.try_into().ok()
    }
}

impl Answer for String {
    fn parse(json: &Json) -> Option<Self> {
        json.as_str().map(str::to_owned)
    }
}

impl<T: Answer> Answer for Vec<T> {
    fn parse(json: &Json) -> Option<Self> {
        json.as_array()?.iter().map(T::parse).collect()
    }
}

/// The status comes first.
impl<T: Answer> Answer for (i32, T) {
    fn parse(json: &Json) -> Option<Self> {
        Some((i32::parse(json.get(0)?)?, T::parse(json.get(1)?)?))
    }
}

impl Answer for RawMessage {
    fn parse(json: &Json) -> Option<Self> {
        let number = |index| u32::parse(json.get(index)?);
        Some(Self {
            protocol: number(0)?,
            rx_status: number(1)?,
            timestamp: number(2)?,
            data: bridge::from_hex(json.get(3)?.as_str()?)?,
        })
    }
}

fn read<T: Answer>(answer: &Json) -> Result<T> {
    T::parse(answer).ok_or_else(|| bridge::strange(answer))
}

impl Driver {
    fn load(library: &Path, bridge: Option<&Path>) -> Result<Self> {
        match Place::of(library, bridge)? {
            Place::Here => PassThru::load(library).map(Self::Here),
            Place::Bridge(program) => {
                let mut bridge = Bridge::start(&program)?;
                let load = json!(["load", library.to_string_lossy()]);
                bridge.call(&load).map_err(|e| {
                    Error::new(ErrorKind::Unavailable, e.message().to_owned()).with_source(e)
                })?;
                Ok(Self::Bridge(bridge))
            }
        }
    }

    fn open(&mut self) -> Result<(i32, u32)> {
        match self {
            Self::Here(d) => Ok(d.open()),
            Self::Bridge(b) => read(&b.call(&json!(["open"]))?),
        }
    }

    fn connect(&mut self, device: u32, flags: u32, bitrate: u32) -> Result<(i32, u32)> {
        let protocol = sys::PROTOCOL_CAN;
        match self {
            Self::Here(d) => Ok(d.connect(device, protocol, flags, bitrate)),
            Self::Bridge(b) => {
                read(&b.call(&json!(["connect", device, protocol, flags, bitrate]))?)
            }
        }
    }

    fn start_pass_filter(&mut self, channel: u32, tx_flags: u32) -> Result<i32> {
        let protocol = sys::PROTOCOL_CAN;
        match self {
            Self::Here(d) => Ok(d.start_pass_filter(channel, protocol, tx_flags)),
            Self::Bridge(b) => {
                read(&b.call(&json!(["start_pass_filter", channel, protocol, tx_flags]))?)
            }
        }
    }

    fn set_config(&mut self, channel: u32, parameter: u32, value: u32) -> Result<i32> {
        match self {
            Self::Here(d) => Ok(d.set_config(channel, parameter, value)),
            Self::Bridge(b) => read(&b.call(&json!(["set_config", channel, parameter, value]))?),
        }
    }

    fn ioctl(&mut self, channel: u32, id: u32) -> Result<i32> {
        match self {
            Self::Here(d) => Ok(d.ioctl(channel, id)),
            Self::Bridge(b) => read(&b.call(&json!(["ioctl", channel, id]))?),
        }
    }

    fn read_version(&mut self, device: u32) -> Result<(i32, Vec<String>)> {
        match self {
            Self::Here(d) => {
                let (status, versions) = d.read_version(device);
                Ok((status, versions.into()))
            }
            Self::Bridge(b) => read(&b.call(&json!(["read_version", device]))?),
        }
    }

    fn last_error(&mut self) -> Result<String> {
        match self {
            Self::Here(d) => Ok(d.last_error()),
            Self::Bridge(b) => read(&b.call(&json!(["last_error"]))?),
        }
    }

    /// Doesn't wait.
    fn read(&mut self, channel: u32) -> Result<(i32, Vec<RawMessage>)> {
        match self {
            Self::Here(d) => Ok(d.read(channel, BATCH, 0)),
            Self::Bridge(b) => read(&b.call(&json!(["read", channel, BATCH, 0]))?),
        }
    }

    /// Doesn't wait.
    fn write(&mut self, channel: u32, tx_flags: u32, data: &[u8]) -> Result<i32> {
        let protocol = sys::PROTOCOL_CAN;
        match self {
            Self::Here(d) => Ok(d.write(channel, protocol, tx_flags, data, 0)),
            Self::Bridge(b) => {
                let data = bridge::to_hex(data);
                read(&b.call(&json!(["write", channel, protocol, tx_flags, data, 0]))?)
            }
        }
    }

    fn disconnect(&mut self, channel: u32) -> Result<i32> {
        match self {
            Self::Here(d) => Ok(d.disconnect(channel)),
            Self::Bridge(b) => read(&b.call(&json!(["disconnect", channel]))?),
        }
    }

    fn close(&mut self, device: u32) -> Result<i32> {
        match self {
            Self::Here(d) => Ok(d.close(device)),
            Self::Bridge(b) => read(&b.call(&json!(["close", device]))?),
        }
    }

    /// Fails if a status means failure.
    fn check(&mut self, status: i32, kind: ErrorKind, doing: &str) -> Result<()> {
        if status == sys::OK {
            return Ok(());
        }
        let kind = match status {
            sys::ERR_DEVICE_NOT_CONNECTED if kind == ErrorKind::Operation => ErrorKind::Closed,
            _ => kind,
        };
        let detail = self.last_error().unwrap_or_default();
        let detail = if detail.is_empty() {
            String::new()
        } else {
            format!(" ({detail})")
        };
        let message = format!("{doing}: {}{detail}", status_text(status));
        Err(Error::new(kind, message).with_code(status.into()))
    }
}

fn status_text(status: i32) -> &'static str {
    const TEXTS: [&str; 27] = [
        "no error",
        "not supported",
        "invalid channel",
        "invalid protocol",
        "null parameter",
        "invalid IOCTL value",
        "invalid flags",
        "failed",
        "device not connected",
        "timeout",
        "invalid message",
        "invalid time interval",
        "limit exceeded",
        "invalid message ID",
        "device in use",
        "invalid IOCTL",
        "buffer empty",
        "buffer full",
        "buffer overflow",
        "invalid pin",
        "channel in use",
        "wrong message protocol",
        "invalid filter",
        "no flow control",
        "not unique",
        "invalid bitrate",
        "invalid device",
    ];
    let index = usize::try_from(status).ok();
    index
        .and_then(|i| TEXTS.get(i).copied())
        .unwrap_or("unknown error")
}

impl PassThru {
    /// Answers a call for a bridge.
    pub(super) fn answer(
        &mut self,
        name: &str,
        arguments: &Arguments<'_>,
    ) -> std::result::Result<Json, String> {
        let number = |index| arguments.number::<u32>(index);
        Ok(match name {
            "open" => json!(self.open()),
            "connect" => json!(self.connect(number(0)?, number(1)?, number(2)?, number(3)?)),
            "start_pass_filter" => {
                json!(self.start_pass_filter(number(0)?, number(1)?, number(2)?))
            }
            "set_config" => json!(self.set_config(number(0)?, number(1)?, number(2)?)),
            "ioctl" => json!(self.ioctl(number(0)?, number(1)?)),
            "read_version" => json!(self.read_version(number(0)?)),
            "last_error" => json!(self.last_error()),
            "read" => {
                let (status, messages) = self.read(number(0)?, number(1)?, number(2)?);
                let messages: Vec<Json> = messages
                    .iter()
                    .map(|m| {
                        let data = bridge::to_hex(&m.data);
                        json!([m.protocol, m.rx_status, m.timestamp, data])
                    })
                    .collect();
                json!([status, messages])
            }
            "write" => {
                let data = arguments.bytes(3)?;
                json!(self.write(number(0)?, number(1)?, number(2)?, &data, number(4)?))
            }
            "disconnect" => json!(self.disconnect(number(0)?)),
            "close" => json!(self.close(number(0)?)),
            _ => return Err(format!("unknown call `{name}`")),
        })
    }
}

/// The CAN bus of a J2534 device.
#[derive(Debug)]
pub struct J2534Bus {
    info: BusInfo,
    connection: Mutex<Connection>,
    /// Whether sent frames have to be added to the received ones here.
    echo: bool,
    inbox: Inbox,
    filters: SoftwareFilters,
}

/// An open device and channel, which close when dropped.
#[derive(Debug)]
struct Connection {
    driver: Driver,
    device: u32,
    channel: Option<u32>,
}

impl Drop for Connection {
    fn drop(&mut self) {
        // Nothing can be done about failures.
        if let Some(channel) = self.channel {
            let _ = self.driver.disconnect(channel);
        }
        let _ = self.driver.close(self.device);
    }
}

impl J2534Bus {
    /// Opens a device and its CAN bus.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Unavailable`] if the driver, or the bridge it needs, can't be loaded, and
    /// [`ErrorKind::Initialization`] if there is no such device, it isn't connected, or it
    /// doesn't have the bitrate.
    pub fn open(config: &J2534Config) -> Result<Self> {
        let init = ErrorKind::Initialization;
        let device = resolve(&config.channel, config.bridge.as_deref())?;
        let mut driver = Driver::load(&device.library, config.bridge.as_deref())?;

        let (status, number) = driver.open()?;
        driver.check(status, init, "can't open the device")?;
        let mut connection = Connection {
            driver,
            device: number,
            channel: None,
        };
        let driver = &mut connection.driver;
        let (mut status, mut channel) = driver.connect(number, sys::CAN_ID_BOTH, config.bitrate)?;
        if status == sys::ERR_INVALID_FLAGS {
            log::warn!(
                "{} can't receive both kinds of identifiers; receiving standard ones only",
                device.name
            );
            (status, channel) = driver.connect(number, 0, config.bitrate)?;
        }
        let doing = format!("can't connect at {} bit/s", config.bitrate);
        driver.check(status, init, &doing)?;
        connection.channel = Some(channel);
        let driver = &mut connection.driver;

        // J2534 receives nothing without a filter, and has one for each kind of identifier.
        let status = driver.start_pass_filter(channel, 0)?;
        driver.check(status, init, "can't set the filter")?;
        // Fails if only standard ones can be received.
        let status = driver.start_pass_filter(channel, sys::CAN_29BIT_ID)?;
        if status != sys::OK {
            log::warn!("{} receives no extended identifiers", device.name);
        }
        let echo =
            config.receive_own_messages && driver.set_config(channel, sys::LOOPBACK, 1)? != sys::OK;
        // What came before the filters were complete. It doesn't matter if this fails.
        driver.ioctl(channel, sys::CLEAR_RX_BUFFER)?;

        let versions = match driver.read_version(number)? {
            (sys::OK, versions) => versions,
            _ => Vec::new(),
        };
        let mut info = BusInfo::new("j2534", config.channel.as_str(), Protocol::Classic)
            .with_bitrate(config.bitrate)
            .with_device(device.name.clone())
            .with_capabilities(
                Capabilities::HARDWARE_TIMESTAMPS
                    | Capabilities::OWN_MESSAGES
                    | Capabilities::CONFIGURE,
            );
        if let [firmware, dll, ..] = &versions[..] {
            info = info.with_firmware(firmware).with_driver(dll);
        }
        Ok(Self {
            info,
            connection: Mutex::new(connection),
            echo,
            // Microseconds.
            inbox: Inbox::new(&device.name, 1000),
            filters: SoftwareFilters::new(),
        })
    }

    fn read(&self) -> Result<Batch> {
        let mut connection = lock(&self.connection);
        let Connection {
            driver, channel, ..
        } = &mut *connection;
        let (status, messages) = driver.read(channel.unwrap_or_default())?;
        let lost = status == sys::ERR_BUFFER_OVERFLOW;
        if !lost && ![sys::ERR_BUFFER_EMPTY, sys::ERR_TIMEOUT].contains(&status) {
            driver.check(status, ErrorKind::Operation, "can't receive")?;
        }
        Ok(Batch {
            messages: messages.iter().filter_map(decode).collect(),
            lost,
        })
    }
}

/// `None` for what isn't a CAN frame, such as a notice that one was sent.
fn decode(msg: &RawMessage) -> Option<Raw> {
    let has = |flag| msg.rx_status & flag != 0;
    if msg.protocol != sys::PROTOCOL_CAN
        || has(sys::RX_START_OF_MESSAGE)
        || has(sys::RX_TX_INDICATION)
        || msg.data.len() > 12
    {
        return None;
    }
    let (id, data) = msg.data.split_first_chunk()?;
    Some(Raw {
        id: u32::from_be_bytes(*id),
        extended: has(sys::CAN_29BIT_ID),
        data: data.to_vec(),
        ticks: msg.timestamp,
        own: has(sys::RX_TX_MSG_TYPE),
    })
}

/// The device of a channel, with the library that can be used best.
fn resolve(channel: &str, bridge: Option<&Path>) -> Result<Device> {
    let devices = registered::devices();
    let found = registered::find(&devices, channel);
    let here = found
        .iter()
        .find(|d| matches!(Place::of(&d.library, bridge), Ok(Place::Here)));
    if let Some(device) = here.or(found.first()) {
        return Ok(device.clone());
    }
    let mut names: Vec<&str> = devices.iter().map(|d| d.name.as_str()).collect();
    names.dedup();
    let names = if names.is_empty() {
        "none".into()
    } else {
        names.join(", ")
    };
    Err(Error::new(
        ErrorKind::Initialization,
        format!("no J2534 device `{channel}` is registered (registered: {names})"),
    ))
}

impl Bus for J2534Bus {
    fn info(&self) -> &BusInfo {
        &self.info
    }

    fn send(&self, frame: &Frame, timeout: Option<Duration>) -> Result<()> {
        self.info.check_send(frame)?;
        let (id, extended, payload) = parts(frame)?;
        let flags = if extended { sys::CAN_29BIT_ID } else { 0 };
        let data = [&id.to_be_bytes(), payload].concat();
        vendor::send(timeout, || {
            let mut connection = lock(&self.connection);
            let Connection {
                driver, channel, ..
            } = &mut *connection;
            let status = driver.write(channel.unwrap_or_default(), flags, &data)?;
            if status == sys::ERR_BUFFER_FULL {
                return Ok(false);
            }
            driver.check(status, ErrorKind::Operation, "can't send")?;
            Ok(true)
        })?;
        if self.echo {
            self.inbox.echo(frame);
        }
        Ok(())
    }

    fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message>> {
        self.filters
            .recv(timeout, |t| self.inbox.recv(t, || self.read()))
    }

    fn recv_batch(
        &self,
        messages: &mut Vec<Message>,
        max: usize,
        timeout: Option<Duration>,
    ) -> Result<usize> {
        self.filters
            .recv_batch(messages, max, timeout, |m, max, t| {
                self.inbox.recv_batch(m, max, t, || self.read())
            })
    }

    fn stats(&self) -> Result<BusStats> {
        Ok(self.inbox.receiver.stats())
    }

    fn set_filters(&self, filters: &[Filter]) -> Result<()> {
        self.filters.set(filters, false);
        Ok(())
    }
}

/// The registered devices with CAN. Whether they are connected isn't known.
#[allow(clippy::unnecessary_wraps)] // as every backend's
pub(crate) fn detect(_: &DetectOptions) -> Result<Vec<Detected>> {
    let mut detected: Vec<Detected> = Vec::new();
    for device in registered::devices().into_iter().filter(|d| d.can) {
        // Once, although it may have a library for each architecture.
        if detected.iter().any(|d| d.config.channel == device.name) {
            continue;
        }
        let description = match device.vendor.as_str() {
            "" => device.name.clone(),
            vendor => format!("{} ({vendor})", device.name),
        };
        let config = BusConfig::new("j2534", device.name);
        let found = Detected::new(config, description);
        detected.push(match Place::of(&device.library, None) {
            Ok(_) => found,
            Err(why) => found.with_hint(why.message()),
        });
    }
    Ok(detected)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::FdConfig;

    #[test]
    fn messages_are_decoded() {
        let msg = |rx_status, data: &[u8]| RawMessage {
            protocol: sys::PROTOCOL_CAN,
            rx_status,
            timestamp: 7,
            data: data.to_vec(),
        };
        let raw = decode(&msg(sys::CAN_29BIT_ID, &[0x18, 0xDA, 0xF1, 0x10, 1, 2])).unwrap();
        assert_eq!((raw.id, raw.extended), (0x18DA_F110, true));
        assert_eq!((&raw.data[..], raw.own), (&[1, 2][..], false));
        assert!(decode(&msg(sys::RX_TX_MSG_TYPE, &[0; 4])).unwrap().own);
        for other in [
            msg(sys::RX_TX_INDICATION, &[0; 4]),
            msg(0, &[0; 3]),
            msg(0, &[0; 13]),
            RawMessage {
                protocol: 6,
                ..msg(0, &[0; 4])
            },
        ] {
            assert_eq!(decode(&other), None);
        }
    }

    #[test]
    fn options() {
        let config = BusConfig::new("j2534", "x").with_extra("bridge", "b.exe");
        let config = J2534Config::try_from(&config).unwrap();
        assert_eq!(config.bitrate, 500_000);
        assert_eq!(config.bridge, Some("b.exe".into()));
        let fd = BusConfig {
            fd: Some(FdConfig::default()),
            ..BusConfig::new("j2534", "x")
        };
        let listen = BusConfig::new("j2534", "x").with_extra("listen_only", true);
        for wrong in [fd, listen] {
            let err = J2534Config::try_from(&wrong).unwrap_err();
            assert_eq!(err.kind(), ErrorKind::InvalidInput);
        }
        let err = J2534Bus::open(&J2534Config::new("no such device")).unwrap_err();
        assert!(err.message().contains("no such device"), "{err}");
    }
}
