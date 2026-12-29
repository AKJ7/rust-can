//! Adapters with a TMC RP1210 driver, for trucks, buses and off-highway machines: the Nexiq
//! USB-Link, DG Technologies' DPA 5, Noregon's DLA+, Cummins' INLINE and others.
//!
//! Opened through [`open`](crate::open), the interface name is `rp1210`. The channel is
//! `<API>:<DeviceID>`: the driver's name in `RP121032.INI`, and one of the device numbers in
//! the driver's own INI file, such as `NULN2R32:1`. Without a number, it is the driver's first
//! device. These options are read from [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `bridge` | | the program that runs the driver, instead of this one; see [`passthru`](crate::passthru) |
//! | `directory` | `%WINDIR%` | where the INI files are |
//! | `library` | | the path of the driver's library, if it isn't one of the system's |
//!
//! - **Bitrate:** 500 kbit/s by default. RP1210 takes whole kilobits, so 83333 bit/s becomes
//!   83.
//! - **Own messages** are reported by this backend when the driver has taken them.
//! - **Receiving:** the driver is asked for messages every millisecond.

mod ini;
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
use ini::Vendor;
pub(super) use sys::Api;

/// How many messages to take from the driver at once.
const BATCH: usize = 64;
/// What starts a message: which kind of identifier it has.
const STANDARD: u8 = 0;
const EXTENDED: u8 = 1;

/// How to open an [`Rp1210Bus`].
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Rp1210Config {
    /// The driver's name, and the device's number after a colon.
    pub channel: String,
    /// The bitrate.
    pub bitrate: u32,
    /// Whether to receive the frames this bus sends.
    pub receive_own_messages: bool,
    /// The program to run the driver in. `None` uses one only for drivers that need it.
    pub bridge: Option<PathBuf>,
    /// Where the INI files are, if not where Windows is.
    pub directory: Option<PathBuf>,
    /// The driver's library, if not one of the system's.
    pub library: Option<PathBuf>,
}

impl Rp1210Config {
    /// A bus at 500 kbit/s.
    pub fn new(channel: impl Into<String>) -> Self {
        Self {
            channel: channel.into(),
            bitrate: DEFAULT_BITRATE,
            receive_own_messages: false,
            bridge: None,
            directory: None,
            library: None,
        }
    }
}

impl TryFrom<&BusConfig> for Rp1210Config {
    type Error = Error;

    fn try_from(config: &BusConfig) -> Result<Self> {
        let mut options = Options::new(config);
        let bridge = common_options(config, &mut options)?;
        let result = Self {
            bitrate: config.bitrate.unwrap_or(DEFAULT_BITRATE),
            receive_own_messages: config.receive_own_messages,
            bridge,
            directory: options.string("directory").map(PathBuf::from),
            library: vendor::library_option(&mut options),
            ..Self::new(&config.channel)
        };
        options.finish();
        Ok(result)
    }
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    Ok(Box::new(Rp1210Bus::open(&config.try_into()?)?))
}

/// The driver, in this process or in a bridge.
#[derive(Debug)]
enum Driver {
    Here(Api),
    Bridge(Bridge),
}

/// A code that the bridge returned.
fn code(answer: &Json) -> Result<i16> {
    let code = answer.as_i64().and_then(|n| i16::try_from(n).ok());
    code.ok_or_else(|| bridge::strange(answer))
}

impl Driver {
    fn load(library: &Path, bridge: Option<&Path>) -> Result<Self> {
        match Place::of(library, bridge)? {
            Place::Here => Api::load(library).map(Self::Here),
            Place::Bridge(program) => {
                let mut bridge = Bridge::start(&program)?;
                let load = json!(["rp1210.load", library.to_string_lossy()]);
                bridge.call(&load).map_err(|e| {
                    Error::new(ErrorKind::Unavailable, e.message().to_owned()).with_source(e)
                })?;
                Ok(Self::Bridge(bridge))
            }
        }
    }

    fn connect(&mut self, device: i16, protocol: &str) -> Result<i16> {
        match self {
            Self::Here(d) => Ok(d.connect(device, protocol)),
            Self::Bridge(b) => code(&b.call(&json!(["rp1210.connect", device, protocol]))?),
        }
    }

    fn disconnect(&mut self, client: i16) -> Result<i16> {
        match self {
            Self::Here(d) => Ok(d.disconnect(client)),
            Self::Bridge(b) => code(&b.call(&json!(["rp1210.disconnect", client]))?),
        }
    }

    fn send(&mut self, client: i16, message: &[u8]) -> Result<i16> {
        match self {
            Self::Here(d) => Ok(d.send(client, message)),
            Self::Bridge(b) => {
                let message = bridge::to_hex(message);
                code(&b.call(&json!(["rp1210.send", client, message]))?)
            }
        }
    }

    /// The messages there are, and the code of the error after them, or 0.
    fn read(&mut self, client: i16) -> Result<(i16, Vec<Vec<u8>>)> {
        match self {
            Self::Here(d) => Ok(d.read_all(client)),
            Self::Bridge(b) => {
                let answer = b.call(&json!(["rp1210.read", client]))?;
                let messages = answer[1].as_array().and_then(|messages| {
                    let bytes = messages
                        .iter()
                        .map(|m| m.as_str().and_then(bridge::from_hex));
                    bytes.collect::<Option<_>>()
                });
                let messages = messages.ok_or_else(|| bridge::strange(&answer))?;
                Ok((code(&answer[0])?, messages))
            }
        }
    }

    fn command(&mut self, command: i16, client: i16) -> Result<i16> {
        match self {
            Self::Here(d) => Ok(d.command(command, client, &[])),
            Self::Bridge(b) => code(&b.call(&json!(["rp1210.command", command, client]))?),
        }
    }

    fn error_text(&mut self, code: i16) -> Result<String> {
        match self {
            Self::Here(d) => Ok(d.error(code)),
            Self::Bridge(b) => {
                let answer = b.call(&json!(["rp1210.error", code]))?;
                Ok(answer.as_str().unwrap_or_default().to_owned())
            }
        }
    }

    fn error(&mut self, code: i16, kind: ErrorKind, doing: &str) -> Error {
        // Some functions return errors as negative numbers.
        let code = code.saturating_abs();
        let kind = match code {
            sys::ERR_DLL_NOT_INITIALIZED
            | sys::ERR_INVALID_CLIENT_ID
            | sys::ERR_CLIENT_DISCONNECTED
                if kind == ErrorKind::Operation =>
            {
                ErrorKind::Closed
            }
            _ => kind,
        };
        let message = match self.error_text(code) {
            Ok(text) if !text.is_empty() => format!("{doing}: {text}"),
            _ => format!("{doing}: RP1210 error {code}"),
        };
        Error::new(kind, message).with_code(code.into())
    }
}

impl Api {
    fn read_all(&mut self, client: i16) -> (i16, Vec<Vec<u8>>) {
        let mut messages = Vec::new();
        while messages.len() < BATCH {
            match self.read(client) {
                Ok(message) if message.is_empty() => break,
                Ok(message) => messages.push(message),
                Err(code) => return (code, messages),
            }
        }
        (0, messages)
    }

    /// Answers a call for a bridge.
    pub(super) fn answer(
        &mut self,
        name: &str,
        arguments: &Arguments<'_>,
    ) -> std::result::Result<Json, String> {
        let number = |index| arguments.number::<i16>(index);
        Ok(match name {
            "rp1210.connect" => json!(self.connect(number(0)?, arguments.text(1)?)),
            "rp1210.disconnect" => json!(self.disconnect(number(0)?)),
            "rp1210.send" => json!(self.send(number(0)?, &arguments.bytes(1)?)),
            "rp1210.read" => {
                let (code, messages) = self.read_all(number(0)?);
                let messages: Vec<String> = messages.iter().map(|m| bridge::to_hex(m)).collect();
                json!([code, messages])
            }
            "rp1210.command" => json!(self.command(number(0)?, number(1)?, &[])),
            "rp1210.error" => json!(self.error(number(0)?)),
            _ => return Err(format!("unknown call `{name}`")),
        })
    }
}

/// The CAN bus of an RP1210 adapter.
#[derive(Debug)]
pub struct Rp1210Bus {
    info: BusInfo,
    connection: Mutex<Connection>,
    echo: bool,
    inbox: Inbox,
    filters: SoftwareFilters,
}

/// A connected client, which disconnects when dropped.
#[derive(Debug)]
struct Connection {
    driver: Driver,
    client: i16,
}

impl Drop for Connection {
    fn drop(&mut self) {
        // Nothing can be done about failures.
        let _ = self.driver.disconnect(self.client);
    }
}

/// The driver and the device's number of a channel.
fn resolve(channel: &str, directory: &Path) -> Result<(Vendor, i16)> {
    let failed = |message| Error::new(ErrorKind::Initialization, message);
    let (api, device) = channel.split_once(':').unwrap_or((channel, ""));
    let (api, device) = (api.trim(), device.trim());
    let named = device.parse();
    // The name becomes part of a path.
    if api.is_empty() || api.contains(['/', '\\']) || (!device.is_empty() && named.is_err()) {
        return Err(Error::new(
            ErrorKind::InvalidInput,
            format!("`{channel}` is not an RP1210 channel; use one such as NULN2R32:1"),
        ));
    }
    let Some(vendor) = ini::vendor(directory, api) else {
        let mut installed = ini::installed(directory).join(", ");
        if installed.is_empty() {
            installed.push_str("none");
        }
        let message = format!("no RP1210 driver `{api}` is installed (installed: {installed})");
        return Err(failed(message));
    };
    if !vendor.can {
        return Err(failed(format!("the RP1210 driver {api} has no CAN")));
    }
    let first = vendor.devices.first().map(|d| d.id);
    let device = named
        .ok()
        .or(first)
        .ok_or_else(|| failed(format!("the RP1210 driver {api} lists no devices")))?;
    Ok((vendor, device))
}

/// Where a driver's library is.
fn library(api: &str, windows: &Path) -> PathBuf {
    let file = format!("{api}.dll");
    // Most have 32 bits, and those are in SysWOW64 on 64-bit Windows.
    let places = ["System32", "SysWOW64"].map(|d| windows.join(d).join(&file));
    let found = places.into_iter().find(|p| p.exists());
    found.unwrap_or_else(|| file.into())
}

impl Rp1210Bus {
    /// Connects to an adapter's CAN bus.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Unavailable`] if the driver, or the bridge it needs, can't be loaded,
    /// [`ErrorKind::InvalidInput`] for a channel or bitrate that can't be, and
    /// [`ErrorKind::Initialization`] if the driver isn't installed or the adapter isn't
    /// connected.
    pub fn open(config: &Rp1210Config) -> Result<Self> {
        let init = ErrorKind::Initialization;
        let kilobits = config.bitrate / 1000;
        if kilobits == 0 {
            let message = format!("RP1210 has no {} bit/s", config.bitrate);
            return Err(Error::new(ErrorKind::InvalidInput, message));
        }
        let directory = config.directory.clone();
        let directory = directory.unwrap_or_else(ini::windows_directory);
        let (vendor, device) = resolve(&config.channel, &directory)?;
        let path = config.library.clone();
        let path = path.unwrap_or_else(|| library(&vendor.api, &ini::windows_directory()));

        let mut driver = Driver::load(&path, config.bridge.as_deref())?;
        let client = driver.connect(device, &format!("CAN:Baud={kilobits}"))?;
        if !(0..=sys::MAX_CLIENT).contains(&client) {
            let doing = format!("can't connect to device {device} of {}", vendor.api);
            return Err(driver.error(client, init, &doing));
        }
        let mut connection = Connection { driver, client };
        let driver = &mut connection.driver;
        // Nothing is received before.
        let result = driver.command(sys::CMD_SET_ALL_FILTERS_TO_PASS, client)?;
        if result != 0 {
            return Err(driver.error(result, init, "can't set the filter"));
        }

        let known = vendor.devices.iter().find(|d| d.id == device);
        let description = known.map(|d| d.description.as_str()).unwrap_or_default();
        let description = format!("{} {description}", vendor.name);
        let info = BusInfo::new("rp1210", config.channel.as_str(), Protocol::Classic)
            .with_bitrate(kilobits * 1000)
            .with_device(description.trim())
            .with_capabilities(
                Capabilities::HARDWARE_TIMESTAMPS
                    | Capabilities::OWN_MESSAGES
                    | Capabilities::CONFIGURE,
            );
        Ok(Self {
            info,
            connection: Mutex::new(connection),
            echo: config.receive_own_messages,
            inbox: Inbox::new(&config.channel, vendor.nanos_per_tick),
            filters: SoftwareFilters::new(),
        })
    }

    fn read(&self) -> Result<Batch> {
        let mut connection = lock(&self.connection);
        let Connection { driver, client } = &mut *connection;
        let (code, messages) = driver.read(*client)?;
        let messages: Vec<Raw> = messages.iter().filter_map(|m| decode(m)).collect();
        let lost = code == sys::ERR_RX_QUEUE_FULL;
        // Else the error comes again after these.
        if code != 0 && !lost && messages.is_empty() {
            return Err(driver.error(code, ErrorKind::Operation, "can't receive"));
        }
        Ok(Batch { messages, lost })
    }
}

/// A received message: a timestamp, the kind of identifier, the identifier and the data.
/// `None` for kinds that aren't CAN frames.
fn decode(message: &[u8]) -> Option<Raw> {
    let (ticks, rest) = message.split_first_chunk()?;
    let (&kind, rest) = rest.split_first()?;
    let (id, data) = match kind {
        STANDARD => {
            let (id, data) = rest.split_first_chunk()?;
            (u16::from_be_bytes(*id).into(), data)
        }
        EXTENDED => {
            let (id, data) = rest.split_first_chunk()?;
            (u32::from_be_bytes(*id), data)
        }
        _ => return None,
    };
    (data.len() <= 8).then(|| Raw {
        id,
        extended: kind == EXTENDED,
        data: data.to_vec(),
        ticks: u32::from_be_bytes(*ticks),
        own: false,
    })
}

fn encode(id: u32, extended: bool, data: &[u8]) -> Vec<u8> {
    let id = id.to_be_bytes();
    if extended {
        [&[EXTENDED], &id[..], data].concat()
    } else {
        [&[STANDARD], &id[2..], data].concat()
    }
}

impl Bus for Rp1210Bus {
    fn info(&self) -> &BusInfo {
        &self.info
    }

    fn send(&self, frame: &Frame, timeout: Option<Duration>) -> Result<()> {
        self.info.check_send(frame)?;
        let (id, extended, data) = parts(frame)?;
        let message = encode(id, extended, data);
        vendor::send(timeout, || {
            let mut connection = lock(&self.connection);
            let Connection { driver, client } = &mut *connection;
            match driver.send(*client, &message)? {
                0 => Ok(true),
                code if code.saturating_abs() == sys::ERR_TX_QUEUE_FULL => Ok(false),
                code => Err(driver.error(code, ErrorKind::Operation, "can't send")),
            }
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

/// The devices of the installed drivers that have CAN. Whether they are connected isn't
/// known.
#[allow(clippy::unnecessary_wraps)] // as every backend's
pub(crate) fn detect(_: &DetectOptions) -> Result<Vec<Detected>> {
    let windows = ini::windows_directory();
    let mut detected = Vec::new();
    for api in ini::installed(&windows) {
        let Some(vendor) = ini::vendor(&windows, &api).filter(|v| v.can) else {
            continue;
        };
        let place = Place::of(&library(&api, &windows), None);
        for device in &vendor.devices {
            let config = BusConfig::new("rp1210", format!("{api}:{}", device.id));
            let description = format!("{} {}", vendor.name, device.description);
            let found = Detected::new(config, description.trim());
            detected.push(match &place {
                Ok(_) => found,
                Err(why) => found.with_hint(why.message()),
            });
        }
    }
    Ok(detected)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn messages() {
        let raw = decode(&[0, 0, 1, 0, 0, 0x07, 0xE8, 1, 2, 3]).unwrap();
        assert_eq!((raw.ticks, raw.id, raw.extended), (256, 0x7E8, false));
        assert_eq!(raw.data, [1, 2, 3]);
        assert_eq!(encode(0x7E8, false, &[1]), [0, 0x07, 0xE8, 1]);
        let bytes = encode(0x18DA_F110, true, &[]);
        assert_eq!(bytes, [1, 0x18, 0xDA, 0xF1, 0x10]);
        let raw = decode(&[&[0; 4], &bytes[..]].concat()).unwrap();
        assert_eq!((raw.id, raw.extended), (0x18DA_F110, true));
        // Too short, an ISO 15765 type, and too long.
        for other in [&[0; 6][..], &[0, 0, 0, 0, 2, 0, 0, 0, 0], &[0; 16]] {
            assert_eq!(decode(other), None);
        }
    }

    #[test]
    fn channels() {
        let nowhere = Path::new("/no/such/directory");
        for wrong in ["", ":1", "A:x", "../A:1"] {
            let err = resolve(wrong, nowhere).unwrap_err();
            assert_eq!(err.kind(), ErrorKind::InvalidInput, "{wrong}");
        }
        let err = resolve("NULN2R32:1", nowhere).unwrap_err();
        assert!(err.message().contains("installed: none"), "{err}");
    }
}
