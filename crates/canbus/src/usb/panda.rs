//! comma.ai's pandas with CAN FD: the red panda, and the one in the comma three, 3X and four.
//!
//! The interface name is `panda`. The channel is the panda's serial number, or empty for the
//! first one, and `@` and the bus can follow: `@1`, `0123456789abcdef01234567@2`. Without a
//! bus, all three are received, each message with its bus as the channel, and sending is on
//! bus 0. These options are read from [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `listen_only` | false | only listen, and don't acknowledge frames |
//!
//! # Not every frame can be sent
//!
//! A panda only sends what its safety mode allows. This backend asks for the mode that allows
//! everything, which comma.ai's release firmware doesn't have. The panda then only sends
//! diagnostic requests: 8 bytes, to the identifiers 6xx, 7xx, 18DB33F1 and 18DAxxF1. This is
//! logged when the bus opens. A frame the panda refuses is an error of the next
//! [`recv`](crate::Bus::recv), as it is only known later.
//!
//! - **Bitrates** are 10k, 20k, 50k, 100k, 125k, 250k, 500k and 1M, and for data also 2M and
//!   5M. Without any, the panda keeps those it has.
//! - **Remote frames** can't be sent.
//! - **When it closes**, the panda is put in its silent mode.

use std::io;
use std::sync::Arc;
use std::time::Duration;

use super::device::{self, Device, Found, Request, Selector};
use super::{
    Driver, Line, Lines, Port, READ_TIMEOUT, Shared, UsbBus, already_open, make_id, setup_error,
    u32_at, write_frame,
};
use crate::detect::{DetectOptions, Detected};
use crate::frame::{dlc_to_len, len_to_dlc};
use crate::wire::lock;
use crate::{
    Bus, BusConfig, BusInfo, BusState, Capabilities, DataFrame, Error, ErrorKind, FdFrame, Frame,
    IdExt as _, Options, Protocol, Result, Timestamp, Timing,
};

const NAME: &str = "panda";
const IDS: [(u16, u16); 2] = [(0xBBAA, 0xDDCC), (0x3801, 0xDDCC)];
const BUSES: u8 = 3;
/// The number of a line that has all buses.
const ALL: u8 = 0xFF;
const ENDPOINT_IN: u8 = 0x81;
const ENDPOINT_OUT: u8 = 0x03;
const READ_SIZE: usize = 16_384;

const RESET_COMMUNICATIONS: u8 = 0xC0;
const HARDWARE_TYPE: u8 = 0xC1;
const HEALTH: u8 = 0xD2;
const SET_SAFETY_MODE: u8 = 0xDC;
const PACKET_VERSIONS: u8 = 0xDD;
const SET_SPEED: u8 = 0xDE;
const SET_POWER_SAVE: u8 = 0xE7;
const SET_FD_AUTO: u8 = 0xE8;
const CLEAR: u8 = 0xF1;
const DISABLE_HEARTBEAT: u8 = 0xF8;
const SET_DATA_SPEED: u8 = 0xF9;

const SILENT: u16 = 0;
const ELM327: u16 = 3;
const ALL_OUTPUT: u16 = 17;
/// Where the panda's health report has the safety mode.
const SAFETY_MODE_AT: usize = 31;
/// Of the packet layout that this was written for: the start of a hash.
const PACKET_VERSION: u32 = 0x83E4_60B9;
/// Those with CAN FD, which the protocol is for.
const HARDWARE: [(u8, &str); 4] = [
    (0x07, "red panda"),
    (0x09, "tres"),
    (0x0A, "cuatro"),
    (0xB1, "body"),
];
const BITRATES: [u32; 8] = [
    10_000, 20_000, 50_000, 100_000, 125_000, 250_000, 500_000, 1_000_000,
];
const DATA_ONLY_BITRATES: [u32; 2] = [2_000_000, 5_000_000];

/// How to open a [`UsbBus`] with this protocol.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct PandaConfig {
    /// The panda's serial number, or empty for the first one.
    pub serial: String,
    /// Which of its buses, or `None` for all.
    pub bus: Option<u8>,
    /// The bitrate, or `None` for the one it has.
    pub bitrate: Option<u32>,
    /// The data bitrate; the nominal one if `None`.
    pub data_bitrate: Option<u32>,
    /// Whether CAN FD frames can be sent. They are always received.
    pub fd: bool,
    /// Whether to only listen.
    pub listen_only: bool,
    /// Whether to receive the frames this bus sends.
    pub receive_own_messages: bool,
}

impl PandaConfig {
    /// All buses of a panda, with the bitrates that it has.
    pub fn new(serial: impl Into<String>) -> Self {
        Self {
            serial: serial.into(),
            bus: None,
            bitrate: None,
            data_bitrate: None,
            fd: false,
            listen_only: false,
            receive_own_messages: false,
        }
    }

    /// Opens the bus.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Initialization`] if there is no such panda or it is in use, and
    /// [`ErrorKind::InvalidInput`] for a bitrate it doesn't have.
    pub fn open(&self) -> Result<UsbBus> {
        self.check()?;
        let selector = if self.serial.is_empty() {
            Selector::First
        } else {
            Selector::Serial(self.serial.clone())
        };
        self.open_device(&selector.select(NAME, device::list(NAME, &IDS)?)?)
    }

    fn check(&self) -> Result<()> {
        if self.bus.is_some_and(|bus| bus >= BUSES) {
            return Err(invalid("a panda has the buses 0 to 2"));
        }
        let list = |rates: &[u32]| {
            let rates: Vec<String> = rates.iter().map(ToString::to_string).collect();
            rates.join(", ")
        };
        if self.bitrate.is_some_and(|b| !BITRATES.contains(&b)) {
            let message = format!("the bitrate must be one of {}", list(&BITRATES));
            return Err(invalid(&message));
        }
        let known = |b| BITRATES.contains(&b) || DATA_ONLY_BITRATES.contains(&b);
        if self.data_bitrate.is_some_and(|b| !known(b)) {
            let (all, more) = (list(&BITRATES), list(&DATA_ONLY_BITRATES));
            return Err(invalid(&format!(
                "the data bitrate must be one of {all}, {more}"
            )));
        }
        Ok(())
    }

    fn open_device(&self, found: &Found) -> Result<UsbBus> {
        static OPEN: Shared<Panda> = Shared::new();
        self.check()?;
        OPEN.open(
            NAME,
            found,
            |device| {
                self.set_up(device).inspect_err(|e| {
                    // It may already allow sending.
                    if e.kind() != ErrorKind::Unsupported {
                        let _ = out(device, SET_SAFETY_MODE, SILENT, 0);
                    }
                })?;
                Ok(Receiver::default())
            },
            |device, lines, first| self.start(found, device, lines, first),
        )
    }

    /// What is only done once for a panda.
    fn set_up(&self, device: &dyn Device) -> Result<()> {
        let failed = |e| setup_error(NAME, "setting the panda up", e);
        let hardware = device
            .control_in(request(HARDWARE_TYPE, 0, 0), 0x40)
            .map_err(failed)?;
        let hardware = hardware.first().copied().unwrap_or_default();
        if !HARDWARE.iter().any(|(kind, _)| *kind == hardware) {
            let message = format!(
                "{NAME}: hardware type {hardware:#04X} is not supported, only the red panda and \
                 those in the comma three, 3X and four"
            );
            return Err(Error::new(ErrorKind::Unsupported, message));
        }
        let versions = device.control_in(request(PACKET_VERSIONS, 0, 0), 8);
        let version = versions.ok().and_then(|v| u32_at(&v, 4));
        if version != Some(PACKET_VERSION) {
            log::warn!(
                "{NAME}: its firmware has another version of the protocol than this was written \
                 for; if frames are missing, update it"
            );
        }
        let mode = if self.listen_only { SILENT } else { ALL_OUTPUT };
        for (command, value) in [
            // Else it goes silent after some seconds without a sign of life.
            (DISABLE_HEARTBEAT, 0),
            (SET_POWER_SAVE, 0),
            (SET_SAFETY_MODE, mode),
        ] {
            out(device, command, value, 0).map_err(failed)?;
        }
        if !self.listen_only {
            let health = device
                .control_in(request(HEALTH, 0, 0), 0x40)
                .map_err(failed)?;
            if health.get(SAFETY_MODE_AT).copied().map(u16::from) != Some(ALL_OUTPUT) {
                log::warn!(
                    "{NAME}: its firmware doesn't allow sending every frame, only diagnostic \
                     requests"
                );
                // With 1, bus 1 stays what it is.
                out(device, SET_SAFETY_MODE, ELM327, 1).map_err(failed)?;
            }
        }
        out(device, RESET_COMMUNICATIONS, 0, 0).map_err(failed)?;
        // What it received before.
        out(device, CLEAR, 0xFFFF, 0).map_err(failed)
    }

    fn start(
        &self,
        found: &Found,
        device: &dyn Device,
        lines: &Lines<Panda>,
        first: bool,
    ) -> Result<(u8, Arc<Panda>, BusInfo)> {
        let number = self.bus.unwrap_or(ALL);
        {
            let lines = lock(lines);
            let taken = lines.keys().any(|n| *n == number || *n == ALL) || number == ALL;
            if taken && !lines.is_empty() {
                let bus = self.bus.map_or("0 to 2".to_owned(), |bus| bus.to_string());
                return Err(already_open(NAME, &bus));
            }
            if !first && lines.values().any(|l| l.listen_only != self.listen_only) {
                return Err(invalid(
                    "`listen_only` has to be the same for all buses of a panda",
                ));
            }
        }
        let failed = |e| setup_error(NAME, "setting the bitrate", e);
        let buses = self.bus.map_or(0..BUSES, |bus| bus..bus + 1);
        for bus in buses.map(u16::from) {
            out(device, SET_FD_AUTO, bus, 0).map_err(failed)?;
            if let Some(bitrate) = self.bitrate {
                out(device, SET_SPEED, bus, speed(bitrate)).map_err(failed)?;
            }
            if let Some(bitrate) = self.data_bitrate.or(self.bitrate).filter(|_| self.fd) {
                out(device, SET_DATA_SPEED, bus, speed(bitrate)).map_err(failed)?;
            }
        }
        let channel = match self.bus {
            Some(bus) => format!("{}@{bus}", found.serial),
            None => found.serial.clone(),
        };
        let line = Arc::new(Panda {
            port: Port::new(
                NAME,
                u32::from(self.bus.unwrap_or(0)),
                self.receive_own_messages,
            ),
            bus: self.bus,
            listen_only: self.listen_only,
        });
        lock(lines).insert(number, Arc::clone(&line));
        let mut capabilities = Capabilities::OWN_MESSAGES | Capabilities::CONFIGURE;
        capabilities.set(Capabilities::FD, self.fd);
        let protocol = if self.fd {
            Protocol::Fd
        } else {
            Protocol::Classic
        };
        let mut info = BusInfo::new(NAME, channel, protocol)
            .with_capabilities(capabilities)
            .with_device(found.describe("panda"));
        info.bitrate = self.bitrate;
        info.data_bitrate = self.data_bitrate.or(self.bitrate).filter(|_| self.fd);
        Ok((number, line, info))
    }
}

fn invalid(what: &str) -> Error {
    Error::new(ErrorKind::InvalidInput, format!("{NAME}: {what}"))
}

impl TryFrom<&BusConfig> for PandaConfig {
    type Error = Error;

    fn try_from(config: &BusConfig) -> Result<Self> {
        if matches!(config.timing, Some(Timing::Classic(_) | Timing::Fd(_))) {
            return Err(invalid("a panda takes bitrates, but no bit timing"));
        }
        let (serial, bus) = match config.channel.rsplit_once('@') {
            Some((serial, bus)) => {
                let number = bus.trim().parse().ok().filter(|bus| *bus < BUSES);
                let bus = number.ok_or_else(|| {
                    invalid(&format!("a panda has the buses 0 to 2, not `{bus}`"))
                })?;
                (serial, Some(bus))
            }
            None => (config.channel.as_str(), None),
        };
        let mut options = Options::new(config);
        let listen_only = options.bool("listen_only")?.unwrap_or(false);
        options.finish();
        Ok(Self {
            serial: serial.trim().into(),
            bus,
            bitrate: config.nominal_bitrate(),
            data_bitrate: config.data_bitrate(),
            fd: config.is_fd(),
            listen_only,
            receive_own_messages: config.receive_own_messages,
        })
    }
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    Ok(Box::new(PandaConfig::try_from(config)?.open()?))
}

pub(crate) fn detect(_: &DetectOptions) -> Result<Vec<Detected>> {
    let found = device::list(NAME, &IDS)?;
    let detected = found.iter().map(|found| {
        let config = BusConfig::new(NAME, found.serial.as_str());
        Detected::new(config, found.describe("panda"))
    });
    Ok(detected.collect())
}

const fn request(request: u8, value: u16, index: u16) -> Request {
    Request {
        to_interface: false,
        request,
        value,
        index,
    }
}

fn out(device: &dyn Device, command: u8, value: u16, index: u16) -> io::Result<()> {
    device.control_out(request(command, value, index), &[])
}

/// In the panda's unit.
fn speed(bitrate: u32) -> u16 {
    u16::try_from(bitrate / 100).unwrap_or(u16::MAX)
}

/// The size of a packet's header.
const HEADER: usize = 6;

/// A packet with a frame.
#[derive(Debug, Clone, PartialEq)]
struct Packet {
    bus: u8,
    frame: Frame,
    /// It was sent by the panda.
    returned: bool,
    /// The safety mode didn't allow it.
    rejected: bool,
}

fn checksum(bytes: &[u8]) -> u8 {
    bytes.iter().fold(0, |sum, byte| sum ^ byte)
}

fn encode(bus: u8, frame: &Frame) -> Vec<u8> {
    let word = frame
        .id()
        .map_or(0, |id| id.as_raw() << 3 | u32::from(id.is_extended()) << 2);
    let dlc = len_to_dlc(frame.len()).unwrap_or_default();
    let fd = matches!(frame, Frame::Fd(_));
    let mut bytes = vec![dlc << 4 | bus << 1 | u8::from(fd)];
    bytes.extend(word.to_le_bytes());
    bytes.push(checksum(&bytes) ^ checksum(frame.data()));
    bytes.extend(frame.data());
    bytes
}

/// Received bytes, in which a packet can go on in the next transfer.
#[derive(Default)]
struct Parser {
    buffer: Vec<u8>,
}

impl Parser {
    /// The packets that are complete now, and whether there was something else.
    fn feed(&mut self, bytes: &[u8]) -> (Vec<Packet>, bool) {
        self.buffer.extend_from_slice(bytes);
        let (mut packets, mut at, mut damaged) = (Vec::new(), 0, false);
        while let Some(header) = self.buffer.get(at..at + HEADER) {
            let len = dlc_to_len(header[0] >> 4).unwrap_or_default();
            let Some(packet) = self.buffer.get(at..at + HEADER + len) else {
                break;
            };
            if checksum(packet) != 0 {
                // Nothing tells where the next one starts, except that a transfer often does.
                damaged = true;
                at = self.buffer.len();
                break;
            }
            match decode(packet) {
                Some(packet) => packets.push(packet),
                None => damaged = true,
            }
            at += HEADER + len;
        }
        self.buffer.drain(..at);
        (packets, damaged)
    }
}

fn decode(packet: &[u8]) -> Option<Packet> {
    let word = u32_at(packet, 1)?;
    let id = make_id(word >> 3, word & 4 != 0)?;
    let data = packet.get(HEADER..)?;
    let frame = if packet[0] & 1 != 0 {
        // The panda doesn't say, but always switches when it sends.
        FdFrame::new(id, data).ok()?.with_brs(true).into()
    } else {
        DataFrame::new(id, data).ok()?.into()
    };
    Some(Packet {
        bus: packet[0] >> 1 & 7,
        frame,
        returned: word & 2 != 0,
        rejected: word & 1 != 0,
    })
}

/// One open bus, or all of them.
struct Panda {
    port: Port,
    bus: Option<u8>,
    listen_only: bool,
}

impl Line for Panda {
    fn port(&self) -> &Port {
        &self.port
    }

    fn state(&self) -> Option<BusState> {
        self.listen_only.then_some(BusState::ListenOnly)
    }

    fn send(&self, device: &dyn Device, frame: &Frame, timeout: Option<Duration>) -> Result<()> {
        if matches!(frame, Frame::Remote(_)) {
            return Err(Error::new(
                ErrorKind::Unsupported,
                "a panda can't send remote frames",
            ));
        }
        let bytes = encode(self.bus.unwrap_or(0), frame);
        write_frame(device, &self.port, Some(ENDPOINT_OUT), &bytes, timeout)
    }

    fn stop(&self, _device: &dyn Device) {}
}

impl Panda {
    fn take(&self, packet: Packet, now: Timestamp) {
        let id = packet.frame.id().map_or(0, |id| id.as_raw());
        if packet.rejected {
            self.port.queue.push_error(Error::new(
                ErrorKind::Operation,
                format!("the panda's safety mode doesn't allow sending to {id:X}"),
            ));
            return;
        }
        let msg = crate::Message::new(packet.frame, now).with_channel(u32::from(packet.bus));
        if !packet.returned {
            self.port.queue.push(msg);
        } else if self.port.own_messages {
            self.port
                .queue
                .push(msg.with_direction(crate::Direction::Tx));
        }
    }
}

#[derive(Default)]
struct Receiver {
    parser: Parser,
    warned: bool,
}

impl Driver<Panda> for Receiver {
    fn receive(&mut self, device: &dyn Device, lines: &Lines<Panda>) -> io::Result<()> {
        let bytes = device.read(Some(ENDPOINT_IN), READ_SIZE, READ_TIMEOUT)?;
        let now = Timestamp::now();
        let (packets, damaged) = self.parser.feed(&bytes);
        if damaged && !std::mem::replace(&mut self.warned, true) {
            log::warn!("{NAME}: skipped received bytes that make no sense");
        }
        for packet in packets {
            let lines = lock(lines);
            let line = lines.get(&packet.bus).or_else(|| lines.get(&ALL)).cloned();
            drop(lines);
            if let Some(line) = line {
                line.take(packet, now);
            }
        }
        Ok(())
    }

    fn finish(&mut self, device: &dyn Device) {
        if let Err(e) = out(device, SET_SAFETY_MODE, SILENT, 0) {
            log::debug!("{NAME}: can't make it silent: {e}");
        }
    }
}

#[cfg(test)]
mod tests;
