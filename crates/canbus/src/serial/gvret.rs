//! Adapters that speak the binary protocol GVRET, as `SavvyCAN` does: ESP32RET, the Macchina
//! M2, and the `CANDue`.
//!
//! The interface name is `gvret`. The channel is the serial port, or `socket://HOST:PORT` for
//! ESP32RET over a wireless network, usually `socket://192.168.4.1:23`. Adapters with several buses take the
//! number of the bus after an `@`: `COM5@1`. It is 0 otherwise. These options are read from
//! [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `listen_only` | false | only listen, and don't acknowledge frames |
//! | `serial_baudrate` | 1000000 | the speed of the serial port |
//! | `timeout` | 2.0 | how many seconds the adapter may take to answer |
//! | `rtscts` | false | hardware flow control |
//!
//! - **The bitrate** and the listen-only mode are set for this bus only, and only buses 0
//!   and 1 have them. If neither is given, the adapter keeps its settings.
//! - **Remote and CAN FD frames** are not supported.
//! - **Several programs or buses** can't share a serial port. For both buses of an adapter
//!   at once, connect over TCP, if it accepts two connections.

use std::time::{Duration, Instant};

use super::{BusProtocol, Item, Link, Port, SerialBus, Step, make_id, split_channel};
use crate::clock::DeviceClock;
use crate::{
    Bus, BusConfig, BusInfo, Capabilities, DataFrame, Error, ErrorKind, Frame, IdExt as _, Options,
    Protocol, Result, Value,
};

const NAME: &str = "gvret";
/// Twice this switches from text to the binary protocol.
const BINARY: u8 = 0xE7;
const START: u8 = 0xF1;
const FRAME: u8 = 0x00;
const SET_BUSES: u8 = 0x05;
const GET_BUSES: u8 = 0x06;
const GET_DEVICE: u8 = 0x07;
const KEEPALIVE: u8 = 0x09;
const GET_BUS_COUNT: u8 = 0x0C;
const EXTENDED: u32 = 0x8000_0000;
/// Up to the data of a received frame.
const HEADER: usize = 11;
const SPEED_GIVEN: u32 = 0x8000_0000;
const SPEED_ENABLE: u32 = 0x4000_0000;
const SPEED_LISTEN_ONLY: u32 = 0x2000_0000;
const SPEED_MASK: u32 = 0x000F_FFFF;
/// How many buses can be configured.
const CONFIGURABLE: u8 = 2;
/// Some firmware stops after a while without a sign of life.
const KEEPALIVE_PERIOD: Duration = Duration::from_secs(1);

/// How to open a [`SerialBus`] with this protocol.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct GvretConfig {
    /// The serial port.
    pub port: Port,
    /// Which of the adapter's buses to use, from 0.
    pub bus: u8,
    /// The bitrate, or `None` for the one it has.
    pub bitrate: Option<u32>,
    /// Whether to only listen.
    pub listen_only: bool,
    /// How long the adapter may take to answer.
    pub timeout: Duration,
    /// Whether to receive the frames this bus sends.
    pub receive_own_messages: bool,
}

impl GvretConfig {
    /// Bus 0 of an adapter, with the settings that it has.
    pub fn new(address: impl Into<String>) -> Self {
        Self {
            port: Port::new(address, 1_000_000),
            bus: 0,
            bitrate: None,
            listen_only: false,
            timeout: Duration::from_secs(2),
            receive_own_messages: false,
        }
    }

    /// Opens the bus.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Initialization`] if the port can't be opened, no such adapter answers,
    /// or it doesn't have this bus, and [`ErrorKind::InvalidInput`] for a bitrate above
    /// 1 Mbit/s.
    pub fn open(&self) -> Result<SerialBus> {
        if self.bitrate.is_some_and(|b| b == 0 || b > 1_000_000) {
            return Err(Error::new(
                ErrorKind::InvalidInput,
                format!("{NAME}: the bitrate can be at most 1000000"),
            ));
        }
        let mut link = Link::open(NAME, &self.port, decode)?;
        let device = self.ask(&mut link)?;
        if self.bus >= device.count.max(1) {
            return Err(link.error(format!(
                "there is no bus {}, as the adapter has {} (from 0)",
                self.bus, device.count
            )));
        }
        let mut current = device.buses.get(usize::from(self.bus)).copied();
        if self.bitrate.is_some() || self.listen_only {
            let mut buses = device.buses;
            let Some(bus) = buses.get_mut(usize::from(self.bus)) else {
                return Err(link.error(format!(
                    "only buses 0 to {} have a bitrate and a listen-only mode that can be set",
                    CONFIGURABLE - 1
                )));
            };
            *bus = Settings {
                enabled: true,
                listen_only: self.listen_only,
                bitrate: self.bitrate.unwrap_or(bus.bitrate),
            };
            current = Some(*bus);
            link.write(&set_buses(&buses))?;
        }
        let channel = if self.bus == 0 {
            self.port.address.clone()
        } else {
            format!("{}@{}", self.port.address, self.bus)
        };
        let mut info = BusInfo::new(NAME, &*channel, Protocol::Classic).with_capabilities(
            Capabilities::OWN_MESSAGES
                | Capabilities::CONFIGURE
                | Capabilities::HARDWARE_TIMESTAMPS,
        );
        if let Some(settings) = current.filter(|s| s.bitrate > 0) {
            info = info.with_bitrate(settings.bitrate);
        }
        if let Some(build) = device.build {
            info = info
                .with_device("GVRET adapter")
                .with_firmware(format!("build {build}"));
        }
        let bus = self.bus;
        link.into_bus(BusProtocol {
            listen_only: current.is_some_and(|s| s.listen_only),
            receive_own_messages: self.receive_own_messages,
            clock: Some(DeviceClock::new(1000, 1 << 32)),
            only_bus: bus,
            keepalive: Some((vec![START, KEEPALIVE], KEEPALIVE_PERIOD)),
            ..BusProtocol::new(info, Box::new(move |frame| encode(frame, bus)))
        })
    }

    /// Switches to the binary protocol, and asks what the adapter is.
    fn ask(&self, link: &mut Link<Reply>) -> Result<Device> {
        let questions = [
            BINARY,
            BINARY,
            START,
            GET_BUS_COUNT,
            START,
            GET_DEVICE,
            START,
            GET_BUSES,
        ];
        let end = Instant::now() + self.timeout;
        let mut device = Device {
            count: CONFIGURABLE,
            build: None,
            buses: [Settings::default(); 2],
        };
        loop {
            // Again, as some start anew when their port is opened.
            link.write(&questions)?;
            let left = end.saturating_duration_since(Instant::now());
            let buses = link.answer(left.min(Duration::from_millis(500)), |reply| {
                match reply {
                    Reply::BusCount(count) => device.count = count,
                    Reply::Build(build) => device.build = Some(build),
                    Reply::Buses(buses) => return Some(buses),
                    Reply::Other => {}
                }
                None
            })?;
            if let Some(buses) = buses {
                device.buses = buses;
                return Ok(device);
            }
            if Instant::now() >= end {
                return Err(link.error("no adapter with GVRET firmware answers"));
            }
        }
    }
}

struct Device {
    count: u8,
    build: Option<u16>,
    buses: [Settings; 2],
}

impl TryFrom<&BusConfig> for GvretConfig {
    type Error = Error;

    fn try_from(config: &BusConfig) -> Result<Self> {
        super::check_classic(NAME, config)?;
        let mut options = Options::new(config);
        let (address, bus) = split_channel(&config.channel);
        let invalid = |what: &str| Error::new(ErrorKind::InvalidInput, format!("{NAME}: {what}"));
        let mut this = Self::new(address);
        this.bus = u8::try_from(bus.unwrap_or(0))
            .map_err(|_| invalid("the number after `@` is the adapter's bus, such as 1"))?;
        if let Some(baud_rate) = options.int("serial_baudrate")? {
            this.port.baud_rate = baud_rate;
        }
        this.port.rtscts = options.bool("rtscts")?.unwrap_or(false);
        this.listen_only = options.bool("listen_only")?.unwrap_or(false);
        if let Some(value) = options.get("timeout") {
            let timeout = match value {
                Value::Float(seconds) => Duration::try_from_secs_f64(*seconds).ok(),
                _ => value
                    .as_int()
                    .and_then(|n| u64::try_from(n).ok())
                    .map(Duration::from_secs),
            };
            this.timeout =
                timeout.ok_or_else(|| invalid("`timeout` must be a number of seconds"))?;
        }
        options.finish();
        this.bitrate = config.nominal_bitrate();
        this.receive_own_messages = config.receive_own_messages;
        Ok(this)
    }
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    Ok(Box::new(GvretConfig::try_from(config)?.open()?))
}

/// The settings of one bus.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Settings {
    enabled: bool,
    listen_only: bool,
    bitrate: u32,
}

/// What the adapter answers.
#[derive(Debug, PartialEq)]
enum Reply {
    BusCount(u8),
    Build(u16),
    Buses([Settings; 2]),
    Other,
}

fn set_buses(buses: &[Settings; 2]) -> Vec<u8> {
    let mut bytes = vec![START, SET_BUSES];
    for bus in buses {
        let mut speed = SPEED_GIVEN | bus.bitrate & SPEED_MASK;
        if bus.enabled {
            speed |= SPEED_ENABLE;
        }
        if bus.listen_only {
            speed |= SPEED_LISTEN_ONLY;
        }
        bytes.extend(speed.to_le_bytes());
    }
    bytes
}

fn encode(frame: &Frame, bus: u8) -> Result<Vec<u8>> {
    let Frame::Data(frame) = frame else {
        return Err(Error::new(
            ErrorKind::Unsupported,
            format!("{NAME} can only send classic data frames"),
        ));
    };
    let extended = if frame.id().is_extended() {
        EXTENDED
    } else {
        0
    };
    let mut bytes = vec![START, FRAME];
    bytes.extend((frame.id().as_raw() | extended).to_le_bytes());
    bytes.extend([bus, u8::try_from(frame.len()).unwrap_or(8)]);
    bytes.extend(frame.data());
    // A checksum that nobody looks at.
    bytes.push(0);
    Ok(bytes)
}

fn decode(bytes: &[u8]) -> Step<Reply> {
    if bytes[0] != START {
        // Such as the text it writes before it switches to the binary protocol.
        let garbage = bytes.iter().position(|b| *b == START);
        return Step::Skip(garbage.unwrap_or(bytes.len()));
    }
    let Some(&command) = bytes.get(1) else {
        return Step::Incomplete;
    };
    // The size of the answers, without these two bytes.
    let size = match command {
        FRAME => return decode_frame(bytes),
        0x01 => 4, // the adapter's time
        GET_BUSES => 10,
        GET_DEVICE => 6,
        KEEPALIVE => 2,
        GET_BUS_COUNT => 1,
        _ => return Step::Skip(1),
    };
    let Some(body) = bytes.get(2..2 + size) else {
        return Step::Incomplete;
    };
    let reply = match command {
        GET_BUS_COUNT => Reply::BusCount(body[0]),
        GET_DEVICE => Reply::Build(u16::from_le_bytes([body[0], body[1]])),
        GET_BUSES => {
            let settings = |at: usize| Settings {
                enabled: body[at] & 0x01 != 0,
                listen_only: body[at] & 0x10 != 0,
                bitrate: u32::from_le_bytes([
                    body[at + 1],
                    body[at + 2],
                    body[at + 3],
                    body[at + 4],
                ]),
            };
            Reply::Buses([settings(0), settings(5)])
        }
        _ => Reply::Other,
    };
    Step::Item(2 + size, Item::Reply(reply))
}

fn decode_frame(bytes: &[u8]) -> Step<Reply> {
    let Some((header, rest)) = bytes.split_first_chunk::<HEADER>() else {
        return Step::Incomplete;
    };
    let micros = u32::from_le_bytes([header[2], header[3], header[4], header[5]]);
    let id = u32::from_le_bytes([header[6], header[7], header[8], header[9]]);
    let (len, bus) = (usize::from(header[10] & 0x0F), header[10] >> 4);
    let extended = id & EXTENDED != 0;
    let Some(id) = make_id(id & !EXTENDED, extended).filter(|_| len <= 8) else {
        return Step::Skip(1);
    };
    // With the checksum.
    if rest.len() <= len {
        return Step::Incomplete;
    }
    match DataFrame::new(id, &rest[..len]) {
        Ok(frame) => Step::Item(
            HEADER + len + 1,
            Item::Frame {
                frame: frame.into(),
                ticks: Some(micros.into()),
                bus,
            },
        ),
        Err(_) => Step::Skip(1),
    }
}

#[cfg(test)]
mod tests {
    use proptest::prelude::*;

    use super::super::testing::{all, any_data_frame};
    use super::*;
    use crate::id;

    #[test]
    fn known_bytes() {
        let id = id::extended(0x18FE_F100).unwrap();
        let frame = DataFrame::new(id, &[1, 2, 3]).unwrap().into();
        assert_eq!(
            encode(&frame, 1).unwrap(),
            [0xF1, 0, 0, 0xF1, 0xFE, 0x98, 1, 3, 1, 2, 3, 0]
        );
        let bus = |enabled, listen_only, bitrate| Settings {
            enabled,
            listen_only,
            bitrate,
        };
        let set = set_buses(&[bus(true, true, 500_000), bus(false, false, 250_000)]);
        assert_eq!(set[2..6], (0xE000_0000u32 + 500_000).to_le_bytes());
        assert_eq!(set[6..], (0x8000_0000u32 + 250_000).to_le_bytes());

        // Text, an unknown command, and a frame of bus 2 that has a start byte in its data.
        let mut bytes = b"GVRET console\r\n".to_vec();
        bytes.extend([0xF1, 0x0C, 3, 0xF1, 0x7E]);
        bytes.extend([
            0xF1, 0, 0x40, 0x42, 0x0F, 0, 0x23, 1, 0, 0, 0x22, 0xAA, 0xF1, 0,
        ]);
        bytes.extend([0xF1, 0x09, 0xDE, 0xAD, 0xF1, 0x07, 0x8A, 2, 1, 0, 0, 0]);
        bytes.extend([0xF1, 0x06, 0x11, 0x20, 0xA1, 7, 0, 0, 0x90, 0xD0, 3, 0]);
        let frame = DataFrame::new(id::standard(0x123).unwrap(), &[0xAA, 0xF1]).unwrap();
        let expected = vec![
            Item::Reply(Reply::BusCount(3)),
            Item::Frame {
                frame: frame.into(),
                ticks: Some(1_000_000),
                bus: 2,
            },
            Item::Reply(Reply::Other),
            Item::Reply(Reply::Build(650)),
            Item::Reply(Reply::Buses([
                bus(true, true, 500_000),
                bus(false, false, 250_000),
            ])),
        ];
        assert_eq!(all(decode, &bytes), (expected, 17));
    }

    /// What an adapter sends for a frame that it received.
    fn received(frame: &Frame) -> Vec<u8> {
        let id = frame.id().unwrap();
        let extended = if id.is_extended() { EXTENDED } else { 0 };
        let mut bytes = vec![START, FRAME, 1, 2, 3, 4];
        bytes.extend((id.as_raw() | extended).to_le_bytes());
        bytes.push(u8::try_from(frame.len()).unwrap());
        bytes.extend(frame.data());
        bytes.push(0);
        bytes
    }

    proptest! {
        #![proptest_config(ProptestConfig { failure_persistence: None, ..Default::default() })]

        #[test]
        fn round_trips(frames in prop::collection::vec(any_data_frame(), 1..5), piece in 1..20usize) {
            super::super::testing::round_trip(decode, received, &frames, piece);
        }

        /// It has no checksum or end, so noise can also swallow what follows.
        #[test]
        fn any_bytes(noise in prop::collection::vec(prop_oneof![Just(START), 0..13u8, any::<u8>()], 0..60)) {
            let frame = DataFrame::new(id::standard(1).unwrap(), &[7]).unwrap().into();
            super::super::testing::survives(decode, &noise, received, &frame);
        }
    }
}
