//! python-can's own protocol for serial lines, for simple gateways and for connecting two
//! programs.
//!
//! The interface name is `serial`. The channel is the serial port. These options are read
//! from [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `baudrate` | 115200 | the speed of the serial port |
//! | `rtscts` | false | hardware flow control |
//!
//! - **Messages** are `AA`, a time in milliseconds (4 bytes), the DLC, the identifier (4
//!   bytes, with the flags that Linux has for extended, remote and error frames), the data,
//!   and `BB`. Numbers have their lowest byte first.
//! - **The bitrate** is whatever is behind the serial line has.
//! - **Times** are those of the sender, unless it sends 0, as python-can does for messages
//!   without one.

use std::time::Instant;

use super::{BusProtocol, Item, Link, Port, SerialBus, Step, make_id, remote_data};
use crate::clock::DeviceClock;
use crate::detect::{DetectOptions, Detected};
use crate::{
    Bus, BusConfig, BusInfo, Capabilities, DataFrame, Error, ErrorClass, ErrorFrame, Frame,
    IdExt as _, Options, Protocol, RemoteFrame, Result,
};

const NAME: &str = "serial";
const START: u8 = 0xAA;
const END: u8 = 0xBB;
/// Up to the data.
const HEADER: usize = 10;
const EXTENDED: u32 = 0x8000_0000;
const REMOTE: u32 = 0x4000_0000;
const ERROR: u32 = 0x2000_0000;
const ID_MASK: u32 = 0x1FFF_FFFF;

/// How to open a [`SerialBus`] with this protocol.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct FramedConfig {
    /// The serial port.
    pub port: Port,
    /// Whether to receive the frames this bus sends.
    pub receive_own_messages: bool,
}

impl FramedConfig {
    /// A bus on a port at 115200 baud.
    pub fn new(address: impl Into<String>) -> Self {
        Self {
            port: Port::new(address, 115_200),
            receive_own_messages: false,
        }
    }

    /// Opens the bus.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Initialization`](crate::ErrorKind::Initialization) if the port can't be opened.
    pub fn open(&self) -> Result<SerialBus> {
        let link = Link::<()>::open(NAME, &self.port, decode)?;
        let info = BusInfo::new(NAME, &*self.port.address, Protocol::Classic).with_capabilities(
            Capabilities::OWN_MESSAGES
                | Capabilities::ERROR_FRAMES
                | Capabilities::HARDWARE_TIMESTAMPS,
        );
        let start = Instant::now();
        let encode = move |frame: &Frame| {
            // Not 0, which would mean that there is none.
            let millis = start.elapsed().as_millis() % u128::from(u32::MAX) + 1;
            Ok(encode(frame, u32::try_from(millis).unwrap_or(u32::MAX)))
        };
        link.into_bus(BusProtocol {
            receive_own_messages: self.receive_own_messages,
            clock: Some(DeviceClock::new(1_000_000, 1 << 32)),
            ..BusProtocol::new(info, Box::new(encode))
        })
    }
}

impl TryFrom<&BusConfig> for FramedConfig {
    type Error = Error;

    fn try_from(config: &BusConfig) -> Result<Self> {
        super::check_classic(NAME, config)?;
        let mut options = Options::new(config);
        let port = super::port(config, &mut options, &["baudrate"], 115_200)?;
        options.finish();
        if config.nominal_bitrate().is_some() {
            log::warn!(
                "{NAME}: the bitrate can't be set from here; `baudrate` is the serial port's speed"
            );
        }
        Ok(Self {
            port,
            receive_own_messages: config.receive_own_messages,
        })
    }
}

/// Every serial port, as any of them can be used.
pub(crate) fn detect(_: &DetectOptions) -> Result<Vec<Detected>> {
    super::detect_ports("serial", |_| true)
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    Ok(Box::new(FramedConfig::try_from(config)?.open()?))
}

fn encode(frame: &Frame, millis: u32) -> Vec<u8> {
    let mut id = frame.id().map_or(0, |id| {
        id.as_raw() | if id.is_extended() { EXTENDED } else { 0 }
    });
    let zeros = [0; 8];
    let data = if let Frame::Remote(f) = frame {
        id |= REMOTE;
        // python-can reads this many bytes, although it doesn't send them.
        &zeros[..f.dlc().min(8).into()]
    } else {
        frame.data()
    };
    let mut bytes = vec![START];
    bytes.extend(millis.to_le_bytes());
    bytes.push(u8::try_from(data.len()).unwrap_or(8));
    bytes.extend(id.to_le_bytes());
    bytes.extend(data);
    bytes.push(END);
    bytes
}

fn decode(bytes: &[u8]) -> Step<()> {
    if bytes[0] != START {
        let garbage = bytes.iter().position(|b| *b == START);
        return Step::Skip(garbage.unwrap_or(bytes.len()));
    }
    if bytes.get(5).is_some_and(|dlc| *dlc > 8) {
        return Step::Skip(1);
    }
    let Some((header, rest)) = bytes.split_first_chunk::<HEADER>() else {
        return Step::Incomplete;
    };
    let millis = u32::from_le_bytes([header[1], header[2], header[3], header[4]]);
    let (dlc, id) = (header[5], [header[6], header[7], header[8], header[9]]);
    let id = u32::from_le_bytes(id);
    let len = if id & REMOTE != 0 {
        remote_data(rest, dlc.into(), END, START)
    } else {
        Some(dlc.into())
    };
    let Some((len, end)) = len.and_then(|len| Some((len, *rest.get(len)?))) else {
        return Step::Incomplete;
    };
    if end != END {
        return Step::Skip(1);
    }
    let frame: Option<Frame> = if id & ERROR != 0 {
        let mut data = [0; 8];
        data[..len].copy_from_slice(&rest[..len]);
        let mut error = ErrorFrame::from_linux(id & ID_MASK, data);
        if error.class.is_empty() {
            // python-can only says that there was one.
            error.class = ErrorClass::BUS_ERROR;
        }
        Some(error.into())
    } else {
        make_id(id & ID_MASK, id & EXTENDED != 0).and_then(|identifier| {
            Some(if id & REMOTE != 0 {
                RemoteFrame::new(identifier, dlc).ok()?.into()
            } else {
                DataFrame::new(identifier, &rest[..len]).ok()?.into()
            })
        })
    };
    match frame {
        Some(frame) => {
            let ticks = (millis != 0).then_some(millis.into());
            Step::Item(HEADER + len + 1, Item::frame(frame, ticks))
        }
        None => Step::Skip(1),
    }
}

#[cfg(test)]
mod tests {
    use proptest::prelude::*;

    use super::super::testing::{all, any_classic_frame, round_trip, survives};
    use super::*;
    use crate::id;

    #[test]
    fn messages_of_python_can() {
        // As its tests have them: 0.42 s, 0x123, and 1.5 s, an extended identifier.
        let bytes = [
            &[0xAA, 0xA4, 1, 0, 0, 2, 0x23, 1, 0, 0, 0xAA, 0xBB, 0xBB][..],
            &[0xAA, 0xDC, 5, 0, 0, 0, 0x01, 0, 0, 0x80, 0xBB],
            // Remote with a DLC but no data, which only python-can's sender writes.
            &[0xAA, 0, 0, 0, 0, 4, 0x01, 0, 0, 0x40, 0xBB],
            // An error frame.
            &[0xAA, 0, 0, 0, 0, 0, 0, 0, 0, 0x20, 0xBB],
        ]
        .concat();
        let std = |raw| id::standard(raw).unwrap();
        let expected = vec![
            Item::frame(
                DataFrame::new(std(0x123), &[0xAA, 0xBB]).unwrap(),
                Some(420),
            ),
            Item::frame(
                DataFrame::new(id::extended(1).unwrap(), &[]).unwrap(),
                Some(1500),
            ),
            Item::frame(RemoteFrame::new(std(1), 4).unwrap(), None),
            Item::frame(ErrorFrame::new(ErrorClass::BUS_ERROR), None),
        ];
        assert_eq!(all(decode, &bytes), (expected, 0));
        let frame = DataFrame::new(std(0x123), &[0xAA, 0xBB]).unwrap();
        assert_eq!(encode(&frame.into(), 420), bytes[..13]);
    }

    #[test]
    fn garbage_is_skipped() {
        let frame: Frame = DataFrame::new(id::standard(1).unwrap(), &[7])
            .unwrap()
            .into();
        let good = encode(&frame, 1);
        let mut no_end = good.clone();
        *no_end.last_mut().unwrap() = 0;
        let long = [0xAA, 0, 0, 0, 0, 9, 0, 0, 0, 0];
        let wrong_id = [0xAA, 0, 0, 0, 0, 0, 0, 8, 0, 0, 0xBB];
        for bad in [&b"text"[..], &no_end, &long, &wrong_id] {
            let (items, skipped) = all(decode, &[bad, &good].concat());
            assert_eq!(items, [Item::frame(frame.clone(), Some(1))]);
            assert_eq!(skipped, bad.len() as u64);
        }
    }

    proptest! {
        #![proptest_config(ProptestConfig { failure_persistence: None, ..Default::default() })]

        #[test]
        fn round_trips(frames in prop::collection::vec(any_classic_frame(), 1..5), piece in 1..20usize) {
            round_trip(decode, |f| encode(f, 1), &frames, piece);
        }

        #[test]
        fn any_bytes(noise in prop::collection::vec(prop_oneof![Just(START), Just(END), any::<u8>()], 0..60)) {
            let frame = DataFrame::new(id::standard(1).unwrap(), &[7]).unwrap().into();
            survives(decode, &noise, |f| encode(f, 1), &frame);
        }
    }
}
