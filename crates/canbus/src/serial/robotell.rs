//! Robotell USB-CAN adapters.
//!
//! The interface name is `robotell`. The channel is the serial port, which `@` and its baud
//! rate can follow. These options are read from [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `tty_baudrate` | 115200 | the baud rate of the serial port |
//! | `rtscts` | false | hardware flow control |
//!
//! The adapter remembers its bitrate, up to 1 Mbit/s, and keeps it if none is given.
//!
//! Every message on the serial line is `AA AA`, 17 bytes, and `55 55`, where `A5` goes
//! before each `AA`, `55` and `A5` in between. The adapter's settings are messages to a
//! channel of their own.

use std::fmt::Write as _;
use std::time::Duration;

use super::{BusProtocol, Item, Link, Port, SerialBus, Step, make_id};
use crate::{
    Bus, BusConfig, BusInfo, Capabilities, DataFrame, Error, ErrorKind, Frame, IdExt as _, Options,
    Protocol, RemoteFrame, Result,
};

const NAME: &str = "robotell";
const HEAD: u8 = 0xAA;
const TAIL: u8 = 0x55;
const ESCAPE: u8 = 0xA5;
/// The identifier, 8 data bytes, their number, the channel, the format, the type, and a
/// checksum.
const SIZE: usize = 17;
const CONFIG_CHANNEL: u8 = 0xFF;
const RESET: u32 = 0x01FF_FEC0;
const BITRATE: u32 = 0x01FF_FED0;
const SERIAL_NUMBER: [u32; 2] = [0x01FF_FFF0, 0x01FF_FFF1];
const MAX_BITRATE: u32 = 1_000_000;
const ANSWER: Duration = Duration::from_secs(1);

/// How to open a [`SerialBus`] with this protocol.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct RobotellConfig {
    /// The serial port.
    pub port: Port,
    /// The bitrate, or `None` for the one it has.
    pub bitrate: Option<u32>,
    /// Whether to receive the frames this bus sends.
    pub receive_own_messages: bool,
}

impl RobotellConfig {
    /// A bus with the bitrate that the adapter has.
    pub fn new(address: impl Into<String>) -> Self {
        Self {
            port: Port::new(address, 115_200),
            bitrate: None,
            receive_own_messages: false,
        }
    }

    /// Opens the bus.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::InvalidInput`] for a bitrate above 1 Mbit/s, and
    /// [`ErrorKind::Initialization`] if the port can't be opened.
    pub fn open(&self) -> Result<SerialBus> {
        if self.bitrate.is_some_and(|b| b > MAX_BITRATE) {
            return Err(Error::new(
                ErrorKind::InvalidInput,
                format!("{NAME}: the bitrate can be at most {MAX_BITRATE}"),
            ));
        }
        let mut link = Link::open(NAME, &self.port, decode)?;
        let mut answers = configure(&mut link, RESET, &[0; 8])?.is_some();
        if let Some(bitrate) = self.bitrate {
            answers |= configure(&mut link, BITRATE, &bitrate.to_le_bytes())?.is_some();
        }
        let mut number = String::new();
        if answers {
            for part in SERIAL_NUMBER {
                link.write(&pack(&config_message(part, &[0; 8], true)))?;
                if let Some(data) = config_answer(&mut link, part)? {
                    for byte in data {
                        let _ = write!(number, "{byte:02X}");
                    }
                }
            }
        } else {
            log::warn!(
                "{NAME}: nothing answers on {}; is this such an adapter?",
                self.port.address
            );
        }
        let mut info = BusInfo::new(NAME, &*self.port.address, Protocol::Classic)
            .with_capabilities(Capabilities::OWN_MESSAGES | Capabilities::CONFIGURE);
        if let Some(bitrate) = self.bitrate {
            info = info.with_bitrate(bitrate);
        }
        if !number.is_empty() {
            info = info.with_device(format!("Robotell USB-CAN, serial number {number}"));
        }
        link.into_bus(BusProtocol {
            receive_own_messages: self.receive_own_messages,
            ..BusProtocol::new(info, Box::new(|frame| Ok(encode(frame))))
        })
    }
}

impl TryFrom<&BusConfig> for RobotellConfig {
    type Error = Error;

    fn try_from(config: &BusConfig) -> Result<Self> {
        super::check_classic(NAME, config)?;
        let mut options = Options::new(config);
        let port = super::port(
            config,
            &mut options,
            &["tty_baudrate", "ttyBaudrate"],
            115_200,
        )?;
        options.finish();
        Ok(Self {
            port,
            bitrate: config.nominal_bitrate(),
            receive_own_messages: config.receive_own_messages,
        })
    }
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    Ok(Box::new(RobotellConfig::try_from(config)?.open()?))
}

/// What a setting has now.
#[derive(Debug, PartialEq)]
struct Setting {
    id: u32,
    data: [u8; 8],
}

fn configure(link: &mut Link<Setting>, id: u32, value: &[u8]) -> Result<Option<[u8; 8]>> {
    link.write(&pack(&config_message(id, value, false)))?;
    config_answer(link, id)
}

fn config_answer(link: &mut Link<Setting>, id: u32) -> Result<Option<[u8; 8]>> {
    link.answer(ANSWER, |setting| (setting.id == id).then_some(setting.data))
}

fn config_message(id: u32, value: &[u8], read: bool) -> [u8; SIZE - 1] {
    message(
        id,
        if read { &[] } else { value },
        value.len(),
        CONFIG_CHANNEL,
        true,
        read,
    )
}

fn message(
    id: u32,
    data: &[u8],
    len: usize,
    channel: u8,
    extended: bool,
    remote: bool,
) -> [u8; SIZE - 1] {
    let mut message = [0; SIZE - 1];
    message[..4].copy_from_slice(&id.to_le_bytes());
    message[4..4 + data.len()].copy_from_slice(data);
    message[12] = u8::try_from(len).unwrap_or(8);
    message[13] = channel;
    message[14] = extended.into();
    message[15] = remote.into();
    message
}

fn encode(frame: &Frame) -> Vec<u8> {
    let (id, extended) = frame
        .id()
        .map_or((0, false), |id| (id.as_raw(), id.is_extended()));
    let len = match frame {
        Frame::Remote(f) => f.dlc().into(),
        _ => frame.len(),
    };
    let remote = matches!(frame, Frame::Remote(_));
    pack(&message(id, frame.data(), len, 0, extended, remote))
}

fn checksum(message: &[u8]) -> u8 {
    message.iter().fold(0, |sum, byte| sum.wrapping_add(*byte))
}

fn pack(message: &[u8; SIZE - 1]) -> Vec<u8> {
    let mut bytes = vec![HEAD, HEAD];
    for byte in message.iter().copied().chain([checksum(message)]) {
        if matches!(byte, HEAD | TAIL | ESCAPE) {
            bytes.push(ESCAPE);
        }
        bytes.push(byte);
    }
    bytes.extend([TAIL, TAIL]);
    bytes
}

fn decode(bytes: &[u8]) -> Step<Setting> {
    if bytes[0] != HEAD {
        let garbage = bytes.iter().position(|b| *b == HEAD);
        return Step::Skip(garbage.unwrap_or(bytes.len()));
    }
    match bytes.get(1) {
        None => return Step::Incomplete,
        Some(&HEAD) => {}
        Some(_) => return Step::Skip(1),
    }
    let mut message = [0; SIZE];
    let mut at = 2;
    for to in &mut message {
        let Some(byte) = bytes.get(at) else {
            return Step::Incomplete;
        };
        *to = match *byte {
            ESCAPE => {
                at += 1;
                let Some(byte) = bytes.get(at) else {
                    return Step::Incomplete;
                };
                *byte
            }
            // Another message starts, or this one is too short.
            HEAD | TAIL => return Step::Skip(1),
            byte => byte,
        };
        at += 1;
    }
    match bytes.get(at..at + 2) {
        None if bytes.get(at).is_none_or(|b| *b == TAIL) => return Step::Incomplete,
        Some(&[TAIL, TAIL]) => {}
        _ => return Step::Skip(1),
    }
    let used = at + 2;
    match unpack(&message) {
        Some(item) => Step::Item(used, item),
        None => Step::Skip(used),
    }
}

fn unpack(message: &[u8; SIZE]) -> Option<Item<Setting>> {
    let (body, sum) = message.split_at(SIZE - 1);
    if checksum(body) != sum[0] {
        return None;
    }
    let id = u32::from_le_bytes(*body.first_chunk()?);
    let data: [u8; 8] = *body[4..].first_chunk()?;
    if body[13] == CONFIG_CHANNEL {
        return Some(Item::Reply(Setting { id, data }));
    }
    let (len, extended, remote) = (body[12], body[14] == 1, body[15] == 1);
    let id = make_id(id, extended)?;
    let frame: Frame = if remote {
        RemoteFrame::new(id, len).ok()?.into()
    } else {
        DataFrame::new(id, data.get(..len.into())?).ok()?.into()
    };
    Some(Item::frame(frame, None))
}

#[cfg(test)]
mod tests {
    use proptest::prelude::*;

    use super::super::testing::{all, any_classic_frame, round_trip, survives};
    use super::*;
    use crate::id;

    /// From the tests of python-can, which were made with an adapter.
    #[test]
    fn messages_of_python_can() {
        let cases: [(Frame, &[u8]); 2] = [
            (
                DataFrame::new(id::extended(0x0c0_7f0b).unwrap(), &[])
                    .unwrap()
                    .into(),
                &[
                    0xAA, 0xAA, 0x0B, 0x7F, 0xC0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0x4B,
                    0x55, 0x55,
                ],
            ),
            // The data and the checksum need escaping.
            (
                DataFrame::new(id::standard(0x55).unwrap(), &[0xAA, 0x55, 0xA5])
                    .unwrap()
                    .into(),
                &[
                    0xAA, 0xAA, 0xA5, 0x55, 0, 0, 0, 0xA5, 0xAA, 0xA5, 0x55, 0xA5, 0xA5, 0, 0, 0,
                    0, 0, 3, 0, 0, 0, 0xFC, 0x55, 0x55,
                ],
            ),
        ];
        for (frame, bytes) in cases {
            assert_eq!(encode(&frame), bytes);
            assert_eq!(all(decode, bytes), (vec![Item::frame(frame, None)], 0));
        }
        // Setting the bitrate to 1 Mbit/s.
        assert_eq!(
            pack(&config_message(BITRATE, &1_000_000u32.to_le_bytes(), false)),
            [
                0xAA, 0xAA, 0xD0, 0xFE, 0xFF, 1, 0x40, 0x42, 0x0F, 0, 0, 0, 0, 0, 4, 0xFF, 1, 0,
                0x63, 0x55, 0x55
            ]
        );
    }

    #[test]
    fn garbage_is_skipped() {
        let frame: Frame = DataFrame::new(id::standard(1).unwrap(), &[7])
            .unwrap()
            .into();
        let good = encode(&frame);
        let mut wrong_sum = good.clone();
        wrong_sum[6] ^= 1;
        let mut too_long = good.clone();
        too_long.insert(5, 0);
        for bad in [&b"text"[..], &wrong_sum, &too_long, &good[..7], &[HEAD]] {
            let (items, skipped) = all(decode, &[bad, &good].concat());
            assert_eq!(items, [Item::frame(frame.clone(), None)], "{bad:02X?}");
            assert_eq!(skipped, bad.len() as u64);
        }
    }

    proptest! {
        #![proptest_config(ProptestConfig { failure_persistence: None, ..Default::default() })]

        #[test]
        fn round_trips(frames in prop::collection::vec(any_classic_frame(), 1..5), piece in 1..30usize) {
            round_trip(decode, encode, &frames, piece);
        }

        #[test]
        fn any_bytes(
            noise in prop::collection::vec(
                prop_oneof![Just(HEAD), Just(TAIL), Just(ESCAPE), any::<u8>()], 0..80),
            frame in any_classic_frame(),
        ) {
            survives(decode, &noise, encode, &frame);
        }
    }
}
