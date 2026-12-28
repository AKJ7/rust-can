//! The text protocol of Lawicel's CANUSB, which many adapters speak: `CANable` with its slcan
//! firmware, `USBtin`, and Arduino sketches.
//!
//! The interface name is `slcan`. The channel is the serial port, which `@` and its baud
//! rate can follow. These options are read from [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `tty_baudrate` | 115200 | the baud rate of the serial port; USB adapters ignore it |
//! | `listen_only` | false | only listen, and don't acknowledge frames |
//! | `timestamps` | false | ask the adapter for its times, in milliseconds |
//! | `btr` | | the registers BTR0 and BTR1 as four hex digits, instead of a bitrate |
//! | `sleep_after_open` | 2.0 | how many seconds to wait for an adapter that starts again when its port is opened |
//! | `rtscts` | false | hardware flow control |
//!
//! - **Bitrates** are 10k, 20k, 50k, 100k, 125k, 250k, 500k, 750k, 1M, and 83.3k with some
//!   firmware. A bit timing works too, if it can be had from a clock of 8 MHz. Without any,
//!   the adapter keeps the one it has.
//! - **CAN FD** is an extension of the `CANable` 2.0, with data bitrates of 2M and 5M.
//! - **On Linux**, `slcand` can make a network interface of such an adapter instead, which
//!   the `socketcan` backend opens. This backend needs no such setup.

use std::fmt::Write as _;
use std::time::{Duration, Instant};

use super::{BusProtocol, Item, Link, Port, SerialBus, Step};
use crate::clock::DeviceClock;
use crate::detect::{DetectOptions, Detected};
use crate::frame::{dlc_to_len, len_to_dlc};
use crate::{
    Bus, BusConfig, BusInfo, Capabilities, DataFrame, Error, ErrorKind, FdFrame, Frame, IdExt as _,
    Options, Protocol, RemoteFrame, Result, Timing, Value, id,
};

const NAME: &str = "slcan";
const BITRATES: [(u32, &str); 10] = [
    (10_000, "S0"),
    (20_000, "S1"),
    (50_000, "S2"),
    (100_000, "S3"),
    (125_000, "S4"),
    (250_000, "S5"),
    (500_000, "S6"),
    (750_000, "S7"),
    (1_000_000, "S8"),
    (83_300, "S9"),
];
const DATA_BITRATES: [(u32, &str); 2] = [(2_000_000, "Y2"), (5_000_000, "Y5")];
/// The clock that BTR0 and BTR1 are meant for.
const CLOCK: u32 = 8_000_000;
const END: u8 = b'\r';
const REFUSED: u8 = 0x07;
/// The longest line is a CAN FD frame of about 145 bytes.
const MAX_LINE: usize = 256;
/// Its times start again after a minute.
const TIMESTAMP_TICKS: u64 = 60_000;
/// How long an answer takes at most.
const ANSWER: Duration = Duration::from_millis(300);

/// How to open a [`SerialBus`] with this protocol.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
#[allow(clippy::struct_excessive_bools)] // independent options
pub struct SlcanConfig {
    /// The serial port.
    pub port: Port,
    /// Which bit timing to set, if any.
    pub speed: Option<Speed>,
    /// The data bitrate, for adapters with CAN FD.
    pub data_bitrate: Option<u32>,
    /// Whether to allow sending CAN FD frames. Received ones always arrive.
    pub fd: bool,
    /// Whether to only listen.
    pub listen_only: bool,
    /// Whether to ask for the adapter's times.
    pub timestamps: bool,
    /// How long to wait until the adapter answers, after which it is used anyway.
    pub startup_time: Duration,
    /// Whether to receive the frames this bus sends.
    pub receive_own_messages: bool,
}

/// How fast the bus is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Speed {
    /// One of the adapter's bitrates.
    Bitrate(u32),
    /// The registers BTR0 and BTR1 of an SJA1000 at 16 MHz.
    Registers(u8, u8),
}

impl SlcanConfig {
    /// A bus with the adapter's own settings.
    pub fn new(address: impl Into<String>) -> Self {
        Self {
            port: Port::new(address, 115_200),
            speed: None,
            data_bitrate: None,
            fd: false,
            listen_only: false,
            timestamps: false,
            startup_time: Duration::from_secs(2),
            receive_own_messages: false,
        }
    }

    /// Opens the bus.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::InvalidInput`] if the adapter has no such bitrate, and
    /// [`ErrorKind::Initialization`] if the port can't be opened or the adapter refuses.
    pub fn open(&self) -> Result<SerialBus> {
        let mut commands = Vec::new();
        match self.speed {
            Some(Speed::Bitrate(bitrate)) => {
                commands.push(command(&BITRATES, bitrate, "bitrate")?.to_owned());
            }
            Some(Speed::Registers(btr0, btr1)) => {
                commands.push(format!("s{btr0:02X}{btr1:02X}"));
            }
            None => {}
        }
        if let Some(bitrate) = self.data_bitrate {
            commands.push(command(&DATA_BITRATES, bitrate, "data bitrate")?.to_owned());
        }

        let mut link = Link::open(NAME, &self.port, decode)?;
        if !wake(&mut link, self.startup_time)? {
            log::warn!(
                "{NAME}: nothing answers on {}; is this such an adapter?",
                self.port.address
            );
        }
        for command in &commands {
            if ask(&mut link, command)? == Some(Reply::Refused) {
                return Err(link.error(format!("the adapter refused the bit timing ({command})")));
            }
        }
        if self.timestamps && ask(&mut link, "Z1")? == Some(Reply::Refused) {
            log::warn!("{NAME}: this adapter has no timestamps");
        }
        let open = if self.listen_only { "L" } else { "O" };
        if ask(&mut link, open)? == Some(Reply::Refused) {
            return Err(link.error("the adapter refused to open the bus"));
        }

        let (protocol, mut capabilities) = if self.fd {
            (Protocol::Fd, Capabilities::FD)
        } else {
            (Protocol::Classic, Capabilities::empty())
        };
        capabilities |= Capabilities::OWN_MESSAGES | Capabilities::CONFIGURE;
        capabilities.set(Capabilities::HARDWARE_TIMESTAMPS, self.timestamps);
        let mut info =
            BusInfo::new(NAME, &*self.port.address, protocol).with_capabilities(capabilities);
        if let Some(Speed::Bitrate(bitrate)) = self.speed {
            info = info.with_bitrate(bitrate);
        }
        if let Some(bitrate) = self.data_bitrate {
            info = info.with_data_bitrate(bitrate);
        }
        link.into_bus(BusProtocol {
            listen_only: self.listen_only,
            receive_own_messages: self.receive_own_messages,
            clock: Some(DeviceClock::new(1_000_000, TIMESTAMP_TICKS)),
            goodbye: b"C\r".to_vec(),
            problem: |reply| {
                (*reply == Reply::Refused).then_some("the adapter refused to send a frame")
            },
            ..BusProtocol::new(info, Box::new(|frame| Ok(encode(frame))))
        })
    }
}

fn command(table: &[(u32, &'static str)], bitrate: u32, what: &str) -> Result<&'static str> {
    let entry = table.iter().find(|(rate, _)| *rate == bitrate);
    entry.map(|(_, command)| *command).ok_or_else(|| {
        let rates: Vec<String> = table.iter().map(|(rate, _)| rate.to_string()).collect();
        Error::new(
            ErrorKind::InvalidInput,
            format!("{NAME}: the {what} must be one of {}", rates.join(", ")),
        )
    })
}

/// Closes the bus if it is open, and waits until the adapter does what it is told. Returns
/// whether it answers.
fn wake(link: &mut Link<Reply>, timeout: Duration) -> Result<bool> {
    let end = Instant::now() + timeout;
    loop {
        // The first one ends whatever was sent before.
        link.write(b"\rC\r")?;
        if link.answer(ANSWER, Some)?.is_some() {
            // The answers to come.
            while link.answer(ANSWER / 5, Some)?.is_some() {}
            return Ok(true);
        }
        if Instant::now() >= end {
            return Ok(false);
        }
    }
}

/// Sends a command. Some adapters don't answer.
fn ask(link: &mut Link<Reply>, command: &str) -> Result<Option<Reply>> {
    link.write(format!("{command}\r").as_bytes())?;
    link.answer(ANSWER, Some)
}

impl TryFrom<&BusConfig> for SlcanConfig {
    type Error = Error;

    fn try_from(config: &BusConfig) -> Result<Self> {
        let mut options = Options::new(config);
        let port = super::port(
            config,
            &mut options,
            &["tty_baudrate", "ttyBaudrate"],
            115_200,
        )?;
        let btr = options.string("btr");
        let listen_only = options.bool("listen_only")?.unwrap_or(false);
        let timestamps = options.bool("timestamps")?.unwrap_or(false);
        let startup_time = match options.get("sleep_after_open") {
            Some(Value::Float(seconds)) => Duration::try_from_secs_f64(*seconds).ok(),
            Some(value) => value
                .as_int()
                .and_then(|n| u64::try_from(n).ok())
                .map(Duration::from_secs),
            None => Some(Duration::from_secs(2)),
        };
        let invalid = |what: &str| Error::new(ErrorKind::InvalidInput, format!("{NAME}: {what}"));
        let startup_time = startup_time
            .ok_or_else(|| invalid("`sleep_after_open` must be a number of seconds"))?;
        options.finish();
        let speed = match (&config.timing, btr, config.bitrate) {
            (Some(Timing::Classic(timing)), ..) => {
                let timing = timing.recreate_with_f_clock(CLOCK)?;
                Some(Speed::Registers(timing.btr0(), timing.btr1()))
            }
            (Some(Timing::Fd(timing)), ..) => Some(Speed::Bitrate(timing.nom_bitrate())),
            (None, Some(_), Some(_)) => {
                return Err(invalid("either `btr` or a bitrate can be given, not both"));
            }
            (None, Some(btr), None) => {
                // Digits only may have become a number, without its leading zeros.
                let btr = format!("{btr:0>4}");
                let registers = (btr.len() == 4)
                    .then(|| hex(btr.as_bytes()))
                    .flatten()
                    .and_then(|n| u16::try_from(n).ok())
                    .ok_or_else(|| invalid("`btr` must be four hex digits"))?;
                let [btr0, btr1] = registers.to_be_bytes();
                Some(Speed::Registers(btr0, btr1))
            }
            (None, None, bitrate) => bitrate.map(Speed::Bitrate),
        };
        Ok(Self {
            port,
            speed,
            data_bitrate: config.data_bitrate(),
            fd: config.is_fd(),
            listen_only,
            timestamps,
            startup_time,
            receive_own_messages: config.receive_own_messages,
        })
    }
}

/// The adapters that are known to come with this protocol. Others can't be told from any
/// serial port.
pub(crate) fn detect(_: &DetectOptions) -> Result<Vec<Detected>> {
    /// `CANable` and compatible ones, `CANtact`'s old firmware, and Lawicel's CANUSB.
    const IDS: [(u16, u16); 3] = [(0x16D0, 0x117E), (0xAD50, 0x60C4), (0x0403, 0xFFA8)];

    super::detect_ports("slcan", |usb| {
        usb.is_some_and(|usb| IDS.contains(&(usb.vid, usb.pid)))
    })
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    Ok(Box::new(SlcanConfig::try_from(config)?.open()?))
}

/// What the adapter says about a command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Reply {
    Done,
    Refused,
}

fn encode(frame: &Frame) -> Vec<u8> {
    let (kind, dlc) = match frame {
        Frame::Remote(f) => ('r', f.dlc()),
        Frame::Fd(f) if f.brs() => ('b', f.dlc()),
        Frame::Fd(f) => ('d', f.dlc()),
        _ => ('t', len_to_dlc(frame.len()).unwrap_or_default()),
    };
    let mut line = match frame.id() {
        Some(id) if id.is_extended() => {
            format!("{}{:08X}", kind.to_ascii_uppercase(), id.as_raw())
        }
        id => format!("{kind}{:03X}", id.map_or(0, |id| id.as_raw())),
    };
    let _ = write!(line, "{dlc:X}");
    for byte in frame.data() {
        let _ = write!(line, "{byte:02X}");
    }
    line.push('\r');
    line.into_bytes()
}

fn decode(bytes: &[u8]) -> Step<Reply> {
    let Some(end) = bytes.iter().position(|b| matches!(*b, END | REFUSED)) else {
        return if bytes.len() > MAX_LINE {
            Step::Skip(bytes.len())
        } else {
            Step::Incomplete
        };
    };
    let used = end + 1;
    if bytes[end] == REFUSED {
        return Step::Item(used, Item::Reply(Reply::Refused));
    }
    // Some adapters end lines with both.
    let line = bytes[..end].strip_prefix(b"\n").unwrap_or(&bytes[..end]);
    match line.first() {
        Some(b't' | b'T' | b'x' | b'r' | b'R' | b'd' | b'D' | b'b' | b'B') => {
            match decode_frame(line) {
                Some(item) => Step::Item(used, item),
                None => Step::Skip(used),
            }
        }
        // An empty line, `z` after sending, or a version.
        _ if line.is_ascii() => Step::Item(used, Item::Reply(Reply::Done)),
        _ => Step::Skip(used),
    }
}

fn decode_frame(line: &[u8]) -> Option<Item<Reply>> {
    let (kind, rest) = line.split_first()?;
    // `x` is how some adapters mark extended identifiers.
    let extended = kind.is_ascii_uppercase() || *kind == b'x';
    let (raw, rest) = rest.split_at_checked(if extended { 8 } else { 3 })?;
    let raw = hex(raw)?;
    let id = if extended {
        id::extended(raw).ok()?
    } else {
        id::standard(u16::try_from(raw).ok()?).ok()?
    };
    let (dlc, rest) = rest.split_at_checked(1)?;
    let dlc = u8::try_from(hex(dlc)?).ok()?;
    let kind = if *kind == b'x' {
        b't'
    } else {
        kind.to_ascii_lowercase()
    };
    let len = match kind {
        b'r' => 0,
        b't' => usize::from(dlc),
        _ => dlc_to_len(dlc)?,
    };
    let (digits, rest) = rest.split_at_checked(2 * len)?;
    let mut data = [0; 64];
    for (byte, digits) in data.iter_mut().zip(digits.chunks_exact(2)) {
        *byte = u8::try_from(hex(digits)?).ok()?;
    }
    let data = &data[..len];
    let frame: Frame = match kind {
        b'r' => RemoteFrame::new(id, dlc).ok()?.into(),
        b't' => DataFrame::new(id, data).ok()?.into(),
        _ => FdFrame::new(id, data).ok()?.with_brs(kind == b'b').into(),
    };
    let ticks = if rest.len() == 4 { hex(rest) } else { None };
    Some(Item::frame(frame, ticks.map(u64::from)))
}

fn hex(digits: &[u8]) -> Option<u32> {
    digits.iter().try_fold(0u32, |n, digit| {
        let digit = char::from(*digit).to_digit(16)?;
        n.checked_mul(16)?.checked_add(digit)
    })
}

#[cfg(test)]
mod tests {
    use proptest::prelude::*;

    use super::super::testing::{all, any_classic_frame, any_id, round_trip, survives};
    use super::*;

    fn data(raw: u16, bytes: &[u8]) -> Frame {
        let id = id::standard(raw).unwrap();
        DataFrame::new(id, bytes).unwrap().into()
    }

    #[test]
    fn frames_as_text() {
        let extended = id::extended(0x1234).unwrap();
        let fd = FdFrame::new(extended, &[0xAB; 12]).unwrap();
        let cases: [(Frame, &str); 6] = [
            (data(0x123, &[1, 0xAB]), "t123201AB\r"),
            (
                RemoteFrame::new(extended, 8).unwrap().into(),
                "R000012348\r",
            ),
            (
                DataFrame::new(extended, &[]).unwrap().into(),
                "T000012340\r",
            ),
            (fd.into(), "D000012349ABABABABABABABABABABABAB\r"),
            (
                fd.with_brs(true).into(),
                "B000012349ABABABABABABABABABABABAB\r",
            ),
            (data(0x7FF, &[]), "t7FF0\r"),
        ];
        for (frame, text) in cases {
            assert_eq!(encode(&frame), text.as_bytes());
            let got = all(decode, text.as_bytes());
            assert_eq!(got, (vec![Item::frame(frame, None)], 0));
        }
    }

    #[test]
    fn what_adapters_send() {
        // A time, `x`, small letters, answers, and both line ends.
        let text = b"t12321122EA5F\rx000001231ff\r\nz\r\x07\r";
        let extended = DataFrame::new(id::extended(0x123).unwrap(), &[0xFF]).unwrap();
        let expected = vec![
            Item::frame(data(0x123, &[0x11, 0x22]), Some(59_999)),
            Item::frame(extended, None),
            Item::Reply(Reply::Done),
            Item::Reply(Reply::Refused),
            Item::Reply(Reply::Done),
        ];
        assert_eq!(all(decode, text), (expected, 0));
    }

    #[test]
    fn malformed_lines_are_skipped() {
        for bad in [
            "t12",
            "t123",
            "t1239",
            "t1232AA",
            "t8000",
            "tXYZ0",
            "t1231G0",
            "T200000000",
        ] {
            let (items, skipped) = all(decode, format!("{bad}\rt0010\r").as_bytes());
            assert_eq!(items, [Item::frame(data(1, &[]), None)], "{bad}");
            assert_eq!(skipped, bad.len() as u64 + 1);
        }
        let (items, skipped) = all(decode, &[b'x'; 1000]);
        assert_eq!((items.len(), skipped), (0, 1000));
    }

    #[test]
    fn options() {
        let config = |config: BusConfig| SlcanConfig::try_from(&config);
        let base = || BusConfig::new("slcan", "COM5@57600");
        let plain = config(base()).unwrap();
        assert_eq!(plain.port, Port::new("COM5", 57_600));
        assert_eq!(plain.speed, None);

        let btr = |value: Value| config(base().with_extra("btr", value)).map(|c| c.speed);
        let registers = Some(Speed::Registers(0x03, 0x1C));
        assert_eq!(btr("031C".into()).unwrap(), registers);
        assert_eq!(btr(14.into()).unwrap(), Some(Speed::Registers(0, 0x14)));
        assert!(btr("031".into()).is_ok() && btr("031C0".into()).is_err());
        assert!(btr("03XY".into()).is_err());

        let segments = crate::Segments {
            brp: 2,
            tseg1: 13,
            tseg2: 2,
            sjw: 1,
        };
        let timing = crate::BitTiming::new(16_000_000, segments).unwrap();
        let timed = BusConfig {
            timing: Some(Timing::Classic(timing)),
            ..base()
        };
        assert_eq!(
            config(timed).unwrap().speed,
            Some(Speed::Registers(0x00, 0x1C))
        );

        let mut odd = SlcanConfig::new("/nonexistent");
        odd.speed = Some(Speed::Bitrate(333_333));
        assert_eq!(odd.open().unwrap_err().kind(), ErrorKind::InvalidInput);
        odd.speed = None;
        assert_eq!(odd.open().unwrap_err().kind(), ErrorKind::Initialization);
    }

    fn any_frame() -> impl Strategy<Value = Frame> {
        let bytes = prop::collection::vec(any::<u8>(), 0..=64);
        prop_oneof![
            any_classic_frame(),
            (any_id(), bytes, any::<bool>()).prop_map(|(id, data, brs)| {
                FdFrame::new(id, &data).unwrap().with_brs(brs).into()
            }),
        ]
    }

    proptest! {
        #![proptest_config(ProptestConfig { failure_persistence: None, ..Default::default() })]

        #[test]
        fn round_trips(frames in prop::collection::vec(any_frame(), 1..5), piece in 1..40usize) {
            round_trip(decode, encode, &frames, piece);
        }

        #[test]
        fn any_bytes(noise in prop::collection::vec(any::<u8>(), 0..300), frame in any_frame()) {
            survives(decode, &noise, encode, &frame);
        }

        #[test]
        fn any_text(noise in "[tTrRxdDbB0-9A-F\r\x07]{0,300}", frame in any_frame()) {
            survives(decode, noise.as_bytes(), encode, &frame);
        }
    }
}
