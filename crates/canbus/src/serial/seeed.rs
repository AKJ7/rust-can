//! "USB-CAN Analyzer" modules: a CH340 USB serial chip in front of a CAN controller, sold by
//! Seeed Studio and many others.
//!
//! Two interfaces drive them: `seeedstudio`, as in python-can, and `usbcan_analyzer`, as in
//! `CANExplorer`. The channel is the serial port. These options are read from
//! [`BusConfig::extra`]:
//!
//! | `seeedstudio` | `usbcan_analyzer` | Default | |
//! | --- | --- | --- | --- |
//! | `baudrate` | `serial_baudrate` | 2000000 | the speed of the serial port |
//! | `operation_mode` | `mode` | `normal` | or `loopback`, `silent`, `loopback_and_silent` |
//! | `frame_type` | `frame_type` | `STD` | or `EXT`; what it changes is not documented |
//! | `listen_only` | `listen_only` | false | the same as the mode `silent` |
//!
//! They differ in two more ways: `usbcan_analyzer` sends two stop bits, and no remote
//! frames, because it is not known in which form the module wants them. `seeedstudio` sends
//! them as python-can does.
//!
//! - **The bitrate** is one of 5k, 10k, 20k, 50k, 100k, 125k, 200k, 250k, 400k, 500k, 800k
//!   and 1M. The default is 500k.
//! - **2,000,000 baud** is more than some serial drivers can do. Those for the CH340 in
//!   Linux (`ch341`), Windows and macOS (WCH's, or Apple's since macOS 11) can.

use super::{BusProtocol, Item, Link, Port, SerialBus, Step, make_id, remote_data};
use crate::{
    Bus, BusConfig, BusInfo, Capabilities, DataFrame, Error, ErrorKind, Frame, IdExt as _, Options,
    Protocol, RemoteFrame, Result,
};

const START: u8 = 0xAA;
/// Ends a frame. After the start, it means a command.
const END: u8 = 0x55;
const COMMAND_SIZE: usize = 20;
const SETTINGS: u8 = 0x12;
const FRAME: u8 = 0xC0;
const EXTENDED: u8 = 0x20;
const REMOTE: u8 = 0x10;
/// Each with the module's code: its place, plus one.
const BITRATES: [u32; 12] = [
    1_000_000, 800_000, 500_000, 400_000, 250_000, 200_000, 125_000, 100_000, 50_000, 20_000,
    10_000, 5_000,
];

/// Which of the two interfaces it is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Variant {
    /// As python-can's `seeedstudio`.
    Seeedstudio,
    /// As `CANExplorer`'s `usbcan_analyzer`.
    UsbcanAnalyzer,
}

impl Variant {
    const fn name(self) -> &'static str {
        match self {
            Self::Seeedstudio => "seeedstudio",
            Self::UsbcanAnalyzer => "usbcan_analyzer",
        }
    }
}

/// How the module takes part in the bus.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Mode {
    /// It sends, receives and acknowledges.
    #[default]
    Normal = 0,
    /// It also receives what it sends.
    Loopback = 1,
    /// It only listens.
    Silent = 2,
    /// It only receives what it sends, and nothing gets on the bus.
    LoopbackAndSilent = 3,
}

/// How to open a [`SerialBus`] with this protocol.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct SeeedConfig {
    /// The serial port.
    pub port: Port,
    /// Which interface to behave as.
    pub variant: Variant,
    /// The bitrate.
    pub bitrate: u32,
    /// How to take part in the bus.
    pub mode: Mode,
    /// The module's setting for extended frames, whose effect is not documented. Both kinds
    /// are sent and received without it.
    pub extended_frames: bool,
    /// Whether to receive the frames this bus sends.
    pub receive_own_messages: bool,
}

impl SeeedConfig {
    /// A bus at 500 kbit/s.
    pub fn new(variant: Variant, address: impl Into<String>) -> Self {
        let mut port = Port::new(address, 2_000_000);
        port.two_stop_bits = variant == Variant::UsbcanAnalyzer;
        Self {
            port,
            variant,
            bitrate: 500_000,
            mode: Mode::Normal,
            extended_frames: false,
            receive_own_messages: false,
        }
    }

    /// Opens the bus. The module doesn't answer, so this also succeeds if it isn't one.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::InvalidInput`] if the module has no such bitrate, and
    /// [`ErrorKind::Initialization`] if the port can't be opened.
    pub fn open(&self) -> Result<SerialBus> {
        let settings = self.settings()?;
        let name = self.variant.name();
        let mut link = Link::open(name, &self.port, decode)?;
        link.write(&settings)?;
        let info = BusInfo::new(name, &*self.port.address, Protocol::Classic)
            .with_bitrate(self.bitrate)
            .with_capabilities(Capabilities::OWN_MESSAGES | Capabilities::CONFIGURE);
        let remote = self.variant == Variant::Seeedstudio;
        let encode = move |frame: &Frame| {
            if matches!(frame, Frame::Remote(_)) && !remote {
                return Err(Error::new(
                    ErrorKind::Unsupported,
                    "usbcan_analyzer can't send remote frames",
                ));
            }
            Ok(encode(frame))
        };
        link.into_bus(BusProtocol {
            // It can still send to itself in the other silent mode.
            listen_only: self.mode == Mode::Silent,
            receive_own_messages: self.receive_own_messages,
            ..BusProtocol::new(info, Box::new(encode))
        })
    }

    /// The command that sets the module up.
    fn settings(&self) -> Result<[u8; COMMAND_SIZE]> {
        let place = BITRATES.iter().position(|b| *b == self.bitrate);
        let code = place
            .and_then(|i| u8::try_from(i + 1).ok())
            .ok_or_else(|| {
                let rates: Vec<String> = BITRATES.iter().map(ToString::to_string).collect();
                let name = self.variant.name();
                Error::new(
                    ErrorKind::InvalidInput,
                    format!("{name}: the bitrate must be one of {}", rates.join(", ")),
                )
            })?;
        let mut command = [0; COMMAND_SIZE];
        command[..4].copy_from_slice(&[START, END, SETTINGS, code]);
        command[4] = if self.extended_frames { 2 } else { 1 };
        // A filter and its mask are next, which stay 0.
        command[13] = self.mode as u8;
        command[14] = 1;
        command[COMMAND_SIZE - 1] = checksum(&command);
        Ok(command)
    }

    fn from_config(variant: Variant, config: &BusConfig) -> Result<Self> {
        let name = variant.name();
        super::check_classic(name, config)?;
        let mut options = Options::new(config);
        let (baud_rate, mode_option) = match variant {
            Variant::Seeedstudio => ("baudrate", "operation_mode"),
            Variant::UsbcanAnalyzer => ("serial_baudrate", "mode"),
        };
        let mut this = Self::new(variant, "");
        let port = super::port(config, &mut options, &[baud_rate], this.port.baud_rate)?;
        this.port = Port {
            two_stop_bits: this.port.two_stop_bits,
            ..port
        };
        if let Some(bitrate) = config.nominal_bitrate() {
            this.bitrate = bitrate;
        }
        let invalid = |option: &str, value: &str, wanted: &str| {
            Error::new(
                ErrorKind::InvalidInput,
                format!("{name}: `{option}` must be {wanted}, not `{value}`"),
            )
        };
        let listen_only = options.bool("listen_only")?.unwrap_or(false);
        this.mode = match options.string(mode_option) {
            None if listen_only => Mode::Silent,
            None => Mode::Normal,
            Some(mode) => match mode.as_str() {
                "normal" => Mode::Normal,
                "loopback" => Mode::Loopback,
                "silent" => Mode::Silent,
                "loopback_and_silent" | "loopback_silent" => Mode::LoopbackAndSilent,
                other => {
                    let wanted = "normal, loopback, silent or loopback_and_silent";
                    return Err(invalid(mode_option, other, wanted));
                }
            },
        };
        if let Some(kind) = options.string("frame_type") {
            this.extended_frames = match kind.to_ascii_lowercase().as_str() {
                "std" | "standard" => false,
                "ext" | "extended" => true,
                _ => return Err(invalid("frame_type", &kind, "STD or EXT")),
            };
        }
        options.finish();
        this.receive_own_messages = config.receive_own_messages;
        Ok(this)
    }
}

/// The registry's entry points.
#[cfg(feature = "seeedstudio")]
pub(crate) fn open_seeedstudio(config: &BusConfig) -> Result<Box<dyn Bus>> {
    let config = SeeedConfig::from_config(Variant::Seeedstudio, config)?;
    Ok(Box::new(config.open()?))
}

#[cfg(feature = "usbcan_analyzer")]
pub(crate) fn open_usbcan_analyzer(config: &BusConfig) -> Result<Box<dyn Bus>> {
    let config = SeeedConfig::from_config(Variant::UsbcanAnalyzer, config)?;
    Ok(Box::new(config.open()?))
}

/// Of a command: all that is between its start and the checksum itself.
fn checksum(command: &[u8; COMMAND_SIZE]) -> u8 {
    let body = &command[2..COMMAND_SIZE - 1];
    body.iter().fold(0, |sum, byte| sum.wrapping_add(*byte))
}

fn encode(frame: &Frame) -> Vec<u8> {
    let (id, extended) = frame
        .id()
        .map_or((0, false), |id| (id.as_raw(), id.is_extended()));
    let mut info = FRAME | if extended { EXTENDED } else { 0 };
    info |= match frame {
        Frame::Remote(f) => REMOTE | f.dlc().min(8),
        _ => u8::try_from(frame.len()).unwrap_or(8),
    };
    let mut bytes = vec![START, info];
    let id = id.to_le_bytes();
    bytes.extend(&id[..if extended { 4 } else { 2 }]);
    bytes.extend(frame.data());
    bytes.push(END);
    bytes
}

fn decode(bytes: &[u8]) -> Step<()> {
    if bytes[0] != START {
        let garbage = bytes.iter().position(|b| *b == START);
        return Step::Skip(garbage.unwrap_or(bytes.len()));
    }
    let Some(&info) = bytes.get(1) else {
        return Step::Incomplete;
    };
    if info == END {
        // The module's status, whose fields are not documented.
        return match bytes.first_chunk::<COMMAND_SIZE>() {
            None => Step::Incomplete,
            Some(command) if checksum(command) == command[COMMAND_SIZE - 1] => {
                Step::Item(COMMAND_SIZE, Item::Reply(()))
            }
            Some(_) => Step::Skip(1),
        };
    }
    let dlc = info & 0x0F;
    if info & FRAME != FRAME || dlc > 8 {
        return Step::Skip(1);
    }
    let (extended, remote) = (info & EXTENDED != 0, info & REMOTE != 0);
    let id_size = if extended { 4 } else { 2 };
    let Some((id, rest)) = bytes[2..].split_at_checked(id_size) else {
        return Step::Incomplete;
    };
    let mut raw = [0; 4];
    raw[..id_size].copy_from_slice(id);
    let Some(id) = make_id(u32::from_le_bytes(raw), extended) else {
        return Step::Skip(1);
    };
    let len = if remote {
        remote_data(rest, dlc.into(), END, START)
    } else {
        Some(dlc.into())
    };
    let Some((len, end)) = len.and_then(|len| Some((len, *rest.get(len)?))) else {
        return Step::Incomplete;
    };
    let frame = if end != END {
        None
    } else if remote {
        RemoteFrame::new(id, dlc).ok().map(Frame::from)
    } else {
        DataFrame::new(id, &rest[..len]).ok().map(Frame::from)
    };
    match frame {
        Some(frame) => Step::Item(2 + id_size + len + 1, Item::frame(frame, None)),
        None => Step::Skip(1),
    }
}

#[cfg(test)]
mod tests {
    use proptest::prelude::*;

    use super::super::testing::{all, any_classic_frame, any_data_frame, round_trip, survives};
    use super::*;
    use crate::id;

    fn std(raw: u16, data: &[u8]) -> Frame {
        let id = id::standard(raw).unwrap();
        DataFrame::new(id, data).unwrap().into()
    }

    /// Bytes that kobolt/usb-can's canusb.c and python-can produce.
    #[test]
    fn known_bytes() {
        let mut config = SeeedConfig::new(Variant::UsbcanAnalyzer, "x");
        let mut expected = [0; 20];
        expected[..5].copy_from_slice(&[0xAA, 0x55, 0x12, 3, 1]);
        (expected[14], expected[19]) = (1, 0x17);
        assert_eq!(config.settings().unwrap(), expected);
        config.bitrate = 1_000_000;
        config.mode = Mode::Silent;
        config.extended_frames = true;
        let settings = config.settings().unwrap();
        assert_eq!((settings[3], settings[4], settings[13]), (1, 2, 2));
        assert_eq!(settings[19], 0x12 + 1 + 2 + 2 + 1);

        let extended = id::extended(0x18DA_F110).unwrap();
        let cases: [(Frame, &[u8]); 4] = [
            (std(5, &[0xBE, 0xEE]), &[0xAA, 0xC2, 5, 0, 0xBE, 0xEE, 0x55]),
            (
                DataFrame::new(extended, &[2, 0x10, 3]).unwrap().into(),
                &[0xAA, 0xE3, 0x10, 0xF1, 0xDA, 0x18, 2, 0x10, 3, 0x55],
            ),
            (std(0x7FF, &[]), &[0xAA, 0xC0, 0xFF, 7, 0x55]),
            (
                RemoteFrame::new(id::standard(0x200).unwrap(), 2)
                    .unwrap()
                    .into(),
                &[0xAA, 0xD2, 0, 2, 0x55],
            ),
        ];
        for (frame, bytes) in cases {
            assert_eq!(encode(&frame), bytes);
            assert_eq!(all(decode, bytes), (vec![Item::frame(frame, None)], 0));
        }
        // python-can expects data in a remote frame that it receives.
        let remote = RemoteFrame::new(id::standard(0x200).unwrap(), 2).unwrap();
        let (items, _) = all(decode, &[0xAA, 0xD2, 0, 2, 0, 0, 0x55]);
        assert_eq!(items, [Item::frame(remote, None)]);
    }

    #[test]
    fn garbage_is_skipped() {
        let good = encode(&std(0x321, &[0x11]));
        let mut status = [0; COMMAND_SIZE];
        status[..5].copy_from_slice(&[START, END, 4, 1, 2]);
        status[19] = 7;
        let (items, skipped) = all(decode, &[&status[..], &good].concat());
        assert_eq!((items.len(), skipped), (2, 0));

        status[19] = 8;
        let no_end = [0xAA, 0xC1, 0x11, 1, 0x22, 0];
        let long = [0xAA, 0xCF, 0, 0, 0x55];
        let wrong_id = [0xAA, 0xC0, 0, 8, 0x55];
        for bad in [&[0, 0x13, 0x37][..], &no_end, &long, &wrong_id, &status] {
            let (items, skipped) = all(decode, &[bad, &good].concat());
            assert_eq!(items, [Item::frame(std(0x321, &[0x11]), None)]);
            assert_eq!(skipped, bad.len() as u64);
        }
    }

    #[test]
    fn options() {
        let read = |variant, config: &BusConfig| SeeedConfig::from_config(variant, config);
        let base = || BusConfig::new("", "/dev/ttyUSB0");
        let config = read(
            Variant::Seeedstudio,
            &base()
                .with_extra("operation_mode", "loopback_and_silent")
                .with_extra("frame_type", "EXT")
                .with_extra("baudrate", 115_200),
        )
        .unwrap();
        assert_eq!(config.port, Port::new("/dev/ttyUSB0", 115_200));
        assert_eq!(config.mode, Mode::LoopbackAndSilent);
        assert!(config.extended_frames);
        assert_eq!(config.bitrate, 500_000);

        let listen = base().with_extra("listen_only", true);
        let config = read(Variant::UsbcanAnalyzer, &listen).unwrap();
        assert_eq!(config.mode, Mode::Silent);
        assert!(config.port.two_stop_bits);
        assert_eq!(config.port.baud_rate, 2_000_000);

        for (option, value) in [("mode", "quiet"), ("frame_type", "x")] {
            let bad = base().with_extra(option, value);
            let err = read(Variant::UsbcanAnalyzer, &bad).unwrap_err();
            assert_eq!(err.kind(), ErrorKind::InvalidInput);
        }
        let mut odd = SeeedConfig::new(Variant::Seeedstudio, "x");
        odd.bitrate = 333_333;
        assert_eq!(odd.open().unwrap_err().kind(), ErrorKind::InvalidInput);
    }

    proptest! {
        #![proptest_config(ProptestConfig { failure_persistence: None, ..Default::default() })]

        #[test]
        fn round_trips(frames in prop::collection::vec(any_classic_frame(), 1..5), piece in 1..20usize) {
            round_trip(decode, encode, &frames, piece);
        }

        #[test]
        fn any_bytes(
            noise in prop::collection::vec(
                prop_oneof![Just(START), Just(END), Just(0xC3), any::<u8>()], 0..60),
            frame in any_data_frame(),
        ) {
            survives(decode, &noise, encode, &frame);
        }
    }
}
