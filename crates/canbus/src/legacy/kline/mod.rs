//! K-Line: the serial bus of ISO 9141-2 and ISO 14230 (KWP2000), on one wire.
//!
//! | Interface | Channel | |
//! | --- | --- | --- |
//! | `elm327_kline` | `/dev/ttyUSB0@5` | through an ELM327 or OBDLink adapter, which does the timing |
//! | `kline_raw` | `/dev/ttyUSB0@kwp-fast` | through a plain "KKL" cable, with the timing done here |
//!
//! The channel is the serial port, or an address as [`legacy`](super#channels) says. The
//! protocol follows after an `@`, or is the option `protocol`:
//!
//! | Protocol | Interface | |
//! | --- | --- | --- |
//! | `3` | `elm327_kline` | ISO 9141-2 |
//! | `4` | `elm327_kline` | ISO 14230, woken up at 5 baud |
//! | `5` (default) | `elm327_kline` | ISO 14230, woken up fast |
//! | `kwp-fast` (default) | `kline_raw` | ISO 14230, woken up fast |
//! | `kwp-slow` | `kline_raw` | ISO 14230, woken up at 5 baud |
//! | `kw1281` | `kline_raw` | VW's KW1281 at 10400 baud; `kw1281:9600` for another speed |
//!
//! `elm327_kline` has the options `serial_baudrate` and `timeout` of
//! [`elm327`](crate::legacy::elm327).
//!
//! # Plain cables
//!
//! - **The other side is woken up** when the first message is sent to it, when another one is
//!   talked to, and after a pause of 5 s. At 5 baud, that takes 2.5 s, which sending waits for.
//! - **The cable** needs a chip whose driver can hold the line low for exact times, such as
//!   FTDI's. CH340 chips are said to be unreliable at 5 baud. It has to be a serial port of
//!   this computer, not one over a network.
//! - **An echo** of everything that is sent is expected, as there is only one wire.

#[cfg(feature = "kline_raw")]
mod cable;
#[cfg(feature = "kline_raw")]
mod clock;
#[cfg(feature = "kline_raw")]
mod kw1281;
#[cfg(feature = "kline_raw")]
mod raw;
#[cfg(all(test, feature = "kline_raw"))]
mod tests;

use std::fmt;
use std::time::{Duration, Instant};

#[cfg(feature = "kline_raw")]
pub use kw1281::{Kw1281, Kw1281Block, Kw1281Config, Kw1281Timing};
#[cfg(feature = "kline_raw")]
pub use raw::{KLineTiming, RawKLine, RawKLineConfig, WakeUp};

use super::as_can::{CanView, frame_to_header, header_to_frame, refused};
#[cfg(feature = "elm327_kline")]
pub use super::at::Adapter;
#[cfg(feature = "elm327_kline")]
use super::at::Elm;
#[cfg(feature = "elm327_kline")]
use super::header_bus::HeaderDriver;
#[cfg(feature = "elm327_kline")]
use super::worker::Worker;
use super::{AsCan, LinkInfo};
#[cfg(feature = "kline_raw")]
use crate::serial::Port;
use crate::{Bus, BusConfig, Error, ErrorKind, Frame, Message, Options, Result};

const PHYSICAL: u8 = 0x80;
const FUNCTIONAL: u8 = 0xC0;
const ADDRESSING: u8 = 0xC0;
const LENGTH: u8 = 0x3F;
/// The most data in a message.
const MAX_LEN: usize = 255;

/// A K-Line message, without its checksum.
///
/// The header is a format byte, whom the message is for, and who sent it. In ISO 14230, the
/// format has the kind of address in its upper two bits, and the length in the others.
#[derive(Clone, PartialEq, Eq, Hash)]
pub struct KLineFrame {
    header: [u8; 3],
    data: Vec<u8>,
}

impl KLineFrame {
    /// A message with any header, such as `68 6A F1` for ISO 9141-2. In ISO 14230, the length
    /// in the format byte is set when it is sent.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::InvalidInput`] unless there are 1 to 255 bytes of data.
    pub fn new(format: u8, target: u8, source: u8, data: &[u8]) -> Result<Self> {
        if !(1..=MAX_LEN).contains(&data.len()) {
            return Err(refused("a K-Line message has 1 to 255 bytes of data"));
        }
        Ok(Self {
            header: [format, target, source],
            data: data.into(),
        })
    }

    /// An ISO 14230 message for one control unit.
    ///
    /// # Errors
    ///
    /// Those of [`KLineFrame::new`].
    pub fn physical(target: u8, source: u8, data: &[u8]) -> Result<Self> {
        Self::new(PHYSICAL, target, source, data)
    }

    /// An ISO 14230 message for all that have a function.
    ///
    /// # Errors
    ///
    /// Those of [`KLineFrame::new`].
    pub fn functional(target: u8, source: u8, data: &[u8]) -> Result<Self> {
        Self::new(FUNCTIONAL, target, source, data)
    }

    /// The format byte.
    pub fn format(&self) -> u8 {
        self.header[0]
    }

    /// Whom it is for. 0 if the message has no addresses.
    pub fn target(&self) -> u8 {
        self.header[1]
    }

    /// Who sent it. 0 if the message has no addresses.
    pub fn source(&self) -> u8 {
        self.header[2]
    }

    /// What follows the header.
    pub fn data(&self) -> &[u8] {
        &self.data
    }

    /// Whether it is for all that have a function.
    pub fn is_functional(&self) -> bool {
        self.format() & ADDRESSING == FUNCTIONAL
    }
}

impl fmt::Debug for KLineFrame {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "KLineFrame({:02X?} {:02X?})", self.header, self.data)
    }
}

#[cfg(feature = "elm327_kline")]
impl super::header_bus::HeaderFrame for KLineFrame {
    fn from_parts(header: [u8; 3], mut data: Vec<u8>) -> Self {
        // Long messages of ISO 14230 have their length before the data.
        let long = header[0] & ADDRESSING >= PHYSICAL && header[0] & LENGTH == 0;
        if long && data.len() > 1 && usize::from(data[0]) == data.len() - 1 {
            data.remove(0);
        }
        Self { header, data }
    }

    fn checksum(bytes: &[u8]) -> u8 {
        bytes.iter().fold(0, |sum, b| sum.wrapping_add(*b))
    }

    fn parts(&self) -> ([u8; 3], &[u8]) {
        (self.header, &self.data)
    }
}

/// A K-Line with ISO 9141-2 or ISO 14230.
pub trait KLineLink: Send + Sync {
    /// What it is.
    fn info(&self) -> &LinkInfo;

    /// Sends a message, after waking up the other side if that is needed. The timeout is only
    /// for waiting until the line is free.
    ///
    /// # Errors
    ///
    /// - [`ErrorKind::Timeout`] if it stayed busy.
    /// - [`ErrorKind::Operation`] if nobody woke up, or sending failed.
    /// - [`ErrorKind::Closed`] if the connection is lost.
    fn send(&self, frame: &KLineFrame, timeout: Option<Duration>) -> Result<()>;

    /// Receives a message. `None` if there was none in time.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Closed`] if the connection is lost.
    fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message<KLineFrame>>>;

    /// Sends a message, and returns the first that answers it: one for its sender, from its
    /// target unless it was functional. `None` if none came within a time after sending.
    /// Others that are received until then are dropped.
    ///
    /// # Errors
    ///
    /// Those of [`KLineLink::send`].
    fn request(&self, frame: &KLineFrame, timeout: Duration) -> Result<Option<KLineFrame>> {
        self.send(frame, None)?;
        let end = Instant::now() + timeout;
        loop {
            let left = end.saturating_duration_since(Instant::now());
            let Some(msg) = self.recv(Some(left))? else {
                return Ok(None);
            };
            let answer = msg.frame;
            // In ISO 9141-2, messages are for all, and those of OBD start with these.
            let obd = frame.format() == 0x68 && answer.format() == 0x48;
            // Messages without addresses are from the only one that is awake.
            let bare = answer.format() & ADDRESSING == 0;
            let from = frame.is_functional() || answer.source() == frame.target();
            let addressed = answer.target() == frame.source() && from;
            if msg.direction == crate::Direction::Rx && (obd || bare || addressed) {
                return Ok(Some(answer));
            }
        }
    }
}

impl CanView for Box<dyn KLineLink> {
    fn info(&self) -> &LinkInfo {
        (**self).info()
    }

    fn send_frame(&self, frame: &Frame, timeout: Option<Duration>) -> Result<()> {
        let ([format, target, source], mut data) = frame_to_header(frame)?;
        // What made it fit a CAN FD frame doesn't belong to it.
        let len = usize::from(format & LENGTH);
        let padded = matches!(frame, Frame::Fd(_))
            && format & ADDRESSING != 0
            && crate::frame::fd_padded_len(len) == Some(data.len());
        if len > 0 && padded {
            data = &data[..len];
        }
        self.send(&KLineFrame::new(format, target, source, data)?, timeout)
    }

    fn receive(&self, timeout: Option<Duration>) -> Result<Option<Message<Option<Frame>>>> {
        let msg = self.recv(timeout)?;
        Ok(msg.map(|msg| msg.map(|f| header_to_frame(f.header, &f.data))))
    }
}

impl AsCan {
    /// Presents a K-Line.
    pub fn kline(link: Box<dyn KLineLink>) -> Self {
        Self::from_view(Box::new(link))
    }
}

/// The channel without the protocol after it, and the protocol.
fn protocol(config: &BusConfig, options: &mut Options<'_>) -> (String, Option<String>) {
    let (address, mut protocol) = match config.channel.rsplit_once('@') {
        Some((address, protocol)) => (address, Some(protocol.trim().to_ascii_lowercase())),
        None => (config.channel.as_str(), None),
    };
    if let Some(value) = options.get("protocol") {
        protocol = Some(match value.as_int() {
            Some(number) => number.to_string(),
            None => match value {
                crate::Value::String(text) => text.to_ascii_lowercase(),
                _ => String::new(),
            },
        });
    }
    (address.to_owned(), protocol)
}

/// A protocol of an ELM327 for K-Line.
#[cfg(feature = "elm327_kline")]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub enum Elm327Protocol {
    /// ISO 9141-2.
    Iso9141,
    /// ISO 14230, woken up at 5 baud.
    KwpSlow,
    /// ISO 14230, woken up fast. Most vehicles with K-Line since about 2000 have this.
    #[default]
    KwpFast,
}

/// How to open an [`Elm327KLine`].
#[cfg(feature = "elm327_kline")]
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Elm327KLineConfig {
    /// How to reach the adapter.
    pub adapter: Adapter,
    /// Which protocol to use.
    pub protocol: Elm327Protocol,
    /// Whether to receive the messages this side sends.
    pub receive_own_messages: bool,
}

#[cfg(feature = "elm327_kline")]
const ELM327: &str = "elm327_kline";

#[cfg(feature = "elm327_kline")]
impl Elm327KLineConfig {
    /// An adapter at an address, with ISO 14230 woken up fast.
    pub fn new(address: impl Into<String>) -> Self {
        Self {
            adapter: Adapter::new(address),
            protocol: Elm327Protocol::default(),
            receive_own_messages: false,
        }
    }

    /// Opens the link.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Initialization`] if the port can't be opened or no adapter answers.
    pub fn open(&self) -> Result<Elm327KLine> {
        self.start(Elm::open(ELM327, &self.adapter)?)
    }

    /// Opens the link over a connection that isn't built in. The address is only for messages.
    ///
    /// # Errors
    ///
    /// Those of [`Elm327KLineConfig::open`].
    pub fn open_on(&self, transport: Box<dyn super::Transport>) -> Result<Elm327KLine> {
        self.start(Elm::set_up(ELM327, &self.adapter, transport, &[])?)
    }

    fn start(&self, elm: Elm) -> Result<Elm327KLine> {
        let info = LinkInfo {
            interface: ELM327,
            channel: self.adapter.address.clone(),
            device: Some(elm.device.clone()),
            baud_rate: 10_400,
        };
        let number = match self.protocol {
            Elm327Protocol::Iso9141 => 3,
            Elm327Protocol::KwpSlow => 4,
            Elm327Protocol::KwpFast => 5,
        };
        let driver = HeaderDriver::new(elm, number)?;
        let own = self.receive_own_messages;
        Ok(Elm327KLine {
            worker: Worker::start(ELM327, &info.channel, own, driver)?,
            info,
        })
    }
}

#[cfg(feature = "elm327_kline")]
impl TryFrom<&BusConfig> for Elm327KLineConfig {
    type Error = Error;

    fn try_from(config: &BusConfig) -> Result<Self> {
        super::check_plain(ELM327, config)?;
        let mut options = Options::new(config);
        let mut adapter = Adapter::from_options(config, &mut options)?;
        let (address, protocol) = protocol(config, &mut options);
        options.finish();
        adapter.address = address;
        let protocol = match protocol.as_deref() {
            None => Elm327Protocol::default(),
            Some("3") => Elm327Protocol::Iso9141,
            Some("4") => Elm327Protocol::KwpSlow,
            Some("5") => Elm327Protocol::KwpFast,
            Some(other) => {
                return Err(refused(&format!(
                    "{ELM327}: the protocol has to be 3 (ISO 9141-2), 4 (ISO 14230, 5 baud) or \
                     5 (ISO 14230, fast), not `{other}`"
                )));
            }
        };
        Ok(Self {
            adapter,
            protocol,
            receive_own_messages: config.receive_own_messages,
        })
    }
}

/// A K-Line through an ELM327 or OBDLink adapter. It wakes up the other side by itself.
#[cfg(feature = "elm327_kline")]
#[derive(Debug)]
pub struct Elm327KLine {
    worker: Worker<KLineFrame, KLineFrame>,
    info: LinkInfo,
}

#[cfg(feature = "elm327_kline")]
impl KLineLink for Elm327KLine {
    fn info(&self) -> &LinkInfo {
        &self.info
    }

    fn send(&self, frame: &KLineFrame, timeout: Option<Duration>) -> Result<()> {
        self.worker.send(frame.clone(), timeout)
    }

    fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message<KLineFrame>>> {
        self.worker.recv(timeout)
    }
}

/// The registry's entry point.
#[cfg(feature = "elm327_kline")]
pub(crate) fn open_elm327(config: &BusConfig) -> Result<Box<dyn Bus>> {
    let link = Elm327KLineConfig::try_from(config)?.open()?;
    Ok(Box::new(AsCan::kline(Box::new(link))))
}

/// The registry's entry point.
#[cfg(feature = "kline_raw")]
pub(crate) fn open_raw(config: &BusConfig) -> Result<Box<dyn Bus>> {
    const NAME: &str = "kline_raw";
    super::check_plain(NAME, config)?;
    let mut options = Options::new(config);
    let (address, protocol) = protocol(config, &mut options);
    options.finish();
    let protocol = protocol.as_deref().unwrap_or("kwp-fast");
    let (name, speed) = match protocol.split_once(':') {
        Some((name, speed)) => (name, Some(speed)),
        None => (protocol, None),
    };
    let own = config.receive_own_messages;
    let wake_up = match (name, speed) {
        ("kwp-fast", None) => WakeUp::Fast,
        ("kwp-slow", None) => WakeUp::Slow,
        ("kw1281", speed) => {
            let baud_rate = speed.map_or(Ok(raw::BAUD_RATE), str::parse);
            let baud_rate = baud_rate.ok().filter(|b| (1200..=115_200).contains(b));
            let mut kw1281 = Kw1281Config::new(address);
            kw1281.baud_rate = baud_rate.ok_or_else(|| {
                refused("kline_raw: the speed of KW1281 has to be 1200 to 115200 baud")
            })?;
            kw1281.receive_own_messages = own;
            return Ok(Box::new(AsCan::kw1281(kw1281.open()?)));
        }
        _ => {
            return Err(refused(&format!(
                "{NAME}: the protocol has to be kwp-fast, kwp-slow or kw1281, not `{protocol}`"
            )));
        }
    };
    let mut raw = RawKLineConfig::new(address);
    raw.wake_up = wake_up;
    raw.receive_own_messages = own;
    Ok(Box::new(AsCan::kline(Box::new(raw.open()?))))
}

/// Opens the serial port of a plain cable.
#[cfg(feature = "kline_raw")]
fn open_cable(address: &str, baud_rate: u32) -> Result<Box<dyn super::Transport>> {
    let port = Port::new(address, baud_rate);
    let (transport, is_serial) = super::transport::open(&port)?;
    if !is_serial {
        return Err(Error::new(
            ErrorKind::Unsupported,
            format!(
                "{}: a plain K-Line cable has to be on a serial port of this computer",
                port.address
            ),
        ));
    }
    Ok(transport)
}
