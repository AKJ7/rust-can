//! SAE J1708, the bus of older trucks and buses, through an RS-485 adapter.
//!
//! The interface name is `j1708`. The channel is the serial port, or an address as
//! [`legacy`](super#channels) says. A speed other than 9600 baud can follow after an `@`, or
//! be the bitrate. The option `listen_only` refuses to send.
//!
//! - **Messages are told apart by pauses**, which are only 1 ms. If the adapter or its driver
//!   delays what it receives, two messages can look like one.
//! - **Sending** waits for a pause. A collision with others is not repaired: what was on the
//!   bus instead is received, as [`J1708Event::Invalid`] in most cases.
//!
//! What the messages mean is in SAE J1587, and not part of this.

use std::fmt;
use std::time::{Duration, Instant};

use super::as_can::{CanView, refused, to_frame};
use super::worker::{Driver, Sink, Worker};
use super::{AsCan, LinkInfo, Transport, lost};
use crate::serial::Port;
use crate::wire::is_timeout;
use crate::{
    Bus, BusConfig, Capabilities, Error, ErrorClass, ErrorFrame, ErrorKind, Frame, IdExt as _,
    Message, Options, Result, Timestamp, id,
};

const NAME: &str = "j1708";
const BAUD_RATE: u32 = 9600;
/// With the MID and the checksum.
const MAX_LEN: usize = 21;
const MIN_LEN: usize = 2;
/// A pause of this many bits ends a message, and lets others start one. The standard has 10
/// for that, and up to 16 more by priority.
const GAP_BITS: u32 = 29;
/// How much longer to wait for the rest of a message that is not right.
const PATIENCE: u32 = 7;
const LISTEN: Duration = Duration::from_millis(10);
/// How long to wait for a pause before sending.
const BUSY: Duration = Duration::from_secs(1);
/// How much later than on the bus a message may be received.
const LATENCY: Duration = Duration::from_millis(100);

fn sum(bytes: &[u8]) -> u8 {
    bytes.iter().fold(0, |sum, b| sum.wrapping_add(*b))
}

/// A J1708 message.
#[derive(Clone, PartialEq, Eq, Hash)]
pub struct J1708Message {
    /// As it is on the bus.
    bytes: Vec<u8>,
}

impl J1708Message {
    /// A message from a MID, which says who sends it. The checksum is added.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::InvalidInput`] for more than 19 bytes of data.
    pub fn new(mid: u8, data: &[u8]) -> Result<Self> {
        let mut bytes = [&[mid], data].concat();
        bytes.push(sum(&bytes).wrapping_neg());
        Self::from_bytes(&bytes)
    }

    /// A message with its MID and checksum.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::InvalidInput`] unless it has 2 to 21 bytes and the checksum is right.
    pub fn from_bytes(bytes: &[u8]) -> Result<Self> {
        if !(MIN_LEN..=MAX_LEN).contains(&bytes.len()) {
            return Err(refused(
                "a J1708 message has up to 19 bytes between its MID and its checksum",
            ));
        }
        if sum(bytes) != 0 {
            return Err(refused("the checksum of the J1708 message is wrong"));
        }
        Ok(Self {
            bytes: bytes.into(),
        })
    }

    /// Who sent it.
    pub fn mid(&self) -> u8 {
        self.bytes[0]
    }

    /// What is between the MID and the checksum.
    pub fn data(&self) -> &[u8] {
        &self.bytes[1..self.bytes.len() - 1]
    }

    /// All of it, as it is on the bus.
    pub fn as_bytes(&self) -> &[u8] {
        &self.bytes
    }
}

impl fmt::Debug for J1708Message {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "J1708Message({}: {:02X?})", self.mid(), self.data())
    }
}

/// What is received from a J1708 bus.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum J1708Event {
    /// A message.
    Message(J1708Message),
    /// Bytes that are no message, such as after a collision.
    Invalid(Vec<u8>),
}

/// A J1708 bus.
pub trait J1708Bus: Send + Sync {
    /// What it is.
    fn info(&self) -> &LinkInfo;

    /// Sends a message. The timeout is only for waiting until the adapter is free.
    ///
    /// # Errors
    ///
    /// - [`ErrorKind::Timeout`] if there was no pause on the bus.
    /// - [`ErrorKind::Operation`] if this may only listen.
    /// - [`ErrorKind::Closed`] if the connection is lost.
    fn send(&self, message: &J1708Message, timeout: Option<Duration>) -> Result<()>;

    /// Receives something. `None` if there was nothing in time.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Closed`] if the connection is lost.
    fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message<J1708Event>>>;
}

/// How to open a [`SerialJ1708`].
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct J1708Config {
    /// The serial port, or an address as [`legacy`](super#channels) says.
    pub address: String,
    /// The speed: 9600 baud, unless the bus is unusual.
    pub baud_rate: u32,
    /// Whether to refuse to send.
    pub listen_only: bool,
    /// Whether to receive the messages this side sends.
    pub receive_own_messages: bool,
}

impl J1708Config {
    /// An adapter at an address.
    pub fn new(address: impl Into<String>) -> Self {
        Self {
            address: address.into(),
            baud_rate: BAUD_RATE,
            listen_only: false,
            receive_own_messages: false,
        }
    }

    /// Opens the bus.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Initialization`] if the port can't be opened.
    pub fn open(&self) -> Result<SerialJ1708> {
        let port = Port::new(&self.address, self.baud_rate);
        self.open_on(super::transport::open(&port)?.0)
    }

    /// Opens the bus over a connection that isn't built in. The address is only for messages.
    ///
    /// # Errors
    ///
    /// If no thread can be started.
    pub fn open_on(&self, transport: Box<dyn Transport>) -> Result<SerialJ1708> {
        let info = LinkInfo {
            interface: NAME,
            channel: self.address.clone(),
            device: None,
            baud_rate: self.baud_rate,
        };
        let bit = Duration::from_secs(1) / self.baud_rate.max(1);
        let driver = J1708Driver {
            transport,
            bit,
            bytes: Vec::new(),
            quiet_since: Instant::now(),
            echo: None,
        };
        let own = self.receive_own_messages;
        Ok(SerialJ1708 {
            worker: Worker::start(NAME, &info.channel, own, driver)?,
            info,
            listen_only: self.listen_only,
        })
    }
}

impl TryFrom<&BusConfig> for J1708Config {
    type Error = Error;

    fn try_from(config: &BusConfig) -> Result<Self> {
        super::check_plain(NAME, config)?;
        let mut options = Options::new(config);
        let mut this = Self::new(&config.channel);
        if let Some((address, speed)) = config.channel.rsplit_once('@') {
            address.clone_into(&mut this.address);
            this.baud_rate = speed.trim().parse().map_err(|_| {
                refused(&format!(
                    "{NAME}: the speed after the @ has to be a number, not `{speed}`"
                ))
            })?;
        }
        this.baud_rate = config.bitrate.unwrap_or(this.baud_rate);
        if this.baud_rate == 0 {
            return Err(refused("j1708: the speed can't be 0"));
        }
        this.listen_only = options.bool("listen_only")?.unwrap_or(false);
        options.finish();
        this.receive_own_messages = config.receive_own_messages;
        Ok(this)
    }
}

/// A J1708 bus on a serial port.
#[derive(Debug)]
pub struct SerialJ1708 {
    worker: Worker<J1708Message, J1708Event>,
    info: LinkInfo,
    listen_only: bool,
}

impl J1708Bus for SerialJ1708 {
    fn info(&self) -> &LinkInfo {
        &self.info
    }

    fn send(&self, message: &J1708Message, timeout: Option<Duration>) -> Result<()> {
        if self.listen_only {
            return Err(Error::new(
                ErrorKind::Operation,
                "a bus in listen-only mode can't send",
            ));
        }
        self.worker.send(message.clone(), timeout)
    }

    fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message<J1708Event>>> {
        self.worker.recv(timeout)
    }
}

struct J1708Driver {
    transport: Box<dyn Transport>,
    bit: Duration,
    /// Received since the last pause.
    bytes: Vec<u8>,
    /// When there last was something on the bus. In the future while sending.
    quiet_since: Instant,
    /// What was sent, and until when it can come back.
    echo: Option<(Vec<u8>, Instant)>,
}

impl J1708Driver {
    fn gap(&self) -> Duration {
        self.bit * GAP_BITS
    }

    fn take(&mut self, timeout: Duration, out: &Sink<J1708Event>) -> Result<()> {
        let mut bytes = [0; 256];
        match self.transport.read(&mut bytes, timeout) {
            Ok(0) => return Err(lost(NAME, std::io::ErrorKind::UnexpectedEof.into())),
            Ok(n) => {
                self.quiet_since = self.quiet_since.max(Instant::now());
                for byte in &bytes[..n] {
                    self.bytes.push(*byte);
                    if self.bytes.len() == MAX_LEN {
                        self.finish(out);
                    }
                }
                return Ok(());
            }
            Err(e) if is_timeout(&e) => {}
            Err(e) => return Err(lost(NAME, e)),
        }
        let complete = self.bytes.len() >= MIN_LEN && sum(&self.bytes) == 0;
        let gap = self.gap() * if complete { 1 } else { PATIENCE };
        if !self.bytes.is_empty() && self.quiet_since.elapsed() >= gap {
            self.finish(out);
        }
        Ok(())
    }

    fn finish(&mut self, out: &Sink<J1708Event>) {
        let bytes = std::mem::take(&mut self.bytes);
        if let Some((echo, until)) = self.echo.take() {
            if Instant::now() < until {
                if echo == bytes {
                    return;
                }
                self.echo = Some((echo, until));
            }
        }
        let event = match J1708Message::from_bytes(&bytes) {
            Ok(message) => J1708Event::Message(message),
            Err(_) => J1708Event::Invalid(bytes),
        };
        out.received(event, Timestamp::now());
    }
}

impl Driver for J1708Driver {
    type Request = J1708Message;
    type Event = J1708Event;

    fn transmit(&mut self, message: &J1708Message, out: &Sink<J1708Event>) -> Result<()> {
        let end = Instant::now() + BUSY;
        loop {
            let now = Instant::now();
            let left = (self.quiet_since + self.gap()).saturating_duration_since(now);
            self.take(left, out)?;
            if self.bytes.is_empty() && self.quiet_since.elapsed() >= self.gap() {
                break;
            }
            if now > end {
                return Err(Error::new(ErrorKind::Timeout, "the bus is busy"));
            }
        }
        let bytes = message.as_bytes();
        self.transport.write(bytes).map_err(|e| lost(NAME, e))?;
        // Each byte has a start and a stop bit.
        let time = self.bit * 10 * u32::try_from(bytes.len()).unwrap_or(0);
        self.quiet_since = Instant::now() + time;
        self.echo = Some((bytes.into(), self.quiet_since + LATENCY));
        out.sent(|| J1708Event::Message(message.clone()));
        Ok(())
    }

    fn listen(&mut self, out: &Sink<J1708Event>) -> Result<()> {
        let timeout = if self.bytes.is_empty() {
            LISTEN
        } else {
            self.gap()
        };
        self.take(timeout, out)
    }
}

/// The message in the data of a CAN frame.
fn from_can(frame: &Frame) -> Result<J1708Message> {
    let id = match frame {
        Frame::Data(_) | Frame::Fd(_) => frame.id().filter(|id| !id.is_extended()),
        _ => None,
    };
    let data = frame.data();
    if data.is_empty() || id.map(|id| id.as_raw()) != Some(data[0].into()) {
        return Err(refused(
            "J1708 takes data frames whose standard identifier is the MID, and whose data is \
             the whole message, starting with the MID",
        ));
    }
    if data.len() < MIN_LEN || sum(data) != 0 {
        return J1708Message::new(data[0], &data[1..]);
    }
    // What made it fit a CAN FD frame doesn't belong to it.
    let mut bytes = data;
    while let [rest @ .., 0] = bytes {
        let same = crate::frame::fd_padded_len(rest.len()) == Some(data.len());
        if !(matches!(frame, Frame::Fd(_)) && same) {
            break;
        }
        bytes = rest;
    }
    J1708Message::from_bytes(bytes)
}

impl CanView for Box<dyn J1708Bus> {
    fn info(&self) -> &LinkInfo {
        (**self).info()
    }

    fn send_frame(&self, frame: &Frame, timeout: Option<Duration>) -> Result<()> {
        self.send(&from_can(frame)?, timeout)
    }

    fn receive(&self, timeout: Option<Duration>) -> Result<Option<Message<Option<Frame>>>> {
        let msg = self.recv(timeout)?;
        Ok(msg.map(|msg| {
            msg.map(|event| match event {
                J1708Event::Message(m) => {
                    to_frame(id::standard(m.mid().into()).ok()?, m.as_bytes())
                }
                J1708Event::Invalid(_) => Some(ErrorFrame::new(ErrorClass::BUS_ERROR).into()),
            })
        }))
    }
}

impl AsCan {
    /// Presents a J1708 bus. What is not a message is received as an error frame.
    pub fn j1708(bus: Box<dyn J1708Bus>) -> Self {
        let mut this = Self::from_view(Box::new(bus));
        this.info.capabilities |= Capabilities::ERROR_FRAMES;
        this
    }
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    let bus = J1708Config::try_from(config)?.open()?;
    Ok(Box::new(AsCan::j1708(Box::new(bus))))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn messages() {
        let message = J1708Message::new(128, &[84, 100]).unwrap();
        assert_eq!(message.as_bytes(), [128, 84, 100, 200]);
        assert_eq!((message.mid(), message.data()), (128, &[84, 100][..]));
        assert!(J1708Message::new(1, &[0; 19]).is_ok());
        assert!(J1708Message::new(1, &[0; 20]).is_err());
        assert!(J1708Message::from_bytes(&[128, 84, 100, 201]).is_err());
        assert!(J1708Message::from_bytes(&[0]).is_err());
    }

    #[test]
    fn as_can_frames() {
        for len in 0..=19 {
            let message = J1708Message::new(140, &vec![7; len]).unwrap();
            let id = id::standard(140).unwrap();
            let frame = to_frame(id, message.as_bytes()).unwrap();
            assert_eq!(from_can(&frame).unwrap(), message, "{len}");
        }
        let id = id::standard(128).unwrap();
        let without = to_frame(id, &[128, 84, 100]).unwrap();
        assert_eq!(from_can(&without).unwrap().as_bytes(), [128, 84, 100, 200]);
        let other = to_frame(id, &[129, 84, 100]).unwrap();
        assert!(from_can(&other).is_err());
    }
}
