//! SAE J1850 VPW, also known as GM Class 2, through ELM327 and OBDLink adapters.
//!
//! The interface name is `elm327_vpw`. The channel is the serial port, or an address as
//! [`legacy`](super#channels) says. The options are `serial_baudrate` and `timeout`, as for
//! [`elm327`](super::elm327).
//!
//! The adapter listens to all messages, and stops for a moment to send one. It then waits for
//! responses, so sending takes up to a few tenths of a second.

use std::fmt;
use std::time::Duration;

use super::as_can::{CanView, frame_to_header, header_to_frame};
pub use super::at::Adapter;
use super::at::Elm;
use super::header_bus::{HeaderDriver, HeaderFrame};
use super::worker::Worker;
use super::{AsCan, LinkInfo};
use crate::{Bus, BusConfig, Error, Frame, Message, Options, Result};

const NAME: &str = "elm327_vpw";
const BAUD_RATE: u32 = 10_400;

/// A J1850 message, without its checksum.
#[derive(Clone, PartialEq, Eq, Hash)]
pub struct J1850Frame {
    header: [u8; 3],
    data: Vec<u8>,
}

impl J1850Frame {
    /// A message with a header of three bytes.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::InvalidInput`](crate::ErrorKind::InvalidInput) without data.
    pub fn new(priority: u8, target: u8, source: u8, data: &[u8]) -> Result<Self> {
        if data.is_empty() {
            return Err(super::as_can::refused("a J1850 message needs data"));
        }
        Ok(Self {
            header: [priority, target, source],
            data: data.into(),
        })
    }

    /// The first byte of the header: the priority and the kind of message.
    pub fn priority(&self) -> u8 {
        self.header[0]
    }

    /// Whom it is for, or what it is about.
    pub fn target(&self) -> u8 {
        self.header[1]
    }

    /// Who sent it.
    pub fn source(&self) -> u8 {
        self.header[2]
    }

    /// What follows the header.
    pub fn data(&self) -> &[u8] {
        &self.data
    }
}

impl fmt::Debug for J1850Frame {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "J1850Frame({:02X?} {:02X?})", self.header, self.data)
    }
}

impl HeaderFrame for J1850Frame {
    fn from_parts(header: [u8; 3], data: Vec<u8>) -> Self {
        Self { header, data }
    }

    /// A CRC with the polynomial 1D, inverted.
    fn checksum(bytes: &[u8]) -> u8 {
        !bytes.iter().fold(0xFF, |crc, byte| {
            (0..8).fold(crc ^ byte, |crc: u8, _| {
                let next = crc << 1;
                if crc & 0x80 == 0 { next } else { next ^ 0x1D }
            })
        })
    }

    fn parts(&self) -> ([u8; 3], &[u8]) {
        (self.header, &self.data)
    }
}

/// A J1850 bus.
pub trait J1850Bus: Send + Sync {
    /// What it is.
    fn info(&self) -> &LinkInfo;

    /// Sends a message. The timeout is only for waiting until the adapter is free.
    ///
    /// # Errors
    ///
    /// - [`ErrorKind::Timeout`](crate::ErrorKind::Timeout) if the adapter stayed busy.
    /// - [`ErrorKind::Operation`](crate::ErrorKind::Operation) if it could not send.
    /// - [`ErrorKind::Closed`](crate::ErrorKind::Closed) if the connection is lost.
    fn send(&self, frame: &J1850Frame, timeout: Option<Duration>) -> Result<()>;

    /// Receives a message. `None` if there was none in time.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Closed`](crate::ErrorKind::Closed) if the connection is lost.
    fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message<J1850Frame>>>;
}

/// How to open an [`Elm327Vpw`].
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct VpwConfig {
    /// How to reach the adapter.
    pub adapter: Adapter,
    /// Whether to receive the messages this bus sends.
    pub receive_own_messages: bool,
}

impl VpwConfig {
    /// An adapter at an address.
    pub fn new(address: impl Into<String>) -> Self {
        Self {
            adapter: Adapter::new(address),
            receive_own_messages: false,
        }
    }

    /// Opens the bus.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Initialization`](crate::ErrorKind::Initialization) if the port can't be opened or no adapter answers.
    pub fn open(&self) -> Result<Elm327Vpw> {
        self.start(Elm::open(NAME, &self.adapter)?)
    }

    /// Opens the bus over a connection that isn't built in. The address is only for messages.
    ///
    /// # Errors
    ///
    /// Those of [`VpwConfig::open`].
    pub fn open_on(&self, transport: Box<dyn super::Transport>) -> Result<Elm327Vpw> {
        self.start(Elm::set_up(NAME, &self.adapter, transport, &[])?)
    }

    fn start(&self, elm: Elm) -> Result<Elm327Vpw> {
        let info = LinkInfo {
            interface: NAME,
            channel: self.adapter.address.clone(),
            device: Some(elm.device.clone()),
            baud_rate: BAUD_RATE,
        };
        let driver = HeaderDriver::new(elm, 2)?;
        let own = self.receive_own_messages;
        Ok(Elm327Vpw {
            worker: Worker::start(NAME, &info.channel, own, driver)?,
            info,
        })
    }
}

impl TryFrom<&BusConfig> for VpwConfig {
    type Error = Error;

    fn try_from(config: &BusConfig) -> Result<Self> {
        super::check_plain(NAME, config)?;
        let mut options = Options::new(config);
        let adapter = Adapter::from_options(config, &mut options)?;
        options.finish();
        Ok(Self {
            adapter,
            receive_own_messages: config.receive_own_messages,
        })
    }
}

/// A J1850 VPW bus through an ELM327 or OBDLink adapter.
#[derive(Debug)]
pub struct Elm327Vpw {
    worker: Worker<J1850Frame, J1850Frame>,
    info: LinkInfo,
}

impl J1850Bus for Elm327Vpw {
    fn info(&self) -> &LinkInfo {
        &self.info
    }

    fn send(&self, frame: &J1850Frame, timeout: Option<Duration>) -> Result<()> {
        self.worker.send(frame.clone(), timeout)
    }

    fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message<J1850Frame>>> {
        self.worker.recv(timeout)
    }
}

impl CanView for Box<dyn J1850Bus> {
    fn info(&self) -> &LinkInfo {
        (**self).info()
    }

    fn send_frame(&self, frame: &Frame, timeout: Option<Duration>) -> Result<()> {
        let ([priority, target, source], data) = frame_to_header(frame)?;
        self.send(&J1850Frame::new(priority, target, source, data)?, timeout)
    }

    fn receive(&self, timeout: Option<Duration>) -> Result<Option<Message<Option<Frame>>>> {
        let msg = self.recv(timeout)?;
        Ok(msg.map(|msg| msg.map(|f| header_to_frame(f.header, &f.data))))
    }
}

impl AsCan {
    /// Presents a J1850 bus.
    pub fn j1850(bus: Box<dyn J1850Bus>) -> Self {
        Self::from_view(Box::new(bus))
    }
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    let bus = VpwConfig::try_from(config)?.open()?;
    Ok(Box::new(AsCan::j1850(Box::new(bus))))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn checksum() {
        // From the ELM327's data sheet.
        let bytes = [0x48, 0x6B, 0x10, 0x41, 0x00, 0xBE, 0x3E, 0xB8, 0x11];
        assert_eq!(J1850Frame::checksum(&bytes), 0xFA);
        let bytes = [0x48, 0x6B, 0x18, 0x41, 0x00, 0x80, 0x10, 0x80, 0x00];
        assert_eq!(J1850Frame::checksum(&bytes), 0xC0);
    }
}
