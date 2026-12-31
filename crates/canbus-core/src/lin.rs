//! LIN, the bus next to CAN in most vehicles: frames, what else happens on the bus, and the
//! [`LinBus`] trait.
//!
//! On a LIN bus, one node is the master. It sends a *header* with an identifier, and one node
//! answers with the *response*: up to eight bytes and a checksum. That node may be the
//! master itself.

use alloc::boxed::Box;
use alloc::string::String;
use alloc::sync::Arc;
use core::fmt;
use core::time::Duration;

use crate::error::{Error, Result};
use crate::frame::FrameError;
use crate::message::Message;

/// The most data bytes in a LIN frame.
pub const LIN_MAX_LEN: usize = 8;

/// The identifier of a LIN frame: 0 to 63.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct LinId(u8);

impl LinId {
    /// The highest identifier.
    pub const MAX: Self = Self(0x3F);
    /// The master's diagnostic request.
    pub const MASTER_REQUEST: Self = Self(0x3C);
    /// A slave's diagnostic response.
    pub const SLAVE_RESPONSE: Self = Self(0x3D);

    /// An identifier.
    ///
    /// # Errors
    ///
    /// [`FrameError::InvalidLinId`] if `raw` is above `0x3F`.
    pub const fn new(raw: u8) -> Result<Self, FrameError> {
        if raw > Self::MAX.0 {
            return Err(FrameError::InvalidLinId(raw));
        }
        Ok(Self(raw))
    }

    /// The identifier in a byte that has other bits in it, such as [`LinId::protected`].
    pub const fn from_low_bits(byte: u8) -> Self {
        Self(byte & Self::MAX.0)
    }

    /// Its numeric value.
    pub const fn as_raw(self) -> u8 {
        self.0
    }

    /// The byte that is sent: the identifier with its two parity bits.
    pub const fn protected(self) -> u8 {
        let id = self.0;
        let p0 = (id ^ (id >> 1) ^ (id >> 2) ^ (id >> 4)) & 1;
        let p1 = !((id >> 1) ^ (id >> 3) ^ (id >> 4) ^ (id >> 5)) & 1;
        id | (p0 << 6) | (p1 << 7)
    }

    /// Whether it is one of the two for diagnostics.
    pub const fn is_diagnostic(self) -> bool {
        self.0 == Self::MASTER_REQUEST.0 || self.0 == Self::SLAVE_RESPONSE.0
    }
}

/// What the checksum of a response covers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum Checksum {
    /// Only the data: LIN 1.x, and diagnostic frames.
    Classic,
    /// The protected identifier too: LIN 2.x.
    #[default]
    Enhanced,
}

impl Checksum {
    /// The one that frames with this identifier have on a bus that uses `self`. Diagnostic
    /// frames always have the classic one.
    #[must_use]
    pub const fn for_id(self, id: LinId) -> Self {
        if id.is_diagnostic() {
            Self::Classic
        } else {
            self
        }
    }

    /// Computes it.
    pub fn compute(self, id: LinId, data: &[u8]) -> u8 {
        let start = match self {
            Self::Classic => 0,
            Self::Enhanced => u16::from(id.protected()),
        };
        let sum = data.iter().fold(start, |sum, &byte| {
            let sum = sum + u16::from(byte);
            if sum > 0xFF { sum - 0xFF } else { sum }
        });
        // Never above 0xFF, as every step takes the carry off.
        !sum.to_le_bytes()[0]
    }
}

/// Up to eight bytes. Those after the last are 0, so that comparing works.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Default)]
struct Bytes {
    bytes: [u8; LIN_MAX_LEN],
    len: u8,
}

impl Bytes {
    /// As much of `data` as fits.
    fn new(data: &[u8]) -> Self {
        let len = data.len().min(LIN_MAX_LEN);
        let mut bytes = [0; LIN_MAX_LEN];
        bytes[..len].copy_from_slice(&data[..len]);
        #[allow(clippy::cast_possible_truncation)] // at most 8
        let len = len as u8;
        Self { bytes, len }
    }

    fn as_slice(&self) -> &[u8] {
        &self.bytes[..usize::from(self.len)]
    }
}

impl fmt::Debug for Bytes {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:02X?}", self.as_slice())
    }
}

/// A LIN frame: a header with its response.
///
/// ```
/// use canbus_core::lin::{Checksum, LinFrame, LinId};
///
/// let frame = LinFrame::new(LinId::new(0x10)?, &[1, 2])?;
/// assert_eq!(frame.checksum_type(), Checksum::Enhanced);
/// assert_eq!(frame.id().protected(), 0x50);
/// # Ok::<(), canbus_core::FrameError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct LinFrame {
    id: LinId,
    data: Bytes,
    checksum: Checksum,
}

impl LinFrame {
    /// A frame with the enhanced checksum, or the classic one if it is for diagnostics.
    ///
    /// # Errors
    ///
    /// [`FrameError::InvalidLength`] unless there are 1 to 8 bytes.
    pub fn new(id: LinId, data: &[u8]) -> Result<Self, FrameError> {
        if data.is_empty() || data.len() > LIN_MAX_LEN {
            return Err(FrameError::InvalidLength {
                len: data.len(),
                min: 1,
                max: LIN_MAX_LEN,
            });
        }
        Ok(Self {
            id,
            data: Bytes::new(data),
            checksum: Checksum::Enhanced.for_id(id),
        })
    }

    /// With this checksum. Diagnostic frames keep the classic one.
    #[must_use]
    pub const fn with_checksum(mut self, checksum: Checksum) -> Self {
        self.checksum = checksum.for_id(self.id);
        self
    }

    /// The identifier.
    pub const fn id(&self) -> LinId {
        self.id
    }

    /// The data bytes.
    pub fn data(&self) -> &[u8] {
        self.data.as_slice()
    }

    /// Which checksum it has.
    pub const fn checksum_type(&self) -> Checksum {
        self.checksum
    }

    /// The checksum itself.
    pub fn checksum(&self) -> u8 {
        self.checksum.compute(self.id, self.data())
    }
}

/// What was wrong on the bus.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum LinErrorKind {
    /// The checksum doesn't fit the data.
    Checksum,
    /// The parity bits don't fit the identifier.
    Parity,
    /// The sync byte, by which slaves find the baud rate, was malformed.
    Sync,
    /// A byte had no stop bit.
    Framing,
    /// A bit on the bus was not the one that was sent.
    Bit,
    /// The response ended early.
    Incomplete,
    /// The bus is shorted to ground or to the supply.
    Short,
    /// Something else, with the driver's code if it has one.
    Other(Option<u32>),
}

impl fmt::Display for LinErrorKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Checksum => "checksum error",
            Self::Parity => "parity error",
            Self::Sync => "sync error",
            Self::Framing => "framing error",
            Self::Bit => "bit error",
            Self::Incomplete => "incomplete response",
            Self::Short => "short circuit",
            Self::Other(None) => "error",
            Self::Other(Some(code)) => return write!(f, "error {code}"),
        })
    }
}

/// An error on the bus.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct LinError {
    kind: LinErrorKind,
    id: Option<LinId>,
    data: Bytes,
}

impl LinError {
    /// An error of which nothing else is known.
    pub fn new(kind: LinErrorKind) -> Self {
        Self {
            kind,
            id: None,
            data: Bytes::default(),
        }
    }

    /// With the identifier of the frame that it was in.
    #[must_use]
    pub const fn with_id(mut self, id: LinId) -> Self {
        self.id = Some(id);
        self
    }

    /// With the data that arrived, of which the first 8 bytes are kept.
    #[must_use]
    pub fn with_data(mut self, data: &[u8]) -> Self {
        self.data = Bytes::new(data);
        self
    }

    /// What was wrong.
    pub const fn kind(&self) -> LinErrorKind {
        self.kind
    }

    /// The identifier of the frame, if the adapter tells.
    pub const fn id(&self) -> Option<LinId> {
        self.id
    }

    /// The data that arrived, as far as the adapter tells.
    pub fn data(&self) -> &[u8] {
        self.data.as_slice()
    }
}

/// Something that happened on a LIN bus.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum LinEvent {
    /// A header and its response.
    Frame(LinFrame),
    /// A header that nobody answered.
    NoResponse(LinId),
    /// An error.
    Error(LinError),
    /// Somebody woke the bus up.
    WakeUp,
    /// The bus went to sleep.
    Sleep,
}

impl LinEvent {
    /// The identifier, if it has one.
    pub const fn id(&self) -> Option<LinId> {
        match self {
            Self::Frame(f) => Some(f.id),
            Self::NoResponse(id) => Some(*id),
            Self::Error(e) => e.id,
            Self::WakeUp | Self::Sleep => None,
        }
    }
}

impl From<LinFrame> for LinEvent {
    fn from(frame: LinFrame) -> Self {
        Self::Frame(frame)
    }
}

impl From<LinError> for LinEvent {
    fn from(error: LinError) -> Self {
        Self::Error(error)
    }
}

/// A [`LinEvent`], and what was observed about it.
/// [`Direction::Tx`](crate::Direction::Tx) means that this bus sent the response.
pub type LinMessage = Message<LinEvent>;

/// What a node does on the bus.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum LinMode {
    /// It sends the headers. There is one on each bus.
    #[default]
    Master,
    /// It answers headers, or only listens.
    Slave,
}

impl fmt::Display for LinMode {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Master => "master",
            Self::Slave => "slave",
        })
    }
}

/// What an open LIN bus is.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct LinInfo {
    /// The backend's interface name, as used to open it.
    pub interface: String,
    /// The channel, without its mode.
    pub channel: String,
    /// What this node does.
    pub mode: LinMode,
    /// In bits per second.
    pub baudrate: u32,
    /// The checksum of this bus's frames, except those for diagnostics.
    pub checksum: Checksum,
    /// Which adapter it is, when the driver tells.
    pub device: Option<String>,
}

impl LinInfo {
    /// Information about a bus with the enhanced checksum.
    pub fn new(
        interface: impl Into<String>,
        channel: impl Into<String>,
        mode: LinMode,
        baudrate: u32,
    ) -> Self {
        Self {
            interface: interface.into(),
            channel: channel.into(),
            mode,
            baudrate,
            checksum: Checksum::Enhanced,
            device: None,
        }
    }

    /// With this checksum.
    #[must_use]
    pub fn with_checksum(mut self, checksum: Checksum) -> Self {
        self.checksum = checksum;
        self
    }

    /// With a description of the adapter.
    #[must_use]
    pub fn with_device(mut self, device: impl Into<String>) -> Self {
        self.device = Some(device.into());
        self
    }
}

/// A LIN bus: one channel of an adapter, opened as master or slave.
///
/// Threads, timeouts and closing are as with [`Bus`](crate::Bus).
pub trait LinBus: Send + Sync {
    /// What this bus is.
    fn info(&self) -> &LinInfo;

    /// Sends a header and the response to it. Only for a master.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Unsupported`](crate::ErrorKind::Unsupported) for a slave,
    /// [`ErrorKind::InvalidInput`](crate::ErrorKind::InvalidInput) for a checksum that the
    /// adapter can't send on this bus, and
    /// [`ErrorKind::Operation`](crate::ErrorKind::Operation) for driver errors.
    fn publish(&self, frame: &LinFrame) -> Result<()>;

    /// Sends a header for another node to answer. Only for a master. What comes of it is
    /// received: [`LinEvent::Frame`], [`LinEvent::NoResponse`] or [`LinEvent::Error`].
    ///
    /// `len` is the length of the response, if it is known. Some adapters notice its end
    /// sooner with it.
    ///
    /// # Errors
    ///
    /// Those of [`LinBus::publish`], and
    /// [`ErrorKind::InvalidInput`](crate::ErrorKind::InvalidInput) for a length that isn't
    /// 1 to 8.
    fn send_header(&self, id: LinId, len: Option<u8>) -> Result<()>;

    /// Sets the response that this slave gives to a header from now on.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Unsupported`](crate::ErrorKind::Unsupported) for a master or an adapter
    /// that can't, and otherwise those of [`LinBus::publish`].
    fn set_response(&self, frame: &LinFrame) -> Result<()>;

    /// Gives these responses to the next headers with this identifier, one each, before the
    /// one of [`LinBus::set_response`]. They replace those that are still waiting. This is
    /// how a slave sends a message of several frames.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Unsupported`](crate::ErrorKind::Unsupported) unless this is a slave of an
    /// adapter that can, [`ErrorKind::InvalidInput`](crate::ErrorKind::InvalidInput) for a
    /// frame with another identifier, and otherwise those of [`LinBus::publish`].
    fn respond_once(&self, id: LinId, frames: &[LinFrame]) -> Result<()> {
        let _ = (id, frames);
        Err(Error::new(
            crate::error::ErrorKind::Unsupported,
            "this LIN interface can't give a response only once",
        ))
    }

    /// Receives what happens next, waiting at most `timeout`. `Ok(None)` means the timeout
    /// ran out.
    ///
    /// Responses that this bus gave are only received when own messages were asked for when
    /// opening it.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Operation`](crate::ErrorKind::Operation) for driver errors, and
    /// [`ErrorKind::Closed`](crate::ErrorKind::Closed) if the adapter was unplugged.
    fn recv(&self, timeout: Option<Duration>) -> Result<Option<LinMessage>>;
}

macro_rules! forward {
    ($($pointer:ty),*) => {$(
        impl<B: LinBus + ?Sized> LinBus for $pointer {
            fn info(&self) -> &LinInfo {
                (**self).info()
            }

            fn publish(&self, frame: &LinFrame) -> Result<()> {
                (**self).publish(frame)
            }

            fn send_header(&self, id: LinId, len: Option<u8>) -> Result<()> {
                (**self).send_header(id, len)
            }

            fn set_response(&self, frame: &LinFrame) -> Result<()> {
                (**self).set_response(frame)
            }

            fn respond_once(&self, id: LinId, frames: &[LinFrame]) -> Result<()> {
                (**self).respond_once(id, frames)
            }

            fn recv(&self, timeout: Option<Duration>) -> Result<Option<LinMessage>> {
                (**self).recv(timeout)
            }
        }
    )*};
}
forward!(Box<B>, Arc<B>);

#[cfg(test)]
mod tests {
    use super::*;

    fn id(raw: u8) -> LinId {
        LinId::new(raw).unwrap()
    }

    #[test]
    fn identifiers() {
        assert_eq!(LinId::new(0x40), Err(FrameError::InvalidLinId(0x40)));
        // From the table in the LIN specification.
        let table = [
            (0x00, 0x80),
            (0x01, 0xC1),
            (0x02, 0x42),
            (0x10, 0x50),
            (0x3C, 0x3C),
            (0x3D, 0x7D),
            (0x3F, 0xBF),
        ];
        for (raw, protected) in table {
            assert_eq!(id(raw).protected(), protected, "{raw:#X}");
            assert_eq!(LinId::from_low_bits(protected), id(raw));
        }
    }

    #[test]
    fn checksums() {
        // 0x55 + 0x93 + 0xE5 is 0x1CD, and the carry is added: 0xCE.
        let frame = LinFrame::new(id(0x0A), &[0x55, 0x93, 0xE5]).unwrap();
        assert_eq!(frame.id().protected(), 0xCA);
        let classic = frame.with_checksum(Checksum::Classic);
        assert_eq!(classic.checksum(), !0xCE);
        // The protected identifier 0xCA is added too: 0x198, so 0x99.
        assert_eq!(frame.checksum(), !0x99);
        let request = LinFrame::new(LinId::MASTER_REQUEST, &[1]).unwrap();
        assert_eq!(request.checksum_type(), Checksum::Classic);
        let request = request.with_checksum(Checksum::Enhanced);
        assert_eq!(request.checksum_type(), Checksum::Classic);
    }

    #[test]
    fn lengths() {
        assert!(LinFrame::new(id(1), &[]).is_err());
        assert!(LinFrame::new(id(1), &[0; 9]).is_err());
        assert_eq!(LinFrame::new(id(1), &[7; 8]).unwrap().data(), [7; 8]);
        let error = LinError::new(LinErrorKind::Checksum).with_data(&[1; 9]);
        assert_eq!(error.data(), [1; 8]);
    }
}
