//! [`AsCan`]: these buses for programs that only know CAN.

use std::fmt;
use std::time::{Duration, Instant};

use super::LinkInfo;
use crate::{
    Bus, BusInfo, Capabilities, DataFrame, Error, ErrorKind, FdFrame, Filter, Frame, Id,
    IdExt as _, Message, Protocol, Result, SoftwareFilters, id,
};

/// What every such bus can do in terms of CAN.
pub(super) trait CanView: Send + Sync {
    fn info(&self) -> &LinkInfo;
    fn send_frame(&self, frame: &Frame, timeout: Option<Duration>) -> Result<()>;
    /// `None` inside a message stands for one that has no form as a CAN frame.
    fn receive(&self, timeout: Option<Duration>) -> Result<Option<Message<Option<Frame>>>>;
}

/// A J1850, K-Line or J1708 bus as a [`Bus`], in the convention of `CANExplorer`.
///
/// | Bus | Identifier | Data |
/// | --- | --- | --- |
/// | J1850, K-Line | extended: the three bytes of the header | what follows, without the checksum |
/// | J1708 | standard: the MID | the whole message, with the MID and the checksum |
/// | KW1281 | extended: `0x12810000` and the module's address, plus `0x100` for what it says by itself after waking up | the title and data of a block |
///
/// More than 8 bytes make a CAN FD frame. Those have only some lengths, so zeros can follow
/// the data; the message itself has it exactly. More than 64 bytes don't fit, and such
/// messages are left out.
///
/// When sending, the zeros of a K-Line message are taken off again if its format byte has
/// the length, and those of a J1708 message if it has a checksum before them. A checksum is
/// added to a J1708 message that has none.
pub struct AsCan {
    link: Box<dyn CanView>,
    pub(super) info: BusInfo,
    filters: SoftwareFilters,
}

impl fmt::Debug for AsCan {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("AsCan")
            .field("info", &self.info)
            .finish_non_exhaustive()
    }
}

impl AsCan {
    /// Presents a bus.
    pub(super) fn from_view(link: Box<dyn CanView>) -> Self {
        let from = link.info();
        let mut info = BusInfo::new(from.interface, &*from.channel, Protocol::Fd)
            .with_bitrate(from.baud_rate)
            .with_capabilities(Capabilities::OWN_MESSAGES);
        info.device.clone_from(&from.device);
        Self {
            link,
            info,
            filters: SoftwareFilters::new(),
        }
    }
}

impl Bus for AsCan {
    fn info(&self) -> &BusInfo {
        &self.info
    }

    /// Returns when the message was sent, which includes waking up the other side if needed.
    /// The timeout is only for waiting until the adapter is free, and at least 0.1 s.
    fn send(&self, frame: &Frame, timeout: Option<Duration>) -> Result<()> {
        self.info.check_send(frame)?;
        self.link.send_frame(frame, timeout)
    }

    fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message>> {
        self.filters.recv(timeout, |timeout| {
            // A timeout too long to represent is the same as none.
            let deadline = timeout.and_then(|t| Instant::now().checked_add(t));
            loop {
                let left = deadline.map(|d| d.saturating_duration_since(Instant::now()));
                let Some(msg) = self.link.receive(left)? else {
                    return Ok(None);
                };
                if let Some(frame) = msg.frame.clone() {
                    return Ok(Some(msg.map(|_| frame)));
                }
                log::warn!(
                    "{}: left out a message that is too long for a CAN frame",
                    self.info.interface
                );
            }
        })
    }

    fn set_filters(&self, filters: &[Filter]) -> Result<()> {
        self.filters.set(filters, false);
        Ok(())
    }
}

/// A frame for some data, unless it is too long.
pub(super) fn to_frame(id: Id, data: &[u8]) -> Option<Frame> {
    if data.len() <= 8 {
        DataFrame::new(id, data).ok().map(Into::into)
    } else {
        FdFrame::new(id, data).ok().map(Into::into)
    }
}

/// The frame of a message with a header of three bytes.
pub(super) fn header_to_frame(header: [u8; 3], data: &[u8]) -> Option<Frame> {
    let [a, b, c] = header;
    to_frame(id::extended(u32::from_be_bytes([0, a, b, c])).ok()?, data)
}

pub(super) fn refused(why: &str) -> Error {
    Error::new(ErrorKind::InvalidInput, why)
}

/// The header and data in a frame.
pub(super) fn frame_to_header(frame: &Frame) -> Result<([u8; 3], &[u8])> {
    let header = match frame {
        Frame::Data(_) | Frame::Fd(_) => frame.id().filter(Id::is_extended),
        _ => None,
    };
    match header.map(|id| id.as_raw().to_be_bytes()) {
        Some([0, a, b, c]) => Ok(([a, b, c], frame.data())),
        _ => Err(refused(
            "this bus takes data frames whose extended identifier is a header of three bytes",
        )),
    }
}
