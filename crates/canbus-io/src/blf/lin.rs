//! The objects of a BLF file that are about LIN.

use canbus_core::lin::{Checksum, LinError, LinErrorKind, LinEvent, LinFrame, LinId, LinMessage};
use canbus_core::{Direction, Result};

use super::{Object, u16_at};
use crate::text::LineError;

pub(super) const MESSAGE: u32 = 11;
pub(super) const CRC_ERROR: u32 = 12;
const RECEIVE_ERROR: u32 = 14;
const SEND_ERROR: u32 = 15;
const SYNC_ERROR: u32 = 18;
const SLEEP: u32 = 20;
const WAKE_UP: u32 = 21;
// What newer programs write. They start with the time, baud rate and channel of the frame.
const MESSAGE2: u32 = 57;
const SEND_ERROR2: u32 = 58;
const SYNC_ERROR2: u32 = 59;
const CRC_ERROR2: u32 = 60;
const RECEIVE_ERROR2: u32 = 61;
const WAKE_UP2: u32 = 62;

const WAS_AWAKE: u8 = 1;
const IS_AWAKE: u8 = 2;

/// Where the fields of an object are.
struct Places {
    channel: usize,
    /// Followed by the length.
    id: usize,
    data: usize,
    /// Followed by the direction, after two bytes.
    crc: usize,
}

const OLD: Places = Places {
    channel: 0,
    id: 2,
    data: 4,
    crc: 16,
};
const NEW: Places = Places {
    channel: 12,
    id: 37,
    data: 112,
    crc: 120,
};

impl Object<'_> {
    /// The LIN message in it, if this type of object holds one. A header without a response
    /// is a send error to Vector's programs, and other than checksum and sync errors, the
    /// kind of an error is only a number.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::InvalidInput`](canbus_core::ErrorKind::InvalidInput) if the object is
    /// malformed.
    pub fn lin_message(&self) -> Option<Result<LinMessage>> {
        let places = match self.kind {
            MESSAGE | CRC_ERROR | RECEIVE_ERROR | SEND_ERROR | SYNC_ERROR | SLEEP | WAKE_UP => OLD,
            MESSAGE2 | SEND_ERROR2 | SYNC_ERROR2 | CRC_ERROR2 | RECEIVE_ERROR2 | WAKE_UP2 => NEW,
            _ => return None,
        };
        Some(self.decode_lin(&places).map_err(|e| self.malformed(e)))
    }

    fn decode_lin(&self, places: &Places) -> Result<LinMessage, LineError> {
        const SHORT: &str = "it is too short";
        let byte = |at: usize| self.data.get(at).copied().ok_or(SHORT);
        let id = || byte(places.id).map(LinId::from_low_bits);
        let data = || {
            let len = usize::from(byte(places.id + 1)?).min(8);
            self.data.get(places.data..places.data + len).ok_or(SHORT)
        };
        let error = |kind| Ok::<_, &str>(LinError::new(kind).with_id(id()?));
        let mut own = false;
        let event = match self.kind {
            MESSAGE | MESSAGE2 => {
                let (id, data) = (id()?, data()?);
                let crc = u16_at(self.data, places.crc).ok_or(SHORT)?;
                own = byte(places.crc + 2)? == 1;
                let checksum = [Checksum::Classic, Checksum::Enhanced]
                    .into_iter()
                    .find(|c| u16::from(c.compute(id, data)) == crc)
                    .unwrap_or_default();
                LinFrame::new(id, data)?.with_checksum(checksum).into()
            }
            CRC_ERROR | CRC_ERROR2 => error(LinErrorKind::Checksum)?.with_data(data()?).into(),
            RECEIVE_ERROR | RECEIVE_ERROR2 => {
                // The old one has no data, and other fields in their place.
                let (reason, data) = match self.kind {
                    RECEIVE_ERROR => (byte(8)?, &[][..]),
                    _ => (byte(places.data + 10)?, data()?),
                };
                let kind = LinErrorKind::Other(Some(reason.into()));
                error(kind)?.with_data(data).into()
            }
            SEND_ERROR | SEND_ERROR2 => LinEvent::NoResponse(id()?),
            SYNC_ERROR | SYNC_ERROR2 => LinError::new(LinErrorKind::Sync).into(),
            SLEEP if byte(3)? & IS_AWAKE == 0 => LinEvent::Sleep,
            _ => LinEvent::WakeUp,
        };
        let channel = u16_at(self.data, places.channel).ok_or(SHORT)?;
        let time = self.timestamp().ok_or("it has no time")?;
        let mut msg = LinMessage::new(event, time);
        // They count from 1.
        if let Some(index) = channel.checked_sub(1) {
            msg = msg.with_channel(u32::from(index));
        }
        if own {
            msg = msg.with_direction(Direction::Tx);
        }
        Ok(msg)
    }
}

/// The type of an object for a message, and what follows its header.
pub(super) fn encode(msg: &LinMessage, channel: u16) -> Result<(u32, Vec<u8>), &'static str> {
    let (kind, size) = match &msg.frame {
        LinEvent::Frame(_) => (MESSAGE, 24),
        LinEvent::NoResponse(_) => (SEND_ERROR, 8),
        LinEvent::Error(e) => match e.kind() {
            LinErrorKind::Checksum => (CRC_ERROR, 24),
            LinErrorKind::Sync => (SYNC_ERROR, 16),
            _ => (RECEIVE_ERROR, 16),
        },
        LinEvent::WakeUp => (WAKE_UP, 8),
        LinEvent::Sleep => (SLEEP, 8),
        _ => return Err("BLF files here can't hold this kind of LIN event"),
    };
    let mut body = vec![0; size];
    body[..2].copy_from_slice(&channel.to_le_bytes());
    if let Some(id) = msg.frame.id().filter(|_| kind != SYNC_ERROR) {
        body[2] = id.as_raw();
    }
    let mut put_data = |data: &[u8]| {
        body[3] = u8::try_from(data.len()).unwrap_or(8);
        body[4..4 + data.len()].copy_from_slice(data);
    };
    match &msg.frame {
        LinEvent::Frame(f) => {
            put_data(f.data());
            body[16..18].copy_from_slice(&u16::from(f.checksum()).to_le_bytes());
            body[18] = (msg.direction == Direction::Tx).into();
        }
        LinEvent::Error(e) if kind == CRC_ERROR => put_data(e.data()),
        LinEvent::Error(e) if kind == RECEIVE_ERROR => {
            if let LinErrorKind::Other(Some(code)) = e.kind() {
                body[8] = u8::try_from(code).unwrap_or(u8::MAX);
            }
        }
        LinEvent::Sleep => body[3] = WAS_AWAKE,
        _ => {}
    }
    Ok((kind, body))
}
