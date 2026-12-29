//! Blocks of segments, which clients and servers send and receive alike.

use alloc::vec::Vec;

use super::{Bytes, MAX_BLOCK, MAX_RETRIES, SEGMENT_LEN};
use crate::AbortCode;

/// CRC-16-CCITT, starting with 0.
pub(super) fn crc(data: &[u8]) -> u16 {
    data.iter().fold(0, |mut crc: u16, byte| {
        crc ^= u16::from(*byte) << 8;
        for _ in 0..8 {
            let carry = crc & 0x8000 != 0;
            crc <<= 1;
            if carry {
                crc ^= 0x1021;
            }
        }
        crc
    })
}

/// The sender's place in the data.
#[derive(Debug)]
pub(super) struct BlockSender {
    /// Where the block starts.
    start: usize,
    block_size: u8,
    /// How many segments of it were sent.
    sent: u8,
    /// Whether it was sent completely, so that the other side has to confirm it.
    waiting: bool,
    retries: u8,
}

impl BlockSender {
    pub(super) fn new(block_size: u8) -> Result<Self, AbortCode> {
        if block_size == 0 || block_size > MAX_BLOCK {
            return Err(AbortCode::INVALID_BLOCK_SIZE);
        }
        Ok(Self {
            start: 0,
            block_size,
            sent: 0,
            waiting: false,
            retries: 0,
        })
    }

    /// The next segment, unless the other side has to answer first.
    pub(super) fn next(&mut self, data: &[u8]) -> Option<Bytes> {
        if self.waiting {
            return None;
        }
        let rest = &data[self.start + usize::from(self.sent) * SEGMENT_LEN..];
        let len = rest.len().min(SEGMENT_LEN);
        let last = rest.len() <= SEGMENT_LEN;
        self.sent += 1;
        self.waiting = last || self.sent == self.block_size;
        let mut frame = [0; 8];
        frame[0] = u8::from(last) << 7 | self.sent;
        frame[1..=len].copy_from_slice(&rest[..len]);
        Some(frame)
    }

    /// The other side got this many segments, and wants this many next. Returns whether
    /// that was everything.
    pub(super) fn confirmed(
        &mut self,
        segments: u8,
        block_size: u8,
        len: usize,
    ) -> Result<bool, AbortCode> {
        if segments > self.sent {
            return Err(AbortCode::INVALID_SEQUENCE_NUMBER);
        }
        let end = self.start + usize::from(segments) * SEGMENT_LEN;
        // Empty data still takes a segment.
        if segments > 0 && end >= len {
            return Ok(true);
        }
        if segments > 0 {
            self.retries = 0;
        } else if self.retries < MAX_RETRIES {
            self.retries += 1;
        } else {
            return Err(AbortCode::INVALID_SEQUENCE_NUMBER);
        }
        *self = Self {
            start: end,
            retries: self.retries,
            ..Self::new(block_size)?
        };
        Ok(false)
    }

    pub(super) fn is_waiting(&self) -> bool {
        self.waiting
    }
}

/// How many bytes of the last segment are unused.
#[allow(clippy::cast_possible_truncation)] // at most 7
pub(super) fn unused(len: usize) -> u8 {
    match len {
        0 => SEGMENT_LEN as u8,
        len => ((SEGMENT_LEN - len % SEGMENT_LEN) % SEGMENT_LEN) as u8,
    }
}

/// The receiver's place in a block.
#[derive(Debug, Default)]
pub(super) struct BlockReceiver {
    /// How many segments came in order.
    received: u8,
    /// Whether the last of all is among them.
    pub(super) complete: bool,
}

impl BlockReceiver {
    /// Takes a segment. At the end of the block, returns how many to confirm; the sender
    /// repeats the others.
    pub(super) fn segment(&mut self, frame: Bytes, data: &mut Vec<u8>) -> Option<u8> {
        let number = frame[0] & 0x7F;
        let last = frame[0] & 0x80 != 0;
        if number == 0 || number <= self.received {
            return None;
        }
        if number == self.received + 1 {
            data.extend(&frame[1..]);
            self.received = number;
            self.complete = last;
        }
        (last || number == MAX_BLOCK).then(|| core::mem::take(&mut self.received))
    }
}

/// Cuts off the unused bytes of the last segment, and compares the length and the checksum
/// with those that the sender gave.
pub(super) fn finish(
    data: &mut Vec<u8>,
    unused: u8,
    size: Option<usize>,
    checksum: Option<u16>,
) -> Result<(), AbortCode> {
    data.truncate(data.len().saturating_sub(unused.into()));
    if size.is_some_and(|size| size != data.len()) {
        return Err(AbortCode::LENGTH);
    }
    if checksum.is_some_and(|checksum| checksum != crc(data)) {
        return Err(AbortCode::CRC);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    #[test]
    fn crc() {
        // The check value of CRC-16/XMODEM.
        assert_eq!(super::crc(b"123456789"), 0x31C3);
    }
}
