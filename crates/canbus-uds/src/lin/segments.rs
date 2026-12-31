//! Messages in frames, and back.

use alloc::format;
use alloc::string::String;
use alloc::vec::Vec;

/// The longest message.
pub(super) const MAX_LEN: usize = 4095;
const PADDING: u8 = 0xFF;
/// How much a frame alone, the first of several and the others carry.
const SINGLE: usize = 6;
const FIRST: usize = 5;
const CONSECUTIVE: usize = 6;

/// The data of the frames for a message of 1 to 4095 bytes.
pub(super) fn split(nad: u8, message: &[u8]) -> Vec<[u8; 8]> {
    let frame = |head: &[u8], data: &[u8]| {
        let mut frame = [PADDING; 8];
        frame[0] = nad;
        frame[1..=head.len()].copy_from_slice(head);
        frame[1 + head.len()..][..data.len()].copy_from_slice(data);
        frame
    };
    #[allow(clippy::cast_possible_truncation)] // checked by the caller
    let [high, low] = (message.len() as u16).to_be_bytes();
    if message.len() <= SINGLE {
        return Vec::from([frame(&[low], message)]);
    }
    let (first, rest) = message.split_at(FIRST);
    let mut frames = Vec::from([frame(&[0x10 | high, low], first)]);
    let numbers = (0..16).cycle().skip(1);
    let parts = rest.chunks(CONSECUTIVE).zip(numbers);
    frames.extend(parts.map(|(part, number)| frame(&[0x20 | number], part)));
    frames
}

/// Puts the parts of a message together.
#[derive(Debug, Default)]
pub(super) struct Assembler {
    data: Vec<u8>,
    /// How long it will be. 0 if none is arriving.
    total: usize,
    number: u8,
}

impl Assembler {
    pub(super) fn is_busy(&self) -> bool {
        self.total > 0
    }

    pub(super) fn clear(&mut self) {
        *self = Self::default();
    }

    /// Takes the data of a frame, and returns the message if that was its end. After an error,
    /// it waits for the next message.
    pub(super) fn feed(&mut self, frame: &[u8]) -> Result<Option<Vec<u8>>, String> {
        let [_, control, data @ ..] = frame else {
            return Ok(None);
        };
        let low = usize::from(control & 0x0F);
        match control >> 4 {
            0 => {
                self.clear();
                let message = data.get(..low).filter(|_| (1..=SINGLE).contains(&low));
                let message = message.ok_or_else(|| format!("a frame with {low} bytes of data"))?;
                Ok(Some(message.to_vec()))
            }
            1 => {
                self.clear();
                let [length, data @ ..] = data else {
                    return Ok(None);
                };
                let total = low << 8 | usize::from(*length);
                if total <= SINGLE || data.len() < FIRST {
                    return Err(format!("a first frame of a message with {total} bytes"));
                }
                self.data.extend(&data[..FIRST]);
                (self.total, self.number) = (total, 1);
                Ok(None)
            }
            // Without a first frame, it belongs to something that was given up.
            2 if self.is_busy() => {
                let missing = (self.total - self.data.len()).min(CONSECUTIVE);
                let part = data.get(..missing);
                let Some(part) = part.filter(|_| control & 0x0F == self.number) else {
                    self.clear();
                    return Err("a part of a message was lost".into());
                };
                self.data.extend(part);
                self.number = (self.number + 1) & 0x0F;
                if self.data.len() < self.total {
                    return Ok(None);
                }
                let message = core::mem::take(&mut self.data);
                self.clear();
                Ok(Some(message))
            }
            _ => Ok(None),
        }
    }
}

#[cfg(test)]
mod tests {
    use proptest::prelude::*;

    use super::*;

    #[test]
    fn frames() {
        assert_eq!(split(1, &[2; 6]), [[1, 6, 2, 2, 2, 2, 2, 2]]);
        let expected = [
            [1, 0x10, 7, 2, 2, 2, 2, 2],
            [1, 0x21, 2, 2, 0xFF, 0xFF, 0xFF, 0xFF],
        ];
        assert_eq!(split(1, &[2; 7]), expected);
    }

    #[test]
    fn what_is_wrong() {
        let mut assembler = Assembler::default();
        assert_eq!(assembler.feed(&[1, 0x21, 1, 2, 3, 4, 5, 6]), Ok(None));
        assert!(assembler.feed(&[1, 0, 1, 2, 3, 4, 5, 6]).is_err());
        assert!(assembler.feed(&[1, 7, 1, 2, 3, 4, 5, 6]).is_err());
        assert!(assembler.feed(&[1, 0x10, 6, 2, 3, 4, 5, 6]).is_err());
        assert_eq!(assembler.feed(&[1, 0x10, 20, 1, 2, 3, 4, 5]), Ok(None));
        assert!(assembler.feed(&[1, 0x22, 1, 2, 3, 4, 5, 6]).is_err());
        assert!(!assembler.is_busy());
        assert_eq!(assembler.feed(&[]), Ok(None));
    }

    proptest! {
        #[test]
        fn messages_come_back(message in prop::collection::vec(any::<u8>(), 1..=MAX_LEN)) {
            let mut assembler = Assembler::default();
            let frames = split(0x20, &message);
            let (last, others) = frames.split_last().unwrap();
            for frame in others {
                prop_assert_eq!(assembler.feed(frame), Ok(None));
            }
            prop_assert_eq!(assembler.feed(last), Ok(Some(message)));
        }

        #[test]
        fn nothing_panics(
            frames in prop::collection::vec(prop::collection::vec(any::<u8>(), 0..9), 0..50),
        ) {
            let mut assembler = Assembler::default();
            for frame in frames {
                let _ = assembler.feed(&frame);
            }
        }
    }
}
