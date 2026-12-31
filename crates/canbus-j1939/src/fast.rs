//! The fast packets of NMEA 2000.

use alloc::vec::Vec;

/// The longest message.
pub(crate) const MAX_LEN: usize = 223;

/// The frames of a message. `sequence` tells it from the one before.
pub(crate) fn split(data: &[u8], sequence: u8) -> Vec<[u8; 8]> {
    let mut with_len = Vec::with_capacity(data.len() + 1);
    // The caller checks that it isn't longer.
    with_len.push(u8::try_from(data.len()).unwrap_or(u8::MAX));
    with_len.extend(data);
    let parts = with_len.chunks(7).zip(0_u8..);
    parts
        .map(|(part, number)| {
            let mut frame = [0xFF; 8];
            frame[0] = sequence << 5 | number & 0x1F;
            frame[1..=part.len()].copy_from_slice(part);
            frame
        })
        .collect()
}

/// A message of which some frames have come.
#[derive(Debug, Clone)]
pub(crate) struct Unfinished {
    sequence: u8,
    /// The number of the next frame.
    next: u8,
    len: usize,
    data: Vec<u8>,
}

/// What a frame has led to.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum Step {
    /// More frames will come.
    Going,
    Complete(Vec<u8>),
    /// It doesn't belong to anything.
    Unknown,
}

impl Unfinished {
    /// Takes a frame. `current` is what has come so far from the same sender about the same.
    /// The other value is whether something before it was lost.
    pub(crate) fn feed(current: &mut Option<Self>, frame: &[u8]) -> (Step, bool) {
        let Some((&first, mut data)) = frame.split_first() else {
            return (Step::Unknown, false);
        };
        let (sequence, number) = (first >> 5, first & 0x1F);
        let mut lost = false;
        if number == 0 {
            let Some((&len, rest)) = data.split_first() else {
                return (Step::Unknown, false);
            };
            lost = current.is_some();
            *current = None;
            if usize::from(len) > MAX_LEN {
                return (Step::Unknown, lost);
            }
            data = rest;
            *current = Some(Self {
                sequence,
                next: 0,
                len: len.into(),
                data: Vec::new(),
            });
        }
        let Some(message) = current else {
            return (Step::Unknown, lost);
        };
        if (message.sequence, message.next) != (sequence, number) {
            *current = None;
            return (Step::Unknown, true);
        }
        message.next += 1;
        let missing = message.len - message.data.len();
        message.data.extend(&data[..data.len().min(missing)]);
        if message.data.len() < message.len {
            // The frames before the last one are always full.
            if frame.len() < 8 {
                *current = None;
                return (Step::Unknown, true);
            }
            return (Step::Going, lost);
        }
        let data = current.take().map(|message| message.data);
        (Step::Complete(data.unwrap_or_default()), lost)
    }
}
