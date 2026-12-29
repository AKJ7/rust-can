//! The four kinds of frames, as bytes after the address.

use alloc::vec::Vec;
use core::time::Duration;

/// The longest message whose length fits in a first frame's short form.
const SHORT_FF_MAX: usize = 0xFFF;

/// The most data a single frame of `dl` bytes holds, of which `prefix` are the address.
pub(crate) const fn single_frame_capacity(dl: usize, prefix: usize) -> usize {
    // Frames longer than 8 bytes have the length in a byte of its own.
    let pci = if dl > 8 { 2 } else { 1 };
    dl - prefix - pci
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum FlowStatus {
    Continue,
    Wait,
    Overflow,
    Unknown(u8),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Pdu<'a> {
    Single(&'a [u8]),
    First {
        len: usize,
        data: &'a [u8],
    },
    /// The data includes any padding.
    Consecutive {
        sequence: u8,
        data: &'a [u8],
    },
    FlowControl {
        status: FlowStatus,
        block_size: u8,
        separation_time: Duration,
    },
}

impl<'a> Pdu<'a> {
    /// Parses a frame's data without its address, which had `prefix` bytes. `None` for what
    /// the standard says to ignore.
    pub(crate) fn parse(data: &'a [u8], prefix: usize) -> Option<Self> {
        let dl = data.len() + prefix;
        let (&pci, rest) = data.split_first()?;
        let low = pci & 0x0F;
        match pci >> 4 {
            0 => {
                let (len, rest) = match (low, dl > 8) {
                    (0, true) => {
                        let (&len, rest) = rest.split_first()?;
                        (len, rest)
                    }
                    (_, false) => (low, rest),
                    (_, true) => return None,
                };
                if len == 0 {
                    return None;
                }
                rest.get(..len.into()).map(Self::Single)
            }
            1 => {
                if dl < 8 {
                    return None;
                }
                let (&second, rest) = rest.split_first()?;
                let short = usize::from(low) << 8 | usize::from(second);
                let (len, data) = if short > 0 {
                    (short, rest)
                } else {
                    let (len, data) = rest.split_first_chunk::<4>()?;
                    let len = usize::try_from(u32::from_be_bytes(*len)).ok()?;
                    if len <= SHORT_FF_MAX {
                        return None;
                    }
                    (len, data)
                };
                // It would have fit in a single frame.
                if len <= single_frame_capacity(dl, prefix) {
                    return None;
                }
                Some(Self::First { len, data })
            }
            2 => Some(Self::Consecutive {
                sequence: low,
                data: rest,
            }),
            3 => {
                let &[block_size, separation_time, ..] = rest else {
                    return None;
                };
                Some(Self::FlowControl {
                    status: match low {
                        0 => FlowStatus::Continue,
                        1 => FlowStatus::Wait,
                        2 => FlowStatus::Overflow,
                        other => FlowStatus::Unknown(other),
                    },
                    block_size,
                    separation_time: decode_separation_time(separation_time),
                })
            }
            _ => None,
        }
    }
}

/// Appends a whole message as a single frame, which has to fit.
#[allow(clippy::cast_possible_truncation)] // at most 62
pub(crate) fn single_frame(out: &mut Vec<u8>, message: &[u8]) {
    if message.len() <= single_frame_capacity(8, out.len()) {
        out.push(message.len() as u8);
    } else {
        out.extend([0, message.len() as u8]);
    }
    out.extend(message);
}

/// Appends a first frame's header.
#[allow(clippy::cast_possible_truncation)] // the short form is at most 0xFFF
pub(crate) fn first_frame_header(out: &mut Vec<u8>, len: u32) {
    if len as usize <= SHORT_FF_MAX {
        out.extend([0x10 | (len >> 8) as u8, len as u8]);
    } else {
        out.extend([0x10, 0]);
        out.extend(len.to_be_bytes());
    }
}

/// Appends a flow control frame.
pub(crate) fn flow_control(
    out: &mut Vec<u8>,
    status: FlowStatus,
    block_size: u8,
    separation_time: Duration,
) {
    let status = match status {
        FlowStatus::Continue => 0,
        FlowStatus::Wait => 1,
        FlowStatus::Overflow => 2,
        FlowStatus::Unknown(status) => status,
    };
    out.extend([
        0x30 | status,
        block_size,
        encode_separation_time(separation_time),
    ]);
}

/// Rounds up, to at most 127 ms.
#[allow(clippy::cast_possible_truncation)] // checked by the ranges
fn encode_separation_time(time: Duration) -> u8 {
    match time.as_nanos().div_ceil(100_000) {
        0 => 0,
        steps @ 1..=9 => 0xF0 + steps as u8,
        _ => time.as_nanos().div_ceil(1_000_000).min(127) as u8,
    }
}

fn decode_separation_time(raw: u8) -> Duration {
    match raw {
        0..=0x7F => Duration::from_millis(raw.into()),
        0xF1..=0xF9 => Duration::from_micros(u64::from(raw - 0xF0) * 100),
        // Reserved: the standard says to use the longest.
        _ => Duration::from_millis(127),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn separation_times() {
        let us = Duration::from_micros;
        for (time, raw) in [
            (us(0), 0),
            (us(1), 0xF1),
            (us(100), 0xF1),
            (us(850), 0xF9),
            (us(901), 1),
            (us(1000), 1),
            (us(1001), 2),
            (us(127_000), 127),
        ] {
            assert_eq!(encode_separation_time(time), raw, "{time:?}");
            assert!(decode_separation_time(raw) >= time);
        }
        for reserved in [0x80, 0xF0, 0xFA, 0xFF] {
            assert_eq!(decode_separation_time(reserved), us(127_000));
        }
    }

    #[test]
    fn ignored() {
        let mut fd = [0; 12];
        fd[0] = 0x05; // the short form of the length in a long frame
        assert_eq!(Pdu::parse(&fd, 0), None);
        for data in [
            &[][..],
            &[0x00, 1, 2],                      // no length
            &[0x03, 1, 2],                      // longer than the frame
            &[0x10, 20, 1, 2],                  // a short first frame
            &[0x10, 7, 1, 2, 3, 4, 5, 6],       // fits in a single frame
            &[0x10, 0, 0, 0, 0x0F, 0xFF, 1, 2], // the long form without need
            &[0x30, 0],                         // incomplete
            &[0x40, 0, 0],                      // unknown
        ] {
            assert_eq!(Pdu::parse(data, 0), None, "{data:02X?}");
        }
        // With an address, one byte less fits in a single frame.
        assert!(Pdu::parse(&[0x10, 7, 1, 2, 3, 4, 5], 1).is_some());
    }
}
