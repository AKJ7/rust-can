//! How long a classic frame is on the bus.

use canbus::{Frame, Id};

/// The bits of a data frame, with its stuff bits and the pause that follows it.
pub(super) fn bits(frame: &Frame) -> u32 {
    let mut bits = Vec::with_capacity(160);
    let mut push = |value: u32, count: u32| {
        bits.extend((0..count).rev().map(|bit| value >> bit & 1 == 1));
    };
    push(0, 1); // start
    match frame.id() {
        Some(Id::Extended(id)) => {
            let id = id.as_raw();
            push(id >> 18, 11);
            push(0b11, 2); // SRR, IDE
            push(id, 18);
            push(0, 3); // RTR, r1, r0
        }
        Some(Id::Standard(id)) => {
            push(id.as_raw().into(), 11);
            push(0, 3); // RTR, IDE, r0
        }
        None => {}
    }
    push(frame.dlc().unwrap_or(0).into(), 4);
    for byte in frame.data() {
        push((*byte).into(), 8);
    }
    let checksum = crc(&bits);
    bits.extend((0..15).rev().map(|bit| checksum >> bit & 1 == 1));

    let (mut stuffed, mut run, mut last) = (0, 0, None);
    for bit in &bits {
        run = if last == Some(*bit) { run + 1 } else { 1 };
        last = Some(*bit);
        if run == 5 {
            // The opposite bit, which counts for the next run.
            stuffed += 1;
            last = Some(!bit);
            run = 1;
        }
    }
    // Delimiter, acknowledgement and its delimiter, end of frame, and the pause.
    let rest = 1 + 1 + 1 + 7 + 3;
    u32::try_from(bits.len()).unwrap_or(u32::MAX) + stuffed + rest
}

/// CAN's CRC with 15 bits.
fn crc(bits: &[bool]) -> u16 {
    bits.iter().fold(0, |crc, bit| {
        let next = (crc >> 14 & 1 == 1) != *bit;
        let shifted = crc << 1 & 0x7FFF;
        if next { shifted ^ 0x4599 } else { shifted }
    })
}

#[cfg(test)]
mod tests {
    use canbus::{DataFrame, id};

    use super::*;

    fn standard(raw: u16, data: &[u8]) -> Frame {
        DataFrame::new(id::standard(raw).unwrap(), data)
            .unwrap()
            .into()
    }

    #[test]
    fn frames_have_the_known_lengths() {
        // 47 bits and the data, without stuff bits.
        let plain = |frame: &Frame, longest: u32| {
            let least = 47 + 8 * u32::try_from(frame.len()).unwrap();
            assert!((least..=longest).contains(&bits(frame)), "{}", bits(frame));
        };
        // The longest are from the usual formula: g + 8 s + 13 + (g + 8 s - 1) / 4, g = 34.
        plain(&standard(0x555, &[0x55; 8]), 135);
        plain(&standard(0, &[0; 8]), 135);
        plain(&standard(0x123, &[]), 55);
        let extended = DataFrame::new(id::extended(0).unwrap(), &[0; 8]).unwrap();
        let length = bits(&extended.into());
        assert!((131 + 10..=160).contains(&length), "{length}");
    }

    #[test]
    fn the_checksum_is_cans() {
        // The checksum of a message followed by its checksum is 0.
        let message: Vec<bool> = (0..83).map(|i| i % 3 == 0 || i % 7 == 2).collect();
        let checksum = crc(&message);
        assert_ne!(checksum, 0);
        let whole: Vec<bool> = message
            .into_iter()
            .chain((0..15).rev().map(|bit| checksum >> bit & 1 == 1))
            .collect();
        assert_eq!(crc(&whole), 0);
    }
}
