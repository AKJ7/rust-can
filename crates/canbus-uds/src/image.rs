//! [`Image`]: what goes into a control unit's memory, from Intel HEX and S-record files.

use alloc::collections::BTreeMap;
use alloc::format;
use alloc::string::String;
use alloc::vec::Vec;

use crate::error::{Result, UdsError};

/// Data without gaps.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
#[allow(clippy::exhaustive_structs)] // all there is
pub struct Segment {
    /// Where it starts.
    pub address: u64,
    /// The data.
    pub data: Vec<u8>,
}

/// What goes into a control unit's memory.
///
/// ```
/// use canbus_uds::Image;
///
/// let image = Image::from_intel_hex(
///     ":020000040800F2\n:0401000001020304F1\n:00000001FF\n",
/// )?;
/// assert_eq!(image.segments()[0].address, 0x0800_0100);
/// assert_eq!(image.segments()[0].data, [1, 2, 3, 4]);
/// # Ok::<(), canbus_uds::UdsError>(())
/// ```
#[derive(Debug, Clone, PartialEq, Eq, Hash, Default)]
pub struct Image {
    segments: Vec<Segment>,
    start: Option<u64>,
}

impl Image {
    /// From data and its addresses, in any order.
    ///
    /// # Errors
    ///
    /// [`UdsError::Invalid`] if parts overlap, or go beyond the last address.
    pub fn new(parts: impl IntoIterator<Item = (u64, Vec<u8>)>) -> Result<Self> {
        let mut chunks = BTreeMap::new();
        for (address, data) in parts {
            insert(&mut chunks, address, data).map_err(UdsError::Invalid)?;
        }
        Self::merge(chunks, None)
    }

    fn merge(chunks: BTreeMap<u64, Vec<u8>>, start: Option<u64>) -> Result<Self> {
        let mut segments: Vec<Segment> = Vec::new();
        for (address, data) in chunks {
            let end = address.checked_add(data.len() as u64);
            if end.is_none() {
                return Err(UdsError::invalid("the data goes beyond the last address"));
            }
            if let Some(last) = segments.last_mut() {
                let end = last.address + last.data.len() as u64;
                if address < end {
                    return Err(UdsError::invalid(format!(
                        "the data at {address:#010X} overlaps"
                    )));
                }
                if address == end {
                    last.data.extend(data);
                    continue;
                }
            }
            segments.push(Segment { address, data });
        }
        Ok(Self { segments, start })
    }

    /// Reads an Intel HEX or an S-record file, whichever it is.
    ///
    /// # Errors
    ///
    /// [`UdsError::Malformed`] or [`UdsError::Invalid`], with the line, if it is neither or
    /// damaged.
    pub fn parse(text: &str) -> Result<Self> {
        match text.trim_start().as_bytes().first() {
            Some(b':') => Self::from_intel_hex(text),
            Some(b'S' | b's') => Self::from_srec(text),
            _ => Err(UdsError::malformed(
                "this is neither Intel HEX nor S-records",
            )),
        }
    }

    /// Reads an Intel HEX file.
    ///
    /// # Errors
    ///
    /// Those of [`Image::parse`].
    pub fn from_intel_hex(text: &str) -> Result<Self> {
        let mut chunks = BTreeMap::new();
        let (mut base, mut start, mut ended) = (0_u64, None, false);
        for (number, line) in lines(text) {
            let bad = |what: &str| UdsError::malformed(format!("line {number}: {what}"));
            if ended {
                return Err(bad("there is more after the end"));
            }
            let digits = line
                .strip_prefix(':')
                .ok_or_else(|| bad("it doesn't start with ':'"))?;
            let record = hex(digits).ok_or_else(|| bad("these are no hexadecimal digits"))?;
            let [count, high, low, kind, data @ .., _] = record.as_slice() else {
                return Err(bad("it is too short"));
            };
            if data.len() != usize::from(*count) {
                return Err(bad("its length is wrong"));
            }
            if sum(&record) != 0 {
                return Err(bad("its checksum is wrong"));
            }
            let offset = u64::from(u16::from_be_bytes([*high, *low]));
            match (kind, data) {
                (0, []) => {}
                (0, _) if offset + data.len() as u64 > 0x1_0000 => {
                    return Err(bad("the data goes beyond the end of its 64 KiB"));
                }
                (0, _) => {
                    insert(&mut chunks, base + offset, data.to_vec()).map_err(|e| bad(&e))?;
                }
                (1, _) => ended = true,
                (2, [_, _]) => base = big_endian(data) << 4,
                (4, [_, _]) => base = big_endian(data) << 16,
                (3, [_, _, _, _]) => {
                    start = Some((big_endian(&data[..2]) << 4) + big_endian(&data[2..]));
                }
                (5, [_, _, _, _]) => start = Some(big_endian(data)),
                (2..=5, _) => return Err(bad("its length is wrong")),
                _ => return Err(bad("there is no such kind of record")),
            }
        }
        if !ended {
            return Err(UdsError::malformed("the end of the file is missing"));
        }
        Self::merge(chunks, start)
    }

    /// Reads a file of S-records.
    ///
    /// # Errors
    ///
    /// Those of [`Image::parse`].
    pub fn from_srec(text: &str) -> Result<Self> {
        let mut chunks = BTreeMap::new();
        let (mut start, mut records) = (None, 0_u64);
        for (number, line) in lines(text) {
            let bad = |what: &str| UdsError::malformed(format!("line {number}: {what}"));
            let (kind, digits) = match line.as_bytes() {
                [b'S' | b's', kind @ b'0'..=b'9', ..] => (*kind, &line[2..]),
                _ => return Err(bad("it doesn't start with S0 to S9")),
            };
            let record = hex(digits).ok_or_else(|| bad("these are no hexadecimal digits"))?;
            let [count, rest @ .., _] = record.as_slice() else {
                return Err(bad("it is too short"));
            };
            let width = match kind {
                b'0' | b'1' | b'5' | b'9' => 2,
                b'2' | b'6' | b'8' => 3,
                b'3' | b'7' => 4,
                _ => return Err(bad("there is no such kind of record")),
            };
            if record.len() != usize::from(*count) + 1 || rest.len() < width {
                return Err(bad("its length is wrong"));
            }
            if sum(&record) != 0xFF {
                return Err(bad("its checksum is wrong"));
            }
            let (address, data) = rest.split_at(width);
            let address = big_endian(address);
            match kind {
                b'0' => {}
                b'1'..=b'3' => {
                    records += 1;
                    if !data.is_empty() {
                        insert(&mut chunks, address, data.to_vec()).map_err(|e| bad(&e))?;
                    }
                }
                b'5' | b'6' if address == records => {}
                b'5' | b'6' => return Err(bad("the file has another number of records")),
                _ => start = Some(address),
            }
        }
        Self::merge(chunks, start)
    }

    /// Joins segments with up to `max` bytes between them, and fills those with `value`. Some
    /// control units want few segments, or the whole of a memory.
    #[must_use]
    pub fn fill_gaps(mut self, max: u64, value: u8) -> Self {
        let mut joined: Vec<Segment> = Vec::new();
        for segment in self.segments {
            if let Some(last) = joined.last_mut() {
                let gap = segment.address - (last.address + last.data.len() as u64);
                if let (true, Ok(gap)) = (gap <= max, usize::try_from(gap)) {
                    last.data.resize(last.data.len() + gap, value);
                    last.data.extend(segment.data);
                    continue;
                }
            }
            joined.push(segment);
        }
        self.segments = joined;
        self
    }

    /// The data, by address. There is a gap between any two.
    pub fn segments(&self) -> &[Segment] {
        &self.segments
    }

    /// Where the program starts, if the file says so.
    pub const fn start(&self) -> Option<u64> {
        self.start
    }

    /// How many bytes there are, without the gaps.
    pub fn size(&self) -> u64 {
        self.segments.iter().map(|s| s.data.len() as u64).sum()
    }
}

fn insert(chunks: &mut BTreeMap<u64, Vec<u8>>, address: u64, data: Vec<u8>) -> Result<(), String> {
    if data.is_empty() {
        return Ok(());
    }
    if chunks.insert(address, data).is_some() {
        return Err(format!("there is already data at {address:#010X}"));
    }
    Ok(())
}

/// The lines that aren't empty, with their numbers.
fn lines(text: &str) -> impl Iterator<Item = (usize, &str)> {
    (1..)
        .zip(text.lines().map(str::trim))
        .filter(|(_, line)| !line.is_empty())
}

fn hex(digits: &str) -> Option<Vec<u8>> {
    let digits = digits.as_bytes();
    let digit = |d: u8| {
        char::from(d)
            .to_digit(16)
            .and_then(|d| u8::try_from(d).ok())
    };
    if digits.len() % 2 != 0 {
        return None;
    }
    digits
        .chunks(2)
        .map(|d| Some(digit(d[0])? << 4 | digit(d[1])?))
        .collect()
}

fn sum(bytes: &[u8]) -> u8 {
    bytes.iter().fold(0, |sum, byte| sum.wrapping_add(*byte))
}

fn big_endian(bytes: &[u8]) -> u64 {
    bytes.iter().fold(0, |n, byte| n << 8 | u64::from(*byte))
}
