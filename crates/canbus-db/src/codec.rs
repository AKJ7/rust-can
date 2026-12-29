//! [`Codec`]: where the bits of a signal are, worked out once.

use crate::signal::{ByteOrder, Raw, Signal, ValueType};

/// Takes a signal out of data, and puts it in.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Codec {
    /// The first byte with bits of the signal, and the one after the last.
    first: usize,
    end: usize,
    /// How many bits of the first byte come before the signal: from the lowest in little
    /// endian, from the highest in big endian.
    shift: u32,
    length: u32,
    big: bool,
    kind: Kind,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Kind {
    Unsigned,
    Signed,
    Half,
    Single,
    Double,
    /// More than 64 bits.
    Wide,
}

impl Codec {
    /// `None` for signals without bits, and floating point numbers of a strange length.
    pub(crate) fn new(signal: &Signal) -> Option<Self> {
        let length = signal.length;
        let kind = match (signal.value_type, length) {
            (ValueType::Float, 16) => Kind::Half,
            (ValueType::Float, 32) => Kind::Single,
            (ValueType::Float, 64) => Kind::Double,
            (_, 0) | (ValueType::Float, _) => return None,
            (_, 65..) => Kind::Wide,
            (ValueType::Unsigned, _) => Kind::Unsigned,
            (ValueType::Signed, _) => Kind::Signed,
        };
        let big = signal.byte_order == ByteOrder::BigEndian;
        let bit = signal.start % 8;
        let shift = if big { 7 - bit } else { bit };
        let first = signal.start as usize / 8;
        Some(Self {
            first,
            end: first + (shift as usize + length as usize).div_ceil(8),
            shift,
            length,
            big,
            kind,
        })
    }

    /// How many bytes of data it takes to have the whole signal.
    pub(crate) fn end(&self) -> usize {
        self.end
    }

    /// The bits that the signal has in each byte, from its first one on.
    pub(crate) fn masks(&self) -> (usize, Vec<u8>) {
        let mut masks = vec![0; self.end - self.first];
        for i in 0..self.length {
            let (byte, bit) = self.position(i);
            masks[byte - self.first] |= 1 << bit;
        }
        (self.first, masks)
    }

    /// The byte, and the bit in it, of one of the signal's bits, counted from its lowest.
    fn position(&self, i: u32) -> (usize, u32) {
        let from_first = if self.big {
            self.shift + self.length - 1 - i
        } else {
            self.shift + i
        };
        let bit = from_first % 8;
        let bit = if self.big { 7 - bit } else { bit };
        (self.first + from_first as usize / 8, bit)
    }

    /// The bits of a signal with up to 64. `None` if the data is too short.
    #[inline]
    fn bits(&self, data: &[u8]) -> Option<u64> {
        if self.end > data.len() {
            return None;
        }
        let unused = 64 - self.length;
        if let Ok(data) = <[u8; 8]>::try_from(data) {
            #[allow(clippy::cast_possible_truncation)] // below 8, as the signal is in the data
            let skip = self.first as u32 * 8 + self.shift;
            return Some(if self.big {
                u64::from_be_bytes(data) << skip >> unused
            } else {
                u64::from_le_bytes(data) >> skip & u64::MAX >> unused
            });
        }
        let bytes = &data[self.first..self.end];
        // A signal of 64 bits that starts within a byte has bits in 9.
        let mut buffer = [0; 16];
        buffer[..bytes.len()].copy_from_slice(bytes);
        #[allow(clippy::cast_possible_truncation)] // that is the point
        Some(if self.big {
            (u128::from_be_bytes(buffer) << self.shift >> (128 - self.length)) as u64
        } else {
            (u128::from_le_bytes(buffer) >> self.shift) as u64 & u64::MAX >> unused
        })
    }

    #[inline]
    #[allow(clippy::cast_possible_wrap)] // that is the point
    fn sign_extend(&self, bits: u64) -> i64 {
        let unused = 64 - self.length;
        (bits << unused) as i64 >> unused
    }

    /// The value in the data. `None` if the data is too short.
    pub(crate) fn raw(&self, data: &[u8]) -> Option<Raw> {
        if self.kind == Kind::Wide {
            return self.wide(data);
        }
        let bits = self.bits(data)?;
        #[allow(clippy::cast_possible_truncation)] // there are only so many bits
        Some(match self.kind {
            Kind::Signed => Raw::Signed(self.sign_extend(bits)),
            Kind::Half => Raw::Float(half_to_f64(bits as u16)),
            Kind::Single => Raw::Float(f32::from_bits(bits as u32).into()),
            Kind::Double => Raw::Float(f64::from_bits(bits)),
            Kind::Unsigned | Kind::Wide => Raw::Unsigned(bits),
        })
    }

    /// The same as a number.
    #[inline]
    #[allow(clippy::cast_precision_loss, clippy::cast_possible_truncation)]
    pub(crate) fn number(&self, data: &[u8]) -> Option<f64> {
        match self.kind {
            Kind::Unsigned => Some(self.bits(data)? as f64),
            Kind::Signed => Some(self.sign_extend(self.bits(data)?) as f64),
            Kind::Single => Some(f32::from_bits(self.bits(data)? as u32).into()),
            Kind::Double => Some(f64::from_bits(self.bits(data)?)),
            Kind::Half | Kind::Wide => Some(self.raw(data)?.to_f64()),
        }
    }

    /// The value of a multiplexer. `None` also if it has more than 64 bits.
    #[inline]
    pub(crate) fn selector(&self, data: &[u8]) -> Option<u64> {
        (self.kind != Kind::Wide).then(|| self.bits(data)).flatten()
    }

    fn wide(&self, data: &[u8]) -> Option<Raw> {
        if self.end > data.len() {
            return None;
        }
        let mut bytes = vec![0; self.length.div_ceil(8) as usize];
        for i in 0..self.length {
            let (byte, bit) = self.position(i);
            let at = bytes.len() - 1 - i as usize / 8;
            bytes[at] |= (data[byte] >> bit & 1) << (i % 8);
        }
        Some(Raw::Wide(bytes))
    }

    /// Puts a value into data that is long enough. [`Codec::fits`] has said that it fits.
    pub(crate) fn insert(&self, data: &mut [u8], raw: &Raw) {
        let number = raw.to_f64();
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let bits = match (self.kind, raw) {
            (_, Raw::Wide(_)) => 0,
            (Kind::Half, _) => f64_to_half(number).into(),
            (Kind::Single, _) => (number as f32).to_bits().into(),
            (Kind::Double, _) => number.to_bits(),
            (_, Raw::Unsigned(value)) => *value,
            (_, Raw::Signed(value)) => *value as u64,
            (_, Raw::Float(value)) if *value < 0.0 => *value as i64 as u64,
            (_, Raw::Float(value)) => *value as u64,
        };
        for i in 0..self.length {
            let set = match raw {
                Raw::Wide(bytes) => {
                    let byte = bytes.len().checked_sub(1 + i as usize / 8);
                    byte.is_some_and(|byte| bytes[byte] >> (i % 8) & 1 == 1)
                }
                _ => i < 64 && bits >> i & 1 == 1,
            };
            let (byte, bit) = self.position(i);
            data[byte] = data[byte] & !(1 << bit) | u8::from(set) << bit;
        }
    }

    /// Whether the signal can have this value.
    pub(crate) fn fits(&self, raw: &Raw) -> bool {
        let fits_number = |value: i128| match self.kind {
            Kind::Unsigned => value >= 0 && value >> self.length == 0,
            Kind::Signed => {
                let limit = 1_i128 << (self.length - 1);
                (-limit..limit).contains(&value)
            }
            Kind::Wide => value >= 0,
            Kind::Half | Kind::Single | Kind::Double => true,
        };
        match raw {
            Raw::Unsigned(value) => fits_number((*value).into()),
            Raw::Signed(value) => fits_number((*value).into()),
            Raw::Float(value) => match self.kind {
                Kind::Half => !value.is_finite() || value.abs() < 65520.0,
                #[allow(clippy::cast_possible_truncation)]
                Kind::Single => !value.is_finite() || (*value as f32).is_finite(),
                Kind::Double => true,
                #[allow(clippy::cast_possible_truncation)]
                _ => value.fract() == 0.0 && value.abs() < 1.9e19 && fits_number(*value as i128),
            },
            Raw::Wide(bytes) => {
                let used = bytes.iter().skip_while(|b| **b == 0).collect::<Vec<_>>();
                let bits = used
                    .first()
                    .map_or(0, |first| used.len() * 8 - first.leading_zeros() as usize);
                !matches!(
                    self.kind,
                    Kind::Half | Kind::Single | Kind::Double | Kind::Signed
                ) && bits <= self.length as usize
            }
        }
    }

    pub(crate) fn is_float(&self) -> bool {
        matches!(self.kind, Kind::Half | Kind::Single | Kind::Double)
    }
}

fn half_to_f64(bits: u16) -> f64 {
    let fraction = f64::from(bits & 0x3FF);
    let value = match bits >> 10 & 0x1F {
        0 => fraction * 2_f64.powi(-24),
        0x1F if fraction == 0.0 => f64::INFINITY,
        0x1F => f64::NAN,
        exponent => (1.0 + fraction / 1024.0) * 2_f64.powi(i32::from(exponent) - 15),
    };
    if bits >> 15 == 1 { -value } else { value }
}

fn f64_to_half(value: f64) -> u16 {
    let sign = u16::from(value.is_sign_negative()) << 15;
    let value = value.abs();
    if value.is_nan() {
        return sign | 0x7E00;
    }
    if value >= 65520.0 {
        return sign | 0x7C00;
    }
    // The numbers are in the order of their bits.
    let (mut below, mut above) = (0_u16, 0x7C00);
    while above - below > 1 {
        let middle = below.midpoint(above);
        if half_to_f64(middle) <= value {
            below = middle;
        } else {
            above = middle;
        }
    }
    // The one after the largest number stands for infinity here, but such values are above.
    let next = if above == 0x7C00 {
        65536.0
    } else {
        half_to_f64(above)
    };
    let (down, up) = (value - half_to_f64(below), next - value);
    let round_up = up < down || up.total_cmp(&down).is_eq() && below % 2 == 1;
    sign | if round_up { above } else { below }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn half_precision() {
        for bits in 0..=u16::MAX {
            let value = half_to_f64(bits);
            if !value.is_nan() {
                assert_eq!(f64_to_half(value), bits, "{value}");
            }
        }
        assert_eq!(f64_to_half(1.0), 0x3C00);
        assert_eq!(f64_to_half(0.1), 0x2E66);
        assert_eq!(f64_to_half(65519.0), 0x7BFF);
        assert!(half_to_f64(f64_to_half(f64::NAN)).is_nan());
    }
}
