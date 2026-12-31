//! [`Value`] and [`DataType`]: what the bytes mean.

use std::fmt;

use crate::error::{A2lError, Result};

/// A value as people read it.
#[derive(Debug, Clone, PartialEq)]
pub enum Value {
    /// A number. Whole numbers of more than 53 bits are rounded.
    Number(f64),
    /// A word that stands for a number.
    Text(String),
}

impl Value {
    /// The number, if it is one.
    pub const fn as_f64(&self) -> Option<f64> {
        match self {
            Self::Number(value) => Some(*value),
            Self::Text(_) => None,
        }
    }

    /// The word, if it is one.
    pub fn as_str(&self) -> Option<&str> {
        match self {
            Self::Number(_) => None,
            Self::Text(text) => Some(text),
        }
    }
}

impl fmt::Display for Value {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Number(value) => write!(f, "{value}"),
            Self::Text(text) => f.write_str(text),
        }
    }
}

impl From<f64> for Value {
    fn from(value: f64) -> Self {
        Self::Number(value)
    }
}

impl From<&str> for Value {
    fn from(text: &str) -> Self {
        Self::Text(text.to_owned())
    }
}

/// How a number is stored.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum DataType {
    /// `UBYTE`.
    U8,
    /// `SBYTE`.
    I8,
    /// `UWORD`.
    U16,
    /// `SWORD`.
    I16,
    /// `ULONG`.
    U32,
    /// `SLONG`.
    I32,
    /// `A_UINT64`.
    U64,
    /// `A_INT64`.
    I64,
    /// `FLOAT16_IEEE`.
    F16,
    /// `FLOAT32_IEEE`.
    F32,
    /// `FLOAT64_IEEE`.
    F64,
}

impl DataType {
    pub(crate) fn from_name(name: &str) -> Option<Self> {
        Some(match name {
            "UBYTE" => Self::U8,
            "SBYTE" => Self::I8,
            "UWORD" => Self::U16,
            "SWORD" => Self::I16,
            "ULONG" => Self::U32,
            "SLONG" => Self::I32,
            "A_UINT64" => Self::U64,
            "A_INT64" => Self::I64,
            "FLOAT16_IEEE" => Self::F16,
            "FLOAT32_IEEE" => Self::F32,
            "FLOAT64_IEEE" => Self::F64,
            _ => return None,
        })
    }

    /// Its size, in bytes.
    pub const fn size(self) -> usize {
        match self {
            Self::U8 | Self::I8 => 1,
            Self::U16 | Self::I16 | Self::F16 => 2,
            Self::U32 | Self::I32 | Self::F32 => 4,
            Self::U64 | Self::I64 | Self::F64 => 8,
        }
    }

    /// Whether it is a floating point number.
    pub const fn is_float(self) -> bool {
        matches!(self, Self::F16 | Self::F32 | Self::F64)
    }

    const fn is_signed(self) -> bool {
        matches!(self, Self::I8 | Self::I16 | Self::I32 | Self::I64)
    }

    /// The number in the first bytes. Of a whole number, only the bits of `mask`.
    pub(crate) fn decode(self, bytes: &[u8], big_endian: bool, mask: Option<u64>) -> Option<f64> {
        let bits = join(bytes.get(..self.size())?, big_endian);
        #[allow(
            clippy::cast_precision_loss,
            clippy::cast_possible_truncation,
            clippy::cast_possible_wrap
        )]
        Some(match self {
            Self::F16 => half(bits as u16),
            Self::F32 => f32::from_bits(bits as u32).into(),
            Self::F64 => f64::from_bits(bits),
            _ => {
                let (mask, shift, width) = self.field(mask);
                let value = (bits & mask) >> shift;
                if self.is_signed() {
                    let unused = 64 - width;
                    ((value << unused) as i64 >> unused) as f64
                } else {
                    value as f64
                }
            }
        })
    }

    /// Mask, first bit and number of bits.
    fn field(self, mask: Option<u64>) -> (u64, u32, u32) {
        let all = u64::MAX >> (64 - 8 * self.size());
        let mask = mask.map_or(all, |mask| mask & all);
        let mask = if mask == 0 { all } else { mask };
        let shift = mask.trailing_zeros();
        (mask, shift, 64 - (mask >> shift).leading_zeros())
    }

    /// The bytes of a number, rounded. Bits outside of `mask` are taken from `old`.
    pub(crate) fn encode(
        self,
        value: f64,
        big_endian: bool,
        mask: Option<u64>,
        old: &[u8],
    ) -> Result<Vec<u8>> {
        let failed = || A2lError::Value(format!("{value} doesn't fit into the memory"));
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_precision_loss,
            clippy::cast_sign_loss
        )]
        let bits = match self {
            Self::F16 => to_half(value).ok_or_else(failed)?.into(),
            Self::F32 => {
                let short = value as f32;
                if short.is_infinite() && value.is_finite() {
                    return Err(failed());
                }
                short.to_bits().into()
            }
            Self::F64 => value.to_bits(),
            _ => {
                let (mask, shift, width) = self.field(mask);
                let (low, high) = if self.is_signed() {
                    let half = 1_i128 << (width - 1);
                    (-half, half - 1)
                } else {
                    (0, (1_i128 << width) - 1)
                };
                let rounded = value.round();
                if value.is_nan() || rounded.abs() > 2e19 {
                    return Err(failed());
                }
                let mut whole = rounded as i128;
                // The largest numbers of 64 bits are rounded up when they are read.
                if width == 64 && whole == high + 1 {
                    whole = high;
                }
                if !(low..=high).contains(&whole) {
                    return Err(failed());
                }
                let old = if old.len() == self.size() {
                    join(old, big_endian)
                } else {
                    0
                };
                old & !mask | (whole as u64) << shift & mask
            }
        };
        let size = self.size();
        Ok(if big_endian {
            bits.to_be_bytes()[8 - size..].to_vec()
        } else {
            bits.to_le_bytes()[..size].to_vec()
        })
    }
}

fn join(bytes: &[u8], big_endian: bool) -> u64 {
    let join = |value: u64, byte: &u8| value << 8 | u64::from(*byte);
    if big_endian {
        bytes.iter().fold(0, join)
    } else {
        bytes.iter().rev().fold(0, join)
    }
}

/// A floating point number of 16 bits.
fn half(bits: u16) -> f64 {
    let exponent = i32::from(bits >> 10 & 0x1F);
    let fraction = f64::from(bits & 0x3FF) / 1024.0;
    let value = match exponent {
        0 => fraction * 2_f64.powi(-14),
        0x1F if fraction == 0.0 => f64::INFINITY,
        0x1F => f64::NAN,
        _ => (1.0 + fraction) * 2_f64.powi(exponent - 15),
    };
    if bits & 0x8000 == 0 { value } else { -value }
}

#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
fn to_half(value: f64) -> Option<u16> {
    let sign = if value.is_sign_negative() { 0x8000 } else { 0 };
    let size = value.abs();
    if value.is_nan() {
        return Some(0x7E00);
    }
    if size.is_infinite() {
        return Some(sign | 0x7C00);
    }
    // In units of the last bit. Where rounding reaches the next power of two, adding is right.
    let mut exponent = 0_i32;
    while exponent < 31 && size >= 2_f64.powi(exponent - 14) {
        exponent += 1;
    }
    let unit = 2_f64.powi(exponent.max(1) - 25);
    let units = (size / unit).round_ties_even() as u32;
    let bits = if exponent == 0 {
        units
    } else {
        (u32::try_from(exponent).ok()? << 10) + units - 1024
    };
    (bits < 0x7C00).then_some(sign | bits as u16)
}

#[cfg(test)]
mod tests {
    use super::DataType;

    #[test]
    fn numbers_of_all_types() {
        let types = [
            (DataType::U8, 255.0),
            (DataType::I8, -128.0),
            (DataType::U16, 65535.0),
            (DataType::I16, -2.0),
            (DataType::U32, 4_294_967_295.0),
            (DataType::I32, -5.0),
            (DataType::U64, 18_446_744_073_709_551_615.0),
            (DataType::I64, -9e18),
            (DataType::F16, -1.5),
            (DataType::F32, 0.25),
            (DataType::F64, 0.1),
        ];
        for (kind, value) in types {
            for big_endian in [false, true] {
                let bytes = kind.encode(value, big_endian, None, &[]).unwrap();
                assert_eq!(bytes.len(), kind.size());
                assert_eq!(kind.decode(&bytes, big_endian, None), Some(value));
            }
            assert_eq!(kind.decode(&[], false, None), None);
        }
        assert!(DataType::U8.encode(256.0, false, None, &[]).is_err());
        assert!(DataType::U8.encode(-0.6, false, None, &[]).is_err());
        assert!(DataType::U8.encode(f64::NAN, false, None, &[]).is_err());
        assert!(DataType::F32.encode(1e300, false, None, &[]).is_err());
    }

    #[test]
    fn single_bits() {
        let mask = Some(0x0F0);
        let bytes = DataType::I16
            .encode(-3.0, true, mask, &[0xAB, 0xCD])
            .unwrap();
        assert_eq!(bytes, [0xAB, 0xDD]);
        assert_eq!(DataType::I16.decode(&bytes, true, mask), Some(-3.0));
        assert_eq!(DataType::U16.decode(&bytes, true, mask), Some(13.0));
        assert!(DataType::U16.encode(16.0, true, mask, &[0, 0]).is_err());
    }

    #[test]
    fn half_floats() {
        for bits in 0..0x7C00_u16 {
            for bits in [bits, bits | 0x8000] {
                let bytes = bits.to_le_bytes();
                let value = DataType::F16.decode(&bytes, false, None).unwrap();
                let again = DataType::F16.encode(value, false, None, &[]).unwrap();
                assert_eq!(again, bytes, "{value}");
            }
        }
        assert!(DataType::F16.encode(65520.0, false, None, &[]).is_err());
    }
}
