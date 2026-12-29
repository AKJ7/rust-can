//! The types of objects, and how Rust's types are stored in them.

use alloc::string::String;
use alloc::vec::Vec;

use crate::TimeOfDay;

/// The data type of an object.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
#[allow(missing_docs)] // the names say it
pub enum DataType {
    Boolean,
    Integer8,
    Integer16,
    Integer24,
    Integer32,
    Integer40,
    Integer48,
    Integer56,
    Integer64,
    Unsigned8,
    Unsigned16,
    Unsigned24,
    Unsigned32,
    Unsigned40,
    Unsigned48,
    Unsigned56,
    Unsigned64,
    Real32,
    Real64,
    VisibleString,
    OctetString,
    UnicodeString,
    TimeOfDay,
    TimeDifference,
    Domain,
    /// One that a manufacturer or a device profile defined, by its index.
    Other(u16),
}

impl DataType {
    /// The type with this index in the object dictionary.
    pub const fn from_index(index: u16) -> Self {
        match index {
            0x01 => Self::Boolean,
            0x02 => Self::Integer8,
            0x03 => Self::Integer16,
            0x04 => Self::Integer32,
            0x05 => Self::Unsigned8,
            0x06 => Self::Unsigned16,
            0x07 => Self::Unsigned32,
            0x08 => Self::Real32,
            0x09 => Self::VisibleString,
            0x0A => Self::OctetString,
            0x0B => Self::UnicodeString,
            0x0C => Self::TimeOfDay,
            0x0D => Self::TimeDifference,
            0x0F => Self::Domain,
            0x10 => Self::Integer24,
            0x11 => Self::Real64,
            0x12 => Self::Integer40,
            0x13 => Self::Integer48,
            0x14 => Self::Integer56,
            0x15 => Self::Integer64,
            0x16 => Self::Unsigned24,
            0x18 => Self::Unsigned40,
            0x19 => Self::Unsigned48,
            0x1A => Self::Unsigned56,
            0x1B => Self::Unsigned64,
            other => Self::Other(other),
        }
    }

    /// Its index in the object dictionary.
    pub const fn index(self) -> u16 {
        match self {
            Self::Boolean => 0x01,
            Self::Integer8 => 0x02,
            Self::Integer16 => 0x03,
            Self::Integer32 => 0x04,
            Self::Unsigned8 => 0x05,
            Self::Unsigned16 => 0x06,
            Self::Unsigned32 => 0x07,
            Self::Real32 => 0x08,
            Self::VisibleString => 0x09,
            Self::OctetString => 0x0A,
            Self::UnicodeString => 0x0B,
            Self::TimeOfDay => 0x0C,
            Self::TimeDifference => 0x0D,
            Self::Domain => 0x0F,
            Self::Integer24 => 0x10,
            Self::Real64 => 0x11,
            Self::Integer40 => 0x12,
            Self::Integer48 => 0x13,
            Self::Integer56 => 0x14,
            Self::Integer64 => 0x15,
            Self::Unsigned24 => 0x16,
            Self::Unsigned40 => 0x18,
            Self::Unsigned48 => 0x19,
            Self::Unsigned56 => 0x1A,
            Self::Unsigned64 => 0x1B,
            Self::Other(index) => index,
        }
    }

    /// How many bytes it has, unless that varies.
    pub const fn size(self) -> Option<usize> {
        Some(match self {
            Self::Boolean | Self::Integer8 | Self::Unsigned8 => 1,
            Self::Integer16 | Self::Unsigned16 => 2,
            Self::Integer24 | Self::Unsigned24 => 3,
            Self::Integer32 | Self::Unsigned32 | Self::Real32 => 4,
            Self::Integer40 | Self::Unsigned40 => 5,
            Self::Integer48 | Self::Unsigned48 | Self::TimeOfDay | Self::TimeDifference => 6,
            Self::Integer56 | Self::Unsigned56 => 7,
            Self::Integer64 | Self::Unsigned64 | Self::Real64 => 8,
            _ => return None,
        })
    }

    /// How many bits it takes in a PDO, unless that varies.
    #[allow(clippy::cast_possible_truncation)] // at most 64
    pub const fn bits(self) -> Option<u8> {
        match (self, self.size()) {
            (Self::Boolean, _) => Some(1),
            (_, Some(size)) => Some(size as u8 * 8),
            (_, None) => None,
        }
    }

    pub(crate) const fn is_signed(self) -> bool {
        matches!(
            self,
            Self::Integer8
                | Self::Integer16
                | Self::Integer24
                | Self::Integer32
                | Self::Integer40
                | Self::Integer48
                | Self::Integer56
                | Self::Integer64
        )
    }

    /// Compares two values of a number type. `None` for other types.
    pub(crate) fn compare(self, a: &[u8], b: &[u8]) -> Option<core::cmp::Ordering> {
        match self {
            Self::Real32 => f32::from_data(a)?.partial_cmp(&f32::from_data(b)?),
            Self::Real64 => f64::from_data(a)?.partial_cmp(&f64::from_data(b)?),
            _ if self.is_signed() => Some(i64::from_data(a)?.cmp(&i64::from_data(b)?)),
            Self::VisibleString
            | Self::OctetString
            | Self::UnicodeString
            | Self::TimeOfDay
            | Self::TimeDifference
            | Self::Domain
            | Self::Other(_) => None,
            _ => Some(u64::from_data(a)?.cmp(&u64::from_data(b)?)),
        }
    }
}

/// A Rust type that objects can be read as and written from. CANopen puts the lowest byte
/// first.
///
/// Integers can be read from shorter objects too: an `i32` from an INTEGER24, for example.
pub trait Data: Sized {
    /// From an object's data, or `None` if that has another length than this type's.
    fn from_data(data: &[u8]) -> Option<Self>;
    /// As an object's data.
    fn to_data(&self) -> Vec<u8>;
}

macro_rules! integers {
    ($($type:ty, $signed:literal;)*) => {$(
        impl Data for $type {
            fn from_data(data: &[u8]) -> Option<Self> {
                let last = data.last()?;
                let negative = $signed && last & 0x80 != 0;
                let mut bytes = [if negative { 0xFF } else { 0 }; size_of::<Self>()];
                bytes.get_mut(..data.len())?.copy_from_slice(data);
                Some(Self::from_le_bytes(bytes))
            }

            fn to_data(&self) -> Vec<u8> {
                self.to_le_bytes().to_vec()
            }
        }
    )*};
}

integers! {
    u8, false;
    u16, false;
    u32, false;
    u64, false;
    i8, true;
    i16, true;
    i32, true;
    i64, true;
}

macro_rules! floats {
    ($($type:ty)*) => {$(
        impl Data for $type {
            fn from_data(data: &[u8]) -> Option<Self> {
                Some(Self::from_le_bytes(data.try_into().ok()?))
            }

            fn to_data(&self) -> Vec<u8> {
                self.to_le_bytes().to_vec()
            }
        }
    )*};
}

floats! { f32 f64 }

impl Data for bool {
    fn from_data(data: &[u8]) -> Option<Self> {
        match data {
            [byte] => Some(*byte != 0),
            _ => None,
        }
    }

    fn to_data(&self) -> Vec<u8> {
        [u8::from(*self)].to_vec()
    }
}

impl<const N: usize> Data for [u8; N] {
    fn from_data(data: &[u8]) -> Option<Self> {
        data.try_into().ok()
    }

    fn to_data(&self) -> Vec<u8> {
        self.to_vec()
    }
}

impl Data for Vec<u8> {
    fn from_data(data: &[u8]) -> Option<Self> {
        Some(data.to_vec())
    }

    fn to_data(&self) -> Vec<u8> {
        self.clone()
    }
}

/// A VISIBLE_STRING, up to the first zero byte, if there is one.
impl Data for String {
    fn from_data(data: &[u8]) -> Option<Self> {
        let end = data.iter().position(|b| *b == 0).unwrap_or(data.len());
        Some(Self::from_utf8_lossy(&data[..end]).into_owned())
    }

    fn to_data(&self) -> Vec<u8> {
        self.as_bytes().to_vec()
    }
}

impl Data for TimeOfDay {
    fn from_data(data: &[u8]) -> Option<Self> {
        Self::from_bytes(data)
    }

    fn to_data(&self) -> Vec<u8> {
        self.to_bytes().to_vec()
    }
}
