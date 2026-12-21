//! CAN identifiers.
//!
//! The identifier types are `embedded-can`'s, so frames from this crate and from
//! embedded crates share them.

pub use embedded_can::{ExtendedId, Id, StandardId};

use crate::frame::FrameError;

/// An 11-bit standard identifier.
///
/// # Errors
///
/// [`FrameError::InvalidId`] if `raw` is above `0x7FF`.
pub fn standard(raw: u16) -> Result<Id, FrameError> {
    StandardId::new(raw)
        .map(Id::Standard)
        .ok_or(FrameError::InvalidId {
            raw: raw.into(),
            extended: false,
        })
}

/// A 29-bit extended identifier.
///
/// # Errors
///
/// [`FrameError::InvalidId`] if `raw` is above `0x1FFF_FFFF`.
pub fn extended(raw: u32) -> Result<Id, FrameError> {
    ExtendedId::new(raw)
        .map(Id::Extended)
        .ok_or(FrameError::InvalidId {
            raw,
            extended: true,
        })
}

/// Convenience methods on [`Id`].
pub trait IdExt {
    /// The identifier's numeric value.
    fn as_raw(&self) -> u32;
    /// Whether this is a 29-bit extended identifier.
    fn is_extended(&self) -> bool;
}

impl IdExt for Id {
    fn as_raw(&self) -> u32 {
        match self {
            Id::Standard(id) => id.as_raw().into(),
            Id::Extended(id) => id.as_raw(),
        }
    }

    fn is_extended(&self) -> bool {
        matches!(self, Id::Extended(_))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ranges() {
        assert_eq!(standard(0x7FF).unwrap().as_raw(), 0x7FF);
        assert!(standard(0x800).is_err());
        assert_eq!(extended(0x1FFF_FFFF).unwrap().as_raw(), 0x1FFF_FFFF);
        assert!(extended(0x2000_0000).is_err());
        assert!(extended(5).unwrap().is_extended());
        assert!(!standard(5).unwrap().is_extended());
    }
}
