//! Node-IDs and CAN identifiers.

use core::fmt;

use canbus_core::{DataFrame, ExtendedId, Frame, Id, IdExt as _, StandardId};

use crate::CanOpenError;

/// The predefined identifiers. Those above [`EMERGENCY`] get the node-ID added.
pub(crate) const NMT: u16 = 0x000;
pub(crate) const SYNC: u16 = 0x080;
pub(crate) const EMERGENCY: u16 = 0x080;
pub(crate) const TIME: u16 = 0x100;
pub(crate) const SDO_RESPONSE: u16 = 0x580;
pub(crate) const SDO_REQUEST: u16 = 0x600;
pub(crate) const HEARTBEAT: u16 = 0x700;
pub(crate) const LSS_RESPONSE: u16 = 0x7E4;
pub(crate) const LSS_REQUEST: u16 = 0x7E5;

/// In an object with an identifier: that it is not in use.
pub(crate) const COB_INVALID: u32 = 1 << 31;
/// In a PDO's: that it can't be requested. In SYNC's and TIME's: that this node sends it.
pub(crate) const COB_BIT_30: u32 = 1 << 30;
pub(crate) const COB_EXTENDED: u32 = 1 << 29;

/// The number of a node, 1–127.
#[derive(Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct NodeId(u8);

impl NodeId {
    /// A node-ID.
    ///
    /// # Errors
    ///
    /// [`CanOpenError::InvalidNodeId`] for 0 and above 127.
    pub const fn new(raw: u8) -> Result<Self, CanOpenError> {
        match raw {
            1..=127 => Ok(Self(raw)),
            _ => Err(CanOpenError::InvalidNodeId(raw)),
        }
    }

    /// The number.
    pub const fn as_raw(self) -> u8 {
        self.0
    }

    /// Every node-ID, from 1 to 127.
    pub fn all() -> impl Iterator<Item = Self> {
        (1..=127).map(Self)
    }

    /// Its identifier for one of the predefined services.
    pub(crate) fn service(self, base: u16) -> Id {
        standard(base + u16::from(self.0))
    }

    /// The node whose identifier for a service this is.
    #[allow(clippy::cast_possible_truncation)] // below 128
    pub(crate) fn from_service(id: Id, base: u16) -> Option<Self> {
        let Id::Standard(id) = id else {
            return None;
        };
        let offset = id.as_raw().checked_sub(base)?;
        (1..=127).contains(&offset).then_some(Self(offset as u8))
    }
}

impl fmt::Display for NodeId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.0)
    }
}

impl fmt::Debug for NodeId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "NodeId({})", self.0)
    }
}

pub(crate) fn standard(raw: u16) -> Id {
    Id::Standard(StandardId::new(raw).unwrap_or(StandardId::MAX))
}

/// The identifier in an object, without its flags.
#[allow(clippy::cast_possible_truncation)] // masked
pub(crate) fn from_cob(raw: u32) -> Id {
    if raw & COB_EXTENDED == 0 {
        standard((raw & 0x7FF) as u16)
    } else {
        Id::Extended(ExtendedId::new(raw & 0x1FFF_FFFF).unwrap_or(ExtendedId::MAX))
    }
}

#[cfg_attr(not(feature = "std"), allow(dead_code))] // only a remote node needs it
pub(crate) fn to_cob(id: Id) -> u32 {
    let flag = if id.is_extended() { COB_EXTENDED } else { 0 };
    id.as_raw() | flag
}

/// Whether the standard keeps this identifier for a service that can't be moved.
pub(crate) fn is_restricted(id: Id) -> bool {
    let Id::Standard(id) = id else {
        return false;
    };
    matches!(
        id.as_raw(),
        0..=0x07F | 0x101..=0x180 | 0x581..=0x5FF | 0x601..=0x67F | 0x6E0..=0x6FF | 0x701..
    )
}

/// A frame of at most 8 bytes; more are cut off.
pub(crate) fn frame(id: Id, data: &[u8]) -> Option<Frame> {
    let data = &data[..data.len().min(8)];
    DataFrame::new(id, data).ok().map(Into::into)
}
