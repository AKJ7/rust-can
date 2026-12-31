//! [`J1939Id`] and [`Pgn`]: what an identifier says.

use core::fmt;

use canbus_core::{ExtendedId, Id};

use crate::J1939Error;

/// The destination address that means every node.
pub const GLOBAL_ADDRESS: u8 = 255;
/// The source address of a node that has none.
pub const NULL_ADDRESS: u8 = 254;

/// A parameter group number: what a message is about.
///
/// If the second byte is below `0xF0`, messages go to one node or to all, and the last byte
/// is 0. Others always go to all, unless they are longer than 8 bytes.
#[derive(Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Pgn(u32);

impl Pgn {
    /// Asks for a parameter group. The data is its number.
    pub const REQUEST: Self = Self(0xEA00);
    /// Says that a request or command was understood or not.
    pub const ACKNOWLEDGMENT: Self = Self(0xE800);
    /// Claims an address. [`Node`](crate::Node) handles these.
    pub const ADDRESS_CLAIMED: Self = Self(0xEE00);
    /// Tells a node which address to use.
    pub const COMMANDED_ADDRESS: Self = Self(0xFED8);
    #[cfg(feature = "diagnostics")]
    pub(crate) const DM1: Self = Self(0xFECA);
    #[cfg(feature = "diagnostics")]
    pub(crate) const DM2: Self = Self(0xFECB);
    pub(crate) const TRANSPORT_CONTROL: Self = Self(0xEC00);
    pub(crate) const TRANSPORT_DATA: Self = Self(0xEB00);
    pub(crate) const EXTENDED_CONTROL: Self = Self(0xC800);
    pub(crate) const EXTENDED_DATA: Self = Self(0xC700);
    /// Several parameter groups in a CAN FD frame.
    pub(crate) const CONTAINER: Self = Self(0x2500);
    pub(crate) const FD_CONTROL: Self = Self(0x4D00);
    pub(crate) const FD_DATA: Self = Self(0x4E00);

    /// A parameter group number.
    ///
    /// # Errors
    ///
    /// [`J1939Error::InvalidPgn`] if it is above `0x3FFFF`, or the last byte should be 0
    /// but isn't.
    pub const fn new(raw: u32) -> Result<Self, J1939Error> {
        let pgn = Self(raw);
        if raw > 0x3_FFFF || pgn.has_destination() && raw & 0xFF != 0 {
            return Err(J1939Error::InvalidPgn(raw));
        }
        Ok(pgn)
    }

    /// One that is known to be valid.
    #[cfg(feature = "isobus")]
    pub(crate) const fn known(raw: u32) -> Self {
        Self(raw)
    }

    /// The number.
    pub const fn as_raw(self) -> u32 {
        self.0
    }

    /// Whether identifiers with it have a destination (the PDU1 format).
    pub const fn has_destination(self) -> bool {
        self.0 >> 8 & 0xFF < 0xF0
    }

    /// As in data: three bytes, the lowest first.
    pub(crate) const fn to_bytes(self) -> [u8; 3] {
        let [a, b, c, _] = self.0.to_le_bytes();
        [a, b, c]
    }

    pub(crate) fn from_bytes([a, b, c]: [u8; 3]) -> Option<Self> {
        Self::new(u32::from_le_bytes([a, b, c, 0])).ok()
    }
}

/// In hexadecimal, such as `FEEC`.
impl fmt::Display for Pgn {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:04X}", self.0)
    }
}

impl fmt::Debug for Pgn {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Pgn({self})")
    }
}

/// The parts of a 29-bit identifier.
///
/// ```
/// use canbus_core::id;
/// use canbus_j1939::J1939Id;
///
/// let id = J1939Id::from_id(id::extended(0x18EA_FF80)?).unwrap();
/// assert_eq!((id.priority(), id.source(), id.destination()), (6, 0x80, None));
/// assert_eq!(id.pgn().as_raw(), 0xEA00);
/// # Ok::<(), canbus_core::FrameError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct J1939Id {
    priority: u8,
    pgn: Pgn,
    source: u8,
    destination: Option<u8>,
}

impl J1939Id {
    /// Puts an identifier together. No destination means every node, as does
    /// [`GLOBAL_ADDRESS`].
    ///
    /// # Errors
    ///
    /// - [`J1939Error::InvalidPriority`] if the priority is above 7.
    /// - [`J1939Error::InvalidDestination`] for a destination that the parameter group
    ///   can't have.
    pub const fn new(
        priority: u8,
        pgn: Pgn,
        source: u8,
        destination: Option<u8>,
    ) -> Result<Self, J1939Error> {
        if priority > 7 {
            return Err(J1939Error::InvalidPriority(priority));
        }
        let destination = match destination {
            None | Some(GLOBAL_ADDRESS) => None,
            Some(address) if pgn.has_destination() => Some(address),
            Some(address) => return Err(J1939Error::InvalidDestination(address)),
        };
        Ok(Self {
            priority,
            pgn,
            source,
            destination,
        })
    }

    /// Takes an identifier apart. `None` for 11-bit identifiers, and for those that ISO
    /// 15765-3 has set aside for diagnostics.
    pub fn from_id(id: Id) -> Option<Self> {
        let Id::Extended(id) = id else {
            return None;
        };
        let raw = id.as_raw();
        let [_, _, specific, source] = raw.to_be_bytes();
        let pgn = Pgn(raw >> 8 & 0x3_FFFF);
        if pgn.0 >> 16 == 3 {
            return None;
        }
        let (pgn, destination) = if pgn.has_destination() {
            let destination = (specific != GLOBAL_ADDRESS).then_some(specific);
            (Pgn(pgn.0 & 0x3_FF00), destination)
        } else {
            (pgn, None)
        };
        Some(Self {
            priority: (raw >> 26 & 7) as u8,
            pgn,
            source,
            destination,
        })
    }

    /// The identifier.
    pub fn to_id(self) -> Id {
        let specific = if self.pgn.has_destination() {
            self.destination.unwrap_or(GLOBAL_ADDRESS)
        } else {
            0 // part of the number
        };
        let raw = u32::from(self.priority) << 26
            | (self.pgn.0 | u32::from(specific)) << 8
            | u32::from(self.source);
        // The parts are checked, so it always fits.
        Id::Extended(ExtendedId::new(raw).unwrap_or(ExtendedId::MAX))
    }

    /// 0–7; lower goes first.
    pub const fn priority(&self) -> u8 {
        self.priority
    }

    /// The parameter group number.
    pub const fn pgn(&self) -> Pgn {
        self.pgn
    }

    /// The sender's address.
    pub const fn source(&self) -> u8 {
        self.source
    }

    /// The receiver's address, or `None` for every node.
    pub const fn destination(&self) -> Option<u8> {
        self.destination
    }
}
