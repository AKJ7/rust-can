//! [`Name`]: who a node is.

use core::fmt;

use crate::J1939Error;

/// A node's 64-bit NAME, unique on its network. If two nodes want the same address, the one
/// with the lower NAME gets it.
#[derive(Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Name(u64);

/// The parts of a [`Name`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct NameFields {
    /// Whether the node can use another address if it doesn't get the one it wants.
    pub arbitrary_address_capable: bool,
    /// The industry, 0–7.
    pub industry_group: u8,
    /// Which of several equal vehicle systems, 0–15.
    pub vehicle_system_instance: u8,
    /// The vehicle system, 0–127.
    pub vehicle_system: u8,
    /// What the node does.
    pub function: u8,
    /// Which of several nodes with this function, 0–31.
    pub function_instance: u8,
    /// Which of several control units for one function, 0–7.
    pub ecu_instance: u8,
    /// The manufacturer, 0–2047, as SAE assigned it.
    pub manufacturer_code: u16,
    /// A serial number, 0–2097151.
    pub identity_number: u32,
}

impl Name {
    /// Puts a NAME together.
    ///
    /// # Errors
    ///
    /// [`J1939Error::InvalidName`] if a part is out of its range.
    pub fn new(fields: NameFields) -> Result<Self, J1939Error> {
        let parts = [
            (u64::from(fields.identity_number), 0, 21),
            (fields.manufacturer_code.into(), 21, 11),
            (fields.ecu_instance.into(), 32, 3),
            (fields.function_instance.into(), 35, 5),
            (fields.function.into(), 40, 8),
            // Bit 48 is reserved.
            (fields.vehicle_system.into(), 49, 7),
            (fields.vehicle_system_instance.into(), 56, 4),
            (fields.industry_group.into(), 60, 3),
            (fields.arbitrary_address_capable.into(), 63, 1),
        ];
        let mut raw = 0;
        for (value, shift, bits) in parts {
            if value >> bits != 0 {
                return Err(J1939Error::InvalidName);
            }
            raw |= value << shift;
        }
        Ok(Self(raw))
    }

    /// A NAME from its number.
    pub const fn from_raw(raw: u64) -> Self {
        Self(raw)
    }

    /// The number.
    pub const fn as_raw(self) -> u64 {
        self.0
    }

    /// The parts.
    #[allow(clippy::cast_possible_truncation)] // masked
    pub fn fields(self) -> NameFields {
        let part = |shift: u32, bits: u32| self.0 >> shift & ((1 << bits) - 1);
        NameFields {
            identity_number: part(0, 21) as u32,
            manufacturer_code: part(21, 11) as u16,
            ecu_instance: part(32, 3) as u8,
            function_instance: part(35, 5) as u8,
            function: part(40, 8) as u8,
            vehicle_system: part(49, 7) as u8,
            vehicle_system_instance: part(56, 4) as u8,
            industry_group: part(60, 3) as u8,
            arbitrary_address_capable: self.is_arbitrary_address_capable(),
        }
    }

    /// Whether the node can use another address if it doesn't get the one it wants.
    pub const fn is_arbitrary_address_capable(self) -> bool {
        self.0 >> 63 == 1
    }
}

impl fmt::Display for Name {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:016X}", self.0)
    }
}

impl fmt::Debug for Name {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Name({self})")
    }
}
