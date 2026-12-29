//! [`MemoryArea`]: where something is in a control unit's memory.

use alloc::vec::Vec;

use crate::codec::{Reader, put_number};
use crate::error::Result;

/// A part of a control unit's memory.
///
/// Control units differ in how many bytes they want for the address and the size. Four each is
/// usual, and what [`MemoryArea::new`] takes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub struct MemoryArea {
    /// Where it starts.
    pub address: u64,
    /// How many bytes it has.
    pub size: u64,
    /// How many bytes the address has in the message, 1 to 8.
    pub address_len: u8,
    /// How many bytes the size has in the message, 1 to 8.
    pub size_len: u8,
}

impl MemoryArea {
    /// An area whose address and size are sent as four bytes each.
    pub const fn new(address: u64, size: u64) -> Self {
        Self {
            address,
            size,
            address_len: 4,
            size_len: 4,
        }
    }

    /// With other lengths of the address and the size, 1 to 8 bytes each.
    #[must_use]
    pub const fn with_lengths(mut self, address: u8, size: u8) -> Self {
        self.address_len = address;
        self.size_len = size;
        self
    }

    const fn format(self) -> u8 {
        self.size_len << 4 | self.address_len & 0x0F
    }

    pub(crate) fn put(self, to: &mut Vec<u8>) -> Result<()> {
        to.push(self.format());
        self.put_numbers(to)
    }

    fn put_numbers(self, to: &mut Vec<u8>) -> Result<()> {
        put_number(to, self.address, self.address_len, "address")?;
        put_number(to, self.size, self.size_len, "size")
    }

    pub(crate) fn read(r: &mut Reader<'_>) -> Result<Self> {
        let format = r.u8("address and length format")?;
        Self::read_numbers(format, r)
    }

    fn read_numbers(format: u8, r: &mut Reader<'_>) -> Result<Self> {
        let (address_len, size_len) = (format & 0x0F, format >> 4);
        if address_len == 0 || size_len == 0 {
            return Err(crate::UdsError::malformed(
                "an address or size has no bytes",
            ));
        }
        Ok(Self {
            address: r.number(address_len.into(), "address")?,
            size: r.number(size_len.into(), "size")?,
            address_len,
            size_len,
        })
    }

    /// Several with one format, which has to be the same for all.
    pub(crate) fn put_all(areas: &[Self], to: &mut Vec<u8>) -> Result<()> {
        let format = areas.first().map(|area| area.format());
        let Some(format) = format.filter(|f| areas.iter().all(|a| a.format() == *f)) else {
            return Err(crate::UdsError::invalid(
                "the areas need addresses and sizes of the same lengths, and there has to be one",
            ));
        };
        to.push(format);
        areas.iter().try_for_each(|area| area.put_numbers(to))
    }

    pub(crate) fn read_all(r: &mut Reader<'_>) -> Result<Vec<Self>> {
        let format = r.u8("address and length format")?;
        let mut areas = Vec::new();
        while areas.is_empty() || !r.is_empty() {
            areas.push(Self::read_numbers(format, r)?);
        }
        Ok(areas)
    }
}
