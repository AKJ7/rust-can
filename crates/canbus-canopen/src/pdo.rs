//! Process data objects: which objects are in which frame.

use alloc::vec::Vec;
use core::fmt;

use canbus_core::Id;

use crate::{AbortCode, Access, CanOpenError, Data, ObjectDictionary};

/// An object in a PDO.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub struct Mapping {
    /// The object's index.
    pub index: u16,
    /// Its sub-index.
    pub subindex: u8,
    /// Its length in bits.
    pub bits: u8,
}

impl Mapping {
    /// An object with this length in bits.
    pub const fn new(index: u16, subindex: u8, bits: u8) -> Self {
        Self {
            index,
            subindex,
            bits,
        }
    }

    /// As in a mapping parameter.
    pub const fn from_raw(raw: u32) -> Self {
        let [bits, subindex, low, high] = raw.to_le_bytes();
        Self {
            index: u16::from_le_bytes([low, high]),
            subindex,
            bits,
        }
    }

    /// As in a mapping parameter.
    pub const fn as_raw(self) -> u32 {
        let [low, high] = self.index.to_le_bytes();
        u32::from_le_bytes([self.bits, self.subindex, low, high])
    }

    /// Whether it only fills a gap: it stands for a data type instead of an object.
    pub(crate) const fn is_dummy(self) -> bool {
        self.index < 0x20
    }

    /// How many bytes its value has.
    fn len(self) -> usize {
        usize::from(self.bits).div_ceil(8)
    }
}

impl fmt::Debug for Mapping {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "Mapping({:04X}:{:02X}, {} bits)",
            self.index, self.subindex, self.bits
        )
    }
}

/// Whether a node sends or receives a PDO.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum PdoKind {
    /// The node receives it (RPDO).
    Receive,
    /// The node sends it (TPDO).
    Transmit,
}

impl PdoKind {
    /// The index of a PDO's communication parameter. The mapping's is `200` higher.
    ///
    /// # Errors
    ///
    /// [`CanOpenError::NoSuchPdo`] if the number isn't 1–512.
    pub fn index(self, number: u16) -> Result<u16, CanOpenError> {
        if !(1..=512).contains(&number) {
            return Err(CanOpenError::NoSuchPdo(number));
        }
        let base = match self {
            Self::Receive => 0x1400,
            Self::Transmit => 0x1800,
        };
        Ok(base + number - 1)
    }
}

/// How a PDO is set up. [`RemoteNode::configure_pdo`](crate::RemoteNode::configure_pdo)
/// writes it to a node, and [`RemoteNode::pdo_config`](crate::RemoteNode::pdo_config) reads
/// it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PdoConfig {
    /// Its identifier.
    pub id: Id,
    /// Whether it is in use.
    pub enabled: bool,
    /// When it is sent or takes effect: 0 with the next SYNC after a change, 1–240 with
    /// every so many SYNCs, 254 and 255 after a change or [`PdoConfig::event_timer`]. 252 and
    /// 253 are only sent when a remote frame asks for them.
    pub transmission_type: u8,
    /// The shortest time between two, in units of 100 µs. `None` if the node doesn't have
    /// this setting, or to leave it as it is; the same goes for the next two.
    pub inhibit_time: Option<u16>,
    /// How often it is sent even without a change, in milliseconds. For a PDO that the node
    /// receives, after what time it is missed.
    pub event_timer: Option<u16>,
    /// The counter value of the SYNC to start with.
    pub sync_start: Option<u8>,
    /// The objects in it.
    pub mapping: Vec<Mapping>,
}

impl PdoConfig {
    /// One in use, sent after changes.
    pub fn new(id: Id, mapping: impl Into<Vec<Mapping>>) -> Self {
        Self {
            id,
            enabled: true,
            transmission_type: 254,
            inhibit_time: None,
            event_timer: None,
            sync_start: None,
            mapping: mapping.into(),
        }
    }

    /// Takes a received PDO apart: the data of each object, or `None` if the PDO is too
    /// short. [`Data::from_data`] makes a number of it.
    pub fn unpack(&self, data: &[u8]) -> Option<Vec<(Mapping, Vec<u8>)>> {
        unpack(&self.mapping, data)
    }

    /// Puts the data of a PDO together from a value for each object, in order.
    ///
    /// # Errors
    ///
    /// - [`CanOpenError::WrongType`] for an object without a value, or if that is shorter
    ///   than the object.
    /// - [`CanOpenError::MappingTooLong`] if the objects don't fit in a frame.
    pub fn pack(&self, values: &[&dyn DynData]) -> Result<Vec<u8>, CanOpenError> {
        let mut values = values.iter();
        pack(&self.mapping, |mapping| {
            let data = values.next().map(|v| v.dyn_to_data());
            data.filter(|d| d.len() >= mapping.len())
                .ok_or(CanOpenError::WrongType {
                    index: mapping.index,
                    subindex: mapping.subindex,
                })
        })
    }
}

/// The part of [`Data`] that works for a list of values of several types.
pub trait DynData {
    /// [`Data::to_data`].
    fn dyn_to_data(&self) -> Vec<u8>;
}

impl<T: Data> DynData for T {
    fn dyn_to_data(&self) -> Vec<u8> {
        self.to_data()
    }
}

/// Puts values one after another, the lowest bit first.
pub(crate) fn pack<E: From<CanOpenError>>(
    mapping: &[Mapping],
    mut value: impl FnMut(Mapping) -> Result<Vec<u8>, E>,
) -> Result<Vec<u8>, E> {
    let mut bits: u32 = 0;
    let mut packed: u64 = 0;
    for &mapped in mapping {
        let len = u32::from(mapped.bits);
        if bits + len > 64 {
            return Err(CanOpenError::MappingTooLong.into());
        }
        let mut bytes = [0; 8];
        for (to, from) in bytes.iter_mut().zip(value(mapped)?) {
            *to = from;
        }
        if len > 0 {
            packed |= (u64::from_le_bytes(bytes) & mask(len)) << bits;
        }
        bits += len;
    }
    Ok(packed.to_le_bytes()[..bits.div_ceil(8) as usize].to_vec())
}

pub(crate) fn unpack(mapping: &[Mapping], data: &[u8]) -> Option<Vec<(Mapping, Vec<u8>)>> {
    let mut bytes = [0; 8];
    for (to, from) in bytes.iter_mut().zip(data) {
        *to = *from;
    }
    let packed = u64::from_le_bytes(bytes);
    let mut bits = 0;
    let mut values = Vec::with_capacity(mapping.len());
    for &mapped in mapping {
        let len = u32::from(mapped.bits);
        if bits + len > 64 || (bits + len).div_ceil(8) as usize > data.len() {
            return None;
        }
        let value = if len == 0 {
            0
        } else {
            packed >> bits & mask(len)
        };
        values.push((mapped, value.to_le_bytes()[..mapped.len()].to_vec()));
        bits += len;
    }
    Some(values)
}

/// 1–64 ones.
fn mask(bits: u32) -> u64 {
    u64::MAX >> (64 - bits)
}

/// How many bytes a PDO with this mapping has.
pub(crate) fn packed_len(mapping: &[Mapping]) -> usize {
    let bits: usize = mapping.iter().map(|m| usize::from(m.bits)).sum();
    bits.div_ceil(8)
}

/// Whether an object can be in a PDO.
pub(crate) fn check_mapped(
    dictionary: &ObjectDictionary,
    mapping: Mapping,
    transmit: bool,
) -> Result<(), AbortCode> {
    if mapping.is_dummy() {
        // Only data types, and only in PDOs that the node receives.
        let known = crate::DataType::from_index(mapping.index).bits();
        return if !transmit && known == Some(mapping.bits) {
            Ok(())
        } else {
            Err(AbortCode::NOT_MAPPABLE)
        };
    }
    let entry = dictionary.entry(mapping.index, mapping.subindex)?;
    let access = match entry.access {
        Access::WriteOnly | Access::ReadWriteWrite => !transmit,
        Access::ReadOnly | Access::ReadWriteRead | Access::Const => transmit,
        Access::ReadWrite => true,
    };
    // Without a fixed length, up to 8 bytes of the value.
    let length = match entry.data_type.bits() {
        Some(bits) => bits == mapping.bits,
        None => mapping.bits % 8 == 0 && mapping.len() <= 8,
    };
    if !entry.pdo_mappable || !access || !length || mapping.bits == 0 {
        return Err(AbortCode::NOT_MAPPABLE);
    }
    Ok(())
}
