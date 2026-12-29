//! The objects of a running device: values, access from the bus, and stored parameters.

use alloc::boxed::Box;
use alloc::collections::BTreeMap;
use alloc::vec::Vec;
use core::fmt;

use crate::id::{COB_INVALID, from_cob, is_restricted};
use crate::pdo::{self, Mapping};
use crate::sdo::server::Target;
use crate::{AbortCode, CanOpenError, Data, NodeId, ObjectDictionary, ObjectKind};

/// What a device does when its objects are accessed over the bus, beyond keeping their
/// values.
///
/// Both functions are called while the frame is handled, so they must not take long.
pub trait ObjectHandler: Send {
    /// Called before an object is read. A result replaces the object's value.
    fn read(&mut self, index: u16, subindex: u8) -> Option<Result<Vec<u8>, AbortCode>> {
        let _ = (index, subindex);
        None
    }

    /// Called before an object is written, by an SDO or a PDO. The type and limits were
    /// checked already.
    ///
    /// # Errors
    ///
    /// Why the value is refused.
    fn write(&mut self, index: u16, subindex: u8, data: &[u8]) -> Result<(), AbortCode> {
        let _ = (index, subindex, data);
        Ok(())
    }
}

/// Values that were stored with object 1010, by index and sub-index.
pub type SavedParameters = BTreeMap<(u16, u8), Vec<u8>>;

/// "save" and "load".
const SAVE: u32 = 0x6576_6173;
const LOAD: u32 = 0x6461_6F6C;

/// Which objects a sub-index of 1010 and 1011 stands for.
fn group(subindex: u8) -> core::ops::RangeInclusive<u16> {
    match subindex {
        1 => 0x1000..=0x9FFF,
        2 => 0x1000..=0x1FFF,
        3 => 0x6000..=0x9FFF,
        _ => 0x2000..=0x5FFF,
    }
}

/// What writing an object led to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Change {
    /// A value was written, by this device's program or over the bus, and whether it is
    /// another one now.
    Written {
        object: (u16, u8),
        remote: bool,
        changed: bool,
    },
    Saved,
}

pub(crate) struct Objects {
    /// As the device starts.
    initial: ObjectDictionary,
    pub(crate) live: ObjectDictionary,
    pub(crate) saved: SavedParameters,
    /// What 1011 asked for: not to use these saved values at the next reset.
    restore: Vec<u8>,
    pub(crate) handler: Option<Box<dyn ObjectHandler>>,
    /// Not handled by the node yet.
    pub(crate) changes: Vec<Change>,
}

impl fmt::Debug for Objects {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Objects").finish_non_exhaustive()
    }
}

impl Objects {
    pub(crate) fn new(dictionary: ObjectDictionary) -> Self {
        Self {
            live: dictionary.clone(),
            initial: dictionary,
            saved: SavedParameters::new(),
            restore: Vec::new(),
            handler: None,
            changes: Vec::new(),
        }
    }

    /// Gives the objects the values that the device starts with: only those for
    /// communication, or all.
    pub(crate) fn reset(&mut self, node: Option<NodeId>, all: bool) {
        for subindex in core::mem::take(&mut self.restore) {
            let group = group(subindex);
            self.saved.retain(|(index, _), _| !group.contains(index));
        }
        for (index, subindex, entry) in self.live.entries_mut() {
            if !all && !(0x1000..=0x1FFF).contains(&index) {
                continue;
            }
            if let Some(saved) = self.saved.get(&(index, subindex)) {
                entry.value.clone_from(saved);
            } else if let Some(initial) = self.initial.get(index, subindex) {
                entry.value = initial.resolved(node);
            }
        }
    }

    pub(crate) fn number(&self, index: u16, subindex: u8) -> Option<u32> {
        self.live.value(index, subindex)
    }

    /// Changes a value from inside the device, where read-only doesn't matter.
    pub(crate) fn set(
        &mut self,
        index: u16,
        subindex: u8,
        value: &impl Data,
    ) -> Result<(), CanOpenError> {
        let entry = self.live.get_mut(index, subindex);
        let entry = entry.ok_or(CanOpenError::NoSuchObject { index, subindex })?;
        let data = value.to_data();
        if entry.data_type.size().is_some_and(|s| s != data.len()) {
            return Err(CanOpenError::WrongType { index, subindex });
        }
        let changed = entry.value != data;
        entry.value = data;
        self.changes.push(Change::Written {
            object: (index, subindex),
            remote: false,
            changed,
        });
        Ok(())
    }

    /// Stores a value that came over the bus and was checked.
    pub(crate) fn accept(
        &mut self,
        index: u16,
        subindex: u8,
        data: &[u8],
    ) -> Result<(), AbortCode> {
        if let Some(handler) = &mut self.handler {
            handler.write(index, subindex, data)?;
        }
        let entry = self.live.get_mut(index, subindex);
        let entry = entry.ok_or(AbortCode::NO_OBJECT)?;
        let changed = entry.value != data;
        if changed {
            entry.value.clear();
            entry.value.extend(data);
        }
        self.changes.push(Change::Written {
            object: (index, subindex),
            remote: true,
            changed,
        });
        Ok(())
    }

    fn save(&mut self, subindex: u8) {
        let group = group(subindex);
        for (index, sub, entry) in self.live.entries_mut() {
            // Not what the device itself reports, nor these two commands.
            let state = matches!(index, 0x1003 | 0x1010 | 0x1011);
            if group.contains(&index) && entry.access.can_write() && !state {
                self.saved.insert((index, sub), entry.value.clone());
            }
        }
        self.restore.retain(|r| *r != subindex);
        self.changes.push(Change::Saved);
    }

    /// The rules for the objects that configure communication.
    fn check_communication(&self, index: u16, subindex: u8, data: &[u8]) -> Result<(), AbortCode> {
        let new = u32::from_data(data).unwrap_or(0);
        let old = self.number(index, subindex).unwrap_or(0);
        let is_identifier = match index {
            0x1005 | 0x1012 | 0x1014 => true,
            0x1200..=0x12FF => matches!(subindex, 1 | 2),
            0x1400..=0x15FF | 0x1800..=0x19FF => subindex == 1,
            _ => false,
        };
        if is_identifier {
            let valid = |cob: u32| match index {
                0x1005 | 0x1012 => true, // that bit has another meaning
                _ => cob & COB_INVALID == 0,
            };
            if valid(new) && is_restricted(from_cob(new)) {
                return Err(AbortCode::INVALID_VALUE);
            }
            let movable = matches!(index, 0x1005 | 0x1012);
            if !movable && valid(new) && valid(old) && from_cob(new) != from_cob(old) {
                return Err(AbortCode::INVALID_VALUE);
            }
        }
        match (index, subindex) {
            (0x1003, 0) if new != 0 => Err(AbortCode::INVALID_VALUE),
            (0x1016, 1..) => self.check_consumer(subindex, new),
            (0x1019, 0) if self.number(0x1006, 0).unwrap_or(0) != 0 => Err(AbortCode::DEVICE_STATE),
            (0x1019, 0) if new == 1 || new > 240 => Err(AbortCode::INVALID_VALUE),
            (0x1400..=0x15FF | 0x1800..=0x19FF, 2) if (241..=251).contains(&new) => {
                Err(AbortCode::INVALID_VALUE)
            }
            (0x1600..=0x17FF | 0x1A00..=0x1BFF, _) => self.check_mapping(index, subindex, new),
            _ => Ok(()),
        }
    }

    /// Every node can only be watched once.
    fn check_consumer(&self, subindex: u8, new: u32) -> Result<(), AbortCode> {
        let node = |raw: u32| raw >> 16 & 0x7F;
        let active = |raw: u32| node(raw) != 0 && raw & 0xFFFF != 0;
        let object = self.live.object(0x1016).ok_or(AbortCode::NO_OBJECT)?;
        let mut others = object
            .entries
            .iter()
            .filter(|(s, _)| !matches!(**s, 0) && **s != subindex);
        let taken = others.any(|(_, entry)| {
            let raw = u32::from_data(&entry.value).unwrap_or(0);
            active(raw) && node(raw) == node(new)
        });
        if active(new) && taken {
            return Err(AbortCode::INCOMPATIBLE_PARAMETER);
        }
        Ok(())
    }

    fn check_mapping(&self, index: u16, subindex: u8, new: u32) -> Result<(), AbortCode> {
        let transmit = index >= 0x1A00;
        // The PDO has to be off, and for its entries the mapping too.
        let cob = self.number(index - 0x200, 1).unwrap_or(COB_INVALID);
        if cob & COB_INVALID == 0 {
            return Err(AbortCode::UNSUPPORTED_ACCESS);
        }
        if subindex > 0 {
            if self.number(index, 0).unwrap_or(0) != 0 {
                return Err(AbortCode::UNSUPPORTED_ACCESS);
            }
            return pdo::check_mapped(&self.live, Mapping::from_raw(new), transmit);
        }
        if matches!(new, 254 | 255) {
            return Ok(()); // a multiplexed PDO, which has no mapping
        }
        let mut bits = 0;
        for sub in 1..=u8::try_from(new).map_err(|_| AbortCode::INVALID_VALUE)? {
            let raw = self.number(index, sub).ok_or(AbortCode::VALUE_TOO_HIGH)?;
            let mapping = Mapping::from_raw(raw);
            pdo::check_mapped(&self.live, mapping, transmit)?;
            bits += u32::from(mapping.bits);
        }
        if bits > 64 {
            return Err(AbortCode::PDO_LENGTH);
        }
        Ok(())
    }
}

impl Target for Objects {
    fn read(&mut self, index: u16, subindex: u8) -> Result<Vec<u8>, AbortCode> {
        let object = self.live.object(index);
        // The type and structure of an object, which nearly nobody reads.
        if let (Some(object), 0xFF) = (object, subindex) {
            if !object.entries.contains_key(&0xFF) && object.kind.has_subindices() {
                let data_type = object.entries.get(&1).map_or(0, |e| e.data_type.index());
                let code = match object.kind {
                    ObjectKind::Array => 8,
                    _ => 9,
                };
                return Ok((u32::from(data_type) << 8 | code).to_data());
            }
        }
        let entry = self.live.entry(index, subindex)?;
        if !entry.access.can_read() {
            return Err(AbortCode::WRITE_ONLY);
        }
        if index == 0x1003 && u32::from(subindex) > self.number(0x1003, 0).unwrap_or(0) {
            return Err(AbortCode::NO_DATA);
        }
        let own = self.handler.as_mut().and_then(|h| h.read(index, subindex));
        own.unwrap_or_else(|| Ok(entry.value.clone()))
    }

    fn can_write(&mut self, index: u16, subindex: u8) -> Result<Option<usize>, AbortCode> {
        let entry = self.live.entry(index, subindex)?;
        if !entry.access.can_write() {
            return Err(AbortCode::READ_ONLY);
        }
        Ok(entry.data_type.size())
    }

    fn write(&mut self, index: u16, subindex: u8, data: &[u8]) -> Result<(), AbortCode> {
        self.can_write(index, subindex)?;
        self.live.entry(index, subindex)?.check(data)?;
        if let (0x1010 | 0x1011, 1..) = (index, subindex) {
            let signature = u32::from_data(data);
            if index == 0x1010 && signature == Some(SAVE) {
                self.save(subindex);
            } else if index == 0x1011 && signature == Some(LOAD) {
                self.restore.push(subindex);
            } else {
                return Err(AbortCode::CANNOT_STORE);
            }
            return Ok(());
        }
        if (0x1000..=0x1FFF).contains(&index) {
            self.check_communication(index, subindex, data)?;
        }
        self.accept(index, subindex, data)
    }
}
