//! [`ObjectDictionary`]: everything that can be read from and written to a device.

use alloc::collections::BTreeMap;
use alloc::string::String;
use alloc::vec::Vec;

use crate::id::{COB_BIT_30, COB_INVALID};
use crate::{AbortCode, Data, DataType, NodeId};

/// Who may read and write an object over the bus.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Access {
    /// Only reading.
    ReadOnly,
    /// Only writing.
    WriteOnly,
    /// Both.
    ReadWrite,
    /// Both, but in PDOs only reading (`rwr`).
    ReadWriteRead,
    /// Both, but in PDOs only writing (`rww`).
    ReadWriteWrite,
    /// Only reading, and the value never changes.
    Const,
}

impl Access {
    pub(crate) fn can_read(self) -> bool {
        self != Self::WriteOnly
    }

    pub(crate) fn can_write(self) -> bool {
        !matches!(self, Self::ReadOnly | Self::Const)
    }
}

/// How an object is structured.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ObjectKind {
    /// One large block of data.
    Domain,
    /// One value.
    Variable,
    /// Several values of the same type.
    Array,
    /// Several values.
    Record,
}

impl ObjectKind {
    pub(crate) fn has_subindices(self) -> bool {
        matches!(self, Self::Array | Self::Record)
    }
}

/// One value of an object.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Entry {
    /// Its name.
    pub name: String,
    /// Its type.
    pub data_type: DataType,
    /// Who may read and write it.
    pub access: Access,
    /// Whether it can be in a PDO.
    pub pdo_mappable: bool,
    /// The value when the device starts.
    pub value: Vec<u8>,
    /// Whether the node-ID is added to that, as for most identifiers.
    pub adds_node_id: bool,
    /// The lowest value allowed.
    pub low_limit: Option<Vec<u8>>,
    /// The highest value allowed.
    pub high_limit: Option<Vec<u8>>,
}

impl Entry {
    /// An entry that can't be in a PDO and has no limits.
    pub fn new(
        name: impl Into<String>,
        data_type: DataType,
        access: Access,
        value: &impl Data,
    ) -> Self {
        Self {
            name: name.into(),
            data_type,
            access,
            pdo_mappable: false,
            value: value.to_data(),
            adds_node_id: false,
            low_limit: None,
            high_limit: None,
        }
    }

    /// That can be in a PDO.
    #[must_use]
    pub fn mappable(mut self) -> Self {
        self.pdo_mappable = true;
        self
    }

    /// With the lowest and highest values allowed.
    #[must_use]
    pub fn with_limits<T: Data>(mut self, low: &T, high: &T) -> Self {
        self.low_limit = Some(low.to_data());
        self.high_limit = Some(high.to_data());
        self
    }

    /// With the node-ID added to the value.
    #[must_use]
    pub fn plus_node_id(mut self) -> Self {
        self.adds_node_id = true;
        self
    }

    /// Checks the length and the limits.
    pub(crate) fn check(&self, data: &[u8]) -> Result<(), AbortCode> {
        if let Some(size) = self.data_type.size() {
            if data.len() > size {
                return Err(AbortCode::TOO_LONG);
            }
            if data.len() < size {
                return Err(AbortCode::TOO_SHORT);
            }
        }
        let compare = |limit: &Option<Vec<u8>>| self.data_type.compare(data, limit.as_ref()?);
        if compare(&self.high_limit).is_some_and(core::cmp::Ordering::is_gt) {
            return Err(AbortCode::VALUE_TOO_HIGH);
        }
        if compare(&self.low_limit).is_some_and(core::cmp::Ordering::is_lt) {
            return Err(AbortCode::VALUE_TOO_LOW);
        }
        Ok(())
    }

    /// The value for a node with this ID.
    pub(crate) fn resolved(&self, node: Option<NodeId>) -> Vec<u8> {
        let (Some(node), true) = (node, self.adds_node_id) else {
            return self.value.clone();
        };
        let mut data = u64::from_data(&self.value).unwrap_or(0);
        data = data.wrapping_add(node.as_raw().into());
        let mut data = data.to_data();
        data.truncate(self.value.len());
        data
    }
}

/// An object: one or more entries under an index.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Object {
    /// Its name.
    pub name: String,
    /// How it is structured.
    pub kind: ObjectKind,
    /// The entries by sub-index. Variables and domains only have 0. Of the others, 0 is
    /// the highest sub-index.
    pub entries: BTreeMap<u8, Entry>,
}

/// Which device this is, as in object 1018.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Identity {
    /// The manufacturer, as CiA assigned it.
    pub vendor: u32,
    /// The product.
    pub product: u32,
    /// Its revision.
    pub revision: u32,
    /// The serial number.
    pub serial: u32,
}

/// The objects of a device. For a [`Node`](crate::Node), it has the values it starts with.
///
/// Get one from [`ObjectDictionary::device`], or from a file with [`Eds`](crate::Eds).
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct ObjectDictionary {
    objects: BTreeMap<u16, Object>,
}

impl ObjectDictionary {
    /// Without objects.
    pub fn new() -> Self {
        Self::default()
    }

    /// With the objects of CiA 301 that a device usually has, but without PDOs; see
    /// [`ObjectDictionary::add_receive_pdo`] and [`ObjectDictionary::add_transmit_pdo`].
    /// Nothing is sent periodically until the objects for that are written.
    pub fn device(device_type: u32, identity: Identity) -> Self {
        use Access::{Const, ReadOnly, ReadWrite};
        use DataType::{Unsigned8, Unsigned16, Unsigned32};

        let mut this = Self::new();
        this.add_variable(0x1000, "Device type", Unsigned32, ReadOnly, &device_type);
        this.add_variable(0x1001, "Error register", Unsigned8, ReadOnly, &0_u8);
        let errors = (1..=8).map(|_| Entry::new("Error", Unsigned32, ReadOnly, &0_u32));
        this.add_array(0x1003, "Pre-defined error field", errors);
        if let Some(count) = this.get_mut(0x1003, 0) {
            // How many there were; writing 0 clears them.
            count.value = [0].to_vec();
            count.access = ReadWrite;
        }
        this.add_variable(0x1005, "COB-ID SYNC", Unsigned32, ReadWrite, &0x80_u32);
        let name = "Communication cycle period";
        this.add_variable(0x1006, name, Unsigned32, ReadWrite, &0_u32);
        this.add_variable(0x100C, "Guard time", Unsigned16, ReadWrite, &0_u16);
        this.add_variable(0x100D, "Life time factor", Unsigned8, ReadWrite, &0_u8);
        for (index, name) in [(0x1010, "Store parameters"), (0x1011, "Restore parameters")] {
            let entry = |name| Entry::new(name, Unsigned32, ReadWrite, &1_u32);
            let names = ["All", "Communication", "Application", "Manufacturer"];
            this.add_array(index, name, names.map(entry));
        }
        let time = 0x100 | COB_INVALID;
        this.add_variable(0x1012, "COB-ID TIME", Unsigned32, ReadWrite, &time);
        let emergency = Entry::new("COB-ID EMCY", Unsigned32, ReadWrite, &0x80_u32);
        this.add_entry(0x1014, emergency.plus_node_id());
        this.add_variable(0x1015, "Inhibit time EMCY", Unsigned16, ReadWrite, &0_u16);
        let consumers = (1..=8).map(|_| Entry::new("Consumer", Unsigned32, ReadWrite, &0_u32));
        this.add_array(0x1016, "Consumer heartbeat time", consumers);
        let name = "Producer heartbeat time";
        this.add_variable(0x1017, name, Unsigned16, ReadWrite, &0_u16);
        let identity = [
            ("Vendor-ID", identity.vendor),
            ("Product code", identity.product),
            ("Revision number", identity.revision),
            ("Serial number", identity.serial),
        ];
        let identity = identity.map(|(name, value)| Entry::new(name, Unsigned32, ReadOnly, &value));
        this.add_record(0x1018, "Identity object", identity);
        let name = "Synchronous counter overflow value";
        this.add_variable(0x1019, name, Unsigned8, ReadWrite, &0_u8);
        let behaviour = Entry::new("Communication error", Unsigned8, ReadWrite, &0_u8);
        this.add_array(0x1029, "Error behaviour", [behaviour]);
        let sdo = |name, base: u32| Entry::new(name, Unsigned32, Const, &base).plus_node_id();
        let channel = [
            sdo("COB-ID client to server", 0x600),
            sdo("COB-ID server to client", 0x580),
        ];
        this.add_record(0x1200, "SDO server parameter", channel);
        this
    }

    /// Adds an object, or replaces it.
    pub fn insert(&mut self, index: u16, object: Object) {
        self.objects.insert(index, object);
    }

    /// Removes an object.
    pub fn remove(&mut self, index: u16) -> Option<Object> {
        self.objects.remove(&index)
    }

    /// Adds a variable.
    pub fn add_variable(
        &mut self,
        index: u16,
        name: &str,
        data_type: DataType,
        access: Access,
        value: &impl Data,
    ) {
        self.add_entry(index, Entry::new(name, data_type, access, value));
    }

    /// Adds a variable with all of an entry's settings, for example to have it in PDOs.
    pub fn add_entry(&mut self, index: u16, entry: Entry) {
        let kind = if entry.data_type == DataType::Domain {
            ObjectKind::Domain
        } else {
            ObjectKind::Variable
        };
        let object = Object {
            name: entry.name.clone(),
            kind,
            entries: [(0, entry)].into(),
        };
        self.insert(index, object);
    }

    /// Adds an array, with sub-indices from 1.
    pub fn add_array(&mut self, index: u16, name: &str, entries: impl IntoIterator<Item = Entry>) {
        self.add_structure(index, name, ObjectKind::Array, entries);
    }

    /// Adds a record, with sub-indices from 1.
    pub fn add_record(&mut self, index: u16, name: &str, entries: impl IntoIterator<Item = Entry>) {
        self.add_structure(index, name, ObjectKind::Record, entries);
    }

    fn add_structure(
        &mut self,
        index: u16,
        name: &str,
        kind: ObjectKind,
        entries: impl IntoIterator<Item = Entry>,
    ) {
        let mut entries: BTreeMap<u8, Entry> = (1..=254).zip(entries).collect();
        let highest = entries.keys().last().copied().unwrap_or(0);
        let name_of_0 = "Highest sub-index supported";
        let count = Entry::new(name_of_0, DataType::Unsigned8, Access::Const, &highest);
        entries.insert(0, count);
        let object = Object {
            name: name.into(),
            kind,
            entries,
        };
        self.insert(index, object);
    }

    /// Adds the objects of a receive PDO, 1–512, with up to 8 mapped objects. The first four
    /// have the usual identifiers, `200`, `300`, `400` and `500` plus the node-ID; others
    /// are off until they get one. See [`ObjectDictionary::map_pdo`].
    pub fn add_receive_pdo(&mut self, number: u16) {
        self.add_pdo(0x1400, 0x200, number);
    }

    /// Adds the objects of a transmit PDO, as [`ObjectDictionary::add_receive_pdo`] does.
    /// The usual identifiers are `180`, `280`, `380` and `480` plus the node-ID.
    pub fn add_transmit_pdo(&mut self, number: u16) {
        self.add_pdo(0x1800, 0x180, number);
    }

    fn add_pdo(&mut self, base: u16, first_id: u32, number: u16) {
        use Access::ReadWrite;
        use DataType::{Unsigned8, Unsigned16, Unsigned32};

        let offset = number.clamp(1, 512) - 1;
        let transmit = base == 0x1800;
        let id = if offset < 4 {
            let id = first_id + 0x100 * u32::from(offset);
            // Remote frames aren't recommended any more.
            let id = if transmit { id | COB_BIT_30 } else { id };
            Entry::new("COB-ID", Unsigned32, ReadWrite, &id).plus_node_id()
        } else {
            Entry::new("COB-ID", Unsigned32, ReadWrite, &COB_INVALID)
        };
        let settings = [
            id,
            Entry::new("Transmission type", Unsigned8, ReadWrite, &254_u8),
            Entry::new("Inhibit time", Unsigned16, ReadWrite, &0_u16),
            Entry::new("Reserved", Unsigned8, ReadWrite, &0_u8),
            Entry::new("Event timer", Unsigned16, ReadWrite, &0_u16),
            Entry::new("SYNC start value", Unsigned8, ReadWrite, &0_u8),
        ];
        // Only transmit PDOs have the last.
        let count = if transmit { 6 } else { 5 };
        let name = if transmit { "TPDO" } else { "RPDO" };
        let parameter = alloc::format!("{name} communication parameter");
        self.add_record(base + offset, &parameter, settings.into_iter().take(count));
        if let Some(object) = self.objects.get_mut(&(base + offset)) {
            object.entries.remove(&4);
        }
        let mapping = (1..=8).map(|_| Entry::new("Mapped object", Unsigned32, ReadWrite, &0_u32));
        let index = base + 0x200 + offset;
        self.add_record(index, &alloc::format!("{name} mapping parameter"), mapping);
        if let Some(count) = self.get_mut(index, 0) {
            count.value = [0].to_vec();
            count.access = ReadWrite;
        }
    }

    /// Puts objects into a PDO that was added, by the index of its communication parameter,
    /// `1400` and up or `1800` and up. Sub-indices that don't exist are ignored.
    #[allow(clippy::cast_possible_truncation)] // there are at most 254 entries
    pub fn map_pdo(&mut self, index: u16, mapping: &[crate::Mapping]) {
        let index = index + 0x200;
        for (sub, mapped) in (1..=254).zip(mapping) {
            if let Some(entry) = self.get_mut(index, sub) {
                entry.value = mapped.as_raw().to_data();
            }
        }
        if let Some(count) = self.get_mut(index, 0) {
            count.value = [mapping.len() as u8].to_vec();
        }
    }

    /// An object.
    pub fn object(&self, index: u16) -> Option<&Object> {
        self.objects.get(&index)
    }

    /// The objects by index.
    pub fn objects(&self) -> impl Iterator<Item = (u16, &Object)> {
        self.objects.iter().map(|(&index, object)| (index, object))
    }

    /// An entry.
    pub fn get(&self, index: u16, subindex: u8) -> Option<&Entry> {
        self.objects.get(&index)?.entries.get(&subindex)
    }

    /// An entry, to change it.
    pub fn get_mut(&mut self, index: u16, subindex: u8) -> Option<&mut Entry> {
        self.objects.get_mut(&index)?.entries.get_mut(&subindex)
    }

    /// Finds an entry by its name: the object's, or for arrays and records the object's and
    /// the entry's, with a dot between.
    pub fn find(&self, name: &str) -> Option<(u16, u8)> {
        let (object_name, entry_name) = match name.split_once('.') {
            Some((object, entry)) => (object, Some(entry)),
            None => (name, None),
        };
        self.objects().find_map(|(index, object)| {
            if object.name == name {
                return Some((index, 0));
            }
            let mut entries = object.entries.iter();
            let found = entries.find(|(_, entry)| Some(entry.name.as_str()) == entry_name);
            (object.name == object_name).then_some((index, *found?.0))
        })
    }

    /// A value.
    pub fn value<T: Data>(&self, index: u16, subindex: u8) -> Option<T> {
        T::from_data(&self.get(index, subindex)?.value)
    }

    /// An entry, or why there is none.
    pub(crate) fn entry(&self, index: u16, subindex: u8) -> Result<&Entry, AbortCode> {
        let object = self.objects.get(&index).ok_or(AbortCode::NO_OBJECT)?;
        object.entries.get(&subindex).ok_or(AbortCode::NO_SUBINDEX)
    }

    pub(crate) fn entries_mut(&mut self) -> impl Iterator<Item = (u16, u8, &mut Entry)> {
        self.objects.iter_mut().flat_map(|(&index, object)| {
            let entries = object.entries.iter_mut();
            entries.map(move |(&sub, entry)| (index, sub, entry))
        })
    }
}
