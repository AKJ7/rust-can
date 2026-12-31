//! [`Ddop`]: what an implement consists of.

use alloc::string::String;
use alloc::vec::Vec;
use core::fmt;

use super::{long, word};
use crate::Name;

/// The object that means none.
const NONE: u16 = 0xFFFF;
/// From this version of the task controller on, texts are UTF-8, and there are longer labels.
const VERSION_WITH_UTF8: u8 = 4;

/// A device descriptor object pool: the parts of an implement, and the values that each part has.
///
/// ```
/// use canbus_j1939::Name;
/// use canbus_j1939::isobus::{Ddop, Device, DeviceElement, ElementType, ProcessData};
///
/// let mut pool = Ddop::new(Device::new("Sprayer", *b"SPR0001", Name::from_raw(1)));
/// pool.elements.push(DeviceElement::new(1, ElementType::Device, "Sprayer", 0, 0));
/// let mut rate = ProcessData::new(2, 1, "Rate");
/// rate.settable = true;
/// pool.process_data.push(rate);
/// pool.elements[0].objects.push(2);
/// let bytes = pool.encode(3)?;
/// assert_eq!(Ddop::decode(&bytes)?, pool);
/// # Ok::<(), canbus_j1939::isobus::DdopError>(())
/// ```
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct Ddop {
    /// The implement. Its object has the number 0.
    pub device: Device,
    /// Its parts.
    pub elements: Vec<DeviceElement>,
    /// Values that change.
    pub process_data: Vec<ProcessData>,
    /// Values that don't.
    pub properties: Vec<Property>,
    /// How to show values.
    pub units: Vec<Unit>,
}

/// An implement (DVC).
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Device {
    /// What it is called.
    pub designator: String,
    /// The version of its software.
    pub software_version: String,
    /// Its NAME.
    pub name: Name,
    /// Its serial number.
    pub serial_number: String,
    /// Tells this pool from others of the implement. Change it with every change of the pool.
    pub structure_label: [u8; 7],
    /// The language and units: two letters and five bytes, as in a language command.
    pub localization_label: [u8; 7],
    /// More of the structure label, at most 32 bytes. Only for task controllers of version 4.
    pub extended_label: Vec<u8>,
}

/// What a part of an implement is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum ElementType {
    /// The implement itself.
    Device,
    /// Something it does, or a sensor.
    Function,
    /// A tank or hopper.
    Bin,
    /// A section, such as of a boom.
    Section,
    /// A part of a section, such as a nozzle.
    Unit,
    /// Where it is attached.
    Connector,
    /// A reference for positions.
    NavigationReference,
    /// Something newer.
    Other(u8),
}

impl ElementType {
    const fn from_byte(byte: u8) -> Self {
        match byte {
            1 => Self::Device,
            2 => Self::Function,
            3 => Self::Bin,
            4 => Self::Section,
            5 => Self::Unit,
            6 => Self::Connector,
            7 => Self::NavigationReference,
            other => Self::Other(other),
        }
    }

    const fn to_byte(self) -> u8 {
        match self {
            Self::Device => 1,
            Self::Function => 2,
            Self::Bin => 3,
            Self::Section => 4,
            Self::Unit => 5,
            Self::Connector => 6,
            Self::NavigationReference => 7,
            Self::Other(byte) => byte,
        }
    }
}

/// A part of an implement (DET).
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct DeviceElement {
    /// The number of the object.
    pub id: u16,
    /// What it is.
    pub kind: ElementType,
    /// What it is called.
    pub designator: String,
    /// The number of the part, at most 4095. Messages with values have it.
    pub number: u16,
    /// The object that it is a part of: another element, or 0 for the device.
    pub parent: u16,
    /// Its process data and properties.
    pub objects: Vec<u16>,
}

/// When a value can be sent (of [`ProcessData`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum Trigger {
    /// At a time interval.
    Time = 0x01,
    /// At a distance interval.
    Distance = 0x02,
    /// When it crosses a limit.
    Threshold = 0x04,
    /// When it has changed by some amount.
    Change = 0x08,
    /// As a total at the end of a task.
    Total = 0x10,
}

/// A value of a part that changes (DPD).
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct ProcessData {
    /// The number of the object.
    pub id: u16,
    /// What it is: a number of ISO's data dictionary.
    pub ddi: u16,
    /// Whether the task controller asks for it if nothing else is configured.
    pub is_default: bool,
    /// Whether the task controller can set it.
    pub settable: bool,
    /// Whether it is a control source, which others can follow.
    pub control_source: bool,
    /// When it can be sent: the bits of [`Trigger`].
    pub triggers: u8,
    /// What it is called.
    pub designator: String,
    /// The [`Unit`] to show it with.
    pub unit: Option<u16>,
}

/// A value of a part that doesn't change (DPT).
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Property {
    /// The number of the object.
    pub id: u16,
    /// What it is: a number of ISO's data dictionary.
    pub ddi: u16,
    /// The value.
    pub value: i32,
    /// What it is called.
    pub designator: String,
    /// The [`Unit`] to show it with.
    pub unit: Option<u16>,
}

/// How to show a value (DVP): `(value + offset) * scale`.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct Unit {
    /// The number of the object.
    pub id: u16,
    /// What to add first.
    pub offset: i32,
    /// What to multiply with then.
    pub scale: f32,
    /// How many digits to show after the point.
    pub decimals: u8,
    /// What to write behind it.
    pub designator: String,
}

/// What is wrong with a pool.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum DdopError {
    /// An object at this position is cut off, or of an unknown kind.
    InvalidObject {
        /// In bytes from the start.
        position: usize,
    },
    /// The pool doesn't have exactly one device.
    NoSingleDevice,
    /// Two objects have the same number.
    DuplicateObject(u16),
    /// An object names one that isn't there.
    MissingObject {
        /// Which one names it.
        in_object: u16,
        /// The missing one.
        id: u16,
    },
    /// A text or label of this object is too long, or has letters that version 3 doesn't know.
    InvalidText(u16),
    /// The number of a part is above 4095.
    InvalidElementNumber(u16),
}

impl fmt::Display for DdopError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidObject { position } => write!(f, "invalid object at byte {position}"),
            Self::NoSingleDevice => f.write_str("the pool must have one device"),
            Self::DuplicateObject(id) => write!(f, "two objects have the number {id}"),
            Self::MissingObject { in_object, id } => {
                write!(f, "object {in_object} names object {id}, which is missing")
            }
            Self::InvalidText(id) => write!(f, "a text of object {id} can't be encoded"),
            Self::InvalidElementNumber(number) => {
                write!(f, "element number {number} is above 4095")
            }
        }
    }
}

impl core::error::Error for DdopError {}

impl Device {
    /// An implement with English texts and metric units.
    pub fn new(designator: impl Into<String>, structure_label: [u8; 7], name: Name) -> Self {
        Self {
            designator: designator.into(),
            software_version: String::new(),
            name,
            serial_number: String::new(),
            structure_label,
            // A point, 24 hours, days first, metric, and the last byte is reserved.
            localization_label: [b'e', b'n', 0x40, 0x00, 0x00, 0x00, 0xFF],
            extended_label: Vec::new(),
        }
    }
}

impl DeviceElement {
    /// A part without values.
    pub fn new(
        id: u16,
        kind: ElementType,
        designator: impl Into<String>,
        number: u16,
        parent: u16,
    ) -> Self {
        Self {
            id,
            kind,
            designator: designator.into(),
            number,
            parent,
            objects: Vec::new(),
        }
    }
}

impl ProcessData {
    /// One that can't be set, and is sent only when asked for.
    pub fn new(id: u16, ddi: u16, designator: impl Into<String>) -> Self {
        Self {
            id,
            ddi,
            is_default: false,
            settable: false,
            control_source: false,
            triggers: 0,
            designator: designator.into(),
            unit: None,
        }
    }

    /// With one more way to be sent.
    #[must_use]
    pub const fn with_trigger(mut self, trigger: Trigger) -> Self {
        self.triggers |= trigger as u8;
        self
    }
}

impl Property {
    /// A value without unit.
    pub fn new(id: u16, ddi: u16, value: i32, designator: impl Into<String>) -> Self {
        Self {
            id,
            ddi,
            value,
            designator: designator.into(),
            unit: None,
        }
    }
}

impl Unit {
    /// Without offset.
    pub fn new(id: u16, scale: f32, decimals: u8, designator: impl Into<String>) -> Self {
        Self {
            id,
            offset: 0,
            scale,
            decimals,
            designator: designator.into(),
        }
    }
}

impl Ddop {
    /// Without parts.
    pub const fn new(device: Device) -> Self {
        Self {
            device,
            elements: Vec::new(),
            process_data: Vec::new(),
            properties: Vec::new(),
            units: Vec::new(),
        }
    }

    /// Reads the binary form, as it goes over the bus.
    ///
    /// # Errors
    ///
    /// [`DdopError::InvalidObject`] or [`DdopError::NoSingleDevice`]. That objects name each other
    /// correctly isn't checked, see [`Ddop::check`].
    pub fn decode(data: &[u8]) -> Result<Self, DdopError> {
        let mut device = None;
        let (mut elements, mut process_data) = (Vec::new(), Vec::new());
        let (mut properties, mut units) = (Vec::new(), Vec::new());
        let mut reader = Reader { data, at: 0 };
        while reader.at < data.len() {
            let position = reader.at;
            let invalid = DdopError::InvalidObject { position };
            let read = reader.take(3).and_then(|tag| {
                match tag {
                    b"DVC" if device.is_some() => return Some(false),
                    b"DVC" => device = Some(reader.device()?),
                    b"DET" => elements.push(reader.element()?),
                    b"DPD" => process_data.push(reader.process_data()?),
                    b"DPT" => properties.push(reader.property()?),
                    b"DVP" => units.push(reader.unit()?),
                    _ => return None,
                }
                Some(true)
            });
            match read {
                Some(true) => {}
                Some(false) => return Err(DdopError::NoSingleDevice),
                None => return Err(invalid),
            }
        }
        Ok(Self {
            device: device.ok_or(DdopError::NoSingleDevice)?,
            elements,
            process_data,
            properties,
            units,
        })
    }

    /// Checks that every object has its own number, and names only those that are there.
    ///
    /// # Errors
    ///
    /// The first thing that is wrong.
    pub fn check(&self) -> Result<(), DdopError> {
        let ids = |ids: &mut dyn Iterator<Item = u16>| ids.collect::<Vec<_>>();
        let elements = ids(&mut self.elements.iter().map(|e| e.id));
        let values = ids(&mut (self.process_data.iter().map(|d| d.id))
            .chain(self.properties.iter().map(|p| p.id)));
        let units = ids(&mut self.units.iter().map(|u| u.id));
        let mut all = [&[0][..], &elements, &values, &units].concat();
        all.sort_unstable();
        if let Some(pair) = all.windows(2).find(|pair| pair[0] == pair[1]) {
            return Err(DdopError::DuplicateObject(pair[0]));
        }
        let missing = |in_object, id| Err(DdopError::MissingObject { in_object, id });
        for element in &self.elements {
            if element.number > 0xFFF {
                return Err(DdopError::InvalidElementNumber(element.number));
            }
            if element.parent != 0 && !elements.contains(&element.parent) {
                return missing(element.id, element.parent);
            }
            if let Some(&id) = element.objects.iter().find(|id| !values.contains(id)) {
                return missing(element.id, id);
            }
        }
        let used = (self.process_data.iter().map(|d| (d.id, d.unit)))
            .chain(self.properties.iter().map(|p| (p.id, p.unit)));
        for (id, unit) in used {
            if let Some(unit) = unit.filter(|unit| !units.contains(unit)) {
                return missing(id, unit);
            }
        }
        Ok(())
    }

    /// The binary form, for a task controller of this version: 3 or 4 for most, which
    /// [`TcEvent::Connected`](super::TcEvent::Connected) says.
    ///
    /// # Errors
    ///
    /// What [`Ddop::check`] finds, and [`DdopError::InvalidText`].
    pub fn encode(&self, version: u8) -> Result<Vec<u8>, DdopError> {
        self.check()?;
        let mut writer = Writer {
            data: Vec::new(),
            version,
        };
        let device = &self.device;
        writer.start(*b"DVC", 0);
        writer.text(0, &device.designator)?;
        writer.text(0, &device.software_version)?;
        writer.data.extend(device.name.as_raw().to_le_bytes());
        writer.text(0, &device.serial_number)?;
        writer.data.extend(device.structure_label);
        writer.data.extend(device.localization_label);
        if version >= VERSION_WITH_UTF8 {
            let len = u8::try_from(device.extended_label.len()).ok();
            let len = len.filter(|&len| len <= 32);
            writer.data.push(len.ok_or(DdopError::InvalidText(0))?);
            writer.data.extend(&device.extended_label);
        }
        for element in &self.elements {
            writer.start(*b"DET", element.id);
            writer.data.push(element.kind.to_byte());
            writer.text(element.id, &element.designator)?;
            writer.word(element.number);
            writer.word(element.parent);
            // There are fewer than 65536 numbers, and more than once is useless.
            writer.word(u16::try_from(element.objects.len()).unwrap_or(u16::MAX));
            let objects = element.objects.iter().take(u16::MAX.into());
            objects.for_each(|&id| writer.word(id));
        }
        for data in &self.process_data {
            writer.start(*b"DPD", data.id);
            writer.word(data.ddi);
            let properties = [data.is_default, data.settable, data.control_source];
            let bits = properties.iter().rev();
            let properties = bits.fold(0, |all, &bit| all << 1 | u8::from(bit));
            writer.data.extend([properties, data.triggers]);
            writer.text(data.id, &data.designator)?;
            writer.word(data.unit.unwrap_or(NONE));
        }
        for property in &self.properties {
            writer.start(*b"DPT", property.id);
            writer.word(property.ddi);
            writer.data.extend(property.value.to_le_bytes());
            writer.text(property.id, &property.designator)?;
            writer.word(property.unit.unwrap_or(NONE));
        }
        for unit in &self.units {
            writer.start(*b"DVP", unit.id);
            writer.data.extend(unit.offset.to_le_bytes());
            writer.data.extend(unit.scale.to_le_bytes());
            writer.data.push(unit.decimals);
            writer.text(unit.id, &unit.designator)?;
        }
        Ok(writer.data)
    }

    /// The process data with this number of a part.
    pub fn find(&self, element: u16, ddi: u16) -> Option<&ProcessData> {
        let elements = self.elements.iter().filter(|e| e.number == element);
        let mut ids = elements.flat_map(|e| &e.objects);
        ids.find_map(|id| {
            let mut data = self.process_data.iter();
            data.find(|data| data.id == *id && data.ddi == ddi)
        })
    }
}

struct Writer {
    data: Vec<u8>,
    version: u8,
}

impl Writer {
    fn start(&mut self, tag: [u8; 3], id: u16) {
        self.data.extend(tag);
        self.word(id);
    }

    fn word(&mut self, word: u16) {
        self.data.extend(word.to_le_bytes());
    }

    fn text(&mut self, id: u16, text: &str) -> Result<(), DdopError> {
        let bytes: Option<Vec<u8>> = if self.version >= VERSION_WITH_UTF8 {
            Some(text.as_bytes().to_vec())
        } else {
            text.chars().map(|c| u8::try_from(c).ok()).collect()
        };
        let invalid = DdopError::InvalidText(id);
        let bytes = bytes.ok_or_else(|| invalid.clone())?;
        self.data
            .push(u8::try_from(bytes.len()).map_err(|_| invalid)?);
        self.data.extend(bytes);
        Ok(())
    }
}

/// Of an object, if it names one.
fn some_id(id: u16) -> Option<u16> {
    (id != NONE).then_some(id)
}

struct Reader<'a> {
    data: &'a [u8],
    at: usize,
}

impl<'a> Reader<'a> {
    fn take(&mut self, len: usize) -> Option<&'a [u8]> {
        let bytes = self.data.get(self.at..)?.get(..len)?;
        self.at += len;
        Some(bytes)
    }

    fn byte(&mut self) -> Option<u8> {
        self.take(1).map(|b| b[0])
    }

    fn word(&mut self) -> Option<u16> {
        word(self.take(2)?, 0)
    }

    fn long(&mut self) -> Option<u32> {
        long(self.take(4)?, 0)
    }

    fn signed(&mut self) -> Option<i32> {
        self.long()
            .map(|number| i32::from_le_bytes(number.to_le_bytes()))
    }

    /// UTF-8, or what older versions have.
    fn text(&mut self) -> Option<String> {
        let len = self.byte()?;
        let bytes = self.take(len.into())?;
        Some(match core::str::from_utf8(bytes) {
            Ok(text) => text.into(),
            Err(_) => bytes.iter().map(|&b| char::from(b)).collect(),
        })
    }

    fn device(&mut self) -> Option<Device> {
        self.take(2)?; // always 0
        let mut device = Device {
            designator: self.text()?,
            software_version: self.text()?,
            name: Name::from_raw(u64::from_le_bytes(*self.take(8)?.first_chunk()?)),
            serial_number: self.text()?,
            structure_label: *self.take(7)?.first_chunk()?,
            localization_label: *self.take(7)?.first_chunk()?,
            extended_label: Vec::new(),
        };
        // Only version 4 has a longer label, and the pool doesn't say its version. So it is there
        // if another object, or the end, comes right after it.
        let start = self.at;
        let label = self.byte().and_then(|len| self.take(len.into()));
        let rest = &self.data[self.at..];
        let is_next = rest.is_empty() || TAGS.iter().any(|tag| rest.starts_with(*tag));
        match label {
            Some(label) if is_next => device.extended_label = label.to_vec(),
            _ => self.at = start,
        }
        Some(device)
    }

    fn element(&mut self) -> Option<DeviceElement> {
        let mut element = DeviceElement {
            id: self.word()?,
            kind: ElementType::from_byte(self.byte()?),
            designator: self.text()?,
            number: self.word()?,
            parent: self.word()?,
            objects: Vec::new(),
        };
        for _ in 0..self.word()? {
            element.objects.push(self.word()?);
        }
        Some(element)
    }

    fn process_data(&mut self) -> Option<ProcessData> {
        let (id, ddi, properties) = (self.word()?, self.word()?, self.byte()?);
        Some(ProcessData {
            id,
            ddi,
            is_default: properties & 1 != 0,
            settable: properties & 2 != 0,
            control_source: properties & 4 != 0,
            triggers: self.byte()?,
            designator: self.text()?,
            unit: some_id(self.word()?),
        })
    }

    fn property(&mut self) -> Option<Property> {
        Some(Property {
            id: self.word()?,
            ddi: self.word()?,
            value: self.signed()?,
            designator: self.text()?,
            unit: some_id(self.word()?),
        })
    }

    fn unit(&mut self) -> Option<Unit> {
        Some(Unit {
            id: self.word()?,
            offset: self.signed()?,
            scale: f32::from_bits(self.long()?),
            decimals: self.byte()?,
            designator: self.text()?,
        })
    }
}

const TAGS: [&[u8; 3]; 4] = [b"DET", b"DPD", b"DPT", b"DVP"];
