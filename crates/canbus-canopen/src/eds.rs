//! [`Eds`]: object dictionaries as files.

use alloc::borrow::Cow;
use alloc::collections::BTreeMap;
use alloc::string::{String, ToString as _};
use alloc::vec::Vec;
use core::fmt::{self, Write as _};

use crate::lss::{bitrate_index, lss_bitrate};
use crate::{Access, Data, DataType, Entry, NodeId, Object, ObjectDictionary, ObjectKind};

/// An electronic data sheet (EDS), which describes a type of device, or a device
/// configuration file (DCF), which has the settings of one device.
///
/// Each object has one value: the default from an EDS, or the configured value from a DCF.
/// Objects of which a file only says that they exist, by `CompactPDO`, are missing.
///
/// ```no_run
/// use canbus_canopen::{Eds, NodeId};
///
/// let eds = Eds::from_bytes(&std::fs::read("drive.eds")?)?;
/// println!("{} by {}", eds.device.product_name, eds.device.vendor_name);
/// for (index, object) in eds.objects.objects() {
///     println!("{index:04X} {}", object.name);
/// }
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Eds {
    /// What the file says about itself, such as `Description` and `CreatedBy`, by the names
    /// in the file.
    pub file: Vec<(String, String)>,
    /// The type of device.
    pub device: DeviceInfo,
    /// The device's settings that aren't objects. Only in a DCF.
    pub commissioning: Option<Commissioning>,
    /// The objects.
    pub objects: ObjectDictionary,
}

/// The type of device that an [`Eds`] is for.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
#[allow(missing_docs)] // as in Identity, and the names say it
pub struct DeviceInfo {
    pub vendor_name: String,
    pub vendor: u32,
    pub product_name: String,
    pub product: u32,
    pub revision: u32,
    pub order_code: String,
    /// The bitrates that it supports.
    pub bitrates: Vec<u32>,
    /// The smallest object that can be in a PDO, in bits.
    pub granularity: u8,
    /// Whether it can be an LSS slave.
    pub lss_supported: bool,
}

/// The settings of a device in a DCF that aren't objects.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Commissioning {
    /// Its node-ID.
    pub node_id: Option<NodeId>,
    /// Its name.
    pub node_name: String,
    /// The bitrate.
    pub bitrate: Option<u32>,
    /// The network's number.
    pub network_number: Option<u32>,
    /// The network's name.
    pub network_name: String,
    /// The serial number, for LSS.
    pub serial: Option<u32>,
}

/// Why a file is not an [`Eds`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct EdsError {
    /// The section with the mistake.
    pub section: String,
    /// What is wrong.
    pub message: String,
}

impl fmt::Display for EdsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "[{}]: {}", self.section, self.message)
    }
}

impl core::error::Error for EdsError {}

/// A section's values. The names of sections and keys are in lower case, which doesn't matter
/// in these files.
type Section = BTreeMap<String, String>;
type Sections = BTreeMap<String, Section>;

impl Eds {
    /// Reads an EDS or DCF.
    ///
    /// # Errors
    ///
    /// [`EdsError`] if a line or value makes no sense, or there are no objects.
    pub fn parse(text: &str) -> Result<Self, EdsError> {
        let (sections, file) = read_sections(text)?;
        let mut objects = ObjectDictionary::new();
        for (name, section) in &sections {
            let Some(index) = hex_index(name) else {
                continue;
            };
            let error = |message| EdsError {
                section: name.clone(),
                message,
            };
            if let Some(object) = read_object(index, section, &sections).map_err(error)? {
                objects.insert(index, object);
            }
        }
        if objects.objects().next().is_none() {
            return Err(EdsError {
                section: "MandatoryObjects".into(),
                message: "there are no objects".into(),
            });
        }
        let empty = Section::new();
        let device = sections.get("deviceinfo").unwrap_or(&empty);
        // Files differ in how they spell it; the standard has one m.
        let commissioning = sections.get("devicecomissioning");
        let commissioning = commissioning.or_else(|| sections.get("devicecommissioning"));
        Ok(Self {
            file,
            device: read_device(device),
            commissioning: commissioning.map(read_commissioning),
            objects,
        })
    }

    /// Reads a file's content, which is UTF-8 or, as from many older programs, Latin-1.
    ///
    /// # Errors
    ///
    /// Those of [`Eds::parse`].
    pub fn from_bytes(data: &[u8]) -> Result<Self, EdsError> {
        let text = match core::str::from_utf8(data) {
            Ok(text) => Cow::Borrowed(text.trim_start_matches('\u{FEFF}')),
            Err(_) => Cow::Owned(data.iter().map(|&b| char::from(b)).collect()),
        };
        Self::parse(&text)
    }

    /// The text of an EDS.
    pub fn to_eds(&self) -> String {
        let mut out = String::new();
        // Writing to a string never fails.
        let _ = self.write(&mut out, false);
        out
    }

    /// The text of a DCF.
    pub fn to_dcf(&self) -> String {
        let mut out = String::new();
        let _ = self.write(&mut out, true);
        out
    }

    fn write(&self, out: &mut String, dcf: bool) -> fmt::Result {
        writeln!(out, "[FileInfo]")?;
        for (key, value) in &self.file {
            writeln!(out, "{key}={value}")?;
        }
        self.write_device(out)?;
        if let Some(settings) = self.commissioning.as_ref().filter(|_| dcf) {
            writeln!(out, "\n[DeviceComissioning]")?;
            if let Some(node) = settings.node_id {
                writeln!(out, "NodeID={node}")?;
            }
            writeln!(out, "NodeName={}", settings.node_name)?;
            if let Some(bitrate) = settings.bitrate {
                writeln!(out, "Baudrate={}", bitrate / 1000)?;
            }
            if let Some(number) = settings.network_number {
                writeln!(out, "NetNumber={number}")?;
            }
            writeln!(out, "NetworkName={}", settings.network_name)?;
            if let Some(serial) = settings.serial {
                writeln!(out, "LSS_SerialNumber={serial}")?;
            }
        }
        writeln!(out, "\n[DummyUsage]")?;
        for index in 1..=7 {
            writeln!(out, "Dummy{index:04}=1")?;
        }
        let is_mandatory = |index| matches!(index, 0x1000 | 0x1001 | 0x1018);
        let is_manufacturer = |index| (0x2000..=0x5FFF).contains(&index);
        let groups: [(&str, &dyn Fn(u16) -> bool); 3] = [
            ("MandatoryObjects", &is_mandatory),
            ("OptionalObjects", &|i| {
                !is_mandatory(i) && !is_manufacturer(i)
            }),
            ("ManufacturerObjects", &is_manufacturer),
        ];
        for (name, belongs) in groups {
            let objects: Vec<_> = self
                .objects
                .objects()
                .filter(|(i, _)| belongs(*i))
                .collect();
            writeln!(out, "\n[{name}]\nSupportedObjects={}", objects.len())?;
            for (number, (index, _)) in (1..).zip(&objects) {
                writeln!(out, "{number}=0x{index:04X}")?;
            }
            for (index, object) in objects {
                write_object(out, index, object, dcf)?;
            }
        }
        Ok(())
    }

    fn write_device(&self, out: &mut String) -> fmt::Result {
        let device = &self.device;
        let count = |base: u16| {
            let objects = self.objects.objects();
            objects
                .filter(|(i, _)| (base..base + 0x200).contains(i))
                .count()
        };
        writeln!(out, "\n[DeviceInfo]")?;
        writeln!(out, "VendorName={}", device.vendor_name)?;
        writeln!(out, "VendorNumber=0x{:08X}", device.vendor)?;
        writeln!(out, "ProductName={}", device.product_name)?;
        writeln!(out, "ProductNumber=0x{:08X}", device.product)?;
        writeln!(out, "RevisionNumber=0x{:08X}", device.revision)?;
        writeln!(out, "OrderCode={}", device.order_code)?;
        for index in (0..=8).rev() {
            if let Some(bitrate) = lss_bitrate(index) {
                let supported = u8::from(device.bitrates.contains(&bitrate));
                writeln!(out, "BaudRate_{}={supported}", bitrate / 1000)?;
            }
        }
        writeln!(out, "SimpleBootUpMaster=0\nSimpleBootUpSlave=1")?;
        writeln!(out, "Granularity={}", device.granularity)?;
        writeln!(out, "DynamicChannelsSupported=0\nGroupMessaging=0")?;
        writeln!(out, "NrOfRXPDO={}", count(0x1400))?;
        writeln!(out, "NrOfTXPDO={}", count(0x1800))?;
        writeln!(out, "LSS_Supported={}", u8::from(device.lss_supported))
    }
}

// Reading

/// The sections, and the file's information in its order and spelling.
fn read_sections(text: &str) -> Result<(Sections, Vec<(String, String)>), EdsError> {
    let mut sections = Sections::new();
    let mut file = Vec::new();
    let mut name = String::new();
    for line in text.lines().map(str::trim) {
        if line.is_empty() || line.starts_with(';') {
            continue;
        }
        if let Some(header) = line.strip_prefix('[') {
            let header = header.split(']').next().unwrap_or_default();
            name = header.trim().to_ascii_lowercase();
            sections.entry(name.clone()).or_default();
        } else if let (Some((key, value)), false) = (line.split_once('='), name.is_empty()) {
            let (key, value) = (key.trim(), value.trim());
            if name == "fileinfo" {
                file.push((key.to_string(), value.to_string()));
            }
            let section = sections.entry(name.clone()).or_default();
            section.insert(key.to_ascii_lowercase(), value.to_string());
        } else {
            return Err(EdsError {
                section: name,
                message: alloc::format!("`{line}` is not a key and a value"),
            });
        }
    }
    Ok((sections, file))
}

/// The index in the name of an object's section.
fn hex_index(name: &str) -> Option<u16> {
    let is_hex = name.len() == 4 && name.bytes().all(|b| b.is_ascii_hexdigit());
    is_hex.then(|| u16::from_str_radix(name, 16).ok())?
}

/// A value that isn't empty.
fn text<'a>(section: &'a Section, key: &str) -> Option<&'a str> {
    section
        .get(key)
        .map(String::as_str)
        .filter(|v| !v.is_empty())
}

fn number(section: &Section, key: &str) -> Option<u32> {
    text(section, key).and_then(|v| u32::try_from(parse_number(v)?).ok())
}

/// Some files have comments after numbers and keywords.
fn without_comment(text: &str) -> &str {
    text.split(';').next().unwrap_or_default().trim()
}

/// Decimal, hexadecimal with `0x`, or octal with a leading 0.
fn parse_number(text: &str) -> Option<i128> {
    let text = without_comment(text);
    let (negative, digits) = match text.strip_prefix('-') {
        Some(rest) => (true, rest),
        None => (false, text),
    };
    let hex = digits
        .strip_prefix("0x")
        .or_else(|| digits.strip_prefix("0X"));
    let octal = digits.strip_prefix('0').filter(|d| !d.is_empty());
    let number = match (hex, octal) {
        (Some(hex), _) => u64::from_str_radix(hex, 16).ok()?,
        // Some files have decimal numbers with leading zeros.
        (_, Some(octal)) => u64::from_str_radix(octal, 8)
            .or_else(|_| digits.parse())
            .ok()?,
        _ => digits.parse().ok()?,
    };
    let number = i128::from(number);
    Some(if negative { -number } else { number })
}

fn read_object(
    index: u16,
    section: &Section,
    sections: &Sections,
) -> Result<Option<Object>, String> {
    let kind = match text(section, "objecttype").map(parse_number) {
        None | Some(Some(7)) => ObjectKind::Variable,
        Some(Some(2)) => ObjectKind::Domain,
        Some(Some(8)) => ObjectKind::Array,
        Some(Some(9)) => ObjectKind::Record,
        // Data types, and placeholders.
        Some(Some(0 | 5 | 6)) => return Ok(None),
        Some(_) => return Err("the ObjectType is unknown".into()),
    };
    let name = text(section, "parametername").unwrap_or_default();
    let mut entries = BTreeMap::new();
    if !kind.has_subindices() {
        entries.insert(0, read_entry(section, kind)?);
    } else if let Some(count) = number(section, "compactsubobj").filter(|n| *n > 0) {
        let count = u8::try_from(count).map_err(|_| "CompactSubObj is above 255")?;
        let highest = Entry::new(
            "Highest sub-index supported",
            DataType::Unsigned8,
            Access::ReadOnly,
            &count,
        );
        entries.insert(0, highest);
        let extra = |suffix| sections.get(&alloc::format!("{index:04x}{suffix}"));
        let (names, values) = (extra("name"), extra("value"));
        for sub in 1..=count {
            let key = sub.to_string();
            let mut entry = read_entry(section, ObjectKind::Variable)?;
            let own_name = names.and_then(|n| text(n, &key));
            entry.name = own_name.map_or_else(|| alloc::format!("{name}{sub}"), Into::into);
            if let Some(value) = values.and_then(|v| text(v, &key)) {
                (entry.value, entry.adds_node_id) = parse_value(entry.data_type, value)?;
            }
            entries.insert(sub, entry);
        }
    } else {
        let prefix = alloc::format!("{index:04x}sub");
        // `0` comes right after `/`, and only names with the prefix follow.
        let subsections = sections.range(prefix.clone()..);
        for (name, section) in subsections.take_while(|(name, _)| name.starts_with(&prefix)) {
            let sub = u8::from_str_radix(&name[prefix.len()..], 16);
            let sub = sub.map_err(|_| alloc::format!("[{name}] has no valid sub-index"))?;
            let entry = read_entry(section, ObjectKind::Variable);
            let entry = entry.map_err(|e| alloc::format!("sub-index {sub:X}: {e}"))?;
            entries.insert(sub, entry);
        }
    }
    Ok(Some(Object {
        name: name.into(),
        kind,
        entries,
    }))
}

fn read_entry(section: &Section, kind: ObjectKind) -> Result<Entry, String> {
    let data_type = match (number(section, "datatype"), kind) {
        (Some(index), _) => {
            DataType::from_index(u16::try_from(index).map_err(|_| "the DataType is unknown")?)
        }
        (None, ObjectKind::Domain) => DataType::Domain,
        (None, _) => return Err("there is no DataType".into()),
    };
    let access = text(section, "accesstype").unwrap_or("rw");
    let access = match without_comment(access).to_ascii_lowercase().as_str() {
        "ro" => Access::ReadOnly,
        "wo" => Access::WriteOnly,
        "rw" => Access::ReadWrite,
        "rwr" => Access::ReadWriteRead,
        "rww" => Access::ReadWriteWrite,
        "const" => Access::Const,
        other => return Err(alloc::format!("the AccessType `{other}` is unknown")),
    };
    let value = text(section, "parametervalue").or_else(|| text(section, "defaultvalue"));
    let (value, adds_node_id) = match value {
        Some(value) => parse_value(data_type, value)?,
        None => (alloc::vec![0; data_type.size().unwrap_or(0)], false),
    };
    let limit = |key| {
        let limit = text(section, key).map(|v| parse_value(data_type, v));
        limit.transpose().map(|v| v.map(|(value, _)| value))
    };
    Ok(Entry {
        name: text(section, "parametername").unwrap_or_default().into(),
        data_type,
        access,
        pdo_mappable: number(section, "pdomapping") == Some(1),
        value,
        adds_node_id,
        low_limit: limit("lowlimit")?,
        high_limit: limit("highlimit")?,
    })
}

/// A value, and whether the node-ID has to be added.
fn parse_value(data_type: DataType, text: &str) -> Result<(Vec<u8>, bool), String> {
    let invalid = || alloc::format!("`{text}` is not a value of type {data_type:?}");
    let bytes = || {
        // Pairs of digits, with or without spaces.
        let digits: String = text.chars().filter(|c| !c.is_whitespace()).collect();
        if digits.len() % 2 != 0 || !digits.is_ascii() {
            return None;
        }
        let pairs = (0..digits.len()).step_by(2).map(|i| &digits[i..i + 2]);
        let bytes = pairs.map(|pair| u8::from_str_radix(pair, 16).ok());
        bytes.collect::<Option<Vec<_>>>()
    };
    let value = match (data_type, data_type.size()) {
        (DataType::VisibleString, _) => text.as_bytes().to_vec(),
        (DataType::UnicodeString, _) => {
            bytes().unwrap_or_else(|| text.encode_utf16().flat_map(u16::to_le_bytes).collect())
        }
        (DataType::OctetString | DataType::Domain, _) => {
            bytes().unwrap_or_else(|| text.as_bytes().to_vec())
        }
        (DataType::TimeOfDay | DataType::TimeDifference, _) => {
            let bytes = bytes().filter(|b| b.len() == 6);
            match parse_number(text) {
                Some(0) => alloc::vec![0; 6],
                _ => bytes.ok_or_else(invalid)?,
            }
        }
        (DataType::Real32, _) if !text.starts_with("0x") => {
            text.parse::<f32>().map_err(|_| invalid())?.to_data()
        }
        (DataType::Real64, _) if !text.starts_with("0x") => {
            text.parse::<f64>().map_err(|_| invalid())?.to_data()
        }
        (_, size) => {
            let (number, adds_node_id) = parse_sum(text).ok_or_else(invalid)?;
            // Types that aren't known get the usual size.
            let size = size.unwrap_or(4);
            let bits = u32::try_from(size * 8).unwrap_or(64);
            // Negative numbers are also written as they are stored, in hexadecimal.
            if number >= 1 << bits || number < -(1 << (bits - 1)) {
                return Err(invalid());
            }
            return Ok((number.to_le_bytes()[..size].to_vec(), adds_node_id));
        }
    };
    Ok((value, false))
}

/// A number, or `$NODEID` and a number in any order.
fn parse_sum(text: &str) -> Option<(i128, bool)> {
    let (mut sum, mut adds_node_id) = (0, false);
    for part in without_comment(text).split('+').map(str::trim) {
        if part.eq_ignore_ascii_case("$NODEID") {
            adds_node_id = true;
        } else {
            sum += parse_number(part)?;
        }
    }
    Some((sum, adds_node_id))
}

fn read_device(section: &Section) -> DeviceInfo {
    let string = |key| text(section, key).unwrap_or_default().to_string();
    let value = |key: &str| number(section, key).unwrap_or(0);
    let supported = |bitrate: &u32| value(&alloc::format!("baudrate_{}", bitrate / 1000)) == 1;
    let bitrates = (0..=8).rev().filter_map(lss_bitrate);
    DeviceInfo {
        vendor_name: string("vendorname"),
        vendor: value("vendornumber"),
        product_name: string("productname"),
        product: value("productnumber"),
        revision: value("revisionnumber"),
        order_code: string("ordercode"),
        bitrates: bitrates.filter(supported).collect(),
        granularity: u8::try_from(value("granularity")).unwrap_or(0),
        lss_supported: value("lss_supported") == 1,
    }
}

fn read_commissioning(section: &Section) -> Commissioning {
    let string = |key| text(section, key).unwrap_or_default().to_string();
    let node_id = number(section, "nodeid").and_then(|n| u8::try_from(n).ok());
    let bitrate = number(section, "baudrate").and_then(|b| b.checked_mul(1000));
    Commissioning {
        node_id: node_id.and_then(|n| NodeId::new(n).ok()),
        node_name: string("nodename"),
        bitrate: bitrate.filter(|b| bitrate_index(*b).is_some()),
        network_number: number(section, "netnumber"),
        network_name: string("networkname"),
        serial: number(section, "lss_serialnumber"),
    }
}

// Writing

fn write_object(out: &mut String, index: u16, object: &Object, dcf: bool) -> fmt::Result {
    writeln!(out, "\n[{index:04X}]\nParameterName={}", object.name)?;
    let kind = match object.kind {
        ObjectKind::Domain => 2,
        ObjectKind::Variable => 7,
        ObjectKind::Array => 8,
        ObjectKind::Record => 9,
    };
    writeln!(out, "ObjectType=0x{kind}")?;
    if !object.kind.has_subindices() {
        return object
            .entries
            .get(&0)
            .map_or(Ok(()), |entry| write_entry(out, entry, dcf));
    }
    writeln!(out, "SubNumber={}", object.entries.len())?;
    for (sub, entry) in &object.entries {
        writeln!(
            out,
            "\n[{index:04X}sub{sub:X}]\nParameterName={}",
            entry.name
        )?;
        writeln!(out, "ObjectType=0x7")?;
        write_entry(out, entry, dcf)?;
    }
    Ok(())
}

fn write_entry(out: &mut String, entry: &Entry, dcf: bool) -> fmt::Result {
    let access = match entry.access {
        Access::ReadOnly => "ro",
        Access::WriteOnly => "wo",
        Access::ReadWrite => "rw",
        Access::ReadWriteRead => "rwr",
        Access::ReadWriteWrite => "rww",
        Access::Const => "const",
    };
    writeln!(out, "DataType=0x{:04X}", entry.data_type.index())?;
    writeln!(out, "AccessType={access}")?;
    let node_id = if entry.adds_node_id { "$NODEID+" } else { "" };
    let value = format_value(entry.data_type, &entry.value);
    writeln!(out, "DefaultValue={node_id}{value}")?;
    if dcf {
        writeln!(out, "ParameterValue={node_id}{value}")?;
    }
    writeln!(out, "PDOMapping={}", u8::from(entry.pdo_mappable))?;
    for (key, limit) in [
        ("LowLimit", &entry.low_limit),
        ("HighLimit", &entry.high_limit),
    ] {
        if let Some(limit) = limit {
            writeln!(out, "{key}={}", format_value(entry.data_type, limit))?;
        }
    }
    Ok(())
}

fn format_value(data_type: DataType, value: &[u8]) -> String {
    let hex = || {
        value.iter().fold(String::new(), |mut out, byte| {
            let _ = write!(out, "{byte:02X}");
            out
        })
    };
    let number = match data_type {
        DataType::VisibleString => return String::from_utf8_lossy(value).into_owned(),
        DataType::Real32 => f32::from_data(value).map(|v| v.to_string()),
        DataType::Real64 => f64::from_data(value).map(|v| v.to_string()),
        DataType::OctetString
        | DataType::UnicodeString
        | DataType::Domain
        | DataType::TimeOfDay
        | DataType::TimeDifference => None,
        _ if data_type.is_signed() => i64::from_data(value).map(|v| v.to_string()),
        _ => u64::from_data(value).map(|v| alloc::format!("0x{v:X}")),
    };
    number.unwrap_or_else(hex)
}
