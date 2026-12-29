//! EDS and DCF files.

mod sim;

use canbus_canopen::{
    Access, Commissioning, DataType, DeviceInfo, Eds, Entry, Identity, Node, NodeConfig,
    ObjectDictionary, ObjectKind,
};
use proptest::prelude::*;
use sim::{dictionary, id};

const DRIVE: &str = r"
[FileInfo]
FileName=drive.eds
Description=A drive
CreatedBy=Somebody

[DeviceInfo]
VendorName=Example
VendorNumber=0x1234
ProductName=Drive
ProductNumber=5
RevisionNumber=0x10002
BaudRate_10=0
BaudRate_125=1
BaudRate_1000=1
Granularity=8
LSS_Supported=1

[Comments]
Lines=1
Line1=Nothing to say

[MandatoryObjects]
SupportedObjects=3
1=0x1000
2=0x1001
3=0x1018

[1000]
ParameterName=Device type
ObjectType=0x7
DataType=0x0007
AccessType=ro
DefaultValue=0x20192
PDOMapping=0

[1001]
ParameterName=Error register
; without an ObjectType, it is a variable
DataType=0x0005
AccessType=RO
DefaultValue=

[1018]
ParameterName=Identity object
ObjectType=0x9
SubNumber=2

[1018sub0]
ParameterName=Highest sub-index supported
ObjectType=0x7
DataType=0x0005
AccessType=ro
DefaultValue=1

[1018sub1]
ParameterName=Vendor-ID
ObjectType=0x7
DataType=0x0007
AccessType=ro
DefaultValue=0x1234 ; a comment

[1400]
ParameterName=RPDO
ObjectType=9
[1400sub1]
ParameterName=COB-ID
DataType=7
AccessType=rw
DefaultValue=$NODEID+0x200
[1400SubA]
ParameterName=Other order
DataType=7
AccessType=rw
DefaultValue=0x300 + $nodeid

[2000]
ParameterName=Temperatures
ObjectType=0x8
DataType=0x0003
AccessType=rww
DefaultValue=-5
LowLimit=-100
HighLimit=0x64
PDOMapping=1
CompactSubObj=3
[2000Name]
NrOfEntries=1
2=Motor
[2000Value]
NrOfEntries=1
3=010

[2001]
ParameterName=Ratio
DataType=8
AccessType=rw
DefaultValue=1.5
ParameterValue=2.5

[2002]
ParameterName=Name
DataType=9
AccessType=const
DefaultValue=Drive; type = 1

[2003]
ParameterName=Bytes
DataType=0xA
AccessType=rw
DefaultValue=01 02 FF

[2004]
ParameterName=Program
ObjectType=2
AccessType=wo

[2005]
ParameterName=As stored
DataType=2
AccessType=rw
DefaultValue=0xFF
";

#[test]
fn a_file_is_read_with_all_its_peculiarities() {
    let eds = Eds::parse(DRIVE).unwrap();
    assert_eq!(eds.file[1], ("Description".into(), "A drive".into()));
    assert_eq!(
        eds.device,
        DeviceInfo {
            vendor_name: "Example".into(),
            vendor: 0x1234,
            product_name: "Drive".into(),
            product: 5,
            revision: 0x10002,
            order_code: String::new(),
            bitrates: vec![125_000, 1_000_000],
            granularity: 8,
            lss_supported: true,
        }
    );
    assert_eq!(eds.commissioning, None);
    let objects = &eds.objects;
    assert_eq!(objects.value(0x1000, 0), Some(0x20192_u32));
    assert_eq!(objects.value(0x1001, 0), Some(0_u8));
    assert_eq!(objects.value(0x1018, 1), Some(0x1234_u32));
    for (sub, value) in [(1, 0x200), (0xA, 0x300)] {
        let entry = objects.get(0x1400, sub).unwrap();
        assert!(entry.adds_node_id);
        assert_eq!(objects.value(0x1400, sub), Some(value));
    }

    let temperatures = objects.object(0x2000).unwrap();
    assert_eq!(temperatures.kind, ObjectKind::Array);
    assert_eq!(objects.value(0x2000, 0), Some(3_u8));
    let names: Vec<_> = temperatures
        .entries
        .values()
        .map(|e| e.name.as_str())
        .collect();
    assert_eq!(names[1..], ["Temperatures1", "Motor", "Temperatures3"]);
    let entry = objects.get(0x2000, 1).unwrap();
    assert_eq!(entry.data_type, DataType::Integer16);
    assert_eq!(entry.access, Access::ReadWriteWrite);
    assert!(entry.pdo_mappable);
    assert_eq!(entry.value, (-5_i16).to_le_bytes());
    assert_eq!(entry.low_limit, Some((-100_i16).to_le_bytes().to_vec()));
    assert_eq!(entry.high_limit, Some(vec![100, 0]));
    // Octal.
    assert_eq!(objects.value(0x2000, 3), Some(8_i16));
    assert_eq!(objects.find("Temperatures.Motor"), Some((0x2000, 2)));

    assert_eq!(objects.value(0x2001, 0), Some(2.5_f32));
    let name = objects.value::<String>(0x2002, 0);
    assert_eq!(name.as_deref(), Some("Drive; type = 1"));
    assert_eq!(objects.value(0x2003, 0), Some(vec![1_u8, 2, 0xFF]));
    assert_eq!(objects.object(0x2004).unwrap().kind, ObjectKind::Domain);
    assert_eq!(objects.value(0x2005, 0), Some(-1_i8));

    Node::new(Some(id(5)), eds.objects, NodeConfig::default()).unwrap();
}

#[test]
fn mistakes_are_reported_with_their_place() {
    let error = |old: &str, new: &str| {
        assert!(DRIVE.contains(old));
        let error = Eds::parse(&DRIVE.replacen(old, new, 1)).unwrap_err();
        error.to_string()
    };
    let message = error("DefaultValue=0x20192", "DefaultValue=many");
    assert_eq!(message, "[1000]: `many` is not a value of type Unsigned32");
    let message = error("DefaultValue=0x20192", "DefaultValue=0x100000000");
    assert!(message.contains("0x100000000"), "{message}");
    let message = error("AccessType=ro", "AccessType=maybe");
    assert_eq!(message, "[1000]: the AccessType `maybe` is unknown");
    let message = error("[1018sub1]", "[1018subX]");
    assert!(message.starts_with("[1018]"), "{message}");
    let message = error("Granularity=8", "Granularity");
    assert_eq!(
        message,
        "[deviceinfo]: `Granularity` is not a key and a value"
    );
    assert!(Eds::parse("").is_err());
}

#[test]
fn an_old_file_in_latin_1_and_one_with_a_byte_order_mark_are_read() {
    let mut bytes = DRIVE.replace("A drive", "Ger~t").into_bytes();
    let place = bytes.iter().position(|b| *b == b'~').unwrap();
    bytes[place] = 0xE4;
    let eds = Eds::from_bytes(&bytes).unwrap();
    assert_eq!(eds.file[1].1, "Gerät");
    let windows = format!("\u{FEFF}{}", DRIVE.trim_start().replace('\n', "\r\n"));
    assert_eq!(Eds::from_bytes(windows.as_bytes()), Eds::parse(DRIVE));
}

#[test]
fn a_written_file_reads_the_same() {
    let mut eds = Eds {
        objects: dictionary(),
        ..Eds::parse(DRIVE).unwrap()
    };
    assert_eq!(Eds::parse(&eds.to_eds()), Ok(eds.clone()));
    eds.commissioning = Some(Commissioning {
        node_id: Some(id(17)),
        node_name: "Left drive".into(),
        bitrate: Some(500_000),
        network_number: Some(1),
        network_name: "Machine".into(),
        serial: Some(99),
    });
    assert_eq!(Eds::parse(&eds.to_dcf()), Ok(eds.clone()));
    // Only a DCF has these.
    assert_eq!(Eds::parse(&eds.to_eds()).unwrap().commissioning, None);
}

fn entry() -> impl Strategy<Value = Entry> {
    let types = [
        DataType::Boolean,
        DataType::Integer8,
        DataType::Integer24,
        DataType::Integer32,
        DataType::Integer64,
        DataType::Unsigned8,
        DataType::Unsigned16,
        DataType::Unsigned48,
        DataType::Unsigned64,
        DataType::Real32,
        DataType::Real64,
        DataType::VisibleString,
        DataType::OctetString,
        DataType::UnicodeString,
        DataType::TimeOfDay,
    ];
    let accesses = [
        Access::ReadOnly,
        Access::WriteOnly,
        Access::ReadWrite,
        Access::ReadWriteRead,
        Access::ReadWriteWrite,
        Access::Const,
    ];
    let kind = (
        prop::sample::select(types.to_vec()),
        prop::sample::select(accesses.to_vec()),
    );
    let value = (
        any::<[u8; 8]>(),
        "[A-Za-z0-9]([ -~]{0,20}[A-Za-z0-9])?",
        any::<bool>(),
    );
    (kind, value).prop_map(|((data_type, access), (bytes, text, mappable))| {
        let value = match (data_type, data_type.size()) {
            (DataType::Boolean, _) => vec![bytes[0] & 1],
            (DataType::VisibleString, _) => text.into_bytes(),
            (DataType::Real32, _) => (f32::from(bytes[0]) / 3.0).to_le_bytes().to_vec(),
            (DataType::Real64, _) => (f64::from(bytes[0]) / 3.0).to_le_bytes().to_vec(),
            (_, size) => bytes[..size.unwrap_or(8)].to_vec(),
        };
        let mut entry = Entry::new("Some name", data_type, access, &value);
        entry.pdo_mappable = mappable;
        entry
    })
}

proptest! {
    #[test]
    fn any_dictionary_survives_a_file(
        variables in prop::collection::btree_map(0x2000_u16..0xA000, entry(), 0..10),
        records in prop::collection::btree_map(0x2000_u16..0xA000, prop::collection::vec(entry(), 1..20), 0..5),
    ) {
        let mut objects = ObjectDictionary::device(0, Identity::default());
        for (index, entry) in variables {
            objects.add_entry(index, entry);
        }
        for (index, entries) in records {
            objects.add_record(index, "A record", entries);
        }
        let eds = Eds { objects, ..Eds::default() };
        prop_assert_eq!(Eds::parse(&eds.to_eds()), Ok(eds.clone()));
        prop_assert_eq!(Eds::parse(&eds.to_dcf()), Ok(eds));
    }

    #[test]
    fn garbage_does_no_harm(
        lines in prop::collection::vec("(\\[(1018|2000)(sub[0-9A-F]{1,3})?\\])|((DataType|DefaultValue|ObjectType|CompactSubObj|LowLimit)=[-0-9A-Fx$+é]{0,20})|.{0,20}", 0..40),
        bytes in prop::collection::vec(any::<u8>(), 0..200),
    ) {
        let _ = Eds::parse(&lines.join("\n"));
        let _ = Eds::from_bytes(&bytes);
    }
}
