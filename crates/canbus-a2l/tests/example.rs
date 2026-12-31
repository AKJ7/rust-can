//! Reading files, and values in an image of the memory.

use canbus_a2l::{A2l, A2lError, AxisKind, Cdfx, Image, Kind, Memory, Value, Values};
use proptest::prelude::*;

const TEXT: &str = include_str!("data/example.a2l");
const CDFX: &str = include_str!("data/example.cdfx");

fn numbers(values: &[Value]) -> Vec<f64> {
    values.iter().map(|value| value.as_f64().unwrap()).collect()
}

fn image() -> Image {
    Image::new([(0x1000, vec![0; 0x1000])])
}

fn put(image: &mut Image, address: u32, data: &[u8]) {
    image.write(address, 0, data).unwrap();
}

#[test]
fn what_a_file_says() {
    let a2l = A2l::parse(TEXT).unwrap();
    assert_eq!((a2l.project(), a2l.module()), ("Example", "Engine"));
    assert_eq!(a2l.big_endian(), Some(false));
    assert_eq!(a2l.epk(), Some(("V1.0", Some(0x1F00))));
    let speed = a2l.measurement("Speed").unwrap();
    assert_eq!(speed.address, Some(0x1000));
    assert_eq!((speed.unit.as_str(), speed.size()), ("rpm", 2));
    assert_eq!(speed.limits, (0.0, 16000.0));
    assert_eq!(speed.events, [1, 0]);
    assert_eq!(speed.value(&[0x10, 0x27], false).unwrap(), 2500.0.into());
    let matrix = a2l.measurement("Matrix").unwrap();
    assert_eq!((&matrix.shape[..], matrix.size()), (&[2, 3][..], 6));
    let map = a2l.characteristic("Map").unwrap();
    assert_eq!(map.kind, Kind::Map);
    assert_eq!(map.axes[0].kind, AxisKind::Standard);
    assert_eq!(map.axes[1].kind, AxisKind::Shared("LoadAxis".to_owned()));
    assert!(matches!(a2l.measurement("Map"), Err(A2lError::Unknown(_))));
}

#[test]
fn the_rest_is_read_after_a_mistake() {
    let a2l = A2l::parse(TEXT).unwrap();
    let problems: Vec<String> = a2l.problems().iter().map(ToString::to_string).collect();
    let all = problems.join("\n");
    for (name, why) in [
        ("Cube", "kind"),
        ("Strange", "UFOO"),
        ("Pointers", "pointers"),
    ] {
        let found = problems.iter().find(|text| text.contains(name));
        assert!(found.is_some_and(|text| text.contains(why)), "{all}");
    }
    assert_eq!(problems.len(), 3, "{all}");
    let mut image = image();
    let cube = a2l.read_from(&mut image, "Cube");
    assert!(matches!(cube, Err(A2lError::Unsupported(_))), "{cube:?}");
    // Up to where it was cut off
    let half = A2l::parse(&TEXT[..TEXT.find(" Map ").unwrap()]).unwrap();
    assert!(half.measurement("Speed").is_ok());
    assert!(!half.problems().is_empty());
    assert!(matches!(A2l::parse("hello"), Err(A2lError::Invalid(_))));
}

#[test]
fn reaching_the_control_unit() {
    let a2l = A2l::parse(TEXT).unwrap();
    let xcp = a2l.xcp().unwrap();
    assert_eq!(xcp.timeout.unwrap().as_millis(), 1000);
    assert_eq!(xcp.big_endian, Some(false));
    let cycles = xcp.events.iter().map(|event| event.cycle.as_micros());
    assert!(cycles.eq([10_000, 500]));
    assert_eq!((xcp.can[0].bitrate, xcp.can[0].fd), (Some(500_000), true));
    assert_eq!(xcp.can[0].data_bitrate, Some(2_000_000));
    assert_eq!((&*xcp.udp[0].host, xcp.udp[0].port), ("127.0.0.1", 5555));
    let ccp = a2l.ccp().unwrap();
    assert_eq!((ccp.station, ccp.big_endian), (0x39, Some(true)));
    assert_eq!(ccp.events[0].cycle.as_millis(), 10);
    assert_eq!(ccp.lists, [(0, Some(3))]);
}

#[test]
fn single_values() {
    let a2l = A2l::parse(TEXT).unwrap();
    let mut memory = image();
    a2l.write_to(&mut memory, "Idle", &Values::new([850.25]))
        .unwrap();
    assert_eq!(memory.read(0x1100, 0, 2).unwrap(), 3401_u16.to_le_bytes());
    let idle = a2l.read_from(&mut memory, "Idle").unwrap();
    assert_eq!(idle.values, [Value::Number(850.25)]);
    let high = a2l.write_to(&mut memory, "Idle", &Values::new([9000.0]));
    assert!(matches!(high, Err(A2lError::Value(_))), "{high:?}");

    // Only the bits of its mask
    put(&mut memory, 0x1102, &[0xF1]);
    a2l.write_to(&mut memory, "Mode", &Values::new(["On"]))
        .unwrap();
    assert_eq!(memory.read(0x1102, 0, 1).unwrap(), [0xF5]);
    let mode = a2l.read_from(&mut memory, "Mode").unwrap();
    assert_eq!(mode.values, ["On".into()]);
    assert!(
        a2l.write_to(&mut memory, "Mode", &Values::new(["?"]))
            .is_err()
    );

    a2l.write_to(&mut memory, "Name", &Values::new(["Zürich"]))
        .unwrap();
    assert_eq!(memory.read(0x1110, 0, 8).unwrap(), b"Z\xFCrich\0\0");
    let name = a2l.read_from(&mut memory, "Name").unwrap();
    assert_eq!(name.values, ["Zürich".into()]);

    let speed = a2l.write_to(&mut memory, "Speed", &Values::new([1.0]));
    assert!(matches!(speed, Err(A2lError::Value(_))), "{speed:?}");
}

#[test]
fn maps_with_all_kinds_of_axes() {
    let a2l = A2l::parse(TEXT).unwrap();
    let mut memory = image();
    // Three of four points along x, an empty byte, and then the points, the last one first.
    put(&mut memory, 0x1200, &[3, 0, 200, 0, 100, 0, 50, 0]);
    // Two columns next to each other for each x
    put(&mut memory, 0x1208, &[1, 2, 3, 4, 5, 6]);
    put(&mut memory, 0x1300, &[10, 20]);
    let map = a2l.read_from(&mut memory, "Map").unwrap();
    assert_eq!(numbers(&map.axes[0]), [50.0, 100.0, 200.0]);
    assert_eq!(numbers(&map.axes[1]), [10.0, 20.0]);
    assert_eq!(numbers(&map.values), [0.5, 1.5, 2.5, 1.0, 2.0, 3.0]);

    let new = [9.5, 8.5, 7.5, 6.5, 5.5, 4.5];
    let axes = [
        vec![1.0.into(), 2.0.into(), 3.0.into()],
        map.axes[1].clone(),
    ];
    let values = Values::new(new).with_axes(axes);
    a2l.write_to(&mut memory, "Map", &values).unwrap();
    assert_eq!(a2l.read_from(&mut memory, "Map").unwrap(), values);
    let bytes = memory.read(0x1200, 0, 14).unwrap();
    assert_eq!(
        bytes,
        [3, 0, 3, 0, 2, 0, 1, 0, 19, 13, 17, 11, 15, 9],
        "{bytes:?}"
    );
    let few = a2l.write_to(&mut memory, "Map", &Values::new([1.0]));
    assert!(matches!(few, Err(A2lError::Value(_))), "{few:?}");
    put(&mut memory, 0x1200, &[5]);
    let many = a2l.read_from(&mut memory, "Map");
    assert!(matches!(many, Err(A2lError::Value(_))), "{many:?}");

    let curve = a2l.read_from(&mut memory, "Curve").unwrap();
    assert_eq!(numbers(&curve.axes[0]), [10.0, 14.0, 18.0]);
    assert_eq!(curve.values.len(), 3);
    let points = Values::new([3.0, 4.0]);
    a2l.write_to(&mut memory, "LoadAxis", &points).unwrap();
    assert_eq!(memory.read(0x1300, 0, 2).unwrap(), [3, 4]);
}

#[test]
fn values_from_cdfx() {
    let mut file = Cdfx::parse(CDFX).unwrap();
    let problems = file.problems();
    assert_eq!(problems.len(), 2, "{problems:?}");
    assert!(problems[0].text.contains("which way"), "{problems:?}");
    let idle = file.entry("Idle").unwrap();
    assert_eq!((&*idle.unit, &*idle.state), ("rpm", "checked"));
    let map = file.entry("Map").unwrap().values.clone();
    assert_eq!(numbers(&map.values), [1.0, 3.0, 5.0, 2.0, 4.0, 6.0]);
    let block = numbers(&file.entry("Block").unwrap().values.values);
    assert!(block[..2] == [3.5, 16.0] && block[2].is_nan());

    let a2l = A2l::parse(TEXT).unwrap();
    let mut memory = image();
    put(&mut memory, 0x1200, &[3]);
    for name in ["Idle", "Name", "Map"] {
        let values = &file.entry(name).unwrap().values;
        a2l.write_to(&mut memory, name, values).unwrap();
        let mut written = a2l.read_from(&mut memory, name).unwrap();
        if name == "Map" {
            // This one is by itself.
            written.axes[1].clone_from(&values.axes[1]);
        }
        assert_eq!(&written, values);
    }

    let new = Values::new([6.0, 5.0, 4.0, 3.0, 2.0, 1.0]);
    file.set("Map", &new).unwrap();
    file.set("Idle", &Values::new([1.0])).unwrap();
    file.set("Idle", &Values::new([900.5])).unwrap();
    file.set("Name", &Values::new(["<&>"])).unwrap();
    file.set("Block", &Values::new([1.0, f64::NAN, 3.0]))
        .unwrap();
    assert!(file.set("Block", &Values::new([1.0])).is_err());
    assert!(file.set("Idle", &Values::new(["text"])).is_err());
    let text = file.to_xml();
    assert!(text.contains("<V>6</V><V>3</V></VG>"), "{text}");
    assert!(text.contains("<!-- stays -->"), "{text}");
    let again = Cdfx::parse(text).unwrap();
    assert_eq!(again.entry("Map").unwrap().values.values, new.values);
    assert_eq!(again.entry("Map").unwrap().values.axes, map.axes);
    assert_eq!(
        again.entry("Idle").unwrap().values.values,
        Values::new([900.5]).values
    );
    assert_eq!(again.entry("Name").unwrap().values.values, ["<&>".into()]);
    let block = numbers(&again.entry("Block").unwrap().values.values);
    assert!(block[1].is_nan());
    assert_eq!(block[..1], [1.0]);
    assert_eq!(block[2..], [3.0]);
}

/// Every address has something.
struct Everywhere(u8);

impl Memory for Everywhere {
    fn read(&mut self, address: u32, _: u8, len: usize) -> canbus_a2l::MemoryResult<Vec<u8>> {
        if len > 1 << 20 {
            return Err("that is too much".into());
        }
        let start = usize::try_from(address).unwrap();
        let bytes = (start..start + len).map(|i| (i % 7).to_le_bytes()[0] & self.0);
        Ok(bytes.collect())
    }

    fn write(&mut self, _: u32, _: u8, _: &[u8]) -> canbus_a2l::MemoryResult<()> {
        Ok(())
    }
}

proptest! {
    /// Files with mistakes don't make it panic, and neither does what they describe.
    #[test]
    fn changed_files(
        changes in prop::collection::vec((any::<prop::sample::Index>(), any::<prop::sample::Index>()), 1..6),
        mask: u8,
    ) {
        let mut words: Vec<&str> = TEXT.split(' ').collect();
        for (to, from) in changes {
            let word = words[from.index(words.len())];
            let to = to.index(words.len());
            words[to] = word;
        }
        if let Ok(a2l) = A2l::parse(&words.join(" ")) {
            for name in a2l.characteristics().iter().map(|c| &c.name) {
                if let Ok(values) = a2l.read_from(&mut Everywhere(mask), name) {
                    let _ = a2l.write_to(&mut Everywhere(mask), name, &values);
                }
            }
            for name in a2l.measurements().iter().map(|m| &m.name) {
                let _ = a2l.read_from(&mut Everywhere(mask), name);
            }
        }
    }

    #[test]
    fn nonsense(text in "(/begin |/end |MODULE |CHARACTERISTIC |\"|/\\*|[ -~é\n]){0,40}") {
        let _ = A2l::parse(&text);
        let _ = Cdfx::parse(format!("<MSRSW>{text}</MSRSW>"));
    }

    #[test]
    fn changed_cdfx(at: prop::sample::Index, len in 0..30_usize, new in "[<>/VTG0-9x ]{0,8}") {
        let at = at.index(CDFX.len());
        let text = [&CDFX[..at], &new, &CDFX[(at + len).min(CDFX.len())..]].concat();
        if let Ok(mut file) = Cdfx::parse(text) {
            for entry in file.entries().to_vec() {
                file.set(&entry.name, &entry.values).unwrap();
            }
            prop_assert!(Cdfx::parse(file.to_xml()).is_ok());
        }
    }
}
