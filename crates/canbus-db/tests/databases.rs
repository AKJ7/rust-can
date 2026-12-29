//! What databases do with frames.
#![allow(clippy::float_cmp)] // values that are exact

use std::path::{Path, PathBuf};
use std::time::Duration;

use canbus_core::{DataFrame, FdFrame, Frame, FrameBatch, Id, Message, RemoteFrame, id};
use canbus_db::{
    AttributeValue, Contents, Database, DbError, EncodeOptions, Format, Input, LoadOptions,
    MessageDef, Multiplexer, Raw, Signal, ValueType,
};

fn path(name: &str) -> PathBuf {
    let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data");
    data.join(name)
}

fn open(name: &str) -> Database {
    Database::open(path(name)).unwrap()
}

fn parse(text: &str) -> canbus_db::Result<Database> {
    Database::parse(text, Format::Dbc)
}

fn frame(id: impl Into<Id>, data: &[u8]) -> Frame {
    DataFrame::new(id, data).unwrap().into()
}

fn standard(raw: u16) -> Id {
    id::standard(raw).unwrap()
}

fn extended(raw: u32) -> Id {
    id::extended(raw).unwrap()
}

#[test]
fn all_formats_open() {
    for name in [
        "vehicle.dbc",
        "network.kcd",
        "symbols.sym",
        "system3.arxml",
        "system4.arxml",
    ] {
        let db = open(name);
        assert!(db.messages().count() > 1, "{name}");
        // Signals without a message, and an identifier that two buses have
        let expected = usize::from(["vehicle.dbc", "system4.arxml"].contains(&name));
        assert_eq!(db.warnings().len(), expected, "{name}: {:?}", db.warnings());
    }
    let db = open("busmaster.dbf");
    assert_eq!(db.warnings().len(), 1); // about its parameters
    let error = Database::open("something.txt").unwrap_err();
    assert!(matches!(error, DbError::UnknownFormat(_)), "{error}");
    let error = Database::open(path("missing.dbc")).unwrap_err();
    assert!(matches!(error, DbError::Io(_)), "{error}");
}

#[test]
fn frames_become_values_and_back() {
    let db = open("vehicle.dbc");
    let values = [
        ("EngineSpeed", Input::from(1500.0)),
        ("Torque", Input::from(-20)),
        ("Gear", Input::from("First")),
    ];
    let frame = db.encode("EngineData", &values).unwrap();
    assert_eq!(frame.id(), Some(standard(256)));
    let decoded = db.decode(&frame).unwrap();
    assert_eq!(
        decoded.to_string(),
        "EngineData: EngineSpeed=1500 rpm, Torque=-20 Nm, Temperature=-40 °C, Gear=First, Load=0 %"
    );
    let gear = decoded.get("Gear").unwrap();
    assert_eq!((gear.value(), gear.choice()), (1.0, Some("First")));
    assert_eq!(gear.raw, Raw::Unsigned(1));

    // Signals without a value have that of the file.
    let frame = db.encode::<&str, f64>("EngineData", &[]).unwrap();
    assert_eq!(
        db.decode(&frame).unwrap().get("Torque").unwrap().value(),
        0.0
    );

    let other = db.decode(&self::frame(standard(0x7FF), &[1])).unwrap_err();
    assert!(matches!(other, DbError::NoMessage));
    let remote = RemoteFrame::new(standard(256), 8).unwrap().into();
    assert!(matches!(
        db.decode(&remote).unwrap_err(),
        DbError::NoMessage
    ));
}

#[test]
fn wrong_values_are_errors() {
    let db = open("vehicle.dbc");
    let encode =
        |name: &str, signal: &str, value: Input| db.encode(name, &[(signal, value)]).unwrap_err();
    let is = |error: DbError, text: &str| assert!(error.to_string().contains(text), "{error}");
    is(encode("Nothing", "EngineSpeed", 1.into()), "Nothing");
    is(encode("EngineData", "Nothing", 1.into()), "Nothing");
    is(encode("EngineData", "Gear", "Ninth".into()), "Ninth");
    is(encode("EngineData", "Gear", 6.into()), "Gear");
    is(
        encode("EngineData", "EngineSpeed", 1e6.into()),
        "EngineSpeed",
    );
    is(
        encode("EngineData", "EngineSpeed", f64::NAN.into()),
        "EngineSpeed",
    );
    is(encode("Multiplexed", "ValueA", 1.into()), "ValueA");
    // A value with a name can be outside of the limits.
    db.encode("EngineData", &[("Gear", 7)]).unwrap();

    let options = EncodeOptions::new().with_ignore_limits(true);
    db.encode_with("EngineData", &[("Gear", 6)], options)
        .unwrap();
    // It still has to fit.
    let error = db
        .encode_with("EngineData", &[("Gear", 8)], options)
        .unwrap_err();
    assert!(matches!(error, DbError::OutOfRange { .. }), "{error}");
    let options = EncodeOptions::new().with_ignore_inactive(true);
    db.encode_with("Multiplexed", &[("ValueA", 1)], options)
        .unwrap();
}

#[test]
fn multiplexers_say_which_signals_are_there() {
    let db = open("vehicle.dbc");
    let names = |data: &[u8]| {
        let decoded = db.decode(&frame(standard(513), data)).unwrap();
        let names = decoded.signals.iter().map(|s| s.signal.name.clone());
        names.collect::<Vec<_>>()
    };
    let rest = [0; 7];
    let with = |first: u8| [&[first][..], &rest].concat();
    assert_eq!(names(&with(0x00)), ["Outer", "Shared"]);
    assert_eq!(names(&with(0x21)), ["Outer", "Inner", "Deep", "Shared"]);
    assert_eq!(names(&with(0x61)), ["Outer", "Inner", "Deeper", "Shared"]);
    assert_eq!(names(&with(0x41)), ["Outer", "Inner", "Shared"]);
    assert_eq!(names(&with(0x0F)), ["Outer"]);
    // In a short frame, only some fit.
    assert_eq!(names(&[0x21]), ["Outer", "Inner"]);
    assert_eq!(names(&[]), [""; 0]);

    // The order of the values doesn't matter.
    let values = [("Deep", 9), ("Inner", 2), ("Outer", 1)];
    let frame = db.encode("Nested", &values).unwrap();
    assert_eq!(frame.data(), [0x21, 9, 0, 0, 0, 0, 0, 0]);
}

#[test]
fn a_parameter_group_has_many_identifiers() {
    let db = open("vehicle.dbc");
    let data = [0, 0x00, 0x40, 0, 0, 0, 0, 0];
    let speed = db.signal("VehicleSpeed.WheelSpeed").unwrap();
    for raw in [0x18FE_F1FE, 0x18FE_F100, 0x0CFE_F121] {
        let frame = frame(extended(raw), &data);
        assert_eq!(db.decode(&frame).unwrap().message.name, "VehicleSpeed");
        assert_eq!(speed.decode(&frame).unwrap().value(), 64.0);
    }
    assert!(db.message_for(extended(0x18FE_F2FE)).is_none());
    // Not J1939
    assert!(db.message_for(extended(0x18FF_0000)).is_none());

    // Files that don't say so
    let text =
        "BO_ 2566844926 Speed: 8 Vector__XXX\n SG_ A : 0|8@1+ (1,0) [0|0] \"\" Vector__XXX\n";
    let other = extended(0x18FE_F100);
    assert!(parse(text).unwrap().message_for(other).is_none());
    let options = LoadOptions::new().with_j1939(true);
    let db = options.parse(text, Format::Dbc).unwrap();
    assert!(db.message_for(other).is_some());
}

#[test]
fn containers_have_messages_in_them() {
    let db = open("system4.arxml");
    let bundle = db.message("Bundle").unwrap();
    let status = [("Status", 7.0), ("Count", 300.0)];
    let engine = [("Speed", 100.0)];
    let messages = [("StatusPdu", &status[..]), ("EnginePdu", &engine[..])];
    let data = bundle
        .encode_container(&messages, EncodeOptions::new())
        .unwrap();
    assert_eq!(data[..7], [0x00, 0x0A, 0x0B, 3, 7, 0x01, 0x2C]);
    let frame = bundle.frame(&data).unwrap();
    assert!(matches!(frame, Frame::Fd(_)));
    assert_eq!(frame.data().len(), 20); // zeros fill it up

    let decoded = db.decode(&frame).unwrap();
    let names = decoded
        .contained
        .iter()
        .map(|c| c.message.as_ref().unwrap());
    let names: Vec<&str> = names.map(|m| m.message.name.as_str()).collect();
    assert_eq!(names, ["StatusPdu", "EnginePdu"]);
    let text = decoded.to_string();
    assert!(
        text.starts_with("Bundle [StatusPdu: Status=7, Count=300; EnginePdu: Speed=100 rpm"),
        "{text}"
    );
    let speed = db.signal("Bundle.EnginePdu.Speed").unwrap();
    assert_eq!(speed.decode(&frame).unwrap().value(), 100.0);

    let twice = [("EnginePdu", &engine[..]); 6];
    let error = bundle
        .encode_container(&twice, EncodeOptions::new())
        .unwrap_err();
    assert!(matches!(error, DbError::Unsupported(_)), "{error}");
    assert!(db.encode("Bundle", &engine).is_err());

    // One of which the length says more than there is
    let cut = FdFrame::new(standard(768), &[0, 0x0A, 0x0B, 9, 5, 0, 1]).unwrap();
    let decoded = db.decode(&cut.into()).unwrap();
    let status = decoded.contained[0].message.as_ref().unwrap();
    assert_eq!(status.get("Count").unwrap().value(), 1.0);
}

#[test]
fn batches_give_columns() {
    let db = open("vehicle.dbc");
    let mut batch = FrameBatch::new();
    let mut expected = Vec::new();
    for i in 0..100_u32 {
        let speed = f64::from(i) * 10.0;
        let frame = match i % 4 {
            0 => db.encode("EngineData", &[("EngineSpeed", speed)]).unwrap(),
            1 => frame(standard(256), &[1]), // too short
            2 => RemoteFrame::new(standard(256), 8).unwrap().into(),
            _ => frame(extended(256), &[0; 8]),
        };
        expected.push(if i % 4 == 0 { speed } else { f64::NAN });
        batch.push(&Message::now(frame));
    }
    let speed = db.signal("EngineData.EngineSpeed").unwrap();
    let column = speed.decode_batch(&batch);
    assert_eq!(column.len(), 100);
    for (found, expected) in column.iter().zip(&expected) {
        assert!(found == expected || found.is_nan() && expected.is_nan());
    }
    let samples = speed.samples(&batch);
    expected.retain(|value| !value.is_nan());
    assert_eq!(samples.values, expected);
    assert_eq!(samples.timestamps.len(), 25);
    assert!(matches!(
        db.signal("EngineData.X"),
        Err(DbError::UnknownSignal(_))
    ));
    assert!(matches!(
        db.signal("X.EngineSpeed"),
        Err(DbError::UnknownMessage(_))
    ));
}

#[test]
fn long_signals_keep_all_bits() {
    let db = open("vehicle.dbc");
    let large = db.message("LargeFrame").unwrap();
    let serial: Vec<u8> = (1..=16).collect();
    let values = [
        ("Serial", Input::Raw(Raw::Wide(serial.clone()))),
        ("Long", Input::from(u64::MAX)),
        ("LongSigned", Input::from(i64::MIN)),
    ];
    let options = EncodeOptions::new();
    let data = large.encode_with(&values, options).unwrap();
    let decoded = large.decode(&data);
    let raw = |name| decoded.get(name).unwrap().raw.clone();
    assert_eq!(raw("Serial"), Raw::Wide(serial));
    assert_eq!(raw("Long"), Raw::Unsigned(u64::MAX));
    assert_eq!(raw("LongSigned"), Raw::Signed(i64::MIN));
}

#[test]
fn mistakes_are_errors_or_warnings() {
    let text = "BU_: A\nBO_ 1 First: 8 A\n SG_ Good : 0|8@1+ (1,0) [0|0] \"\" A\n \
                SG_ Bad : 8|8@7+ (1,0) [0|0] \"\" A\n SG_ Far : 60|8@1+ (1,0) [0|0] \"\" A\n\
                BO_ nonsense\nBO_ 2 Second: 8 A\n SG_ Fine : 0|8@1+ (1,0) [0|0] \"\" A\n";
    let error = parse(text).unwrap_err();
    assert!(error.to_string().contains("line 4"), "{error}");
    let options = LoadOptions::new().with_lenient(true);
    let db = options.parse(text, Format::Dbc).unwrap();
    assert_eq!(db.warnings().len(), 3, "{:?}", db.warnings());
    let names: Vec<&str> = db
        .messages()
        .map(|m| m.definition().name.as_str())
        .collect();
    assert_eq!(names, ["First", "Second"]);
    let first = db.decode(&frame(standard(1), &[7; 8])).unwrap();
    assert_eq!(first.to_string(), "First: Good=7");
    db.signal("Second.Fine").unwrap();
}

#[test]
fn the_first_of_two_messages_counts() {
    let text = "BO_ 1 First: 8 A\n\nBO_ 1 Second: 8 A\n";
    let db = parse(text).unwrap();
    assert_eq!(db.warnings().len(), 1);
    assert_eq!(db.message_for(standard(1)).unwrap().name, "First");
    // Another bus can use it as well.
    let mut contents = open("system4.arxml").into_contents();
    contents.retain_bus("Chassis");
    let db = Database::new(contents).unwrap();
    assert_eq!(db.message_for(standard(256)).unwrap().name, "Wheels");
}

#[test]
fn encodings_are_found_out() {
    let folder = std::env::temp_dir().join(format!("canbus-db-encodings-{}", std::process::id()));
    std::fs::create_dir_all(&folder).unwrap();
    let file = folder.join("a.dbc");
    let text = "BO_ 1 A: 8 X\n SG_ T : 0|8@1+ (1,0) [0|0] \"°C\" X\n";
    let unit = |options: &LoadOptions, bytes: &[u8]| {
        std::fs::write(&file, bytes).unwrap();
        let db = options.open(&file)?;
        Ok::<_, DbError>(db.signal("A.T")?.definition().unit.clone().unwrap())
    };
    let any = LoadOptions::new();
    assert_eq!(unit(&any, text.as_bytes()).unwrap(), "°C");
    let marked = [b"\xEF\xBB\xBF", text.as_bytes()].concat();
    assert_eq!(unit(&any, &marked).unwrap(), "°C");
    let windows: Vec<u8> = text
        .chars()
        .map(|c| u8::try_from(u32::from(c)).unwrap())
        .collect();
    assert_eq!(unit(&any, &windows).unwrap(), "°C");
    let japanese = text.replace("°C", "\u{0}").into_bytes();
    let at = japanese.iter().position(|b| *b == 0).unwrap();
    let japanese = [&japanese[..at], &[0x93, 0x78], &japanese[at + 1..]].concat();
    let given = LoadOptions::new().with_encoding("shift_jis");
    assert_eq!(unit(&given, &japanese).unwrap(), "度");
    let error = unit(&LoadOptions::new().with_encoding("klingon"), b"").unwrap_err();
    assert!(matches!(error, DbError::UnknownEncoding(_)), "{error}");
    std::fs::remove_dir_all(folder).unwrap();
}

#[test]
fn a_dbc_file_is_the_same_after_writing() {
    let first = open("vehicle.dbc");
    let written = first.to_dbc();
    assert_eq!(written.left_out, [""; 0]);
    let second = parse(&written.text).unwrap();
    assert_eq!(second.contents(), first.contents());
    assert_eq!(second.to_dbc().text, written.text);

    let weight = |db: &Database| {
        let signal = db.signal("EngineData.EngineSpeed").unwrap();
        db.contents()
            .signal_attribute(signal.definition(), "Weight")
            .cloned()
    };
    assert_eq!(weight(&second), Some(AttributeValue::Float(0.75)));
    let engine = second.message("EngineData").unwrap();
    assert_eq!(engine.cycle_time, Some(Duration::from_millis(10)));
}

#[test]
fn other_formats_become_dbc_files() {
    for name in [
        "network.kcd",
        "symbols.sym",
        "system3.arxml",
        "system4.arxml",
        "busmaster.dbf",
    ] {
        let db = open(name);
        let written = db.to_dbc();
        let options = LoadOptions::new().with_lenient(true);
        let again = options.parse(&written.text, Format::Dbc).unwrap();
        for (a, b) in db
            .messages()
            .filter(|m| m.container.is_none())
            .zip(again.messages().filter(|m| m.name != "Bundle"))
        {
            assert_eq!(
                (&a.id, a.length, a.cycle_time),
                (&b.id, b.length, b.cycle_time),
                "{name}"
            );
            for (a, b) in a.signals.iter().zip(&b.signals) {
                assert_eq!(
                    (a.start, a.length, a.scale),
                    (b.start, b.length, b.scale),
                    "{name}"
                );
                assert_eq!(a.choices.len(), b.choices.len(), "{name}");
            }
        }
        // Containers and several buses can't be in a DBC file.
        let expected = match name {
            "system4.arxml" => 2,
            "network.kcd" => 1,
            _ => 0,
        };
        assert_eq!(written.left_out.len(), expected, "{:?}", written.left_out);
    }
}

#[test]
fn contents_can_be_made_from_nothing() {
    let mut speed = Signal::new("Speed", 0, 16);
    speed.scale = 0.1;
    let mut page = Signal::new("Page", 16, 2);
    page.is_multiplexer = true;
    let mut level = Signal::new("A level with a name that no DBC file can have", 24, 32);
    level.value_type = ValueType::Float;
    level.multiplexer = Some(Multiplexer::new("Page", 2));
    let mut message = MessageDef::new("Drive", standard(1), 8);
    message.signals = vec![speed, page, level];
    let mut contents = Contents::new();
    contents.messages.push(message);

    let db = Database::new(contents.clone()).unwrap();
    let written = parse(&db.to_dbc().text).unwrap();
    let signal = &written.message("Drive").unwrap().signals[2];
    assert_eq!(signal.multiplexer, Some(Multiplexer::new("Page", 2)));
    assert_eq!(signal.value_type, ValueType::Float);

    contents.messages[0].signals[2].multiplexer = Some(Multiplexer::new("Nothing", 2));
    assert!(matches!(
        Database::new(contents.clone()),
        Err(DbError::Invalid(_))
    ));
    // In a circle
    contents.messages[0].signals[1].multiplexer = Some(Multiplexer::new("Page", 1));
    assert!(Database::new(contents).is_err());
}

#[test]
fn ranges_have_a_name_in_arxml() {
    let text = std::fs::read_to_string(path("system4.arxml")).unwrap();
    // The range of the last name goes on.
    let text = text.replacen(
        "<UPPER-LIMIT>2</UPPER-LIMIT>",
        "<UPPER-LIMIT>4</UPPER-LIMIT>",
        1,
    );
    let db = Database::parse(&text, Format::Arxml).unwrap();
    let gear = db.signal("EngineData.Gear").unwrap();
    let choices = &gear.definition().choices;
    assert_eq!(choices.name(4), Some("Second"));
    assert_eq!(choices.value("Second"), Some(2));
}
