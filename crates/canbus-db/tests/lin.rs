//! LDF files: `network.ldf`, which is from `CANExplorer` and has most of the language, and
//! what other versions have.
//!
//! The last test compares with ldfparser. It runs if `CANBUS_TEST_PYTHON` is a Python that has
//! it, and also reads the LDF files in `CANBUS_TEST_DATABASES`, separated as in `PATH`.

use std::env;
use std::fmt::Write as _;
use std::fs;
use std::io::Write as _;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::Arc;
use std::time::Duration;

use canbus::lin::{self, LinBus};
use canbus::{BusConfig, IdExt as _};
use canbus_core::lin::{Checksum, LinEvent, LinFrame, LinId};
use canbus_db::{
    Database, DbError, Format, Initial, Input, Ldf, LdfCommand, LdfValue, LoadOptions, Raw,
};
use proptest::prelude::*;

const NETWORK: &str = include_str!("data/network.ldf");

fn network() -> Ldf {
    Ldf::parse(NETWORK).unwrap()
}

fn frame(raw: u8, data: &[u8]) -> LinFrame {
    LinFrame::new(LinId::new(raw).unwrap(), data).unwrap()
}

fn texts(ldf: &Ldf, frame: &LinFrame) -> String {
    let values = ldf.decode(frame).unwrap();
    let texts = values
        .iter()
        .map(|(s, value)| format!("{}={value}", s.name));
    texts.collect::<Vec<_>>().join(", ")
}

/// A small file, with these lines and sections besides what there has to be.
fn small(version: &str, more: &str) -> String {
    format!(
        "LIN_description_file; // a comment\n\
         LIN_protocol_version = \"{version}\";\n\
         LIN_language_version = \"{version}\";\n\
         LIN_speed = 9.6 kbps;\n\
         {more}"
    )
}

const FRAMES: &str = "\
    Nodes { Master: M, 10ms, 0.2 ms; Slaves: A, B; }
    Signals { X: 4, 3, M, A; Y: 10, 0x200, A, M; Z: 8, 0, B, M; }
    Frames { F1: 1, M { X, 4; } F2: 0x22, A { Y, 6; } F3: 0x30, B { Z, 0; } }
    Schedule_tables { S { F1 delay 10 ms; F2 delay 20ms; } }";

#[test]
fn a_file() {
    let ldf = network();
    assert_eq!(ldf.baudrate, 19_200);
    assert_eq!(ldf.master.time_base, Duration::from_millis(5));
    assert_eq!(ldf.master.jitter, Duration::from_micros(100));
    assert_eq!(ldf.slaves, ["LSM", "RSM", "DoorLeft"]);
    let serial = ldf.signal("Serial").unwrap();
    assert_eq!(serial.initial, Initial::Bytes(vec![1, 2, 3, 4]));
    let node = ldf.node("LSM").unwrap();
    assert_eq!(node.initial_nad, Some(2));
    assert_eq!(node.product_id, Some((0x4A4F, 0x4841, None)));
    assert_eq!(node.p2_min, Some(Duration::from_millis(150)));
    let event = &ldf.event_triggered_frames[0];
    assert_eq!(
        event.collision_schedule.as_deref(),
        Some("Collision_resolver")
    );
    assert_eq!(ldf.schedules[0].slots.len(), 11);
    let (command, delay) = &ldf.schedules[0].slots[6];
    let dump = LdfCommand::DataDump("RSM".into(), [0x10, 0x80, 0, 0xFF, 0xFF]);
    assert_eq!((command, *delay), (&dump, Duration::from_millis(15)));
}

#[test]
fn values() {
    let ldf = network();
    // 0x190 is 400: 0 °C
    let door = frame(0x20, &[1, 2, 3, 4, 0x90, 0x01, 0, 0]);
    assert_eq!(texts(&ldf, &door), "Serial=1234, Temperature=0 degC");
    assert_eq!(texts(&ldf, &frame(4, &[0, 0])), "RightIntLightsSwitch=OFF");
    assert_eq!(
        texts(&ldf, &frame(4, &[0, 3])),
        "RightIntLightsSwitch=103 lux"
    );
    // Shared by two slaves: the first byte says whose it is.
    let shared = frame(6, &[LinId::new(2).unwrap().protected(), 255]);
    assert_eq!(texts(&ldf, &shared), "LeftIntLightsSwitch=FAULT");
    let shared = frame(6, &[LinId::new(3).unwrap().protected(), 255]);
    assert!(matches!(ldf.decode(&shared), Err(DbError::NoMessage)));
    // As far as the data goes
    assert_eq!(texts(&ldf, &frame(0x20, &[1, 2, 3, 4])), "Serial=1234");
}

#[test]
fn encoding() {
    let ldf = network();
    let door = ldf.encode("Door_Frm1", &[("Temperature", -40.0)]).unwrap();
    // Bits without a signal are 1.
    assert_eq!(door.data(), [1, 2, 3, 4, 0, 0xF0, 0xFF, 0xFF]);
    assert_eq!(door.checksum_type(), Checksum::Enhanced);
    let values = [("Serial", Input::Int(9870)), ("Temperature", 1.0.into())];
    let door = ldf.encode("Door_Frm1", &values).unwrap();
    assert_eq!(texts(&ldf, &door), "Serial=9870, Temperature=1 degC");
    let lights = ldf
        .encode("CEM_Frm1", &[("InternalLightsRequest", "error")])
        .unwrap();
    assert_eq!(lights.data(), [0xFE]);
    let raw = Input::Raw(Raw::Unsigned(3));
    let lights = ldf.encode("CEM_Frm1", &[("InternalLightsRequest", raw)]);
    assert_eq!(lights.unwrap().data(), [0xFF]);

    let fail = |frame, signal, value: Input| ldf.encode(frame, &[(signal, value)]).unwrap_err();
    let error = fail("CEM_Frm1", "InternalLightsRequest", "blue".into());
    assert!(matches!(error, DbError::UnknownChoice { .. }));
    for (signal, value) in [("Temperature", 1e6), ("Serial", 1.5)] {
        let error = fail("Door_Frm1", signal, value.into());
        assert!(matches!(error, DbError::OutOfRange { .. }), "{error}");
    }
    let error = fail("Door_Frm1", "Serial", 12345.into());
    assert!(matches!(error, DbError::OutOfRange { .. }));
    let error = fail("Door_Frm1", "Speed", 1.into());
    assert!(matches!(error, DbError::UnknownSignal(_)));
    let error = fail("Window", "Speed", 1.into());
    assert!(matches!(error, DbError::UnknownMessage(_)));
}

#[test]
fn as_a_database() {
    let db = Database::parse(NETWORK, Format::Ldf).unwrap();
    assert_eq!(db.contents().buses[0].bitrate, Some(19_200));
    let door = db.message("Door_Frm1").unwrap();
    assert_eq!(door.id.as_raw(), 0x20);
    assert_eq!(door.senders, ["DoorLeft"]);
    let decoded = door.decode(&[1, 2, 3, 4, 0x9A, 0x01, 0, 0]);
    let temperature = decoded.get("Temperature").unwrap().value();
    assert!((temperature - 1.0).abs() < 1e-9);
    // The first byte of an array is the highest.
    assert_eq!(
        decoded.get("Serial").unwrap().raw,
        Raw::Unsigned(0x0102_0304)
    );
    let data = door.encode(&[("Temperature", 0.0)]).unwrap();
    assert_eq!(data, [1, 2, 3, 4, 0x90, 1, 0, 0]);
    let lights = db.message("RSM_Frm1").unwrap();
    let value = |data: &[u8]| lights.decode(data).to_string();
    assert!(value(&[0, 255]).contains("FAULT"), "{}", value(&[0, 255]));

    // One scale can't be right for both.
    let two = small(
        "2.1",
        &format!(
            "{FRAMES} Signal_encoding_types {{ E {{ physical_value, 0, 9, 1, 0, \"a\"; \
             physical_value, 10, 20, 2, 0, \"b\"; }} }} Signal_representation {{ E: Z; }}"
        ),
    );
    let db = Database::parse(&two, Format::Ldf).unwrap();
    let z = db.signal("F3.Z").unwrap();
    assert_eq!(
        (z.definition().scale, z.definition().unit.as_ref()),
        (1.0, None)
    );
    let ldf = Ldf::parse(&two).unwrap();
    assert_eq!(texts(&ldf, &frame(0x30, &[10])), "Z=20 b");
    assert_eq!(texts(&ldf, &frame(0x30, &[21])), "Z=21");
}

#[test]
fn versions() {
    // Without lengths, the identifier says them.
    let old = small(
        "1.3",
        &format!(
            "{FRAMES} Diagnostic_addresses {{ A: 0x21; }} Signal_groups {{ G: 18 {{ Y, 0; Z, 10; }} }}"
        ),
    );
    let ldf = Ldf::parse(&old).unwrap();
    let lengths: Vec<_> = ldf.frames.iter().map(canbus_db::LdfFrame::len).collect();
    assert_eq!(lengths, [2, 4, 8]);
    assert_eq!(ldf.checksum(&ldf.frames[0]), Checksum::Classic);
    assert_eq!(ldf.diagnostic_addresses, [("A".to_owned(), 0x21)]);
    let first = ldf.encode("F1", &[("X", 5)]).unwrap();
    assert_eq!(first.data(), [0x5F, 0xFF]);
    assert_eq!(first.checksum_type(), Checksum::Classic);
    // From bit 6 on, over three bytes
    assert_eq!(texts(&ldf, &frame(0x22, &[0x40, 0x80, 0, 0])), "Y=513");

    // A slave from before LIN 2 in a newer network
    let attributes = "Node_attributes { A { LIN_protocol = 1.3; configured_NAD = 1; } \
        B { LIN_protocol = \"2.0\"; configured_NAD = 2; product_id = 1, 2; \
        configurable_frames { F1 = 0x0004; F3 = 5; } } }";
    let mixed = Ldf::parse(&small("2.0", &format!("{FRAMES} {attributes}"))).unwrap();
    let checksums = mixed.frames.iter().map(|f| mixed.checksum(f));
    let expected = [Checksum::Classic, Checksum::Classic, Checksum::Enhanced];
    assert_eq!(checksums.collect::<Vec<_>>(), expected);
    let frames = &mixed.node("B").unwrap().configurable_frames;
    assert_eq!(frames[0], ("F1".to_owned(), Some(4)));

    let master = FRAMES.replace("0.2 ms;", "0.2 ms, 24 bits, 30 %;");
    let node = "Node_attributes { A { response_tolerance = 38.5 %; wakeup_time = 50 ms; } }";
    let ldf = Ldf::parse(&small("J2602_1_1.0", &format!("{master} {node}"))).unwrap();
    assert_eq!(ldf.master.header_bits, Some(24));
    assert_eq!(ldf.master.response_tolerance, Some(30.0));
    assert_eq!(ldf.node("A").unwrap().response_tolerance, Some(38.5));
    assert_eq!(ldf.checksum(&ldf.frames[0]), Checksum::Enhanced);

    let iso = small("ISO17987:2015", FRAMES);
    let head = "LDF_file_revision = \"16.05.01\"; LIN_sig_byte_order_big_endian;";
    let text = iso.replace("LIN_speed", &format!("{head} LIN_speed"));
    let ldf = Ldf::parse(&text).unwrap();
    assert_eq!(ldf.file_revision.as_deref(), Some("16.05.01"));
    let error = ldf.decode(&frame(1, &[1])).unwrap_err();
    assert!(matches!(error, DbError::Unsupported(_)));
    assert!(Database::parse(&text, Format::Ldf).is_err());
}

#[test]
fn mistakes() {
    let line = |text: &str| match Ldf::parse(text).unwrap_err() {
        DbError::Invalid(problem) => (problem.line, problem.text),
        other => panic!("{other}"),
    };
    assert_eq!(line("").1, "this is no LDF file");
    let broken = NETWORK.replace("LSMerror: 1, 0,", "LSMerror: 1, 2,");
    let (at, text) = line(&broken);
    assert!(text.contains("LSMerror"), "{text}");
    let place = NETWORK.lines().position(|l| l.contains("LSMerror: 1, 0,"));
    assert_eq!(at, place.map(|i| i + 1));

    // What has a mistake is left out, and the rest is there.
    let broken = NETWORK
        .replace("LSM_Frm2: 0x03", "LSM_Frm2: 0x43")
        .replace("Channel_name", "Kanal")
        .replace("configured_NAD = 0x20", "configured_NAD = 0x120");
    let options = LoadOptions::new().with_lenient(true);
    let ldf = Ldf::parse_with(&broken, &options).unwrap();
    assert_eq!(ldf.frames.len(), 5);
    assert_eq!(ldf.node_attributes.len(), 2);
    assert_eq!(ldf.schedules.len(), 3);
    let warnings: Vec<_> = ldf.warnings.iter().map(ToString::to_string).collect();
    // The three, and a slot that wants the frame.
    assert_eq!(warnings.len(), 4, "{warnings:#?}");
    for text in [
        "LIN_description_file; } } ;",
        "LIN_description_file; Frames { a",
        "{\"",
        "/*",
    ] {
        assert!(Ldf::parse(text).is_err());
        assert!(!Ldf::parse_with(text, &options).unwrap().warnings.is_empty());
    }
}

#[test]
fn files_are_written() {
    for text in [
        NETWORK.to_owned(),
        small("1.3", FRAMES),
        small(
            "J2602_1_1.0",
            &format!(
                "{} composite {{ configuration C {{ D {{ A, B }} }} }}",
                FRAMES.replace("0.2 ms;", "0.2 ms, 24 bits, 30 %;")
            ),
        ),
    ] {
        let ldf = Ldf::parse(&text).unwrap();
        let written = ldf.to_text();
        assert_eq!(Ldf::parse(&written).unwrap(), ldf, "{written}");
    }
    let mut ldf = network();
    ldf.channel_name = Some("a \"b\" \\".to_owned());
    let read = Ldf::parse(&ldf.to_text()).unwrap();
    assert_eq!(read.channel_name.as_deref(), Some("a 'b' \\\\"));
}

fn bus(name: &str) -> Arc<dyn LinBus> {
    lin::open(&BusConfig::new("virtual", name)).unwrap().into()
}

fn next(bus: &dyn LinBus) -> LinEvent {
    let msg = bus.recv(Some(Duration::from_secs(5))).unwrap();
    msg.expect("nothing arrived").frame
}

#[test]
fn a_master_runs_a_schedule() {
    let ldf = network();
    let (master, slave) = (bus("ldf-run@master"), bus("ldf-run@slave"));
    let other = bus("ldf-run@slave");
    let answer = ldf.encode("LSM_Frm2", &[("LSMerror", "error")]).unwrap();
    other.set_response(&answer).unwrap();
    let task = ldf
        .schedule("Normal_Schedule")
        .unwrap()
        .run(&master)
        .unwrap();
    let id = |raw| LinId::new(raw).unwrap();
    let initial = ldf.encode("CEM_Frm1", &[] as &[(&str, i32)]).unwrap();
    assert_eq!(next(&*slave), initial.into());
    assert_eq!(next(&*slave), answer.into());
    for raw in [5, 6, 0x20] {
        assert_eq!(next(&*slave), LinEvent::NoResponse(id(raw)));
    }
    let on = ldf.encode("CEM_Frm1", &[("InternalLightsRequest", "on")]);
    task.update(&on.unwrap()).unwrap();
    // It may have been sent just before.
    let sent = (0..10).map(|_| next(&*slave));
    let sent: Vec<_> = sent.filter(|event| event.id() == Some(id(1))).collect();
    assert_eq!(*sent.last().unwrap(), frame(1, &[0xFD]).into());

    let error = ldf.schedule("Nothing").unwrap_err();
    assert!(matches!(error, DbError::UnknownSchedule(_)));
}

#[test]
fn a_schedule_configures_nodes() {
    let mut ldf = network();
    // No free source says what `UnassignFrameId` sends, and only LIN 2.0 has `AssignFrameId`.
    assert!(ldf.schedule("Configuration_Schedule").is_err());
    ldf.schedules[0].slots.remove(3);
    assert!(ldf.schedule("Configuration_Schedule").is_err());
    ldf.node_attributes[0].configurable_frames[1].1 = Some(0x0102);
    for (_, delay) in &mut ldf.schedules[0].slots {
        *delay = Duration::from_millis(2);
    }
    let (master, slave) = (bus("ldf-nodes@master"), bus("ldf-nodes@slave"));
    let schedule = ldf.schedule("Configuration_Schedule").unwrap();
    let _task = schedule.run(&master).unwrap();
    let pid = |raw| LinId::new(raw).unwrap().protected();
    for data in [
        [2, 6, 0xB0, 0x4F, 0x4A, 0x41, 0x48, 0x21],
        [0x21, 6, 0xB7, 0, pid(6), pid(1), pid(2), pid(3)],
        [0x20, 6, 0xB1, 0x4E, 0x4E, 2, 1, pid(1)],
        [0x20, 6, 0xB7, 0, 1, 2, 3, 4],
        [0x7F, 6, 0xB3, 1, 3, 1, 0xFF, 1],
        [0x20, 6, 0xB4, 0x10, 0x80, 0, 0xFF, 0xFF],
        [0x20, 1, 0xB6, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF],
        [0x3C, 0xB2, 0, 0, 0xFF, 0x7F, 0xFF, 0xFF],
    ] {
        assert_eq!(next(&*slave), frame(0x3C, &data).into());
    }
    // The slot for a request is silent.
    assert_eq!(next(&*slave), LinEvent::NoResponse(LinId::SLAVE_RESPONSE));
}

proptest! {
    #[test]
    fn any_data_can_be_read(raw in 0..64_u8, data in prop::collection::vec(any::<u8>(), 1..=8)) {
        let ldf = network();
        if let Ok(values) = ldf.decode(&frame(raw, &data)) {
            for (_, value) in values {
                let _ = value.to_string();
            }
        }
    }
}

fn describe(value: &LdfValue<'_>) -> String {
    match value {
        LdfValue::Name(text) => format!("text {text}"),
        LdfValue::Text(text) => format!("text {text}"),
        LdfValue::Physical(value, _) => format!("float {:016x}", value.to_bits()),
        LdfValue::Number(value) => format!("int {value}"),
        LdfValue::Bytes(bytes) => format!("bytes {bytes:?}"),
        other => panic!("{other:?}"),
    }
}

#[test]
fn like_ldfparser() {
    let Some(python) = env::var_os("CANBUS_TEST_PYTHON") else {
        eprintln!("skipped: CANBUS_TEST_PYTHON is not set");
        return;
    };
    let tests = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests");
    let mut files = vec![tests.join("data/network.ldf")];
    let more = env::var_os("CANBUS_TEST_DATABASES").unwrap_or_default();
    let is_ldf = |path: &PathBuf| path.extension().is_some_and(|e| e == "ldf");
    files.extend(env::split_paths(&more).filter(is_ldf));
    let folder = env::temp_dir().join(format!("canbus-ldf-{}", std::process::id()));
    fs::create_dir_all(&folder).unwrap();
    let written = folder.join("written.ldf");
    for file in files {
        let ldf = Ldf::open(&file).unwrap();
        fs::write(&written, ldf.to_text()).unwrap();
        let (mut input, mut expected) = (String::new(), String::new());
        let mut seed = 1_u64;
        for def in ldf.frames.iter().cycle().take(500) {
            // Knuth's generator
            seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
            let mut data = seed.to_be_bytes();
            if seed >> 7 & 1 == 1 {
                // Small values more often, as those have names and digits.
                data = data.map(|byte| byte & 0x07);
            }
            let sent = LinFrame::new(def.id, &data[..def.len().into()]).unwrap();
            write!(input, "{}\t", def.name).unwrap();
            for byte in sent.data() {
                write!(input, "{byte:02x}").unwrap();
            }
            input.push('\n');
            let mut values: Vec<_> = ldf.decode(&sent).unwrap();
            values.sort_by_key(|(signal, _)| &signal.name);
            let values = values.iter();
            let values = values.map(|(s, value)| format!("{}={}", s.name, describe(value)));
            let values: Vec<_> = values.collect();
            writeln!(expected, "{}", values.join("\t")).unwrap();
        }
        let mut child = Command::new(&python)
            .arg(tests.join("python/ldf.py"))
            .args([&file, &written])
            .env("PYTHONDONTWRITEBYTECODE", "1")
            .env("PYTHONIOENCODING", "utf-8")
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .unwrap();
        // It reads everything before it writes.
        child
            .stdin
            .take()
            .unwrap()
            .write_all(input.as_bytes())
            .unwrap();
        let output = child.wait_with_output().unwrap();
        assert!(output.status.success(), "{}", file.display());
        let output = String::from_utf8(output.stdout).unwrap();
        for (ours, theirs) in expected.lines().zip(output.lines()) {
            assert_eq!(ours, theirs, "{}", file.display());
        }
        assert_eq!(expected.lines().count(), output.lines().count());
    }
    fs::remove_dir_all(&folder).unwrap();
}
