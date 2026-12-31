//! The commands on the virtual bus, which only exists inside one process.

use std::io::{self, Write};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use canbus::{Bus, BusConfig, ErrorKind, Frame, Message, Result, Timestamp, TimestampSource};
use clap::Parser as _;

use crate::output::Env;
use crate::{Cli, run};

#[derive(Clone, Default)]
struct Buffer(Arc<Mutex<Vec<u8>>>);

impl Write for Buffer {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        self.0.lock().unwrap().write(bytes)
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

impl Buffer {
    fn lines(&self) -> Vec<String> {
        let bytes = self.0.lock().unwrap();
        let text = std::str::from_utf8(&bytes).unwrap();
        text.lines().map(str::to_owned).collect()
    }
}

fn parse(line: &str) -> Cli {
    Cli::try_parse_from(line.split_whitespace()).unwrap_or_else(|e| panic!("{e}"))
}

fn can(line: &str) -> Result<()> {
    run(parse(line), &Env::new(io::sink()))
}

/// A command that runs until it is told to stop.
struct Running {
    env: Env,
    out: Buffer,
    thread: thread::JoinHandle<Result<()>>,
}

impl Running {
    fn new(line: &str) -> Self {
        let out = Buffer::default();
        let env = Env::new(out.clone());
        let (cli, inside) = (parse(line), env.clone());
        Self {
            env,
            out,
            thread: thread::spawn(move || run(cli, &inside)),
        }
    }

    fn end(self) -> Result<Vec<String>> {
        self.env.stop.set();
        self.thread.join().unwrap()?;
        Ok(self.out.lines())
    }
}

fn open(channel: &str) -> Box<dyn Bus> {
    canbus::open(BusConfig::virtual_(channel)).unwrap()
}

fn wait_until(what: &str, condition: impl Fn() -> bool) {
    let end = Instant::now() + Duration::from_secs(10);
    while !condition() {
        assert!(Instant::now() < end, "waited for {what}");
        thread::sleep(Duration::from_millis(5));
    }
}

/// Sends until something is there, as the other side opens its bus some time.
fn send_until(bus: &dyn Bus, frame: &str, condition: impl Fn() -> bool) {
    let frame = canbus_io::parse_frame(frame).unwrap();
    wait_until("a reaction", || {
        bus.send(&frame, None).unwrap();
        condition()
    });
}

struct Dir(PathBuf);

impl Dir {
    fn new(name: &str) -> Self {
        let path = std::env::temp_dir().join(format!("canbus-cli-{name}-{}", std::process::id()));
        std::fs::create_dir_all(&path).unwrap();
        Self(path)
    }

    /// Without spaces, as [`parse`] splits there.
    fn file(&self, name: &str) -> String {
        self.0.join(name).to_str().unwrap().to_owned()
    }
}

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn write_log(path: &str, messages: &[(u64, &str)]) {
    let mut log = canbus_io::create(path).unwrap();
    for (ms, frame) in messages {
        let time = Timestamp::from_nanos(
            (1_700_000_000_000 + ms) * 1_000_000,
            TimestampSource::Unknown,
        );
        let frame = canbus_io::parse_frame(frame).unwrap();
        log.write(&Message::new(frame, time)).unwrap();
    }
    log.finish().unwrap();
}

fn frames(path: &str) -> Vec<Frame> {
    let messages = canbus_io::read(path).unwrap();
    messages.map(|m| m.unwrap().frame).collect()
}

fn parsed(frames: &[&str]) -> Vec<Frame> {
    let parse = |f: &&str| canbus_io::parse_frame(f).unwrap();
    frames.iter().map(parse).collect()
}

#[test]
fn the_arguments_are_consistent() {
    use clap::CommandFactory as _;
    Cli::command().debug_assert();
}

#[test]
fn sending() {
    let bus = open("cli-send");
    can("can send -i virtual -c cli-send 123#DE.AD 12345678#R 7FF#").unwrap();
    for frame in parsed(&["123#DEAD", "12345678#R", "7FF#"]) {
        assert_eq!(
            bus.recv(Some(Duration::ZERO)).unwrap().unwrap().frame,
            frame
        );
    }
    let err = can("can send -i virtual -c cli-send 123##1AABB").unwrap_err();
    assert_eq!(err.kind(), ErrorKind::InvalidInput);

    let fd = "virtual -c cli-send-fd --fd";
    let bus = canbus::open("virtual:cli-send-fd@500k/2M".parse().unwrap()).unwrap();
    can(&format!("can send 123##1AABB -i {fd}")).unwrap();
    let got = bus.recv(Some(Duration::ZERO)).unwrap().unwrap().frame;
    assert_eq!(got, parsed(&["123##1AABB"])[0]);

    let xl = canbus::BusConfig::virtual_("cli-send-xl").with_extra("protocol", "xl");
    let bus = canbus::open(xl).unwrap();
    can("can send 45123#80:00:12345678#AABB -i virtual -c cli-send-xl -o protocol=xl").unwrap();
    let got = bus.recv(Some(Duration::ZERO)).unwrap().unwrap().frame;
    assert_eq!(got, parsed(&["45123#80:00:12345678#AABB"])[0]);
}

#[test]
fn recording_to_a_file() {
    let dir = Dir::new("record");
    for extension in ["blf", "asc.gz"] {
        let path = dir.file(&format!("out.{extension}"));
        let channel = format!("cli-record-{extension}");
        let bus = open(&channel);
        // Only what the filter lets through, and no more than asked for.
        let logger = Running::new(&format!(
            "can logger -i virtual -c {channel} -f {path} --filter 100:7FC 200:7FF -n 3"
        ));
        let frame = canbus_io::parse_frame("300#").unwrap();
        bus.send(&frame, None).unwrap();
        send_until(&*bus, "101#AA", || logger.thread.is_finished());
        logger.end().unwrap();
        assert_eq!(frames(&path), parsed(&["101#AA"; 3]));
    }
}

#[test]
fn recording_until_the_end() {
    let dir = Dir::new("until");
    let path = dir.file("out.log");
    let bus = open("cli-until");
    let line = format!("can logger -i virtual -c cli-until -f {path}");
    // Both ways to end: from outside, and by time.
    let logger = Running::new(&line);
    wait_until("the file", || std::fs::exists(&path).unwrap());
    thread::sleep(Duration::from_millis(200));
    bus.send(&parsed(&["1#"])[0], None).unwrap();
    thread::sleep(Duration::from_millis(200));
    logger.end().unwrap();
    assert_eq!(frames(&path), parsed(&["001#"]));

    let start = Instant::now();
    can(&format!("{line} --duration 0.2")).unwrap();
    assert!(start.elapsed() >= Duration::from_millis(200));
    assert_eq!(frames(&path), []);
}

#[test]
fn recording_to_several_files() {
    let dir = Dir::new("several");
    let bus = open("cli-several");
    let path = dir.file("out.log");
    let logger = Running::new(&format!(
        "can logger -i virtual -c cli-several -f {path} --file-size 400 -n 100"
    ));
    send_until(&*bus, "101#AA", || logger.thread.is_finished());
    logger.end().unwrap();
    let files: Vec<PathBuf> = std::fs::read_dir(&dir.0)
        .unwrap()
        .map(|f| f.unwrap().path())
        .collect();
    assert!(files.len() > 5, "{files:?}");
    let count = |f: &PathBuf| canbus_io::read(f).unwrap().count();
    assert_eq!(files.iter().map(count).sum::<usize>(), 100);
}

#[test]
fn recording_around_triggers() {
    let dir = Dir::new("trigger");
    let bus = open("cli-trigger");
    let path = dir.file("out.log");
    let logger = Running::new(&format!(
        "can logger -i virtual -c cli-trigger -f {path} --trigger 7E8 --trigger error --after 60"
    ));
    // Nothing is written yet.
    let first = parsed(&["101#AA"]).remove(0);
    for _ in 0..20 {
        bus.send(&first, None).unwrap();
        thread::sleep(Duration::from_millis(20));
    }
    assert_eq!(std::fs::read_dir(&dir.0).unwrap().count(), 0);
    send_until(&*bus, "7E8#", || {
        std::fs::read_dir(&dir.0).unwrap().count() == 1
    });
    thread::sleep(Duration::from_millis(100));
    logger.end().unwrap();
    let file = std::fs::read_dir(&dir.0).unwrap().next().unwrap().unwrap();
    let got = frames(file.path().to_str().unwrap());
    assert!(got.starts_with(&[first]), "what came before is there");
    assert!(got.ends_with(&parsed(&["7E8#"])));

    for wrong in [
        "--trigger 7E8",
        "-f x.log --before 1",
        "-f x.log --trigger x",
    ] {
        let line = format!("can logger -i virtual -c cli-trigger {wrong}");
        assert!(Cli::try_parse_from(line.split_whitespace()).is_err());
    }
}

#[test]
fn converting_to_another_trc_version() {
    let dir = Dir::new("trc");
    let (from, to) = (dir.file("in.log"), dir.file("out.trc"));
    write_log(&from, &[(0, "100#01")]);
    can(&format!("can logconvert {from} {to} --trc-version 1.1")).unwrap();
    let text = std::fs::read_to_string(&to).unwrap();
    assert!(text.starts_with(";$FILEVERSION=1.1"), "{text}");
    let line = format!("can logconvert {from} {to} --trc-version 4.0");
    assert!(Cli::try_parse_from(line.split_whitespace()).is_err());
}

#[test]
fn playing_from_a_time_on() {
    let dir = Dir::new("from");
    let bus = open("cli-from");
    for extension in ["log", "asc", "blf", "pcapng"] {
        let path = dir.file(&format!("in.{extension}"));
        let log = [
            (0, "100#01"),
            (2_000, "101#"),
            (5_000, "102#"),
            (5_010, "103#"),
        ];
        write_log(&path, &log);
        can(&format!(
            "can player -i virtual -c cli-from {path} --from 5"
        ))
        .unwrap();
        let got: Vec<Frame> = std::iter::from_fn(|| bus.recv(Some(Duration::ZERO)).unwrap())
            .map(|m| m.frame)
            .collect();
        assert_eq!(got, parsed(&["102#", "103#"]), "{extension}");
    }
}

#[test]
fn printing() {
    let bus = open("cli-print");
    let logger = Running::new("can logger -i virtual -c cli-print");
    send_until(&*bus, "101#AB", || !logger.out.lines().is_empty());
    let lines = logger.end().unwrap();
    assert!(lines[0].contains("ID:      101    S Rx"), "{}", lines[0]);
    assert!(lines[0].contains("DL:  1    ab"), "{}", lines[0]);
}

#[test]
fn a_reader_that_went_away_ends_printing() {
    struct Gone;
    impl Write for Gone {
        fn write(&mut self, _: &[u8]) -> io::Result<usize> {
            Err(io::ErrorKind::BrokenPipe.into())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }
    let bus = open("cli-gone");
    let env = Env::new(Gone);
    let inside = env.clone();
    let logger = thread::spawn(move || run(parse("can logger -i virtual -c cli-gone"), &inside));
    send_until(&*bus, "101#AB", || logger.is_finished());
    logger.join().unwrap().unwrap();
    assert!(matches!(env.printed(), crate::Printed::Unwanted));
}

#[test]
fn playing() {
    let dir = Dir::new("play");
    let path = dir.file("in.asc");
    let log = [
        (0, "100#01"),
        (60, "101#R2"),
        (60, "102#"),
        (90_000, "103#03"),
    ];
    write_log(&path, &log);
    let all: Vec<&str> = log.iter().map(|(_, frame)| *frame).collect();
    let received = |bus: &dyn Bus| -> (Vec<Frame>, Vec<Timestamp>) {
        let messages = std::iter::from_fn(|| bus.recv(Some(Duration::ZERO)).unwrap());
        messages.map(|m| (m.frame, m.timestamp)).unzip()
    };

    let bus = open("cli-play");
    let line = format!("can player -i virtual -c cli-play {path}");
    can(&format!("{line} --skip 0.12")).unwrap();
    let (got, times) = received(&*bus);
    assert_eq!(got, parsed(&all));
    // From the first frame, as a frame that is late doesn't delay those after it. A busy
    // computer can be late by a lot, but not by the 90 seconds that are skipped.
    let after = |i: usize| times[i].duration_since(times[0]).unwrap().as_millis();
    for (i, want) in [(1, 60), (2, 60), (3, 180)] {
        assert!(
            (want - 10..want + 2000).contains(&after(i)),
            "{i}: {}",
            after(i)
        );
    }

    // Faster, and more than once.
    let start = Instant::now();
    can(&format!("{line} --speed 1000 --loop=3")).unwrap();
    assert!(start.elapsed() >= Duration::from_millis(250));
    assert_eq!(received(&*bus).0.len(), 12);

    let env = Env::new(io::sink());
    let buffer = Buffer::default();
    let shown = Env::new(buffer.clone());
    run(parse(&format!("{line} --ignore-timestamps -v")), &shown).unwrap();
    assert_eq!(received(&*bus).0, parsed(&all));
    assert_eq!(buffer.lines().len(), 4);

    // It can be stopped in the middle of a pause.
    let inside = env.clone();
    let player = thread::spawn(move || run(parse(&line), &inside));
    wait_until("the start", || {
        received(&*bus).0.contains(&parsed(&["102#"])[0])
    });
    env.stop.set();
    player.join().unwrap().unwrap();
}

#[test]
fn playing_what_the_bus_can_not_send() {
    let dir = Dir::new("refused");
    let path = dir.file("in.blf");
    write_log(&path, &[(0, "100##1AA"), (1, "101#")]);
    let bus = open("cli-refused");
    let err = can(&format!("can player -i virtual -c cli-refused {path}")).unwrap_err();
    assert!(err.message().contains("1 message could not"), "{err}");
    let got = bus.recv(Some(Duration::ZERO)).unwrap().unwrap().frame;
    assert_eq!(got, parsed(&["101#"])[0]);

    let err = can("can player -i virtual -c x missing.blf").unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Operation);
}

#[test]
fn bridging() {
    let (left, right) = (open("cli-left"), open("cli-right"));
    let bridge = Running::new(
        "can bridge -i virtual -c cli-left --filter 100:700 --to -i virtual -c cli-right",
    );
    let receives = |bus: &dyn Bus, frame: &str| {
        let got = bus.recv(Some(Duration::from_millis(20))).unwrap();
        got.is_some_and(|m| m.frame == parsed(&[frame])[0])
    };
    left.send(&parsed(&["200#"])[0], None).unwrap();
    send_until(&*left, "101#AA", || receives(&*right, "101#AA"));
    send_until(&*right, "202#BB", || receives(&*left, "202#BB"));
    bridge.end().unwrap();
    while let Some(msg) = right.recv(Some(Duration::ZERO)).unwrap() {
        assert_eq!(msg.frame, parsed(&["101#AA"])[0]);
    }

    let err = can("can bridge -i virtual --to --nonsense").unwrap_err();
    assert!(err.message().contains("--nonsense"), "{err}");
}

#[test]
fn describing_a_bus() {
    #[derive(clap::Parser)]
    struct Only {
        #[command(flatten)]
        bus: crate::bus_args::BusArgs,
    }
    let config = |line: &str| {
        let words = std::iter::once("can").chain(line.split_whitespace());
        Only::try_parse_from(words).map(|only| only.bus.config().unwrap())
    };
    let bus = config(
        "-i vector -c 1 -b 500k --data_bitrate 2M --app-name CANoe --receive-own-messages \
         -o serial=1234 --bus-kwargs rx-queue-size=64 name=x",
    )
    .unwrap();
    assert_eq!((&*bus.interface, &*bus.channel), ("vector", "1"));
    assert_eq!(bus.nominal_bitrate(), Some(500_000));
    assert_eq!(bus.data_bitrate(), Some(2_000_000));
    assert!(bus.receive_own_messages);
    let extra: Vec<(&str, String)> = bus
        .extra
        .iter()
        .map(|(key, value)| (key.as_str(), value.to_string()))
        .collect();
    let expected = [
        ("app_name", "CANoe"),
        ("name", "x"),
        ("rx_queue_size", "64"),
        ("serial", "1234"),
    ];
    assert_eq!(extra, expected.map(|(k, v)| (k, v.to_owned())));

    let bus =
        config("-i pcan --timing f_clock=8_000_000 brp=1 tseg1=11 tseg2=4 sjw=2 nof_samples=1")
            .unwrap();
    assert_eq!(bus.nominal_bitrate(), Some(500_000));

    for bad in [
        "--filter 100",
        "--filter 100~7FF",
        "--filter x:1",
        "-o x",
        "--nonsense",
    ] {
        assert!(config(bad).is_err(), "{bad}");
    }
}

#[test]
fn completions() {
    let out = Buffer::default();
    run(parse("can completions bash"), &Env::new(out.clone())).unwrap();
    assert!(out.lines().iter().any(|l| l.contains("logconvert")));
}

const DATABASE: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../canbus-db/tests/data/vehicle.dbc"
);

fn output(line: &str) -> Result<Vec<String>> {
    let out = Buffer::default();
    run(parse(line), &Env::new(out.clone()))?;
    Ok(out.lines())
}

#[test]
fn decode_shows_values() {
    let dir = Dir::new("decode");
    let log = dir.file("in.log");
    let frames = [
        (0, "100#7017000000080000"),
        (10, "7FF#01"),
        (20, "18FEF100#0000400000000000"),
    ];
    write_log(&log, &frames);
    let lines = output(&format!("can decode {DATABASE} {log}")).unwrap();
    assert_eq!(lines.len(), 2, "{lines:?}");
    assert!(lines[0].starts_with("(1700000000.000000) "), "{lines:?}");
    assert!(lines[0].contains("EngineData: EngineSpeed=1500 rpm, Torque=-100 Nm"));
    assert!(lines[1].contains("VehicleSpeed: "), "{lines:?}");
    assert!(lines[1].contains("WheelSpeed=64 km/h"), "{lines:?}");

    let all = output(&format!("can decode {DATABASE} {log} --all")).unwrap();
    assert_eq!(all.len(), 3);
    let only = "--only EngineData.Gear";
    let gear = output(&format!("can decode {DATABASE} {log} {only}")).unwrap();
    assert!(gear[0].ends_with(" EngineData: Gear=First"), "{gear:?}");
    assert_eq!(gear.len(), 1);
    let error = can(&format!("can decode {DATABASE} {log} --only Nothing")).unwrap_err();
    assert_eq!(error.kind(), ErrorKind::InvalidInput);
    let error = can(&format!("can decode {DATABASE} {log} --bus-name Rear")).unwrap_err();
    assert!(error.message().contains("no names of buses"), "{error}");
}

#[test]
fn decode_receives() {
    let running = Running::new(&format!("can decode {DATABASE} -i virtual -c cli-decode"));
    let bus = open("cli-decode");
    send_until(&*bus, "100#7017000000080000", || {
        !running.out.lines().is_empty()
    });
    let lines = running.end().unwrap();
    assert!(lines[0].contains("EngineSpeed=1500 rpm"), "{lines:?}");
}

#[test]
fn logconvert_writes_values() {
    let dir = Dir::new("values");
    let (log, table) = (dir.file("in.log"), dir.file("out.csv"));
    write_log(
        &log,
        &[
            (0, "101#010203"),
            (10, "7FF#01"),
            (20, "100#0000000000080000"),
        ],
    );
    can(&format!(
        "can logconvert {log} {table} --database {DATABASE}"
    ))
    .unwrap();
    let text = std::fs::read_to_string(&table).unwrap();
    let lines: Vec<&str> = text.lines().collect();
    assert_eq!(
        lines[0],
        "timestamp,channel,id,message,signal,value,unit,text"
    );
    assert_eq!(lines.len(), 1 + 3 + 5);
    let ends = |line: &str, end: &str| assert!(line.ends_with(end), "{line}");
    ends(lines[1], ",101,Counted,Checksum,1,,");
    ends(lines[7], ",100,EngineData,Gear,1,,First");

    let other = dir.file("out.asc");
    let error = can(&format!(
        "can logconvert {log} {other} --database {DATABASE}"
    ));
    assert_eq!(error.unwrap_err().kind(), ErrorKind::Unsupported);
}

#[test]
fn logconvert_writes_protocols() {
    let folder = Dir::new("protocols");
    let (log, csv) = (folder.file("in.log"), folder.file("out.csv"));
    write_log(
        &log,
        &[
            (1, "7E0#0322F190"),
            (2, "7E8#100862F190010203"),
            (3, "7E8#210405"),
            (4, "18EAFF80#ECFE00"),
            (5, "123#0322F190"),
        ],
    );
    can(&format!(
        "can logconvert {log} {csv} --decode uds:7E0,7e8 --decode j1939"
    ))
    .unwrap();
    let text = std::fs::read_to_string(&csv).unwrap();
    let lines: Vec<&str> = text.lines().collect();
    assert_eq!(lines[0], "timestamp,channel,id,protocol,text,payload");
    let ends = [
        ",7E0,UDS,ISO-TP SF (3 B): 22 F1 90 | UDS ReadDataByIdentifier F190,22F190",
        ",7E8,ISO-TP,ISO-TP FF (total 8 B),",
        ",7E8,UDS,ISO-TP complete (8 B): 62 F1 90 01 02 03 04 05 | UDS ReadDataByIdentifier \
         answer F190: 01 02 03 04 05,62F1900102030405",
        ",18EAFF80,J1939,\"J1939 EA00 Request 80 to all, P6: FEEC Vehicle Identification\",",
    ];
    assert_eq!(lines.len(), 1 + ends.len(), "{text}");
    for (line, end) in lines[1..].iter().zip(ends) {
        assert!(line.ends_with(end), "{line}");
    }
    let error = can(&format!("can logconvert {log} {log}.asc --decode uds")).unwrap_err();
    assert_eq!(error.kind(), ErrorKind::Unsupported);
    for wrong in ["x", "uds:", "uds:zz", "uds:FFFFFFFFF"] {
        let line = ["can", "logger", "--decode", wrong];
        assert!(Cli::try_parse_from(line).is_err(), "{wrong}");
    }
}

#[test]
fn printing_protocols() {
    let bus = open("cli-protocols");
    let line = "can logger -i virtual -c cli-protocols --decode canopen --decode uds:7E8";
    let command = Running::new(line);
    let out = command.out.clone();
    send_until(&*bus, "705#05", || !out.lines().is_empty());
    let lines = command.end().unwrap();
    let end = "    CANopen heartbeat of node 5: operational";
    assert!(lines[0].ends_with(end), "{}", lines[0]);
}

/// A control unit that knows these requests, all of whose answers fit into a frame.
fn car(channel: &str) -> Arc<AtomicBool> {
    let bus = open(channel);
    let cleared = Arc::new(AtomicBool::new(false));
    let flag = Arc::clone(&cleared);
    thread::spawn(move || {
        while let Ok(Some(msg)) = bus.recv(Some(Duration::from_secs(20))) {
            let data = msg.frame.data();
            let answer: &[u8] = match &data[1..=usize::from(data[0])] {
                [1, 0] => &[0x41, 0, 0x88, 0x10, 0, 0],
                [1, 1] => &[0x41, 1, 0x81, 0x07, 0x01, 0x01],
                [1, 5] => &[0x41, 5, 0x5A],
                [1, 0x0C] => &[0x41, 0x0C, 0x27, 0x10],
                [3] => &[0x43, 1, 0x04, 0x20],
                [4] => {
                    flag.store(true, Ordering::SeqCst);
                    &[0x44]
                }
                _ => continue,
            };
            let mut answer = [&[u8::try_from(answer.len()).unwrap()], answer].concat();
            answer.resize(8, 0x55);
            let digits: Vec<_> = answer.iter().map(|b| format!("{b:02X}")).collect();
            let frame = canbus_io::parse_frame(&format!("7E8#{}", digits.concat()));
            bus.send(&frame.unwrap(), None).unwrap();
        }
    });
    cleared
}

#[test]
fn obd_without_a_car() {
    let nobody = can("can obd -i virtual -c cli-obd-nobody").unwrap_err();
    assert_eq!(nobody.kind(), ErrorKind::Timeout);
}

#[test]
fn obd_asks_a_car() {
    let was_cleared = car("cli-obd");
    let lines = output("can obd -i virtual -c cli-obd").unwrap();
    let expected = [
        "Vehicle: doesn't say",
        "",
        "Control unit 7E8",
        "  Warning lamp on, 1 fault code",
        "  Tested: misfires, fuel system, components",
        "  Not tested yet: catalyst",
        "",
        "Fault codes",
        "  stored:",
        "    7E8  P0420  Catalyst, bank 1: efficiency too low",
        "  pending: the car doesn't say",
        "  permanent: the car doesn't say",
        "",
        "Values",
        "  7E8  Coolant temperature  50 °C",
        "  7E8  Engine speed         2500 /min",
    ];
    assert_eq!(lines, expected);
    let cleared = output("can obd -i virtual -c cli-obd --clear").unwrap();
    assert_eq!(cleared, ["the fault codes are cleared"]);
    assert!(was_cleared.load(Ordering::SeqCst));
}
