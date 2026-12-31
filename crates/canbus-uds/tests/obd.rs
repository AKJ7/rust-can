//! OBD-II against simulated cars: on the virtual bus with all kinds of identifiers, through a
//! simulated ELM327, and the simulated car of `CANExplorer`.

use std::collections::BTreeMap;
use std::io::{BufRead as _, BufReader, Read as _, Write as _};
use std::net::{TcpListener, TcpStream};
use std::path::PathBuf;
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

use canbus::{Bus, BusConfig, DataFrame, FdConfig, Frame, IdExt as _, id};
use canbus_isotp::{Address, Config, Link};
use canbus_uds::UdsError;
use canbus_uds::obd::{DtcKind, Identifiers, Obd, Pid, Quantity, Unit};
use proptest::prelude::*;

const VIN: &[u8; 17] = b"WVWZZZ1JZXW000001";

const fn ms(ms: u64) -> Duration {
    Duration::from_millis(ms)
}

fn wire() -> BusConfig {
    static NEXT: AtomicU32 = AtomicU32::new(0);
    let name = format!("obd-{}", NEXT.fetch_add(1, Ordering::Relaxed));
    BusConfig::virtual_(name).with_fd(FdConfig::default())
}

fn open(config: &BusConfig) -> Box<dyn Bus> {
    canbus::open(config.clone()).unwrap()
}

/// The lists of which numbers there are.
fn list(numbers: &[u8], base: u8) -> [u8; 4] {
    let mut mask = 0_u32;
    for number in numbers {
        match number.checked_sub(base) {
            Some(n @ 1..=0x20) => mask |= 1 << (0x20 - n),
            // There is another list.
            Some(0x21..) => mask |= 1,
            _ => {}
        }
    }
    mask.to_be_bytes()
}

/// A control unit, as SAE J1979 wants it on CAN.
#[derive(Debug, Clone)]
struct Ecu {
    values: BTreeMap<u8, Vec<u8>>,
    codes: Vec<[u8; 2]>,
    is_engine: bool,
    /// Refuses to clear.
    running: bool,
}

impl Ecu {
    fn engine() -> Self {
        let values = [
            (0x01, vec![0x82, 0x07, 0xFF, 0x04]),
            (0x05, vec![0x5A]),
            (0x0C, vec![0x27, 0x10]),
            (0x20, vec![]),
            (0x42, vec![0x30, 0xD4]),
            (0xA6, vec![0, 1, 0xE2, 0x40]),
        ];
        Self {
            values: values.into(),
            codes: vec![[0x01, 0x33], [0x04, 0x20], [0xC1, 0x00], [0x03, 0x01]],
            is_engine: true,
            running: false,
        }
    }

    fn gearbox() -> Self {
        Self {
            values: [(0x01, vec![0, 0, 0, 0]), (0x05, vec![0x64])].into(),
            codes: Vec::new(),
            is_engine: false,
            running: false,
        }
    }

    fn numbers(&self) -> Vec<u8> {
        self.values.keys().copied().collect()
    }

    /// The answer on CAN.
    fn answer(&mut self, request: &[u8]) -> Option<Vec<u8>> {
        let head = |rest: &[u8]| {
            let mut answer = request.to_vec();
            answer[0] += 0x40;
            answer.extend(rest);
            Some(answer)
        };
        match *request {
            [0x01, pid] if pid % 0x20 == 0 => {
                let list = list(&self.numbers(), pid);
                (pid == 0 || list != [0; 4]).then(|| head(&list))?
            }
            [0x01, pid] => head(self.values.get(&pid)?),
            [0x02, 0x00, 0] if self.is_engine => head(&list(&[0x02, 0x05, 0x0C], 0)),
            [0x02, 0x02, 0] if self.is_engine => head(&self.codes.first().map_or([0; 2], |c| *c)),
            [0x02, 0x02, 0] => head(&[0, 0]),
            [0x02, pid @ (0x05 | 0x0C), 0] if self.is_engine => head(&self.values[&pid]),
            [service @ (0x03 | 0x07 | 0x0A)] => {
                let codes = match service {
                    0x03 => &self.codes[..],
                    _ => &self.codes[..self.codes.len().min(1)],
                };
                let count = u8::try_from(codes.len()).unwrap();
                head(&[&[count], &codes.concat()[..]].concat())
            }
            [0x04] if self.running => Some(vec![0x7F, 0x04, 0x22]),
            [0x04] => {
                self.codes.clear();
                head(&[])
            }
            [0x06, 0x00] if self.is_engine => head(&list(&[0x01, 0x21], 0)),
            [0x06, 0x20] if self.is_engine => head(&list(&[0x01, 0x21], 0x20)),
            [0x06, 0x01] if self.is_engine => head(&[
                0x01, 0x0A, 0x0B, 0xB8, 0x0B, 0xB8, 0x0B, 0xB8, // the first test
                0x01, 0x80, 0x90, 0xFF, 0xF6, 0xFF, 0x9C, 0x00, 0x05,
            ]),
            [0x06, 0x21] if self.is_engine => head(&[0x82, 0x24, 0, 9, 0, 0, 0, 5]),
            [0x09, 0x00] if self.is_engine => head(&list(&[2, 4, 6, 10], 0)),
            [0x09, 0x00] => head(&list(&[10], 0)),
            [0x09, 0x02] if self.is_engine => head(&[&[1], &VIN[..]].concat()),
            [0x09, 0x04] if self.is_engine => head(
                &[
                    &[2],
                    &b"CAL-1\0\0\0\0\0\0\0\0\0\0\0CAL-2-IS-LONGER"[..],
                    &[0],
                ]
                .concat(),
            ),
            [0x09, 0x06] if self.is_engine => head(&[2, 1, 2, 3, 4, 0xAB, 0xCD, 0xEF, 0x01]),
            [0x09, 0x0A] => head(b"\x01ECM\0-EngineControl\0\0"),
            _ => None,
        }
    }

    /// The same as UDS, as SAE J1979-2 wants it.
    fn answer_uds(&mut self, request: &[u8]) -> Option<Vec<u8>> {
        let old = |ecu: &mut Self, service, number, skip: usize| {
            let answer = ecu.answer(&[service, number])?;
            Some([&[0x62], &request[1..], &answer[skip..]].concat())
        };
        let codes = |ecu: &Self, head: &[u8], severity: &[u8], len: usize| {
            let codes = ecu.codes.iter().take(len);
            let codes = codes.map(|c| [severity, &c[..], &[0x11, 0x2F]].concat());
            [head, &codes.collect::<Vec<_>>().concat()].concat()
        };
        match *request {
            [0x22, 0xF4, pid] => old(self, 0x01, pid, 2),
            [0x22, 0xF6, number] if number % 0x20 != 0 => {
                // Without the number in front of each result.
                let answer = self.answer(&[0x06, number])?;
                let results = answer[1..].chunks(9).flat_map(|r| r[1..].to_vec());
                Some([0x62, 0xF6, number].into_iter().chain(results).collect())
            }
            [0x22, 0xF6, number] => old(self, 0x06, number, 2),
            [0x22, 0xF8, 0] => old(self, 0x09, 0, 2),
            [0x22, 0xF8, number] => old(self, 0x09, number, 3),
            [0x19, 0x42, 0x33, status, 0x1E] => {
                let head = [0x59, 0x42, 0x33, 0xFF, 0x1E, 0x04];
                Some(codes(self, &head, &[2], if status == 8 { 9 } else { 1 }))
            }
            [0x19, 0x55, 0x33] => Some(codes(self, &[0x59, 0x55, 0x33, 0xFF, 0x04], &[], 1)),
            [0x14, 0xFF, 0xFF, 0x33] => {
                self.codes.clear();
                Some(vec![0x54])
            }
            _ => None,
        }
    }

    /// The messages before CAN: short, with a number instead of how many there are.
    fn answer_short(&mut self, request: &[u8]) -> Vec<Vec<u8>> {
        let head = [request[0] + 0x40];
        match *request {
            [service @ (0x03 | 0x07), ..] => {
                let codes = if service == 3 { &self.codes[..] } else { &[] };
                let mut codes = codes.concat();
                codes.resize(codes.len().div_ceil(6).max(1) * 6, 0);
                codes.chunks(6).map(|c| [&head, c].concat()).collect()
            }
            [0x06, 0x00] if self.is_engine => {
                vec![[&[0x46, 0, 0xFF][..], &list(&[5], 0)].concat()]
            }
            [0x06, 0x05] if self.is_engine => vec![
                vec![0x46, 5, 0x01, 0, 9, 0, 10],
                vec![0x46, 5, 0x82, 0, 9, 0, 10],
            ],
            [0x09, 0x00] if self.is_engine => {
                vec![[&[0x49, 0, 1][..], &list(&[2], 0)].concat()]
            }
            [0x09, 0x02] if self.is_engine => {
                let vin = [&[0; 3], &VIN[..]].concat();
                let parts = (1..).zip(vin.chunks(4));
                parts.map(|(n, c)| [&[0x49, 2, n], c].concat()).collect()
            }
            [0x06 | 0x09, ..] | [0x0A] => Vec::new(),
            _ => self.answer(request).into_iter().collect(),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    Standard,
    Extended,
    Uds,
    Header,
    Kwp,
}

/// Whether a request is one, and its data.
fn request(kind: Kind, frame: &Frame) -> Option<Vec<u8>> {
    let raw = frame.id()?.as_raw();
    let data = frame.data();
    match (kind, raw) {
        (Kind::Standard | Kind::Uds, 0x7DF) | (Kind::Extended, 0x18DB_33F1) => {
            assert_eq!(data.len(), 8, "OBD wants whole frames");
            Some(data[1..=usize::from(data[0])].to_vec())
        }
        (Kind::Header, 0x68_6AF1) => Some(data.to_vec()),
        (Kind::Kwp, _) if raw & 0xC0_FFFF == 0xC0_33F1 => {
            assert_eq!(usize::try_from(raw >> 16 & 0x3F).unwrap(), data.len());
            Some(data.to_vec())
        }
        _ => None,
    }
}

/// The engine and the gearbox on a bus.
fn drive(bus: Box<dyn Bus>, kind: Kind, mut ecus: Vec<Ecu>) {
    let start = std::time::Instant::now();
    let mut links: Vec<_> = (0..ecus.len())
        .map(|n| {
            let n = u8::try_from(n).unwrap();
            let address = if kind == Kind::Extended {
                Address::normal(
                    id::extended(0x18DA_F110 + u32::from(n)).unwrap(),
                    id::extended(u32::from_be_bytes([0x18, 0xDA, 0x10 + n, 0xF1])).unwrap(),
                )
            } else {
                let id = |id| id::standard(id).unwrap();
                Address::normal(id(0x7E8 + u16::from(n)), id(0x7E0 + u16::from(n)))
            };
            Link::new(address, Config::default()).unwrap()
        })
        .collect();
    thread::spawn(move || {
        while let Ok(Some(msg)) = bus.recv(Some(ms(20_000))) {
            if let Some(request) = request(kind, &msg.frame) {
                for (n, ecu) in ecus.iter_mut().enumerate() {
                    let source = 0x10 + u32::try_from(n).unwrap();
                    let answers = match kind {
                        Kind::Header | Kind::Kwp => ecu.answer_short(&request),
                        Kind::Uds => ecu.answer_uds(&request).into_iter().collect(),
                        _ => ecu.answer(&request).into_iter().collect(),
                    };
                    for answer in answers {
                        let len = u32::try_from(answer.len()).unwrap();
                        let header = match kind {
                            Kind::Header => 0x48_6B00 | source,
                            Kind::Kwp => 0x80_F100 | len << 16 | source,
                            _ => {
                                links[n].reset();
                                links[n].send(&answer).unwrap();
                                continue;
                            }
                        };
                        let id = id::extended(header).unwrap();
                        let frame = DataFrame::new(id, &answer).unwrap().into();
                        bus.send(&frame, None).unwrap();
                    }
                }
            }
            for link in &mut links {
                link.on_frame(&msg.frame, start.elapsed());
                while let Some(frame) = link.poll_transmit(start.elapsed()) {
                    bus.send(&frame, None).unwrap();
                }
            }
        }
    });
}

fn check(kind: Kind, ways: Option<&[Identifiers]>) {
    let config = wire();
    drive(open(&config), kind, vec![Ecu::engine(), Ecu::gearbox()]);
    let mut car = match ways {
        Some(ways) => Obd::connect_with(open(&config), ways).unwrap(),
        None => Obd::connect(open(&config)).unwrap(),
    };
    let (engine, gearbox) = match kind {
        Kind::Standard | Kind::Uds => (Unit(0x7E8), Unit(0x7E9)),
        Kind::Extended => (Unit(0x18DA_F110), Unit(0x18DA_F111)),
        Kind::Header | Kind::Kwp => (Unit(0x10), Unit(0x11)),
    };
    let is_can = !matches!(kind, Kind::Header | Kind::Kwp);
    assert_eq!(car.is_uds(), kind == Kind::Uds);
    let units: Vec<(Unit, Vec<u8>)> = car
        .units()
        .map(|(unit, pids)| (unit, pids.map(|p| p.0).collect()))
        .collect();
    let expected = [
        (engine, vec![0x01, 0x05, 0x0C, 0x42, 0xA6]),
        (gearbox, vec![0x01, 0x05]),
    ];
    assert_eq!(units, expected);

    let readings = car
        .current(&[Pid::COOLANT_TEMPERATURE, Pid::FUEL_LEVEL])
        .unwrap();
    let values: Vec<_> = readings
        .iter()
        .map(|r| (r.unit, r.values()[0].quantity))
        .collect();
    let celsius = |value| Quantity::Number(value, "°C");
    assert_eq!(values, [(engine, celsius(50.0)), (gearbox, celsius(60.0))]);
    assert_eq!(car.current_all().unwrap().len(), 7);
    let status = car.status().unwrap();
    assert!(status[0].1.warning_lamp && !status[1].1.warning_lamp);
    assert!(
        status[0]
            .1
            .monitors
            .contains(&("fuel vapour system", false))
    );

    let codes = |car: &mut Obd, kind| -> Vec<String> {
        let dtcs = car.dtcs(kind).unwrap();
        dtcs.iter().map(ToString::to_string).collect()
    };
    let stored = codes(&mut car, DtcKind::Stored);
    if kind == Kind::Uds {
        assert_eq!(stored, ["P0133-11", "P0420-11", "U0100-11", "P0301-11"]);
        assert_eq!(codes(&mut car, DtcKind::Pending), ["P0133-11"]);
        assert_eq!(codes(&mut car, DtcKind::Permanent), ["P0133-11"]);
        assert!(car.freeze_frame(0).is_err());
    } else {
        assert_eq!(stored, ["P0133", "P0420", "U0100", "P0301"]);
        let frame = car.freeze_frame(0).unwrap();
        let text: Vec<_> = frame.iter().map(|r| r.values()[0].to_string()).collect();
        let expected = [
            "Fault code: P0133",
            "Coolant temperature: 50 °C",
            "Engine speed: 2500 /min",
        ];
        assert_eq!(text, expected);
    }
    if !is_can {
        assert!(codes(&mut car, DtcKind::Pending).is_empty());
        let permanent = car.dtcs(DtcKind::Permanent);
        assert!(matches!(permanent, Err(UdsError::Timeout)));
    }

    let tests = car.tests().unwrap();
    if is_can {
        assert_eq!(tests.len(), 3);
        assert!(tests[0].passed() && tests[1].passed() && !tests[2].passed());
        assert_eq!(tests[0].name(), Some("oxygen sensor"));
        let value = tests[0].scaled(tests[0].value).unwrap();
        assert_eq!(value.to_string(), "366 mV");
        let signed = (tests[1].test, tests[1].scaled(tests[1].value).unwrap());
        assert_eq!((signed.0, signed.1.to_string()), (0x80, "-10 ms".into()));
        let expected = [(engine, "CAL-1"), (engine, "CAL-2-IS-LONGER")];
        let calibrations = car.calibrations().unwrap();
        let calibrations: Vec<_> = calibrations.iter().map(|(u, t)| (*u, &**t)).collect();
        assert_eq!(calibrations, expected);
        let sums = car.calibration_checksums().unwrap();
        assert_eq!(sums, [(engine, 0x0102_0304), (engine, 0xABCD_EF01)]);
        assert_eq!(car.names().unwrap()[1].1, "ECM-EngineControl");
    } else {
        assert_eq!(tests.len(), 2);
        assert!(tests[0].passed() && !tests[1].passed());
    }
    assert_eq!(
        car.vin().unwrap().as_deref(),
        Some(&*String::from_utf8_lossy(VIN))
    );

    car.clear().unwrap();
    assert!(codes(&mut car, DtcKind::Stored).is_empty());
    if kind != Kind::Uds {
        assert!(car.freeze_frame(0).unwrap().is_empty());
    }
}

#[test]
fn a_car_with_11_bits() {
    check(Kind::Standard, None);
}

#[test]
fn a_car_with_29_bits() {
    check(Kind::Extended, None);
}

#[test]
fn a_car_with_uds() {
    check(Kind::Uds, None);
}

#[test]
fn a_car_before_can() {
    check(Kind::Header, Some(&[Identifiers::Kwp, Identifiers::Header]));
}

#[test]
fn a_car_with_kwp2000() {
    check(Kind::Kwp, Some(&[Identifiers::Kwp, Identifiers::Header]));
}

#[test]
fn refusals() {
    let config = wire();
    let nobody = Obd::connect(open(&config));
    assert!(matches!(nobody, Err(UdsError::Timeout)));
    let engine = Ecu {
        running: true,
        ..Ecu::engine()
    };
    drive(open(&config), Kind::Standard, vec![engine]);
    let mut car = Obd::connect(open(&config)).unwrap();
    let refused = car.clear().unwrap_err();
    assert_eq!(
        refused.code(),
        Some(canbus_uds::Nrc::CONDITIONS_NOT_CORRECT)
    );
    assert!(car.request(0x05, &[1, 1]).unwrap().is_empty());
    let long = car.request(0x09, &[0; 9]);
    assert!(matches!(long, Err(UdsError::Invalid(_))));
}

/// An ELM327 with the engine behind it. It knows only the commands it needs.
fn elm327(listener: &TcpListener, vpw: bool) {
    fn answer(engine: &mut Ecu, stream: &mut TcpStream, header: u32, line: &str, vpw: bool) {
        let data: Vec<u8> = (0..line.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&line[i..i + 2], 16).unwrap())
            .collect();
        let mut say = |head: &str, data: &[u8]| {
            let data: Vec<_> = data.iter().map(|b| format!("{b:02X}")).collect();
            write!(stream, "{head} {} \r", data.join(" ")).unwrap();
        };
        if vpw {
            // The simulation doesn't check the checksum that it adds.
            for message in engine.answer_short(&data) {
                let mut whole = vec![0x48, 0x6B, 0x10];
                whole.extend(message);
                whole.push(crc(&whole));
                say("", &whole);
            }
        } else if header == 0x7DF {
            let request = &data[1..=usize::from(data[0])];
            let Some(answer) = engine.answer(request) else {
                return;
            };
            if answer.len() < 8 {
                let mut frame = vec![u8::try_from(answer.len()).unwrap()];
                frame.extend(answer);
                frame.resize(8, 0x55);
                say("7E8", &frame);
            } else {
                panic!("the test only asks for what is short");
            }
        }
    }
    /// Of J1850, bit by bit.
    fn crc(bytes: &[u8]) -> u8 {
        let mut crc = 0xFF_u8;
        for byte in bytes {
            crc ^= byte;
            for _ in 0..8 {
                crc = if crc & 0x80 != 0 {
                    crc << 1 ^ 0x1D
                } else {
                    crc << 1
                };
            }
        }
        !crc
    }
    let (mut stream, _) = listener.accept().unwrap();
    let mut engine = Ecu::engine();
    let mut header = 0x7DF;
    let mut line = String::new();
    let mut byte = [0];
    let mut is_listening = false;
    while stream.read(&mut byte).is_ok_and(|n| n == 1) {
        // Anything stops it, and is not part of a command.
        if std::mem::take(&mut is_listening) {
            write!(stream, "STOPPED\r\r>").unwrap();
            continue;
        }
        if byte[0] != b'\r' {
            line.push(char::from(byte[0]));
            continue;
        }
        let command = std::mem::take(&mut line).replace(' ', "").to_uppercase();
        let reply = match &*command {
            "ATZ" | "ATWS" | "ATI" => "ELM327 v1.5",
            // It is no OBDLink.
            "STI" | "STDI" | "STN" => "?",
            "ATMA" => "",
            _ if command.starts_with("ATSH") => {
                header = u32::from_str_radix(&command[4..], 16).unwrap();
                "OK"
            }
            _ if command.starts_with("AT") => "OK",
            _ if command.starts_with("ST") => "?",
            "" => "",
            _ => {
                answer(&mut engine, &mut stream, header, &command, vpw);
                ""
            }
        };
        is_listening = command == "ATMA";
        let end = if is_listening { "" } else { "\r\r>" };
        if write!(stream, "{reply}{end}").is_err() {
            return;
        }
    }
}

fn through_an_elm327(interface: &str, vpw: bool) -> Obd {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let port = listener.local_addr().unwrap().port();
    thread::spawn(move || elm327(&listener, vpw));
    let config = format!("{interface}:socket://127.0.0.1:{port}");
    Obd::connect(canbus::open(config.parse().unwrap()).unwrap()).unwrap()
}

#[test]
fn through_an_elm327_on_can() {
    let mut car = through_an_elm327("elm327", false);
    let readings = car.current_all().unwrap();
    assert_eq!(readings.len(), 5);
    assert_eq!(
        readings[2].values()[0].to_string(),
        "Engine speed: 2500 /min"
    );
}

#[test]
fn through_an_elm327_before_can() {
    let mut car = through_an_elm327("elm327_vpw", true);
    assert_eq!(car.current_all().unwrap().len(), 5);
    assert_eq!(car.dtcs(DtcKind::Stored).unwrap().len(), 4);
    assert_eq!(car.vin().unwrap().as_deref(), Some("WVWZZZ1JZXW000001"));
}

#[test]
fn the_car_of_canexplorer() {
    let Some(folder) = std::env::var_os("CANEXPLORER_SOURCE") else {
        eprintln!("skipped: CANEXPLORER_SOURCE is not set");
        return;
    };
    let folder = PathBuf::from(folder);
    let script = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/python/canexplorer_obd.py"
    );
    let mut child = Command::new(folder.join(".venv/bin/python"))
        .arg(script)
        .arg(folder)
        .env("PYTHONDONTWRITEBYTECODE", "1")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let input = Mutex::new(child.stdin.take().unwrap());
    let mut output = BufReader::new(child.stdout.take().unwrap());
    let ask = move |request: &[u8]| {
        let request: Vec<_> = request.iter().map(|b| format!("{b:02x}")).collect();
        writeln!(input.lock().unwrap(), "{}", request.concat()).unwrap();
        let mut line = String::new();
        output.read_line(&mut line).unwrap();
        let line = line.trim();
        let digits = (0..line.len()).step_by(2);
        digits
            .map(|i| u8::from_str_radix(&line[i..i + 2], 16).unwrap())
            .collect::<Vec<_>>()
    };
    let config = wire();
    let bus: Arc<dyn Bus> = open(&config).into();
    thread::spawn(move || {
        let mut ask = ask;
        let id = |id| id::standard(id).unwrap();
        let mut link = Link::new(Address::normal(id(0x7E8), id(0x7E0)), Config::default()).unwrap();
        while let Ok(Some(msg)) = bus.recv(Some(ms(20_000))) {
            if let Some(request) = request(Kind::Standard, &msg.frame) {
                link.reset();
                link.send(&ask(&request)).unwrap();
            }
            link.on_frame(&msg.frame, ms(0));
            while let Some(frame) = link.poll_transmit(ms(0)) {
                bus.send(&frame, None).unwrap();
            }
        }
    });
    // The script takes a while to start.
    let mut car = (0..30).find_map(|_| Obd::connect(open(&config)).ok());
    let car = car.as_mut().unwrap();
    let mut values = Vec::new();
    for reading in car.current_all().unwrap() {
        values.extend(reading.values().iter().map(ToString::to_string));
    }
    let expected = [
        "Engine load: 66.667 %",
        "Coolant temperature: 50 °C",
        "Engine speed: 2500 /min",
        "Vehicle speed: 60 km/h",
        "Intake air temperature: 30 °C",
        "Throttle position: 25.098 %",
        "Fuel level: 50.196 %",
        "Supply voltage: 12.5 V",
    ];
    assert_eq!(values, expected);
    let codes: Vec<_> = car.dtcs(DtcKind::Stored).unwrap();
    let codes: Vec<_> = codes.iter().map(ToString::to_string).collect();
    assert_eq!(codes, ["P0133", "P0420"]);
    assert_eq!(car.dtcs(DtcKind::Pending).unwrap()[0].to_string(), "P0171");
    assert_eq!(car.vin().unwrap().as_deref(), Some("1HGCM82633A004352"));
    let (_, status) = &car.status().unwrap()[0];
    assert_eq!((status.warning_lamp, status.codes), (true, 2));
    car.clear().unwrap();
    assert!(car.dtcs(DtcKind::Stored).unwrap().is_empty());
    child.kill().unwrap();
    child.wait().unwrap();
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(256))]

    /// Whatever the data is, there is no panic.
    #[test]
    fn any_data_is_read(pid: u8, data in prop::collection::vec(any::<u8>(), 0..12)) {
        for value in Pid(pid).values(&data) {
            prop_assert!(!value.to_string().is_empty());
        }
    }
}
