//! The adapters that look like a serial port, against simulated ones in this file. They are
//! reached over TCP on every system, and through pseudo-terminals on Linux.
//!
//! The simulated adapters are strict: they panic at anything a real one may not understand.
#![cfg(all(
    feature = "gvret",
    feature = "robotell",
    feature = "seeedstudio",
    feature = "serial",
    feature = "slcan",
    feature = "usbcan_analyzer"
))]

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::io::{Read, Write};
use std::net::{Shutdown, TcpListener, TcpStream};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use canbus::conformance::Harness;
use canbus::{
    Bus, BusConfig, BusState, Capabilities, DataFrame, Error, ErrorKind, FdConfig, Frame,
    RemoteFrame, TimestampSource, id, open,
};

const SECOND: Option<Duration> = Some(Duration::from_secs(1));

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    Slcan,
    Serial,
    Robotell,
    Seeed,
    Gvret,
}

/// A frame on the simulated bus.
#[derive(Debug, Clone, Default)]
#[allow(clippy::struct_excessive_bools)] // independent flags
struct Wire {
    id: u32,
    extended: bool,
    remote: bool,
    fd: bool,
    brs: bool,
    /// Of a remote frame.
    dlc: u8,
    data: Vec<u8>,
    /// For adapters with several.
    bus: u8,
}

/// What the adapters have in common.
struct Hub {
    kind: Kind,
    start: Instant,
    /// Where frames go, by the number of the adapter.
    outputs: Mutex<BTreeMap<usize, Box<dyn Write + Send>>>,
    /// How many adapters have ever been ready.
    ready: AtomicUsize,
    /// Commands that set something, for the tests to look at.
    commands: Mutex<Vec<String>>,
}

/// Adapters of one kind on one CAN bus. Every connection is another one.
struct Adapters {
    hub: Arc<Hub>,
    interface: &'static str,
    port: u16,
    fd: bool,
}

impl Adapters {
    fn new(kind: Kind, interface: &'static str) -> Self {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        let hub = Arc::new(Hub {
            kind,
            start: Instant::now(),
            outputs: Mutex::default(),
            ready: AtomicUsize::new(0),
            commands: Mutex::default(),
        });
        thread::spawn({
            let hub = Arc::clone(&hub);
            move || {
                for (number, stream) in listener.incoming().enumerate() {
                    let stream = stream.unwrap();
                    stream.set_nodelay(true).unwrap();
                    let output = stream.try_clone().unwrap();
                    let hub = Arc::clone(&hub);
                    thread::spawn(move || hub.serve(number, stream, Box::new(output)));
                }
            }
        });
        Self {
            hub,
            interface,
            port,
            fd: false,
        }
    }

    fn with_fd(self) -> Self {
        Self { fd: true, ..self }
    }

    fn config(&self) -> BusConfig {
        BusConfig {
            fd: self.fd.then(FdConfig::default),
            ..BusConfig::new(self.interface, format!("socket://127.0.0.1:{}", self.port))
        }
    }

    /// Opens a bus and waits until its adapter is ready, as not all of them answer.
    fn open(&self, config: BusConfig) -> Box<dyn Bus> {
        let before = self.hub.ready.load(Ordering::SeqCst);
        let bus = open(config).unwrap();
        let end = Instant::now() + Duration::from_secs(5);
        while self.hub.ready.load(Ordering::SeqCst) == before {
            assert!(Instant::now() < end, "the adapter was not set up");
            thread::sleep(Duration::from_millis(1));
        }
        bus
    }

    fn commands(&self) -> Vec<String> {
        self.hub.commands.lock().unwrap().clone()
    }

    /// Waits for a command, as closing sends one that nobody waits for.
    fn wait_for_command(&self, command: &str) {
        let end = Instant::now() + Duration::from_secs(5);
        while !self.commands().iter().any(|c| c == command) {
            assert!(Instant::now() < end, "{:?}", self.commands());
            thread::sleep(Duration::from_millis(1));
        }
    }

    /// Sends bytes to every program.
    fn say(&self, bytes: &[u8]) {
        for output in self.hub.outputs.lock().unwrap().values_mut() {
            output.write_all(bytes).unwrap();
        }
    }
}

impl Harness for Adapters {
    fn open(&self, receive_own_messages: bool) -> Box<dyn Bus> {
        self.open(BusConfig {
            receive_own_messages,
            ..self.config()
        })
    }
}

impl Hub {
    fn serve(&self, number: usize, mut input: impl Read, output: Box<dyn Write + Send>) {
        // It is in `outputs` while the bus is open.
        let mut closed = Some(output);
        if self.kind == Kind::Serial {
            self.set_open(number, &mut closed, true);
        }
        let mut buffer = Vec::new();
        let mut chunk = [0; 256];
        while let Ok(n @ 1..) = input.read(&mut chunk) {
            buffer.extend_from_slice(&chunk[..n]);
            loop {
                let used = match self.kind {
                    Kind::Slcan => self.slcan(number, &mut closed, &buffer),
                    Kind::Serial => self.serial(number, &buffer),
                    Kind::Robotell => self.robotell(number, &mut closed, &buffer),
                    Kind::Seeed => self.seeed(number, &mut closed, &buffer),
                    Kind::Gvret => self.gvret(number, &mut closed, &buffer),
                };
                let Some(used) = used else { break };
                buffer.drain(..used);
            }
        }
        self.outputs.lock().unwrap().remove(&number);
    }

    fn set_open(&self, number: usize, closed: &mut Option<Box<dyn Write + Send>>, open: bool) {
        let mut outputs = self.outputs.lock().unwrap();
        if open {
            if let Some(output) = closed.take() {
                outputs.insert(number, output);
                self.ready.fetch_add(1, Ordering::SeqCst);
            }
        } else if let Some(output) = outputs.remove(&number) {
            *closed = Some(output);
        }
    }

    fn answer(&self, number: usize, closed: &mut Option<Box<dyn Write + Send>>, bytes: &[u8]) {
        let mut outputs = self.outputs.lock().unwrap();
        // The program may be gone.
        let _ = match closed {
            Some(output) => output.write_all(bytes),
            None => outputs.get_mut(&number).unwrap().write_all(bytes),
        };
    }

    fn command(&self, text: impl Into<String>) {
        self.commands.lock().unwrap().push(text.into());
    }

    /// Puts a frame on the bus. The lock is held, so that every adapter sees the same order.
    fn relay(&self, from: usize, wire: &Wire) {
        let bytes = self.received(wire);
        for (number, output) in self.outputs.lock().unwrap().iter_mut() {
            if *number != from {
                // One that is closing may not take it any more.
                let _ = output.write_all(&bytes);
            }
        }
    }

    /// How an adapter tells about a frame.
    fn received(&self, wire: &Wire) -> Vec<u8> {
        let len = u8::try_from(wire.data.len()).unwrap();
        match self.kind {
            Kind::Slcan => {
                let kind = match (wire.fd, wire.brs, wire.remote) {
                    (true, true, _) => 'b',
                    (true, false, _) => 'd',
                    (_, _, true) => 'r',
                    _ => 't',
                };
                let mut text = if wire.extended {
                    format!("{}{:08X}", kind.to_ascii_uppercase(), wire.id)
                } else {
                    format!("{kind}{:03X}", wire.id)
                };
                let dlc = if wire.remote { wire.dlc } else { fd_dlc(len) };
                let _ = write!(text, "{dlc:X}");
                for byte in &wire.data {
                    let _ = write!(text, "{byte:02X}");
                }
                text += "\r";
                text.into_bytes()
            }
            Kind::Serial => {
                let millis = u32::try_from(self.start.elapsed().as_millis()).unwrap() + 1;
                let mut bytes = vec![0xAA];
                bytes.extend(millis.to_le_bytes());
                bytes.push(if wire.remote { wire.dlc } else { len });
                let flags = u32::from(wire.extended) << 31 | u32::from(wire.remote) << 30;
                bytes.extend((wire.id | flags).to_le_bytes());
                bytes.extend(&wire.data);
                bytes.push(0xBB);
                bytes
            }
            Kind::Robotell => {
                let mut body = wire.id.to_le_bytes().to_vec();
                body.extend(&wire.data);
                body.resize(12, 0);
                body.extend([
                    if wire.remote { wire.dlc } else { len },
                    0,
                    wire.extended.into(),
                    wire.remote.into(),
                ]);
                robotell_bytes(body)
            }
            Kind::Seeed => {
                let dlc = if wire.remote { wire.dlc | 0x10 } else { len };
                let mut bytes = vec![0xAA, 0xC0 | u8::from(wire.extended) << 5 | dlc];
                let id = wire.id.to_le_bytes();
                bytes.extend(if wire.extended { &id[..] } else { &id[..2] });
                bytes.extend(&wire.data);
                bytes.push(0x55);
                bytes
            }
            Kind::Gvret => {
                let micros = self.start.elapsed().as_micros() & 0xFFFF_FFFF;
                let mut bytes = vec![0xF1, 0];
                bytes.extend(u32::try_from(micros).unwrap().to_le_bytes());
                bytes.extend((wire.id | u32::from(wire.extended) << 31).to_le_bytes());
                bytes.push(len | wire.bus << 4);
                bytes.extend(&wire.data);
                bytes.push(0);
                bytes
            }
        }
    }

    // Each takes one command from the start of the bytes, and says how long it was.

    fn slcan(
        &self,
        number: usize,
        closed: &mut Option<Box<dyn Write + Send>>,
        bytes: &[u8],
    ) -> Option<usize> {
        let end = bytes.iter().position(|b| *b == b'\r')?;
        let line = std::str::from_utf8(&bytes[..end]).unwrap();
        let Some(kind) = line.chars().next() else {
            self.answer(number, closed, b"\r");
            return Some(1);
        };
        if "tTrRdDbB".contains(kind) {
            assert!(closed.is_none(), "{line} while closed");
            let lower = kind.to_ascii_lowercase();
            let digits = if kind == lower { 3 } else { 8 };
            let dlc = u8::from_str_radix(&line[1 + digits..2 + digits], 16).unwrap();
            let data: Vec<u8> = (2 + digits..line.len())
                .step_by(2)
                .map(|i| u8::from_str_radix(&line[i..i + 2], 16).unwrap())
                .collect();
            if lower == 'r' {
                assert!(data.is_empty());
            } else {
                assert_eq!(fd_dlc(u8::try_from(data.len()).unwrap()), dlc, "{line}");
            }
            let wire = Wire {
                id: u32::from_str_radix(&line[1..=digits], 16).unwrap(),
                extended: kind != lower,
                remote: lower == 'r',
                fd: "db".contains(lower),
                brs: lower == 'b',
                dlc,
                data,
                bus: 0,
            };
            self.relay(number, &wire);
            self.answer(number, closed, if kind == lower { b"z\r" } else { b"Z\r" });
            return Some(end + 1);
        }
        self.command(line);
        match line {
            // Refused while it is closed, as by the CANUSB.
            "C" if closed.is_some() => self.answer(number, closed, b"\x07"),
            "C" => {
                self.set_open(number, closed, false);
                self.answer(number, closed, b"\r");
            }
            "O" | "L" => {
                self.answer(number, closed, b"\r");
                self.set_open(number, closed, true);
            }
            // As if it had no such bitrate.
            "S9" => self.answer(number, closed, b"\x07"),
            _ => {
                assert!(closed.is_some(), "{line} while open");
                assert!("SsYZ".contains(kind), "{line}");
                self.answer(number, closed, b"\r");
            }
        }
        Some(end + 1)
    }

    fn serial(&self, number: usize, bytes: &[u8]) -> Option<usize> {
        let header = bytes.get(..10)?;
        assert_eq!(header[0], 0xAA);
        assert_ne!(header[1..5], [0; 4]);
        let id = u32::from_le_bytes(header[6..].try_into().unwrap());
        let len = usize::from(header[5]);
        let rest = bytes.get(10..=10 + len)?;
        assert_eq!(rest[len], 0xBB);
        let remote = id >> 30 & 1 == 1;
        let wire = Wire {
            id: id & 0x1FFF_FFFF,
            extended: id >> 31 == 1,
            remote,
            dlc: header[5],
            data: if remote {
                Vec::new()
            } else {
                rest[..len].to_vec()
            },
            ..Wire::default()
        };
        self.relay(number, &wire);
        Some(11 + len)
    }

    fn robotell(
        &self,
        number: usize,
        closed: &mut Option<Box<dyn Write + Send>>,
        bytes: &[u8],
    ) -> Option<usize> {
        assert_eq!(bytes.first()?, &0xAA);
        assert_eq!(bytes.get(1)?, &0xAA);
        let mut body = Vec::new();
        let mut end = 2;
        while *bytes.get(end)? != 0x55 {
            end += usize::from(bytes[end] == 0xA5);
            body.push(*bytes.get(end)?);
            end += 1;
        }
        assert_eq!(bytes.get(end + 1)?, &0x55);
        assert_eq!(body.len(), 17);
        let sum = body.pop().unwrap();
        assert_eq!(sum, body.iter().fold(0u8, |sum, b| sum.wrapping_add(*b)));
        let id = u32::from_le_bytes(body[..4].try_into().unwrap());
        let (len, remote) = (body[12], body[15] == 1);
        if body[13] == 0xFF {
            let value = u32::from_le_bytes(body[4..8].try_into().unwrap());
            self.command(format!("{id:X}={value}"));
            if remote {
                body[4..12].copy_from_slice(&id.to_be_bytes().repeat(2));
            }
            self.answer(number, closed, &robotell_bytes(body));
            if id == 0x01FF_FFF1 {
                // The last thing it is asked.
                self.set_open(number, closed, true);
            }
        } else {
            let data = &body[4..12];
            let wire = Wire {
                id,
                extended: body[14] == 1,
                remote,
                dlc: len,
                data: if remote {
                    Vec::new()
                } else {
                    data[..len.into()].to_vec()
                },
                ..Wire::default()
            };
            self.relay(number, &wire);
        }
        Some(end + 2)
    }

    fn seeed(
        &self,
        number: usize,
        closed: &mut Option<Box<dyn Write + Send>>,
        bytes: &[u8],
    ) -> Option<usize> {
        let info = *bytes.get(1)?;
        assert_eq!(bytes[0], 0xAA);
        if info == 0x55 {
            let command = bytes.get(..20)?;
            let sum: u32 = command[2..19].iter().map(|b| u32::from(*b)).sum();
            assert_eq!(sum & 0xFF, u32::from(command[19]));
            self.command(format!("{command:02X?}"));
            self.set_open(number, closed, true);
            return Some(20);
        }
        assert_eq!(info & 0xC0, 0xC0);
        let extended = info & 0x20 != 0;
        let start = if extended { 6 } else { 4 };
        let mut id = [0; 4];
        id[..start - 2].copy_from_slice(bytes.get(2..start)?);
        let remote = info & 0x10 != 0;
        let len = if remote { 0 } else { usize::from(info & 0x0F) };
        let rest = bytes.get(start..=start + len)?;
        assert_eq!(rest[len], 0x55);
        let wire = Wire {
            id: u32::from_le_bytes(id),
            extended,
            remote,
            dlc: info & 0x0F,
            data: rest[..len].to_vec(),
            ..Wire::default()
        };
        self.relay(number, &wire);
        Some(start + len + 1)
    }

    fn gvret(
        &self,
        number: usize,
        closed: &mut Option<Box<dyn Write + Send>>,
        bytes: &[u8],
    ) -> Option<usize> {
        if *bytes.first()? == 0xE7 {
            self.answer(number, closed, b"some text\r\n");
            return Some(1);
        }
        let command = *bytes.get(1)?;
        assert_eq!(bytes[0], 0xF1);
        match command {
            0x00 => {
                let header = bytes.get(2..8)?;
                let id = u32::from_le_bytes(header[..4].try_into().unwrap());
                let len = usize::from(header[5]);
                let rest = bytes.get(8..=8 + len)?;
                let wire = Wire {
                    id: id & 0x1FFF_FFFF,
                    extended: id >> 31 == 1,
                    data: rest[..len].to_vec(),
                    bus: header[4],
                    ..Wire::default()
                };
                self.relay(number, &wire);
                return Some(9 + len);
            }
            0x05 => {
                let speeds = bytes.get(2..10)?;
                self.command(format!("{speeds:02X?}"));
                return Some(10);
            }
            0x06 => {
                // 500 and 250 kbit/s, the second one off.
                self.answer(
                    number,
                    closed,
                    &[0xF1, 6, 1, 0x20, 0xA1, 7, 0, 0, 0x90, 0xD0, 3, 0],
                );
                self.set_open(number, closed, true);
            }
            0x07 => self.answer(number, closed, &[0xF1, 7, 0x8A, 2, 1, 0, 0, 0]),
            0x09 => {
                self.command("keepalive");
                self.answer(number, closed, &[0xF1, 9, 0xDE, 0xAD]);
            }
            0x0C => self.answer(number, closed, &[0xF1, 0x0C, 3]),
            _ => panic!("command {command:02X}"),
        }
        Some(2)
    }
}

fn robotell_bytes(mut body: Vec<u8>) -> Vec<u8> {
    body.push(body.iter().fold(0, |sum: u8, b| sum.wrapping_add(*b)));
    let mut bytes = vec![0xAA, 0xAA];
    for byte in body {
        if [0xAA, 0x55, 0xA5].contains(&byte) {
            bytes.push(0xA5);
        }
        bytes.push(byte);
    }
    bytes.extend([0x55, 0x55]);
    bytes
}

fn fd_dlc(len: u8) -> u8 {
    match len {
        0..=8 => len,
        _ => {
            9 + u8::try_from(
                [12, 16, 20, 24, 32, 48, 64]
                    .iter()
                    .position(|l| *l == len)
                    .unwrap(),
            )
            .unwrap()
        }
    }
}

fn data(raw: u16, bytes: &[u8]) -> Frame {
    DataFrame::new(id::standard(raw).unwrap(), bytes)
        .unwrap()
        .into()
}

fn remote(raw: u16, dlc: u8) -> Frame {
    RemoteFrame::new(id::standard(raw).unwrap(), dlc)
        .unwrap()
        .into()
}

fn refused(config: BusConfig) -> Error {
    open(config).err().expect("an error")
}

fn next(bus: &dyn Bus) -> canbus::Message {
    bus.recv(SECOND).unwrap().expect("a message")
}

/// What every one of them does when the adapter is unplugged: messages that arrived are
/// still delivered, and then it is closed.
fn check_unplugged(adapters: &Adapters) {
    let proxy = Proxy::new(adapters);
    let bus = adapters.open(proxy.config(adapters));
    let sender = adapters.open(adapters.config());
    sender.send(&data(3, &[3]), SECOND).unwrap();
    thread::sleep(Duration::from_millis(100));
    proxy.unplug();
    assert_eq!(next(&*bus).frame, data(3, &[3]));
    assert_eq!(bus.recv(SECOND).unwrap_err().kind(), ErrorKind::Closed);
    let err = bus.send(&data(4, &[]), SECOND).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Closed);
}

/// Something in between that can break the connection.
struct Proxy {
    port: u16,
    stream: Arc<Mutex<Option<TcpStream>>>,
}

impl Proxy {
    fn new(adapters: &Adapters) -> Self {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        let stream = Arc::<Mutex<Option<TcpStream>>>::default();
        let target = adapters.port;
        thread::spawn({
            let stream = Arc::clone(&stream);
            move || {
                let (program, _) = listener.accept().unwrap();
                let adapter = TcpStream::connect(("127.0.0.1", target)).unwrap();
                *stream.lock().unwrap() = Some(program.try_clone().unwrap());
                let (mut from, mut to) =
                    (program.try_clone().unwrap(), adapter.try_clone().unwrap());
                thread::spawn(move || std::io::copy(&mut from, &mut to));
                let (mut from, mut to) = (adapter, program);
                let _ = std::io::copy(&mut from, &mut to);
            }
        });
        Self { port, stream }
    }

    fn config(&self, adapters: &Adapters) -> BusConfig {
        BusConfig {
            channel: format!("socket://127.0.0.1:{}", self.port),
            ..adapters.config()
        }
    }

    fn unplug(&self) {
        let stream = self.stream.lock().unwrap();
        stream.as_ref().unwrap().shutdown(Shutdown::Both).unwrap();
    }
}

mod slcan {
    use super::*;

    fn adapters() -> Adapters {
        Adapters::new(Kind::Slcan, "slcan")
    }

    mod classic {
        use super::*;

        canbus::conformance_tests!(adapters());
    }

    mod fd {
        use super::*;

        canbus::conformance_tests!(adapters().with_fd());
    }

    #[test]
    fn settings() {
        let adapters = adapters();
        let bus = adapters.open(
            BusConfig {
                bitrate: Some(250_000),
                ..adapters.config()
            }
            .with_extra("listen_only", true)
            .with_extra("timestamps", true),
        );
        assert_eq!(adapters.commands(), ["C", "S5", "Z1", "L"]);
        assert_eq!(bus.info().bitrate, Some(250_000));
        assert_eq!(bus.state().unwrap(), BusState::ListenOnly);
        let err = bus.send(&data(1, &[]), SECOND).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::Operation);
        assert!(
            bus.info()
                .capabilities
                .contains(Capabilities::HARDWARE_TIMESTAMPS)
        );
        // 40 ms apart, over the end of its minute.
        adapters.say(b"t0010EA4C\rt00100014\r");
        let (first, second) = (next(&*bus), next(&*bus));
        assert_eq!(first.timestamp.source(), TimestampSource::Hardware);
        let apart = second.timestamp.as_nanos() - first.timestamp.as_nanos();
        assert_eq!(apart, 40_000_000);
        drop(bus);
        let end = Instant::now() + Duration::from_secs(5);
        while adapters.commands().last().unwrap() != "C" {
            assert!(Instant::now() < end);
        }
        let _registers = adapters.open(adapters.config().with_extra("btr", "031C"));
        assert!(adapters.commands().contains(&"s031C".to_owned()));
    }

    #[test]
    fn a_refused_bitrate() {
        let config = BusConfig {
            bitrate: Some(83_300),
            ..adapters().config()
        };
        let err = refused(config);
        assert_eq!(err.kind(), ErrorKind::Initialization);
        assert!(err.to_string().contains("bit timing"), "{err}");
    }

    #[test]
    fn unplugged() {
        check_unplugged(&adapters());
    }

    #[test]
    fn urls() {
        for (channel, kind) in [
            ("rfc2217://localhost:1", ErrorKind::Unsupported),
            ("", ErrorKind::InvalidInput),
            ("socket://127.0.0.1", ErrorKind::Initialization),
        ] {
            let err = refused(BusConfig::new("slcan", channel));
            assert_eq!(err.kind(), kind, "{err}");
        }
    }
}

mod serial {
    use super::*;

    fn adapters() -> Adapters {
        Adapters::new(Kind::Serial, "serial")
    }

    canbus::conformance_tests!(adapters());

    #[test]
    fn times_and_garbage() {
        let adapters = adapters();
        let bus = adapters.open(adapters.config());
        adapters
            .say(b"\xAA\xE8\x03\0\0\0\x01\0\0\0\xBBgarbage\xAA\xAA\x4C\x04\0\0\0\x02\0\0\0\xBB");
        let (first, second) = (next(&*bus), next(&*bus));
        assert_eq!(first.timestamp.source(), TimestampSource::Hardware);
        let apart = second.timestamp.as_nanos() - first.timestamp.as_nanos();
        assert_eq!(apart, 100_000_000);
        adapters.say(b"\xAA\0\0\0\0\0\x01\0\0\0\xBB");
        assert_eq!(next(&*bus).timestamp.source(), TimestampSource::Software);
    }

    #[test]
    fn unplugged() {
        check_unplugged(&adapters());
    }
}

mod robotell {
    use super::*;

    fn adapters() -> Adapters {
        Adapters::new(Kind::Robotell, "robotell")
    }

    canbus::conformance_tests!(adapters());

    #[test]
    fn settings() {
        let adapters = adapters();
        let bus = adapters.open(BusConfig {
            bitrate: Some(1_000_000),
            ..adapters.config()
        });
        let expected = ["1FFFEC0=0", "1FFFED0=1000000", "1FFFFF0=0", "1FFFFF1=0"];
        assert_eq!(adapters.commands(), expected);
        let device = bus.info().device.as_deref().unwrap();
        assert!(
            device.contains("01FFFFF001FFFFF001FFFFF101FFFFF1"),
            "{device}"
        );
        let fast = BusConfig {
            bitrate: Some(1_000_001),
            ..adapters.config()
        };
        assert_eq!(refused(fast).kind(), ErrorKind::InvalidInput);
    }

    #[test]
    fn unplugged() {
        check_unplugged(&adapters());
    }
}

mod seeedstudio {
    use super::*;

    fn adapters() -> Adapters {
        Adapters::new(Kind::Seeed, "seeedstudio")
    }

    canbus::conformance_tests!(adapters());

    #[test]
    fn settings() {
        let adapters = adapters();
        let bus = adapters.open(
            BusConfig {
                bitrate: Some(125_000),
                ..adapters.config()
            }
            .with_extra("operation_mode", "silent"),
        );
        let command =
            "[AA, 55, 12, 07, 01, 00, 00, 00, 00, 00, 00, 00, 00, 02, 01, 00, 00, 00, 00, 1D]";
        assert_eq!(adapters.commands(), [command]);
        let err = bus.send(&data(1, &[]), SECOND).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::Operation);
    }

    #[test]
    fn unplugged() {
        check_unplugged(&adapters());
    }
}

mod usbcan_analyzer {
    use super::*;

    fn adapters() -> Adapters {
        Adapters::new(Kind::Seeed, "usbcan_analyzer")
    }

    canbus::conformance_tests!(adapters());

    #[test]
    fn remote_frames_are_only_received() {
        let adapters = adapters();
        let bus = adapters.open(adapters.config());
        let err = bus.send(&remote(1, 2), SECOND).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::Unsupported);
        adapters.say(&[0xAA, 0xD2, 1, 0, 0x55]);
        assert_eq!(next(&*bus).frame, remote(1, 2));
    }
}

mod gvret {
    use super::*;

    fn adapters() -> Adapters {
        Adapters::new(Kind::Gvret, "gvret")
    }

    canbus::conformance_tests!(adapters());

    #[test]
    fn several_buses() {
        let adapters = adapters();
        let on = |bus: u8| BusConfig {
            channel: format!("{}@{bus}", adapters.config().channel),
            ..adapters.config()
        };
        let first = adapters.open(adapters.config());
        let second = adapters.open(on(1));
        let other_second = adapters.open(on(1));
        assert_eq!(first.info().bitrate, Some(500_000));
        assert_eq!(second.info().bitrate, Some(250_000));
        assert!(second.info().channel.ends_with("@1"));
        assert!(first.info().device.as_deref().unwrap().contains("650"));

        second.send(&data(1, &[1]), SECOND).unwrap();
        assert_eq!(next(&*other_second).frame, data(1, &[1]));
        let nothing = first.recv(Some(Duration::from_millis(100))).unwrap();
        assert!(nothing.is_none());
        assert!(!adapters.commands().iter().any(|c| c.starts_with('[')));

        // Only this bus is set. The other keeps what it has.
        let _set = adapters.open(BusConfig {
            bitrate: Some(125_000),
            ..on(1).with_extra("listen_only", true)
        });
        adapters.wait_for_command("[20, A1, 07, C0, 48, E8, 01, E0]");

        let err = refused(on(3));
        assert_eq!(err.kind(), ErrorKind::Initialization);
        assert!(err.to_string().contains("no bus 3"), "{err}");
        // The third has no settings.
        let _third = adapters.open(on(2));
        let set = BusConfig {
            bitrate: Some(125_000),
            ..on(2)
        };
        assert_eq!(refused(set).kind(), ErrorKind::Initialization);
    }

    #[test]
    fn signs_of_life() {
        let adapters = adapters();
        let _bus = adapters.open(adapters.config());
        adapters.wait_for_command("keepalive");
    }

    #[test]
    fn nobody_answers() {
        // It takes connections, but says nothing.
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let config = BusConfig {
            channel: format!("socket://{}", listener.local_addr().unwrap()),
            ..adapters().config()
        }
        .with_extra("timeout", 0.2);
        let err = refused(config);
        assert_eq!(err.kind(), ErrorKind::Initialization);
        assert!(err.to_string().contains("no adapter"), "{err}");
    }

    #[test]
    fn remote_frames_are_refused() {
        let adapters = adapters();
        let bus = adapters.open(adapters.config());
        let err = bus.send(&remote(1, 2), SECOND).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::Unsupported);
    }

    #[test]
    fn unplugged() {
        check_unplugged(&adapters());
    }
}

/// A real serial port as far as the backends can tell, except that it has no speed.
#[cfg(target_os = "linux")]
mod pseudo_terminal {
    use std::fs::OpenOptions;
    use std::os::unix::fs::OpenOptionsExt;

    use serialport::{SerialPort, TTYPort};

    use super::*;

    /// Connects a new pseudo-terminal to an adapter, and returns its name.
    fn plug_in(adapters: &Adapters) -> String {
        static NUMBER: AtomicUsize = AtomicUsize::new(1000);
        let (mut adapter, program) = TTYPort::pair().unwrap();
        let name = program.name().unwrap();
        // While one side is open, the other can be opened again. Not as a port, which would
        // lock it.
        let keep = OpenOptions::new()
            .read(true)
            .custom_flags(0o400) // O_NOCTTY
            .open(&name)
            .unwrap();
        drop(program);
        adapter.set_timeout(Duration::from_secs(60)).unwrap();
        let output = adapter.try_clone_native().unwrap();
        let hub = Arc::clone(&adapters.hub);
        thread::spawn(move || {
            let _keep = keep;
            let number = NUMBER.fetch_add(1, Ordering::SeqCst);
            hub.serve(number, adapter, Box::new(output));
        });
        name
    }

    fn exchange(kind: Kind, interface: &'static str) {
        let adapters = Adapters::new(kind, interface);
        let config = |channel| BusConfig {
            channel,
            ..adapters.config()
        };
        let bus = adapters.open(config(plug_in(&adapters)));
        let other = adapters.open(adapters.config());
        // Every byte has to get through, also those that mean something to a terminal.
        for start in (0..=u8::MAX).step_by(8) {
            let bytes: Vec<u8> = (start..=start + 7).collect();
            bus.send(&data(start.into(), &bytes), SECOND).unwrap();
            assert_eq!(next(&*other).frame, data(start.into(), &bytes));
            other.send(&data(start.into(), &bytes), SECOND).unwrap();
            assert_eq!(next(&*bus).frame, data(start.into(), &bytes));
        }
        // What was sent last still gets there.
        for i in 0..100 {
            bus.send(&data(i, &[7; 8]), SECOND).unwrap();
        }
        drop(bus);
        for i in 0..100 {
            assert_eq!(next(&*other).frame, data(i, &[7; 8]));
        }
    }

    #[test]
    fn slcan() {
        exchange(Kind::Slcan, "slcan");
    }

    #[test]
    fn serial() {
        exchange(Kind::Serial, "serial");
    }

    #[test]
    fn robotell() {
        exchange(Kind::Robotell, "robotell");
    }

    #[test]
    fn seeedstudio() {
        exchange(Kind::Seeed, "seeedstudio");
    }

    #[test]
    fn usbcan_analyzer() {
        exchange(Kind::Seeed, "usbcan_analyzer");
    }

    #[test]
    fn gvret() {
        exchange(Kind::Gvret, "gvret");
    }
}
