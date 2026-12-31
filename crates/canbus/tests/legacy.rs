//! ELM327 adapters and J1708, against simulated ones in this file. They are reached over TCP
//! on every system, and through pseudo-terminals on Linux.
//!
//! The simulated adapters are strict: they panic at anything a real one may not understand.
//! Plain K-Line cables have their tests in the crate.
#![cfg(all(
    feature = "elm327",
    feature = "elm327_kline",
    feature = "elm327_vpw",
    feature = "j1708"
))]

use std::collections::BTreeMap;
use std::io::{self, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use canbus::conformance::{self, Harness};
use canbus::legacy::AsCan;
use canbus::legacy::elm327::Elm327Config;
use canbus::legacy::j1708::{J1708Bus as _, J1708Config, J1708Event, J1708Message};
use canbus::legacy::j1850::{J1850Bus as _, J1850Frame, VpwConfig};
use canbus::legacy::kline::{Elm327KLineConfig, KLineFrame, KLineLink as _};
use canbus::{
    Bus, BusConfig, BusState, DataFrame, Direction, Error, ErrorClass, ErrorKind, FdConfig, Frame,
    RemoteFrame, Value, id, open,
};

const SECOND: Option<Duration> = Some(Duration::from_secs(1));
const TICK: Duration = Duration::from_millis(5);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Model {
    Elm327,
    /// Knows neither `AT PB` nor `AT D1`.
    Old,
    ObdLink,
}

/// Something on the simulated bus.
#[derive(Debug, Clone)]
enum Wire {
    Can {
        id: u32,
        extended: bool,
        remote: Option<u8>,
        data: Vec<u8>,
    },
    /// With its checksum.
    Header(Vec<u8>),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Mode {
    Prompt,
    Monitor,
    /// After sending.
    Responses(Instant),
}

#[allow(clippy::struct_excessive_bools)] // independent settings
struct Adapter {
    output: Box<dyn Write + Send>,
    model: Model,
    mode: Mode,
    echo: bool,
    headers: bool,
    spaces: bool,
    dlc: bool,
    raw: bool,
    long: bool,
    protocol: char,
    /// Of protocol B.
    options: Option<(u8, u8)>,
    priority: u8,
    header: u32,
    header_len: usize,
    filter: bool,
    acknowledge: bool,
}

impl Adapter {
    fn new(model: Model, output: Box<dyn Write + Send>) -> Self {
        Self {
            output,
            model,
            mode: Mode::Prompt,
            echo: true,
            headers: false,
            spaces: true,
            dlc: false,
            raw: false,
            long: false,
            protocol: '0',
            options: None,
            priority: 0x18,
            header: 0x7DF,
            header_len: 3,
            filter: false,
            acknowledge: false,
        }
    }

    fn say(&mut self, text: &str) {
        // It may be unplugged.
        let _ = self.output.write_all(text.as_bytes());
    }

    fn prompt(&mut self, text: &str) {
        self.mode = Mode::Prompt;
        self.say(&format!("{text}\r\r>"));
    }

    fn sends_extended(&self) -> bool {
        match self.protocol {
            'B' => self.options.unwrap().0 & 0x80 == 0,
            '6' | '8' => false,
            '7' | '9' => true,
            other => panic!("protocol {other}"),
        }
    }

    fn show(&mut self, wire: &Wire) {
        if self.mode == Mode::Prompt {
            return; // missed
        }
        assert!(self.headers && self.spaces);
        let hex = |bytes: &[u8]| {
            let bytes: Vec<String> = bytes.iter().map(|b| format!("{b:02X}")).collect();
            bytes.join(" ")
        };
        let line = match wire {
            Wire::Header(bytes) => {
                assert!(self.long);
                hex(bytes)
            }
            Wire::Can {
                id,
                extended,
                remote,
                data,
            } => {
                assert!(self.raw);
                let mut parts = vec![if *extended {
                    hex(&id.to_be_bytes())
                } else {
                    format!("{id:03X}")
                }];
                if self.dlc {
                    parts.push(format!("{:X}", remote.map_or(data.len(), Into::into)));
                }
                match remote {
                    Some(_) => parts.push("RTR".into()),
                    None => parts.push(hex(data)),
                }
                parts.join(" ")
            }
        };
        self.say(&format!("{line} \r"));
    }
}

/// Adapters on one bus. Every connection is another one.
struct Hub {
    model: Model,
    adapters: Mutex<BTreeMap<usize, Adapter>>,
    commands: Mutex<Vec<String>>,
    /// What sending says instead of working.
    failure: Mutex<Option<&'static str>>,
}

struct Elms {
    hub: Arc<Hub>,
    interface: &'static str,
    suffix: &'static str,
    port: u16,
}

fn parse_hex(text: &str) -> Vec<u8> {
    assert!(text.len() % 2 == 0, "{text}");
    (0..text.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&text[i..i + 2], 16).unwrap())
        .collect()
}

fn sum(bytes: &[u8]) -> u8 {
    bytes.iter().fold(0, |sum, b| sum.wrapping_add(*b))
}

/// Of J1850, bit by bit.
fn crc(bytes: &[u8]) -> u8 {
    let mut crc = 0xFF_u8;
    for bit in bytes
        .iter()
        .flat_map(|b| (0..8).rev().map(move |i| b >> i & 1))
    {
        let top = crc >> 7;
        crc <<= 1;
        if top != bit {
            crc ^= 0x1D;
        }
    }
    !crc
}

impl Elms {
    fn new(model: Model, interface: &'static str) -> Self {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        let hub = Arc::new(Hub {
            model,
            adapters: Mutex::default(),
            commands: Mutex::default(),
            failure: Mutex::default(),
        });
        thread::spawn({
            let hub = Arc::clone(&hub);
            move || {
                for stream in listener.incoming() {
                    let stream = stream.unwrap();
                    stream.set_nodelay(true).unwrap();
                    stream.set_read_timeout(Some(TICK)).unwrap();
                    let output = stream.try_clone().unwrap();
                    let hub = Arc::clone(&hub);
                    thread::spawn(move || hub.serve(stream, Box::new(output)));
                }
            }
        });
        Self {
            hub,
            interface,
            suffix: "",
            port,
        }
    }

    fn address(&self) -> String {
        format!("socket://127.0.0.1:{}", self.port)
    }

    fn config(&self) -> BusConfig {
        BusConfig::new(self.interface, self.address() + self.suffix)
    }

    /// Opens something and waits until its adapter listens.
    fn listening<T>(&self, open: impl FnOnce() -> T) -> T {
        let count = || {
            let adapters = self.hub.adapters.lock().unwrap();
            adapters
                .values()
                .filter(|a| a.mode == Mode::Monitor)
                .count()
        };
        // Those of buses that were closed are gone soon.
        let before = self.settled();
        let opened = open();
        let end = Instant::now() + Duration::from_secs(5);
        while count() <= before {
            assert!(Instant::now() < end, "the adapter doesn't listen");
            thread::sleep(Duration::from_millis(1));
        }
        opened
    }

    /// Waits until every adapter listens, and returns how many there are.
    fn settled(&self) -> usize {
        let end = Instant::now() + Duration::from_secs(5);
        loop {
            let modes: Vec<Mode> = {
                let adapters = self.hub.adapters.lock().unwrap();
                adapters.values().map(|a| a.mode).collect()
            };
            if modes.iter().all(|m| *m == Mode::Monitor) {
                return modes.len();
            }
            assert!(Instant::now() < end, "an adapter doesn't listen: {modes:?}");
            thread::sleep(Duration::from_millis(1));
        }
    }

    fn open(&self, config: BusConfig) -> Box<dyn Bus> {
        self.listening(|| open(config).unwrap())
    }

    fn put(&self, wire: &Wire) {
        self.hub.relay(None, wire);
    }

    fn say(&self, text: &str) {
        for adapter in self.hub.adapters.lock().unwrap().values_mut() {
            adapter.say(text);
        }
    }

    fn fail(&self, failure: Option<&'static str>) {
        *self.hub.failure.lock().unwrap() = failure;
    }

    fn commands(&self) -> Vec<String> {
        self.hub.commands.lock().unwrap().clone()
    }

    fn knows(&self, command: &str) -> bool {
        self.commands().iter().any(|c| c == command)
    }
}

impl Harness for Elms {
    fn open(&self, receive_own_messages: bool) -> Box<dyn Bus> {
        self.open(
            self.config()
                .with_receive_own_messages(receive_own_messages),
        )
    }
}

impl Hub {
    fn serve(&self, mut input: impl Read, output: Box<dyn Write + Send>) {
        static NUMBER: AtomicUsize = AtomicUsize::new(0);
        let number = NUMBER.fetch_add(1, Ordering::SeqCst);
        let adapter = Adapter::new(self.model, output);
        self.adapters.lock().unwrap().insert(number, adapter);
        let with = |f: &mut dyn FnMut(&mut Adapter)| {
            f(self.adapters.lock().unwrap().get_mut(&number).unwrap());
        };
        let mut line = String::new();
        let mut byte = [0];
        loop {
            match input.read(&mut byte) {
                Ok(0) => break,
                Ok(_) => {}
                Err(e)
                    if matches!(
                        e.kind(),
                        io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock
                    ) =>
                {
                    with(&mut |a| {
                        if matches!(a.mode, Mode::Responses(end) if end < Instant::now()) {
                            a.prompt("NO DATA");
                        }
                    });
                    continue;
                }
                Err(_) => break,
            }
            let mut interrupted = false;
            with(&mut |a| {
                if a.mode != Mode::Prompt {
                    a.prompt("STOPPED");
                    interrupted = true;
                }
            });
            // What interrupts is not part of a command.
            if interrupted {
                continue;
            }
            match byte[0] {
                b'\r' => {
                    let command = std::mem::take(&mut line).trim_start().to_owned();
                    self.commands.lock().unwrap().push(command.clone());
                    self.command(number, &command);
                }
                byte => line.push(byte.into()),
            }
        }
        self.adapters.lock().unwrap().remove(&number);
    }

    #[allow(clippy::too_many_lines)] // one arm per command
    fn command(&self, number: usize, command: &str) {
        let mut adapters = self.adapters.lock().unwrap();
        let a = adapters.get_mut(&number).unwrap();
        if a.echo {
            a.say(&format!("{command}\r"));
        }
        let tight: String = command.split_whitespace().collect();
        let known = |yes: bool| if yes { "OK" } else { "?" };
        let old = a.model == Model::Old;
        let stn = a.model == Model::ObdLink;
        let answer = match tight.as_str() {
            "ATZ" => {
                let output = std::mem::replace(&mut a.output, Box::new(io::sink()));
                *a = Adapter::new(a.model, output);
                "\r\rELM327 v1.4b"
            }
            "ATE0" => {
                a.echo = false;
                "OK"
            }
            "ATH1" => {
                a.headers = true;
                "OK"
            }
            "STI" if stn => "STN1170 v4.2.0",
            "ATCAF0" => {
                a.raw = true;
                "OK"
            }
            "ATAL" => {
                a.long = true;
                "OK"
            }
            "ATD1" => {
                a.dlc = !old;
                known(!old)
            }
            "ATL0" | "ATS1" | "ATV1" | "ATR1" | "ATCF000" | "ATCM000" | "ATCF00000000"
            | "ATCM00000000" => "OK",
            "ATCSM0" => {
                a.acknowledge = true;
                "OK"
            }
            "ATCSM1" => {
                a.acknowledge = false;
                "OK"
            }
            "STFAC" if stn => {
                a.filter = false;
                "OK"
            }
            "STFPA000,000" if stn => {
                a.filter = true;
                "OK"
            }
            "STCMM1" | "STCMM0" if stn => {
                a.acknowledge = tight.ends_with('1');
                "OK"
            }
            "ATMA" => {
                assert!(!(stn && a.raw), "it would take everything for ISO 15765");
                assert_ne!(a.protocol, '0');
                a.mode = Mode::Monitor;
                return;
            }
            "STM" if stn => {
                assert!(a.filter, "nothing would be received");
                a.mode = Mode::Monitor;
                return;
            }
            other => {
                if let Some(rest) = other.strip_prefix("ATPB") {
                    let bytes = parse_hex(rest);
                    assert_eq!(bytes[0] & 0x60, 0x60);
                    a.options = (!old).then_some((bytes[0], bytes[1]));
                    known(!old)
                } else if let Some(rest) = other.strip_prefix("ATSP") {
                    assert!("23456789B".contains(rest) && rest.len() == 1);
                    a.protocol = rest.chars().next().unwrap();
                    a.filter = false;
                    "OK"
                } else if let Some(rest) = other.strip_prefix("ATCP") {
                    a.priority = u8::from_str_radix(rest, 16).unwrap();
                    "OK"
                } else if let Some(rest) = other.strip_prefix("ATSH") {
                    a.header = u32::from_str_radix(rest, 16).unwrap();
                    a.header_len = rest.len();
                    "OK"
                } else if other.starts_with("ST") {
                    let Some(rest) = other.strip_prefix("STPX").filter(|_| stn) else {
                        assert!(!stn, "{other}");
                        return a.prompt("?");
                    };
                    let (id, data) = rest.split_once(',').unwrap();
                    let id = id.strip_prefix("H:").unwrap();
                    let data = parse_hex(data.strip_prefix("D:").unwrap());
                    assert_eq!(id.len(), if a.sends_extended() { 8 } else { 3 });
                    let wire = Wire::Can {
                        id: u32::from_str_radix(id, 16).unwrap(),
                        extended: id.len() == 8,
                        remote: None,
                        data,
                    };
                    drop(adapters);
                    return self.send(number, &wire);
                } else {
                    assert!(
                        !other.is_empty() && other.bytes().all(|b| b.is_ascii_hexdigit()),
                        "unknown command {command}"
                    );
                    let data = parse_hex(other);
                    let wire = if a.raw {
                        let extended = a.sends_extended();
                        assert_eq!(a.header_len, if extended { 6 } else { 3 });
                        assert!(data.len() <= 8);
                        Wire::Can {
                            id: a.header
                                | if extended {
                                    u32::from(a.priority) << 24
                                } else {
                                    0
                                },
                            extended,
                            remote: None,
                            data,
                        }
                    } else {
                        assert_eq!(a.header_len, 6);
                        let [_, header @ ..] = a.header.to_be_bytes();
                        header_message(a.protocol, header, &data)
                    };
                    drop(adapters);
                    return self.send(number, &wire);
                }
            }
        };
        a.prompt(answer);
    }

    fn send(&self, number: usize, wire: &Wire) {
        let failure = *self.failure.lock().unwrap();
        {
            let mut adapters = self.adapters.lock().unwrap();
            let a = adapters.get_mut(&number).unwrap();
            if let Some(failure) = failure {
                return a.prompt(failure);
            }
            assert!(a.acknowledge || !a.raw);
            a.mode = Mode::Responses(Instant::now() + Duration::from_millis(100));
        }
        self.relay(Some(number), wire);
        // A control unit that answers one request.
        if let Wire::Header(bytes) = wire {
            let answer: [u8; 3] = match bytes[..3] {
                [0x68, 0x6A, 0xF1] => [0x48, 0x6B, 0x10],
                [format, 0x10, 0xF1] if format & 0xC0 == 0x80 => [0x80, 0xF1, 0x10],
                _ => return,
            };
            if let [0x01, 0x0C] = bytes[3..bytes.len() - 1] {
                let protocol = self.adapters.lock().unwrap()[&number].protocol;
                let data = [0x41, 0x0C, 0x1A, 0xF8];
                self.relay(None, &header_message(protocol, answer, &data));
            }
        }
    }

    fn relay(&self, from: Option<usize>, wire: &Wire) {
        for (number, adapter) in self.adapters.lock().unwrap().iter_mut() {
            if Some(*number) != from {
                adapter.show(wire);
            }
        }
    }
}

fn header_message(protocol: char, header: [u8; 3], data: &[u8]) -> Wire {
    let mut bytes = [&header, data].concat();
    if matches!(protocol, '4' | '5') {
        bytes[0] = bytes[0] & 0xC0 | u8::try_from(data.len()).unwrap();
    }
    bytes.push(if protocol == '2' { crc } else { sum }(&bytes));
    Wire::Header(bytes)
}

fn data(raw: u16, bytes: &[u8]) -> Frame {
    DataFrame::new(id::standard(raw).unwrap(), bytes)
        .unwrap()
        .into()
}

fn ext(raw: u32, bytes: &[u8]) -> Frame {
    DataFrame::new(id::extended(raw).unwrap(), bytes)
        .unwrap()
        .into()
}

fn with(mut config: BusConfig, option: &str, value: impl Into<Value>) -> BusConfig {
    config.extra.insert(option.into(), value.into());
    config
}

fn next(bus: &dyn Bus) -> Frame {
    bus.recv(SECOND)
        .unwrap()
        .expect("nothing was received")
        .frame
}

fn refused(config: BusConfig) -> Error {
    open(config).err().expect("it was opened")
}

/// What applies to adapters that don't listen while they send.
macro_rules! conformance_of {
    ($model:expr) => {
        #[test]
        fn send_and_receive() {
            conformance::send_and_receive(&Elms::new($model, "elm327"));
        }

        #[test]
        fn receiving_times_out() {
            conformance::recv_times_out(&Elms::new($model, "elm327"));
        }

        #[test]
        fn receiving_polls() {
            conformance::recv_polls(&Elms::new($model, "elm327"));
        }

        #[test]
        fn filters() {
            conformance::filters(&Elms::new($model, "elm327"));
        }

        #[test]
        fn own_messages() {
            conformance::own_messages(&Elms::new($model, "elm327"));
        }

        #[test]
        fn refused_frames() {
            conformance::fd_frames(&Elms::new($model, "elm327"));
            conformance::error_frames_are_not_sent(&Elms::new($model, "elm327"));
        }

        #[test]
        fn iterates() {
            conformance::iterates(&Elms::new($model, "elm327"));
        }

        #[test]
        fn close() {
            conformance::close(&Elms::new($model, "elm327"));
        }
    };
}

mod elm327 {
    use super::*;

    conformance_of!(Model::Elm327);

    #[test]
    fn settings() {
        let elms = Elms::new(Model::Elm327, "elm327");
        let bus = elms.open(elms.config().with_bitrate(125_000));
        assert_eq!(bus.info().device.as_deref(), Some("ELM327 v1.4b"));
        assert_eq!(bus.info().bitrate, Some(125_000));
        assert!(elms.knows("ATPB E0 04") && elms.knows("ATSP B"));
        bus.send(&ext(0x18DA_10F1, &[2, 1, 0]), SECOND).unwrap();
        bus.send(&ext(0x18DA_28F1, &[2, 1, 0]), SECOND).unwrap();
        assert!(elms.knows("ATPB 60 04") && elms.knows("ATSH DA28F1"));
        // It didn't change.
        let priorities = |c: &&String| *c == "ATCP 18";
        assert_eq!(elms.commands().iter().filter(priorities).count(), 1);
    }

    #[test]
    fn listen_only() {
        let elms = Elms::new(Model::Elm327, "elm327");
        let bus = elms.open(with(elms.config(), "listen_only", true));
        assert!(elms.knows("ATCSM1") && !elms.knows("ATCSM0"));
        assert_eq!(bus.state().unwrap(), BusState::ListenOnly);
        let err = bus.send(&data(1, &[1]), SECOND).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::Operation);
    }

    #[test]
    fn what_is_received() {
        let elms = Elms::new(Model::Elm327, "elm327");
        let bus = elms.open(elms.config());
        let remote = Wire::Can {
            id: 0x123,
            extended: false,
            remote: Some(4),
            data: Vec::new(),
        };
        elms.put(&remote);
        let expected = RemoteFrame::new(id::standard(0x123).unwrap(), 4).unwrap();
        assert_eq!(next(&*bus), expected.into());
        let class = |frame| match frame {
            Frame::Error(e) => e.class,
            other => panic!("{other:?}"),
        };
        elms.say("CAN ERROR\r");
        assert_eq!(class(next(&*bus)), ErrorClass::BUS_ERROR);
        // Which also ends monitoring.
        for adapter in elms.hub.adapters.lock().unwrap().values_mut() {
            adapter.prompt("BUFFER FULL");
        }
        assert_eq!(class(next(&*bus)), ErrorClass::RX_OVERFLOW);
        for unsendable in [
            RemoteFrame::new(id::standard(1).unwrap(), 1)
                .unwrap()
                .into(),
            data(1, &[]),
        ] {
            let err = bus.send(&unsendable, SECOND).unwrap_err();
            assert_eq!(err.kind(), ErrorKind::Unsupported);
        }
        elms.fail(Some("CAN ERROR"));
        bus.send(&data(1, &[1]), SECOND).unwrap();
        assert_eq!(class(next(&*bus)), ErrorClass::BUS_ERROR);
    }

    #[test]
    fn refusals() {
        let elms = Elms::new(Model::Elm327, "elm327");
        let config = |bitrate| elms.config().with_bitrate(bitrate);
        let err = refused(config(1_000_000));
        assert_eq!(err.kind(), ErrorKind::InvalidInput);
        let err = refused(config(500_000).with_fd(FdConfig::default()));
        assert_eq!(err.kind(), ErrorKind::Unsupported);
    }

    #[test]
    fn nobody_answers() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        let config = BusConfig::new("elm327", format!("socket://127.0.0.1:{port}"));
        let err = refused(with(config, "timeout", 0.2));
        assert_eq!(err.kind(), ErrorKind::Initialization);
        assert!(err.to_string().contains("no ELM327"), "{err}");
    }

    #[test]
    fn unplugged() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        let elms = Elms::new(Model::Elm327, "elm327");
        let address = elms.address();
        let (sender, streams) = std::sync::mpsc::channel();
        thread::spawn(move || {
            let (client, _) = listener.accept().unwrap();
            let adapter = TcpStream::connect(address.trim_start_matches("socket://")).unwrap();
            sender.send(client.try_clone().unwrap()).unwrap();
            let (mut from, mut to) = (client.try_clone().unwrap(), adapter.try_clone().unwrap());
            thread::spawn(move || io::copy(&mut from, &mut to));
            let (mut from, mut to) = (adapter, client);
            let _ = io::copy(&mut from, &mut to);
        });
        let channel = format!("socket://127.0.0.1:{port}");
        let bus = elms.open(BusConfig::new("elm327", channel));
        let client = streams.recv().unwrap();
        client.shutdown(std::net::Shutdown::Both).unwrap();
        let err = bus.recv(SECOND).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::Closed);
        let err = bus.send(&data(1, &[1]), SECOND).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::Closed);
    }

    #[test]
    fn a_connection_of_ones_own() {
        struct Own(TcpStream);
        impl canbus::legacy::Transport for Own {
            fn read(&mut self, bytes: &mut [u8], timeout: Duration) -> io::Result<usize> {
                let timeout = timeout.max(Duration::from_millis(1));
                self.0.set_read_timeout(Some(timeout))?;
                self.0.read(bytes)
            }
            fn write(&mut self, bytes: &[u8]) -> io::Result<()> {
                self.0.write_all(bytes)
            }
        }
        let elms = Elms::new(Model::Elm327, "elm327");
        let config = Elm327Config::new("my own");
        // Every connection is an adapter, which has to listen soon.
        let bus = elms.listening(|| {
            let stream = TcpStream::connect(("127.0.0.1", elms.port)).unwrap();
            config.open_on(Box::new(Own(stream))).unwrap()
        });
        assert_eq!(&*bus.info().channel, "my own");
        let other = elms.open(elms.config());
        bus.send(&data(1, &[1]), SECOND).unwrap();
        assert_eq!(next(&*other), data(1, &[1]));
    }
}

mod old_elm327 {
    use super::*;

    conformance_of!(Model::Old);

    #[test]
    fn bitrates() {
        let elms = Elms::new(Model::Old, "elm327");
        let config = |bitrate| elms.config().with_bitrate(bitrate);
        let bus = elms.open(config(250_000));
        assert!(elms.knows("ATSP 8"));
        bus.send(&ext(1, &[1]), SECOND).unwrap();
        assert!(elms.knows("ATSP 9"));
        let err = refused(config(125_000));
        assert_eq!(err.kind(), ErrorKind::Initialization);
        assert!(err.to_string().contains("only has 500 and 250"), "{err}");
    }
}

mod obdlink {
    use super::*;

    conformance_of!(Model::ObdLink);

    #[test]
    fn settings() {
        let elms = Elms::new(Model::ObdLink, "elm327");
        let bus = elms.open(elms.config());
        assert_eq!(bus.info().device.as_deref(), Some("STN1170 v4.2.0"));
        bus.send(&data(0x7E0, &[2, 1, 0]), SECOND).unwrap();
        assert!(elms.knows("STPX H:7E0,D:020100"));
        assert!(!elms.commands().iter().any(|c| c.starts_with("ATSH")));
    }
}

mod j1850 {
    use super::*;

    #[test]
    fn messages() {
        let elms = Elms::new(Model::Elm327, "elm327_vpw");
        let mut config = VpwConfig::new(elms.address());
        config.receive_own_messages = true;
        let bus = elms.listening(|| config.open().unwrap());
        assert_eq!(bus.info().baud_rate, 10_400);
        let request = J1850Frame::new(0x68, 0x6A, 0xF1, &[1, 0x0C]).unwrap();
        bus.send(&request, SECOND).unwrap();
        let own = bus.recv(SECOND).unwrap().unwrap();
        assert_eq!((own.direction, own.frame), (Direction::Tx, request));
        let answer = bus.recv(SECOND).unwrap().unwrap();
        let expected = J1850Frame::new(0x48, 0x6B, 0x10, &[0x41, 0x0C, 0x1A, 0xF8]).unwrap();
        assert_eq!((answer.direction, answer.frame), (Direction::Rx, expected));

        elms.fail(Some("BUS BUSY"));
        let other = J1850Frame::new(0x6C, 0x10, 0xF1, &[0x20]).unwrap();
        let err = bus.send(&other, SECOND).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::Operation);
        assert!(err.to_string().contains("BUS BUSY"), "{err}");
        elms.fail(None);
        bus.send(&other, SECOND).unwrap();
    }

    #[test]
    fn as_can() {
        let elms = Elms::new(Model::ObdLink, "elm327_vpw");
        let bus = elms.open(elms.config());
        assert_eq!(bus.info().interface, "elm327_vpw");
        // By itself, with 11 bytes.
        let long = header_message('2', [0x88, 0x1B, 0x10], &[5; 11]);
        elms.put(&long);
        let frame = next(&*bus);
        assert!(matches!(frame, Frame::Fd(_)));
        assert_eq!(frame.data(), [&[5; 11][..], &[0]].concat());
        bus.send(&ext(0x68_6AF1, &[1, 0x0C]), SECOND).unwrap();
        assert_eq!(next(&*bus), ext(0x48_6B10, &[0x41, 0x0C, 0x1A, 0xF8]));
        for bad in [data(1, &[1]), ext(0x100_0000, &[1]), ext(1, &[])] {
            let err = bus.send(&bad, SECOND).unwrap_err();
            assert_eq!(err.kind(), ErrorKind::InvalidInput);
        }
    }
}

mod kline {
    use super::*;

    #[test]
    fn requests() {
        let elms = Elms::new(Model::Elm327, "elm327_kline");
        let config = Elm327KLineConfig::new(elms.address());
        let link = elms.listening(|| config.open().unwrap());
        let request = KLineFrame::physical(0x10, 0xF1, &[1, 0x0C]).unwrap();
        let answer = link.request(&request, Duration::from_secs(1)).unwrap();
        assert_eq!(answer.unwrap().data(), [0x41, 0x0C, 0x1A, 0xF8]);
        let nobody = KLineFrame::physical(0x11, 0xF1, &[1, 0x0C]).unwrap();
        let answer = link.request(&nobody, Duration::from_millis(100)).unwrap();
        assert_eq!(answer, None);
        elms.fail(Some("BUS INIT: ...ERROR"));
        let err = link.send(&request, SECOND).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::Operation);
    }

    #[test]
    fn as_can() {
        let elms = Elms {
            suffix: "@3",
            ..Elms::new(Model::Elm327, "elm327_kline")
        };
        let bus = elms.open(elms.config());
        assert!(elms.knows("ATSP3"));
        bus.send(&ext(0x68_6AF1, &[1, 0x0C]), SECOND).unwrap();
        assert_eq!(next(&*bus), ext(0x48_6B10, &[0x41, 0x0C, 0x1A, 0xF8]));
        drop(bus);

        // A long message, whose length is not part of the data.
        let config = BusConfig::new("elm327_kline", elms.address());
        let bus = elms.open(with(config.clone(), "protocol", 4));
        assert!(elms.knows("ATSP4"));
        let mut long = [&[0x80, 0xF1, 0x10, 64], &[9; 64][..]].concat();
        long.push(sum(&long));
        elms.put(&Wire::Header(long));
        assert_eq!(next(&*bus).data(), [9; 64]);

        let err = refused(with(config, "protocol", "kwp"));
        assert_eq!(err.kind(), ErrorKind::InvalidInput);
    }
}

mod j1708 {
    use super::*;

    /// Opens something on a connection, of which this gets the other end.
    fn connect<T>(open: impl FnOnce(String) -> T) -> (TcpStream, T) {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let opened = open(format!("socket://{}", listener.local_addr().unwrap()));
        let (stream, _) = listener.accept().unwrap();
        stream.set_nodelay(true).unwrap();
        stream.set_read_timeout(SECOND).unwrap();
        (stream, opened)
    }

    fn message(mid: u8, data: &[u8]) -> J1708Message {
        J1708Message::new(mid, data).unwrap()
    }

    fn pause() {
        thread::sleep(Duration::from_millis(40));
    }

    #[test]
    fn messages() {
        let (mut line, bus) = connect(|address| J1708Config::new(address).open().unwrap());
        let next = || bus.recv(SECOND).unwrap().unwrap().frame;
        let good = message(128, &[84, 100]);
        line.write_all(good.as_bytes()).unwrap();
        assert_eq!(next(), J1708Event::Message(good.clone()));
        // In two parts. A busy computer may be too late with the second one.
        let long = message(140, &[9; 19]);
        let arrives_whole = (0..20).any(|_| {
            line.write_all(&long.as_bytes()[..7]).unwrap();
            thread::sleep(Duration::from_millis(5));
            line.write_all(&long.as_bytes()[7..]).unwrap();
            let first = next();
            if first == J1708Event::Message(long.clone()) {
                return true;
            }
            assert_eq!(first, J1708Event::Invalid(long.as_bytes()[..7].to_vec()));
            assert_eq!(next(), J1708Event::Invalid(long.as_bytes()[7..].to_vec()));
            false
        });
        assert!(arrives_whole);
        line.write_all(&[128, 84, 1]).unwrap();
        assert_eq!(next(), J1708Event::Invalid(vec![128, 84, 1]));
        line.write_all(good.as_bytes()).unwrap();
        assert_eq!(next(), J1708Event::Message(good));
    }

    #[test]
    fn sending() {
        let (mut line, bus) = connect(|address| {
            let mut config = J1708Config::new(address);
            config.receive_own_messages = true;
            config.open().unwrap()
        });
        let sent = message(172, &[194, 0]);
        let mut read = || {
            let mut bytes = [0; 4];
            line.read_exact(&mut bytes).unwrap();
            // Everybody on the bus hears it, also who sent it.
            line.write_all(&bytes).unwrap();
            bytes
        };
        bus.send(&sent, SECOND).unwrap();
        assert_eq!(read(), *sent.as_bytes());
        let own = bus.recv(SECOND).unwrap().unwrap();
        assert_eq!(own.direction, Direction::Tx);
        assert_eq!(own.frame, J1708Event::Message(sent.clone()));
        assert_eq!(bus.recv(Some(Duration::from_millis(150))).unwrap(), None);
        // There is a pause between messages.
        let start = Instant::now();
        for _ in 0..5 {
            bus.send(&sent, SECOND).unwrap();
        }
        assert!(start.elapsed() >= Duration::from_millis(4 * 7));
        // The same from somebody else is no echo.
        for _ in 0..5 {
            let mut bytes = [0; 4];
            line.read_exact(&mut bytes).unwrap();
        }
        while bus
            .recv(Some(Duration::from_millis(200)))
            .unwrap()
            .is_some()
        {}
        line.write_all(sent.as_bytes()).unwrap();
        let other = bus.recv(SECOND).unwrap().unwrap();
        assert_eq!(other.direction, Direction::Rx);
    }

    #[test]
    fn a_collision() {
        let (mut line, bus) = connect(|address| J1708Config::new(address).open().unwrap());
        bus.send(&message(172, &[194, 0]), SECOND).unwrap();
        let mut bytes = [0; 4];
        line.read_exact(&mut bytes).unwrap();
        line.write_all(&[bytes[0] & 0x80, bytes[1], bytes[2], bytes[3]])
            .unwrap();
        let event = bus.recv(SECOND).unwrap().unwrap().frame;
        assert!(matches!(event, J1708Event::Invalid(_)));
    }

    #[test]
    fn as_can() {
        let (mut line, bus) =
            connect(|address| open(BusConfig::new("j1708", address + "@9600")).unwrap());
        assert_eq!(bus.info().bitrate, Some(9600));
        line.write_all(message(128, &[84, 100]).as_bytes()).unwrap();
        assert_eq!(next(&*bus), data(128, &[128, 84, 100, 200]));
        line.write_all(&[128, 84, 1]).unwrap();
        assert!(matches!(next(&*bus), Frame::Error(e) if e.class == ErrorClass::BUS_ERROR));
        pause();
        // The checksum is added.
        bus.send(&data(172, &[172, 194, 0]), SECOND).unwrap();
        let mut bytes = [0; 4];
        line.read_exact(&mut bytes).unwrap();
        assert_eq!(bytes, *message(172, &[194, 0]).as_bytes());
        let err = bus.send(&data(1, &[2, 3]), SECOND).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::InvalidInput);
        drop(line);
        let err = bus.recv(SECOND).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::Closed);
    }

    #[test]
    fn settings() {
        let (_line, bus) = connect(|address| {
            open(with(BusConfig::new("j1708", address), "listen_only", true)).unwrap()
        });
        let err = bus.send(&data(1, &[1, 3]), SECOND).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::Operation);
        let err = refused(BusConfig::new("j1708", "x@fast"));
        assert_eq!(err.kind(), ErrorKind::InvalidInput);
    }

    #[test]
    fn a_link_as_a_bus() {
        let (mut line, j1708) = connect(|address| J1708Config::new(address).open().unwrap());
        let bus = AsCan::j1708(Box::new(j1708));
        line.write_all(message(1, &[2]).as_bytes()).unwrap();
        assert_eq!(next(&bus), data(1, &[1, 2, 253]));
    }
}

/// Real serial ports as far as the backends can tell.
#[cfg(target_os = "linux")]
mod pseudo_terminal {
    use std::os::unix::fs::OpenOptionsExt as _;

    use serialport::{SerialPort as _, TTYPort};

    use super::*;

    /// The adapter's end, the name of the other, and what keeps that usable.
    fn pair() -> (TTYPort, String, std::fs::File) {
        let (mut adapter, program) = TTYPort::pair().unwrap();
        let name = program.name().unwrap();
        let keep = std::fs::OpenOptions::new()
            .read(true)
            .custom_flags(0o400) // O_NOCTTY
            .open(&name)
            .unwrap();
        drop(program);
        adapter.set_timeout(TICK).unwrap();
        (adapter, name, keep)
    }

    /// Only hears what is sent at one speed.
    struct AtSpeed(TTYPort, u32);

    impl Read for AtSpeed {
        fn read(&mut self, bytes: &mut [u8]) -> io::Result<usize> {
            let n = self.0.read(bytes)?;
            if self.0.baud_rate()? == self.1 {
                Ok(n)
            } else {
                Err(io::ErrorKind::TimedOut.into())
            }
        }
    }

    #[test]
    fn elm327_at_an_unknown_speed() {
        let elms = Elms::new(Model::Elm327, "elm327");
        let (adapter, name, keep) = pair();
        let output = adapter.try_clone_native().unwrap();
        let hub = Arc::clone(&elms.hub);
        thread::spawn(move || {
            let _keep = keep;
            hub.serve(AtSpeed(adapter, 38_400), Box::new(output));
        });
        let config = BusConfig::new("elm327", name);
        let bus = open(with(config, "timeout", 0.3)).unwrap();
        elms.settled();
        let other = elms.open(elms.config());
        bus.send(&data(0x7E0, &[1, 2, 3]), SECOND).unwrap();
        assert_eq!(next(&*other), data(0x7E0, &[1, 2, 3]));
        // It hears nothing until it listens again.
        elms.settled();
        other.send(&data(0x7E8, &[4]), SECOND).unwrap();
        assert_eq!(next(&*bus), data(0x7E8, &[4]));
    }

    #[test]
    fn j1708() {
        let (mut line, name, _keep) = pair();
        let bus = J1708Config::new(name).open().unwrap();
        assert_eq!(line.baud_rate().unwrap(), 9600);
        // Every byte has to get through.
        for start in (0..=240).step_by(16) {
            let bytes: Vec<u8> = (start..=start + 15).collect();
            let message = J1708Message::new(start, &bytes).unwrap();
            line.write_all(message.as_bytes()).unwrap();
            let got = bus.recv(SECOND).unwrap().unwrap().frame;
            assert_eq!(got, J1708Event::Message(message.clone()));
            bus.send(&message, SECOND).unwrap();
            let mut echo = [0; 18];
            line.set_timeout(Duration::from_secs(1)).unwrap();
            line.read_exact(&mut echo).unwrap();
            assert_eq!(echo, *message.as_bytes());
        }
    }
}

/// Bluetooth Low Energy as btleplug has it on Linux, with a script in place of `BlueZ`. Runs if
/// `CANBUS_TEST_PYTHON` is a Python that has dbus-fast.
#[cfg(all(feature = "ble", target_os = "linux"))]
mod ble {
    use std::process::Command;
    use std::{env, fs};

    use canbus::detect::{DetectOptions, detect};

    use super::*;

    const PORT_FILE: &str = "CANBUS_TEST_BLE_PORT";

    #[test]
    fn with_a_simulated_bluez() {
        let Some(python) = env::var_os("CANBUS_TEST_PYTHON") else {
            eprintln!("skipped: CANBUS_TEST_PYTHON is not set");
            return;
        };
        let port = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("ble-port");
        let status = Command::new(python)
            .arg(concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/tests/python/fake_bluez.py"
            ))
            .arg(&port)
            .arg(env::current_exe().unwrap())
            .args(["--exact", "ble::inside", "--ignored", "--nocapture"])
            .env(PORT_FILE, &port)
            .status()
            .unwrap();
        assert!(status.success());
    }

    fn channel(device: &str) -> BusConfig {
        BusConfig::new("elm327", format!("ble://{device}"))
    }

    #[test]
    #[ignore = "started by `with_a_simulated_bluez`"]
    fn inside() {
        let elms = Elms::new(Model::ObdLink, "elm327");
        let port_file = env::var_os(PORT_FILE).expect("not started by the other test");
        fs::write(&port_file, elms.port.to_string()).unwrap();

        // By name, and frames in both directions.
        let bus = elms.open(channel("obdlink cx"));
        let other = elms.open(elms.config());
        let frames = [data(0x123, &[1, 2, 3]), ext(0x18DA_F110, &[0xFF; 8])];
        for frame in &frames {
            bus.send(frame, SECOND).unwrap();
            assert_eq!(next(&*other), *frame);
            elms.settled();
            other.send(frame, SECOND).unwrap();
            assert_eq!(next(&*bus), *frame);
            elms.settled();
        }
        // Only one can be connected, so this fails unless closing disconnects.
        drop(bus);

        // By address, with given characteristics, and in an async program.
        let runtime = tokio::runtime::Runtime::new().unwrap();
        runtime.block_on(async {
            let given = "AA:BB:CC:DD:EE:01?notify=FFF1&write=FFF2";
            drop(elms.open(channel(given)));
        });

        let err = refused(channel("OBDLink CX?notify=FFF1&write=FFF3"));
        assert_eq!(err.kind(), ErrorKind::Initialization);
        assert!(err.to_string().contains("fff3"), "{err}");

        let report = detect(&DetectOptions::default().with_interfaces(["elm327"]));
        let found: Vec<_> = report.backends[0]
            .outcome
            .channels()
            .iter()
            .filter(|c| c.config.channel.starts_with("ble://"))
            .map(|c| (c.config.channel.as_str(), c.description.as_str()))
            .collect();
        let expected = [
            (
                "ble://AA:BB:CC:DD:EE:01",
                "OBDLink CX, Bluetooth Low Energy",
            ),
            ("ble://AA:BB:CC:DD:EE:04", "Dual OBD, Bluetooth Low Energy"),
        ];
        assert_eq!(found, expected);

        // Out of reach while it is in use.
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        fs::write(&port_file, port.to_string()).unwrap();
        let address = elms.address();
        let (sender, streams) = std::sync::mpsc::channel();
        thread::spawn(move || {
            let (client, _) = listener.accept().unwrap();
            let adapter = TcpStream::connect(address.trim_start_matches("socket://")).unwrap();
            sender.send(client.try_clone().unwrap()).unwrap();
            let (mut from, mut to) = (client.try_clone().unwrap(), adapter.try_clone().unwrap());
            thread::spawn(move || io::copy(&mut from, &mut to));
            let (mut from, mut to) = (adapter, client);
            let _ = io::copy(&mut from, &mut to);
        });
        let bus = elms.open(channel("OBDLink CX"));
        let client = streams.recv().unwrap();
        client.shutdown(std::net::Shutdown::Both).unwrap();
        let err = bus.recv(Some(Duration::from_secs(5))).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::Closed);
    }
}
