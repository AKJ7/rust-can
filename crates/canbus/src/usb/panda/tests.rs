use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Instant;

use proptest::prelude::*;

use super::super::sim::{Cable, Node, Pipe, found};
use super::*;
use crate::conformance::Harness;
use crate::{Channel, Direction, FdConfig, id};

const SHORT: Option<Duration> = Some(Duration::from_millis(100));
const LONG: Option<Duration> = Some(Duration::from_secs(2));

/// A simulated red panda.
struct Sim {
    cable: Arc<Cable>,
    hardware: u8,
    /// Whether its firmware has the mode that allows everything.
    allows_all: bool,
    mode: Mutex<u16>,
    /// Requests, with their values and indices.
    requests: Mutex<Vec<(u8, u16, u16)>>,
    pipe: Pipe,
    cleared: AtomicBool,
}

impl Sim {
    fn new(cable: &Arc<Cable>, allows_all: bool, hardware: u8) -> Arc<Self> {
        let this = Arc::new(Self {
            cable: Arc::clone(cable),
            hardware,
            allows_all,
            mode: Mutex::new(SILENT),
            requests: Mutex::default(),
            pipe: Pipe::default(),
            cleared: AtomicBool::new(false),
        });
        for bus in 0..3 {
            let node: Arc<dyn Node> = this.clone();
            cable.connect(Arc::downgrade(&node), bus);
        }
        this
    }

    /// In transfers that end anywhere.
    fn report(&self, bytes: &[u8]) {
        let (first, second) = bytes.split_at(bytes.len() / 2);
        self.pipe.push(first.to_vec());
        self.pipe.push(second.to_vec());
    }

    fn requested(&self, request: u8) -> Vec<(u16, u16)> {
        let requests = lock(&self.requests);
        let theirs = requests.iter().filter(|(r, ..)| *r == request);
        theirs.map(|(_, value, index)| (*value, *index)).collect()
    }
}

/// With the flags for returned (2) and rejected (1) ones.
fn packet(bus: u8, frame: &Frame, flags: u8) -> Vec<u8> {
    let mut bytes = encode(bus, frame);
    bytes[1] |= flags;
    bytes[5] ^= flags;
    bytes
}

impl Node for Sim {
    fn receive(&self, bus: u8, frame: &Frame) {
        if self.cleared.load(Ordering::Relaxed) {
            self.report(&packet(bus, frame, 0));
        }
    }
}

impl Device for Sim {
    fn control_in(&self, request: Request, _: u16) -> io::Result<Vec<u8>> {
        assert!(!request.to_interface);
        Ok(match request.request {
            0xC1 => vec![self.hardware],
            0xD2 => {
                let mut health = vec![0xFF; 60];
                health[31] = u8::try_from(*lock(&self.mode)).unwrap();
                health
            }
            0xDD => [1u32, 0x83E4_60B9]
                .iter()
                .flat_map(|n| n.to_le_bytes())
                .collect(),
            other => panic!("unexpected request {other:#X}"),
        })
    }

    fn control_out(&self, request: Request, data: &[u8]) -> io::Result<()> {
        assert!(data.is_empty());
        let Request {
            request,
            value,
            index,
            ..
        } = request;
        lock(&self.requests).push((request, value, index));
        match request {
            0xDC if value != ALL_OUTPUT || self.allows_all => *lock(&self.mode) = value,
            0xF1 => self.cleared.store(true, Ordering::Relaxed),
            _ => {}
        }
        Ok(())
    }

    fn write(&self, endpoint: Option<u8>, data: &[u8], _: Duration) -> io::Result<()> {
        assert_eq!(endpoint, Some(3));
        assert_eq!(checksum(data), 0);
        let packet_ = decode(data).unwrap();
        let id = packet_.frame.id().unwrap().as_raw();
        let mode = *lock(&self.mode);
        if mode != ALL_OUTPUT && id >> 8 != 7 {
            self.report(&packet(packet_.bus, &packet_.frame, 1));
            return Ok(());
        }
        // As a real one, it always switches the bitrate.
        self.cable.send(self, packet_.bus, &packet_.frame);
        self.report(&packet(packet_.bus, &packet_.frame, 2));
        Ok(())
    }

    fn read(&self, endpoint: Option<u8>, size: usize, timeout: Duration) -> io::Result<Vec<u8>> {
        assert_eq!(endpoint, Some(0x81));
        self.pipe.read(size, timeout)
    }
}

struct Pandas {
    cable: Arc<Cable>,
    fd: bool,
}

impl Harness for Pandas {
    fn open(&self, receive_own_messages: bool) -> Box<dyn Bus> {
        let config = PandaConfig {
            bus: Some(1),
            fd: self.fd,
            receive_own_messages,
            ..PandaConfig::new("")
        };
        let sim = Sim::new(&self.cable, true, 0x07);
        Box::new(config.open_device(&found(sim)).unwrap())
    }
}

mod classic {
    use super::*;
    crate::conformance_tests!(Pandas {
        cable: Arc::default(),
        fd: false,
    });
}

mod fd {
    use super::*;
    crate::conformance_tests!(Pandas {
        cable: Arc::default(),
        fd: true,
    });
}

fn frame(raw: u16) -> Frame {
    DataFrame::new(id::standard(raw).unwrap(), &[1; 8])
        .unwrap()
        .into()
}

#[test]
fn all_buses_or_some() {
    let sim = Sim::new(&Arc::default(), true, 0x09);
    let adapter = found(sim.clone());
    let config = PandaConfig {
        bitrate: Some(250_000),
        receive_own_messages: true,
        ..PandaConfig::new("")
    };
    let all = config.open_device(&adapter).unwrap();
    assert_eq!(sim.requested(0xDE), [(0, 2500), (1, 2500), (2, 2500)]);
    assert_eq!(sim.requested(0xF9), []);
    assert!(config.open_device(&adapter).is_err());
    let one = PandaConfig {
        bus: Some(1),
        ..config.clone()
    };
    assert!(one.open_device(&adapter).is_err());

    all.send(&frame(1), LONG).unwrap();
    let mut got: Vec<(Option<Channel>, Direction)> = (0..3)
        .map(|_| all.recv(LONG).unwrap().unwrap())
        .map(|msg| (msg.channel, msg.direction))
        .collect();
    got.sort_by_key(|(channel, _)| format!("{channel:?}"));
    let want = [Direction::Tx, Direction::Rx, Direction::Rx];
    for (n, (got, want)) in got.into_iter().zip(want).enumerate() {
        let channel = u32::try_from(n).unwrap();
        assert_eq!(got, (Some(channel.into()), want));
    }
    assert_eq!(*lock(&sim.mode), ALL_OUTPUT);
    drop(all);
    assert_eq!(*lock(&sim.mode), SILENT);

    let first = one.open_device(&adapter).unwrap();
    let second = PandaConfig {
        bus: Some(2),
        ..one.clone()
    };
    let silent = PandaConfig {
        listen_only: true,
        ..second.clone()
    };
    assert!(silent.open_device(&adapter).is_err());
    let second = second.open_device(&adapter).unwrap();
    drop(first);
    assert_eq!(*lock(&sim.mode), ALL_OUTPUT, "the other bus is still open");
    drop(second);
}

#[test]
fn refused_frames_are_reported() {
    let sim = Sim::new(&Arc::default(), false, 0x07);
    let bus = PandaConfig {
        bus: Some(0),
        ..PandaConfig::new("")
    };
    let bus = bus.open_device(&found(sim.clone())).unwrap();
    assert_eq!(sim.requested(0xDC), [(ALL_OUTPUT, 0), (ELM327, 1)]);
    bus.send(&frame(0x123), LONG).unwrap();
    let error = bus.recv(LONG).unwrap_err();
    assert_eq!(error.kind(), ErrorKind::Operation);
    assert!(error.message().contains("sending to 123"), "{error}");
    bus.send(&frame(0x7DF), LONG).unwrap();
    assert!(bus.recv(SHORT).unwrap().is_none());
}

#[test]
fn listen_only() {
    let sim = Sim::new(&Arc::default(), true, 0x07);
    let config = PandaConfig {
        listen_only: true,
        ..PandaConfig::new("")
    };
    let bus = config.open_device(&found(sim.clone())).unwrap();
    assert_eq!(*lock(&sim.mode), SILENT);
    assert_eq!(bus.state().unwrap(), BusState::ListenOnly);
    assert_eq!(
        bus.send(&frame(1), LONG).unwrap_err().kind(),
        ErrorKind::Operation
    );
}

#[test]
fn older_pandas_are_refused() {
    let sim = Sim::new(&Arc::default(), true, 0x03);
    let error = PandaConfig::new("")
        .open_device(&found(sim.clone()))
        .unwrap_err();
    assert_eq!(error.kind(), ErrorKind::Unsupported);
    assert!(sim.requested(0xDC).is_empty());
}

#[test]
fn a_damaged_transfer_is_skipped() {
    let sim = Sim::new(&Arc::default(), true, 0x07);
    let bus = PandaConfig::new("")
        .open_device(&found(sim.clone()))
        .unwrap();
    sim.pipe.push(vec![0x55; 40]);
    sim.report(&packet(2, &frame(3), 0));
    let started = Instant::now();
    let msg = bus.recv(LONG).unwrap().unwrap();
    assert_eq!((msg.frame, msg.channel), (frame(3), Some(2.into())));
    assert!(started.elapsed() < Duration::from_secs(1));
    let remote = crate::RemoteFrame::new(id::standard(1).unwrap(), 1).unwrap();
    let error = bus.send(&remote.into(), LONG).unwrap_err();
    assert_eq!(error.kind(), ErrorKind::Unsupported);
}

#[test]
fn options() {
    let parse = |channel: &str| PandaConfig::try_from(&BusConfig::new(NAME, channel));
    let parts = |channel| parse(channel).map(|c| (c.serial, c.bus)).unwrap();
    assert_eq!(parts(""), (String::new(), None));
    assert_eq!(parts("@1"), (String::new(), Some(1)));
    assert_eq!(parts("abc@2"), ("abc".into(), Some(2)));
    assert!(parse("@3").is_err());
    let config = BusConfig {
        bitrate: Some(500_000),
        fd: Some(FdConfig {
            data_bitrate: Some(2_000_000),
        }),
        ..BusConfig::new(NAME, "@0")
    };
    let sim = Sim::new(&Arc::default(), true, 0x07);
    let config = PandaConfig::try_from(&config).unwrap();
    let bus = config.open_device(&found(sim.clone())).unwrap();
    assert_eq!(sim.requested(0xF9), [(0, 20_000)]);
    assert_eq!(bus.info().data_bitrate, Some(2_000_000));
    let odd = PandaConfig {
        bitrate: Some(123),
        ..config
    };
    assert_eq!(odd.open().unwrap_err().kind(), ErrorKind::InvalidInput);
}

/// The example that `CANExplorer`'s tests have, from the panda's own sources.
#[test]
fn layout() {
    let bytes = encode(
        1,
        &DataFrame::new(id::standard(0x123).unwrap(), &[1, 2])
            .unwrap()
            .into(),
    );
    assert_eq!(
        bytes,
        [0x22, 0x18, 0x09, 0, 0, 0x22 ^ 0x18 ^ 0x09 ^ 1 ^ 2, 1, 2]
    );
}

proptest! {
    #[test]
    fn packets_survive_any_split(
        count in 1usize..20,
        cuts in proptest::collection::vec(1usize..30, 1..20),
    ) {
        let frames: Vec<Frame> = (0..count).map(|n| frame(u16::try_from(n).unwrap())).collect();
        let bytes: Vec<u8> = frames.iter().flat_map(|f| encode(2, f)).collect();
        let (mut parser, mut got, mut rest) = (Parser::default(), Vec::new(), &bytes[..]);
        for cut in cuts.iter().cycle() {
            let (now, later) = rest.split_at(rest.len().min(*cut));
            let (packets, damaged) = parser.feed(now);
            prop_assert!(!damaged);
            got.extend(packets.into_iter().map(|p| p.frame));
            rest = later;
            if rest.is_empty() {
                break;
            }
        }
        prop_assert_eq!(got, frames);
    }

    #[test]
    fn anything_can_arrive(bytes in proptest::collection::vec(any::<u8>(), 0..200)) {
        let _ = Parser::default().feed(&bytes);
    }
}
