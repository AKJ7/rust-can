use std::collections::VecDeque;
use std::time::Instant;

use proptest::prelude::*;

use super::super::device::Request;
use super::super::sim::{Cable, Node, Pipe, found};
use super::*;
use crate::conformance::Harness;
use crate::{BusState, Capabilities, id};

const LONG: Option<Duration> = Some(Duration::from_secs(2));

#[derive(Default)]
struct SimChannel {
    registers: Option<[u32; 2]>,
    started: bool,
    waiting: VecDeque<[u8; MESSAGE]>,
}

/// A simulated adapter.
struct Sim {
    cable: Arc<Cable>,
    channels: Mutex<[SimChannel; 2]>,
    answers: [Pipe; 2],
    start: Instant,
}

impl Sim {
    fn new(cable: &Arc<Cable>) -> Arc<Self> {
        let this = Arc::new(Self {
            cable: Arc::clone(cable),
            channels: Mutex::default(),
            answers: Default::default(),
            start: Instant::now(),
        });
        for channel in 0..2 {
            let node: Arc<dyn Node> = this.clone();
            cable.connect(Arc::downgrade(&node), channel);
        }
        this
    }
}

impl Node for Sim {
    fn receive(&self, channel: u8, frame: &Frame) {
        let channel = &mut lock(&self.channels)[usize::from(channel)];
        if !channel.started {
            return;
        }
        let id = frame.id().unwrap();
        let mut message = [0xEE; MESSAGE];
        message[..4].copy_from_slice(&id.as_raw().to_le_bytes());
        let ticks = u32::try_from(self.start.elapsed().as_micros() / 100).unwrap();
        message[4..8].copy_from_slice(&ticks.to_le_bytes());
        message[8..10].copy_from_slice(&[1, 0]);
        let (remote, len) = match frame {
            Frame::Remote(f) => (true, f.dlc()),
            _ => (false, u8::try_from(frame.len()).unwrap()),
        };
        message[10..13].copy_from_slice(&[remote.into(), id.is_extended().into(), len]);
        message[13..13 + frame.len()].copy_from_slice(frame.data());
        channel.waiting.push_back(message);
    }
}

impl Device for Sim {
    fn control_in(&self, _: Request, _: u16) -> io::Result<Vec<u8>> {
        panic!("it has no control requests");
    }

    fn control_out(&self, _: Request, _: &[u8]) -> io::Result<()> {
        panic!("it has no control requests");
    }

    fn write(&self, endpoint: Option<u8>, data: &[u8], _: Duration) -> io::Result<()> {
        assert_eq!(data.len(), 64);
        let word = |n: usize| u32::from_le_bytes(data[4 * n..4 * n + 4].try_into().unwrap());
        let endpoint = endpoint.unwrap();
        let number = (endpoint - 1) / 2;
        if self.answers[usize::from(number)].is_unplugged() {
            return Err(io::ErrorKind::NotConnected.into());
        }
        if endpoint % 2 == 1 {
            assert_eq!(data[0], 1);
            let message = &data[1..=MESSAGE];
            assert_eq!(&message[4..10], &[0, 0, 0, 0, 1, 0]);
            let (frame, _) = decode(data).next().unwrap();
            assert!(lock(&self.channels)[usize::from(number)].started);
            self.cable.send(self, number, &frame);
            return Ok(());
        }
        let channel = &mut lock(&self.channels)[usize::from(number)];
        match word(0) {
            1 => {
                assert_eq!([word(1), word(2), word(3), word(4)], [1, u32::MAX, 0, 1]);
                channel.registers = Some([word(6), word(7)]);
            }
            2 => {
                assert!(channel.registers.is_some());
                channel.started = true;
                channel.waiting.clear();
            }
            3 => channel.started = false,
            10 => {
                let mut answer = 10u32.to_le_bytes().to_vec();
                answer.extend(u32::try_from(channel.waiting.len()).unwrap().to_le_bytes());
                answer.resize(64, 0);
                self.answers[usize::from(number)].push(answer);
            }
            other => panic!("unexpected command {other}"),
        }
        Ok(())
    }

    fn read(&self, endpoint: Option<u8>, size: usize, timeout: Duration) -> io::Result<Vec<u8>> {
        let endpoint = endpoint.unwrap();
        assert_eq!(endpoint & 0x80, 0x80);
        let number = usize::from(((endpoint & 0x7F) - 1) / 2);
        if endpoint % 2 == 0 {
            return self.answers[number].read(size, timeout);
        }
        let waiting = &mut lock(&self.channels)[number].waiting;
        if waiting.is_empty() {
            return Err(io::ErrorKind::TimedOut.into());
        }
        // Not always full.
        let count = waiting
            .len()
            .min(if waiting.len() % 2 == 0 { 3 } else { 2 });
        let mut buffer = vec![u8::try_from(count).unwrap()];
        buffer.extend(waiting.drain(..count).flatten());
        buffer.resize(64, 0);
        Ok(buffer)
    }
}

struct Adapters(Arc<Cable>);

impl Harness for Adapters {
    fn open(&self, receive_own_messages: bool) -> Box<dyn Bus> {
        let config = CanalystConfig {
            receive_own_messages,
            ..CanalystConfig::new(0, 500_000).unwrap()
        };
        Box::new(config.open_device(&found(Sim::new(&self.0))).unwrap())
    }
}

crate::conformance_tests!(Adapters(Arc::default()));

#[test]
fn both_channels() {
    let sim = Sim::new(&Arc::default());
    let adapter = found(sim.clone());
    let open = |channel, bitrate| {
        let config = CanalystConfig::new(channel, bitrate).unwrap();
        config.open_device(&adapter)
    };
    let first = open(0, 500_000).unwrap();
    let second = open(1, 1_000_000).unwrap();
    assert!(open(1, 1_000_000).is_err());
    assert!(open(2, 1_000_000).is_err());
    assert_eq!(second.info().bitrate, Some(1_000_000));
    let registers = lock(&sim.channels).each_ref().map(|c| c.registers);
    assert_eq!(registers, [Some([0, 0x1C]), Some([0, 0x14])]);

    // More than fit in one buffer.
    let frame = |n| {
        DataFrame::new(id::standard(n).unwrap(), &[7])
            .unwrap()
            .into()
    };
    for n in 0..100 {
        first.send(&frame(n), LONG).unwrap();
    }
    for n in 0..100 {
        let msg = second.recv(LONG).unwrap().unwrap();
        assert_eq!((msg.frame, msg.channel), (frame(n), Some(1.into())));
    }
    drop(second);
    let started = lock(&sim.channels).each_ref().map(|c| c.started);
    assert_eq!(started, [true, false]);

    assert!(
        !first
            .info()
            .capabilities
            .contains(Capabilities::LISTEN_ONLY)
    );
    let error = first.set_state(BusState::ListenOnly).unwrap_err();
    assert_eq!(error.kind(), ErrorKind::Unsupported);
    for pipe in &sim.answers {
        pipe.unplug();
    }
    assert_eq!(first.recv(LONG).unwrap_err().kind(), ErrorKind::Closed);
}

#[test]
fn options() {
    let parse = |config: BusConfig| CanalystConfig::try_from(&config);
    let base = BusConfig {
        bitrate: Some(250_000),
        ..BusConfig::new(NAME, "1")
    };
    let config = parse(base.clone().with_extra("device", 2)).unwrap();
    assert_eq!((config.device, config.channel), (2, 1));
    assert_eq!(config.registers, [0x01, 0x1C]);
    let timing = Timing::Classic(crate::BitTiming::from_registers(8_000_000, 0x03, 0x1C).unwrap());
    let with_timing = BusConfig {
        timing: Some(timing),
        ..base.clone()
    };
    assert_eq!(parse(with_timing).unwrap().registers, [0x03, 0x1C]);
    let error = parse(BusConfig::new(NAME, "0")).unwrap_err();
    assert!(error.message().contains("bitrate is needed"), "{error}");
    for (channel, bitrate) in [("2", 250_000), ("0,1", 250_000), ("0", 123)] {
        let config = BusConfig {
            channel: channel.into(),
            bitrate: Some(bitrate),
            ..base.clone()
        };
        assert_eq!(parse(config).unwrap_err().kind(), ErrorKind::InvalidInput);
    }
}

#[test]
fn registers_match_their_bitrates() {
    for (bitrate, [btr0, btr1]) in BITRATES {
        let timing = crate::BitTiming::from_registers(CLOCK, btr0, btr1).unwrap();
        let off = f64::from(timing.bitrate().abs_diff(bitrate)) / f64::from(bitrate);
        assert!(off < 0.02, "{bitrate}: {}", timing.bitrate());
    }
}

proptest! {
    #[test]
    fn anything_can_arrive(bytes in proptest::collection::vec(any::<u8>(), 0..70)) {
        let _ = decode(&bytes).count();
    }
}
