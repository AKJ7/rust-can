use proptest::prelude::*;

use super::super::sim::{Cable, Node, Pipe, found};
use super::*;
use crate::conformance::Harness;
use crate::{ErrorClass, Message, id};

const SHORT: Option<Duration> = Some(Duration::from_millis(100));
const LONG: Option<Duration> = Some(Duration::from_secs(2));

#[derive(Default, Clone, Debug, PartialEq)]
struct SimChannel {
    /// The flags, while it is on the bus.
    started: Option<u32>,
    timing: Vec<u32>,
    data_timing: Vec<u32>,
    data_timing_request: u8,
    starts: u32,
}

/// A simulated adapter with two channels.
struct Sim {
    cable: Arc<Cable>,
    features: u32,
    version: u32,
    channels: Mutex<[SimChannel; 2]>,
    pipe: Pipe,
    /// Nobody acknowledges what it sends.
    alone: AtomicBool,
    start: Instant,
}

impl Sim {
    fn new(cable: &Arc<Cable>, features: u32) -> Arc<Self> {
        let this = Arc::new(Self {
            cable: Arc::clone(cable),
            features,
            version: 2,
            channels: Mutex::default(),
            pipe: Pipe::default(),
            alone: AtomicBool::new(false),
            start: Instant::now(),
        });
        for channel in 0..2 {
            let node: Arc<dyn Node> = this.clone();
            cable.connect(Arc::downgrade(&node), channel);
        }
        this
    }

    fn channel(&self, number: u8) -> SimChannel {
        lock(&self.channels)[usize::from(number)].clone()
    }

    fn report(&self, echo: u32, id: u32, header: [u8; 4], data: &[u8]) {
        let mut bytes = echo.to_le_bytes().to_vec();
        bytes.extend(id.to_le_bytes());
        bytes.extend(header);
        bytes.extend(data);
        let fd = header[2] & 2 != 0;
        bytes.resize(12 + if fd { 64 } else { 8 }, 0);
        if self.features & HARDWARE_TIMESTAMP != 0 {
            let micros = u32::try_from(self.start.elapsed().as_micros()).unwrap();
            // Starts again soon.
            bytes.extend((u32::MAX - 20_000).wrapping_add(micros).to_le_bytes());
        }
        self.pipe.push(bytes);
    }
}

impl Node for Sim {
    fn receive(&self, channel: u8, frame: &Frame) {
        let Some(flags) = self.channel(channel).started else {
            return;
        };
        let id = frame.id().unwrap();
        let mut raw = id.as_raw() | if id.is_extended() { 1 << 31 } else { 0 };
        let mut dlc = len_to_dlc(frame.len()).unwrap();
        let mut kind = 0;
        match frame {
            Frame::Remote(f) => {
                raw |= 1 << 30;
                dlc = f.dlc();
            }
            Frame::Fd(_) if flags & FD == 0 => return,
            Frame::Fd(f) => kind = 2 | u8::from(f.brs()) << 2 | u8::from(f.esi()) << 3,
            _ => {}
        }
        self.report(u32::MAX, raw, [dlc, channel, kind, 0], frame.data());
    }
}

impl Device for Sim {
    fn control_in(&self, request: Request, length: u16) -> io::Result<Vec<u8>> {
        assert!(request.to_interface);
        let numbers: Vec<u32> = match (request.request, length) {
            (5, 12) => vec![1 << 24, self.version, 1],
            (4, 40) => vec![self.features, 80_000_000, 1, 256, 1, 128, 128, 1, 512, 1],
            (11, 72) => vec![
                self.features,
                80_000_000,
                1,
                256,
                1,
                128,
                128,
                1,
                512,
                1,
                1,
                32,
                1,
                16,
                16,
                1,
                32,
                1,
            ],
            other => panic!("unexpected {other:?}"),
        };
        Ok(numbers.iter().flat_map(|n| n.to_le_bytes()).collect())
    }

    fn control_out(&self, request: Request, data: &[u8]) -> io::Result<()> {
        let numbers: Vec<u32> = data
            .chunks(4)
            .map(|c| u32::from_le_bytes(c.try_into().unwrap()))
            .collect();
        if request.request == 0 {
            assert_eq!(numbers, [0xBEEF]);
            return Ok(());
        }
        let channel = &mut lock(&self.channels)[usize::from(request.value)];
        match request.request {
            2 if numbers[0] == 1 => {
                assert_eq!(numbers[1] & !self.features, 0, "it can't do that");
                assert!(!channel.timing.is_empty(), "started without a bitrate");
                assert!(channel.started.is_none(), "started twice");
                channel.started = Some(numbers[1]);
                channel.starts += 1;
            }
            2 => channel.started = None,
            1 => channel.timing = numbers,
            8 | 10 => {
                channel.data_timing = numbers;
                channel.data_timing_request = request.request;
            }
            other => panic!("unexpected request {other}"),
        }
        Ok(())
    }

    fn write(&self, endpoint: Option<u8>, data: &[u8], _timeout: Duration) -> io::Result<()> {
        assert_eq!(endpoint, None);
        if self.pipe.is_unplugged() {
            return Err(io::ErrorKind::NotConnected.into());
        }
        let number = data[9];
        let flags = self.channel(number).started.expect("not started");
        let size = if flags & FD == 0 { 20 } else { 76 };
        let extra = usize::from(self.features & EXTRA_BYTE != 0 || self.version == 1);
        assert_eq!(data.len(), size + extra);
        if self.alone.load(Ordering::Relaxed) {
            return Ok(());
        }
        let word = |at: usize| u32::from_le_bytes(data[at..at + 4].try_into().unwrap());
        let raw = word(4);
        let id: crate::Id = if raw >> 31 == 1 {
            id::extended(raw & 0x1FFF_FFFF).unwrap()
        } else {
            id::standard(u16::try_from(raw & 0x7FF).unwrap()).unwrap()
        };
        let payload = &data[12..12 + dlc_to_len(data[8]).unwrap()];
        let frame: Frame = if raw >> 30 & 1 == 1 {
            RemoteFrame::new(id, data[8]).unwrap().into()
        } else if data[10] & 2 != 0 {
            let frame = FdFrame::new(id, payload).unwrap();
            let frame = frame.with_brs(data[10] & 4 != 0);
            frame.with_esi(data[10] & 8 != 0).into()
        } else {
            DataFrame::new(id, payload).unwrap().into()
        };
        self.cable.send(self, number, &frame);
        self.report(word(0), raw, data[8..12].try_into().unwrap(), &data[12..]);
        Ok(())
    }

    fn read(&self, endpoint: Option<u8>, size: usize, timeout: Duration) -> io::Result<Vec<u8>> {
        assert_eq!(endpoint, None);
        self.pipe.read(size, timeout)
    }
}

const CLASSIC: u32 = LISTEN_ONLY | LOOP_BACK | HARDWARE_TIMESTAMP;
const WITH_FD: u32 = CLASSIC | FD | HAS_LIMITS_EXTENDED;

struct Adapters {
    cable: Arc<Cable>,
    features: u32,
}

impl Adapters {
    fn new(features: u32) -> Self {
        Self {
            cable: Arc::default(),
            features,
        }
    }

    fn open(&self, config: &GsUsbConfig) -> (Arc<Sim>, UsbBus) {
        let sim = Sim::new(&self.cable, self.features);
        let bus = config.open_device(&found(sim.clone())).unwrap();
        (sim, bus)
    }
}

impl Harness for Adapters {
    fn open(&self, receive_own_messages: bool) -> Box<dyn Bus> {
        let config = GsUsbConfig {
            fd: self.features & FD != 0,
            receive_own_messages,
            ..GsUsbConfig::new("")
        };
        Box::new(self.open(&config).1)
    }
}

mod classic {
    use super::*;
    crate::conformance_tests!(Adapters::new(CLASSIC));
}

mod without_timestamps {
    use super::*;
    crate::conformance_tests!(Adapters::new(0));
}

mod fd {
    use super::*;
    crate::conformance_tests!(Adapters::new(WITH_FD | EXTRA_BYTE));
}

fn frame(raw: u16) -> Frame {
    DataFrame::new(id::standard(raw).unwrap(), &[1])
        .unwrap()
        .into()
}

fn received(bus: &UsbBus) -> Message {
    bus.recv(LONG).unwrap().expect("nothing arrived")
}

#[test]
fn channels_of_one_adapter() {
    let sim = Sim::new(&Arc::default(), CLASSIC);
    let adapter = found(sim.clone());
    let config = |channel| GsUsbConfig {
        channel,
        ..GsUsbConfig::new("")
    };
    let first = config(0).open_device(&adapter).unwrap();
    let second = config(1).open_device(&adapter).unwrap();
    let error = config(1).open_device(&adapter).unwrap_err();
    assert!(error.message().contains("already has channel 1"), "{error}");
    let error = config(2).open_device(&adapter).unwrap_err();
    assert!(error.message().contains("the adapter has 2"), "{error}");

    first.send(&frame(1), LONG).unwrap();
    let msg = received(&second);
    assert_eq!((msg.frame, msg.channel), (frame(1), Some("007@1".into())));
    // A failure to open leaves the others alone.
    assert_eq!(sim.channel(1).starts, 1);
    drop(first);
    assert_eq!(sim.channel(0).started, None);
    assert!(sim.channel(1).started.is_some());
    drop(second);
    assert_eq!(sim.channel(1).started, None);
    config(1).open_device(&adapter).unwrap();
}

#[test]
fn sending_waits_for_others() {
    let adapters = Adapters::new(CLASSIC);
    let (sim, bus) = adapters.open(&GsUsbConfig::new(""));
    sim.alone.store(true, Ordering::Relaxed);
    for _ in 0..SLOTS {
        bus.send(&frame(1), Some(Duration::ZERO)).unwrap();
    }
    let started = Instant::now();
    let error = bus.send(&frame(1), SHORT).unwrap_err();
    assert_eq!(error.kind(), ErrorKind::Timeout);
    assert!(started.elapsed() >= Duration::from_millis(90));
    // Restarting drops them.
    sim.alone.store(false, Ordering::Relaxed);
    bus.set_state(BusState::Active).unwrap();
    bus.send(&frame(1), LONG).unwrap();
}

#[test]
fn states() {
    let adapters = Adapters::new(CLASSIC);
    let (sim, bus) = adapters.open(&GsUsbConfig {
        listen_only: true,
        ..GsUsbConfig::new("")
    });
    assert_eq!(bus.state().unwrap(), BusState::ListenOnly);
    assert_eq!(
        bus.send(&frame(1), LONG).unwrap_err().kind(),
        ErrorKind::Operation
    );
    bus.set_state(BusState::Active).unwrap();
    assert_eq!(sim.channel(0).started, Some(HARDWARE_TIMESTAMP));
    bus.send(&frame(1), LONG).unwrap();

    // Bus-off, as Linux describes it.
    sim.report(u32::MAX, ID_ERROR | 0x40, [8, 0, 0, 0], &[0; 8]);
    let Frame::Error(error) = received(&bus).frame else {
        panic!("not an error frame");
    };
    assert!(error.class.contains(ErrorClass::BUS_OFF));
    assert_eq!(bus.state().unwrap(), BusState::BusOff);
    bus.set_state(BusState::Active).unwrap();
    assert_eq!(bus.state().unwrap(), BusState::Active);
}

#[test]
fn lost_messages_are_reported_once() {
    let (sim, bus) = Adapters::new(CLASSIC).open(&GsUsbConfig::new(""));
    for _ in 0..2 {
        sim.report(u32::MAX, 5, [1, 0, FLAG_OVERFLOW, 0], &[1]);
    }
    assert_eq!(received(&bus).frame, frame(5));
    assert_eq!(bus.recv(LONG).unwrap_err().kind(), ErrorKind::Operation);
    assert_eq!(received(&bus).frame, frame(5));
    assert!(bus.recv(SHORT).unwrap().is_none());
}

#[test]
fn unplugging_closes_the_bus() {
    let (sim, bus) = Adapters::new(CLASSIC).open(&GsUsbConfig::new(""));
    sim.pipe.unplug();
    assert_eq!(bus.recv(LONG).unwrap_err().kind(), ErrorKind::Closed);
    assert_eq!(
        bus.send(&frame(1), LONG).unwrap_err().kind(),
        ErrorKind::Closed
    );
}

#[test]
fn what_an_adapter_lacks() {
    let sim = Sim::new(&Arc::default(), 0);
    let adapter = found(sim);
    let base = GsUsbConfig::new("");
    for (config, what) in [
        (
            GsUsbConfig {
                fd: true,
                ..base.clone()
            },
            "CAN FD",
        ),
        (
            GsUsbConfig {
                listen_only: true,
                ..base.clone()
            },
            "listen-only",
        ),
        (
            GsUsbConfig {
                loopback: true,
                ..base.clone()
            },
            "loopback",
        ),
        (GsUsbConfig { bitrate: 7, ..base }, "7 bit/s"),
    ] {
        let error = config.open_device(&adapter).unwrap_err();
        assert!(error.message().contains(what), "{error}");
    }
}

/// Its first firmware doesn't say what it needs.
#[test]
fn cantact_pro() {
    let mut sim = Arc::into_inner(Sim::new(&Arc::default(), WITH_FD)).unwrap();
    sim.version = 1;
    let sim = Arc::new(sim);
    let mut adapter = found(sim.clone());
    adapter.product = "CANtact Pro".into();
    let config = GsUsbConfig {
        fd: true,
        data_bitrate: Some(2_000_000),
        ..GsUsbConfig::new("")
    };
    let bus = config.open_device(&adapter).unwrap();
    assert_eq!(sim.channel(0).data_timing_request, 8);
    bus.send(&frame(1), LONG).unwrap();
}

#[test]
fn timings() {
    let limits = Range {
        tseg1: (1, 256),
        tseg2: (1, 128),
        sjw: 128,
        brp: (1, 512, 1),
    };
    let segments = limits.find(80_000_000, 500_000, SAMPLE_POINT).unwrap();
    assert_eq!((segments.brp, segments.tseg1, segments.tseg2), (1, 139, 20));
    // candleLight's, on an STM32F0.
    let small = Range {
        tseg1: (2, 16),
        tseg2: (1, 8),
        sjw: 4,
        brp: (1, 1024, 1),
    };
    for (bitrate, quanta) in [(10_000, 16), (125_000, 16), (500_000, 16), (1_000_000, 16)] {
        let s = small.find(48_000_000, bitrate, SAMPLE_POINT).unwrap();
        assert_eq!(super::bitrate(48_000_000, s), bitrate);
        assert_eq!((1 + s.tseg1 + s.tseg2, s.tseg2), (quanta, 2), "{bitrate}");
    }
    let odd = small.find(48_000_000, 83_333, SAMPLE_POINT).unwrap();
    assert_eq!(super::bitrate(48_000_000, odd), 83_333);
    assert_eq!(small.find(48_000_000, 7_000_000, SAMPLE_POINT), None);

    // What the adapter gets: the segment before the sample point is in two parts.
    let config = GsUsbConfig {
        timing: Some(Timing::Classic(
            crate::BitTiming::new(
                8_000_000,
                Segments {
                    brp: 1,
                    tseg1: 13,
                    tseg2: 2,
                    sjw: 1,
                },
            )
            .unwrap(),
        )),
        ..GsUsbConfig::new("")
    };
    let (sim, bus) = Adapters::new(CLASSIC).open(&config);
    assert_eq!(bus.info().bitrate, Some(500_000));
    let timing = sim.channel(0).timing;
    assert_eq!(timing.iter().take(3).sum::<u32>() + 1, 16);
    assert_eq!(timing[4], 10);
}

#[test]
fn options() {
    let parse = |interface, config: BusConfig| GsUsbConfig::from_config(interface, &config);
    let config = parse("gs_usb", BusConfig::new("gs_usb", "00ABCDEF@1")).unwrap();
    assert_eq!(config.selector, Selector::Serial("00ABCDEF".into()));
    assert_eq!((config.channel, config.bitrate), (1, 500_000));
    let config = parse("gs_usb", BusConfig::new("gs_usb", "2")).unwrap();
    assert_eq!(config.selector, Selector::Index(2));
    let config = BusConfig::new("gs_usb", "").with_extra("bus", 1);
    let selector = parse("gs_usb", config).unwrap().selector;
    let address = Selector::Address {
        bus: Some(1),
        address: None,
    };
    assert_eq!(selector, address);
    let config = BusConfig::new("cantact", "ch:1").with_extra("monitor", true);
    let config = parse("cantact", config).unwrap();
    assert_eq!((config.channel, config.listen_only), (1, true));
    assert_eq!(config.selector, Selector::First);
    for (interface, channel) in [("gs_usb", "0@x"), ("cantact", "x")] {
        assert!(parse(interface, BusConfig::new(interface, channel)).is_err());
    }
}

#[test]
fn selecting() {
    let devices = || {
        ["1/4", "2/7"]
            .into_iter()
            .zip(["AA", "BB"])
            .map(|(key, serial)| {
                let sim = Sim::new(&Arc::default(), 0);
                let mut found = Found::simulated(key.into(), sim);
                found.serial = serial.into();
                found
            })
            .collect::<Vec<_>>()
    };
    let select = |s: Selector| s.select("gs_usb", devices()).map(|f| f.serial);
    let address = |bus, address| Selector::Address { bus, address };
    assert_eq!(select(Selector::First).unwrap(), "AA");
    assert_eq!(select(Selector::Index(1)).unwrap(), "BB");
    assert_eq!(select(Selector::Serial("bb".into())).unwrap(), "BB");
    assert_eq!(select(address(Some(2), None)).unwrap(), "BB");
    assert_eq!(select(address(Some(2), Some(7))).unwrap(), "BB");
    for missing in [
        Selector::Index(2),
        Selector::Serial("C".into()),
        address(Some(1), Some(7)),
    ] {
        let error = select(missing).unwrap_err();
        assert!(error.message().contains("found: AA, BB"), "{error}");
    }
}

proptest! {
    #[test]
    fn anything_can_arrive(bytes in proptest::collection::vec(any::<u8>(), 0..90)) {
        let _ = decode(&bytes);
        let _ = Limits::parse(&bytes);
    }

    /// Whatever an adapter says about itself, a timing keeps to it.
    #[test]
    fn found_timings_are_valid(
        numbers in proptest::collection::vec(0u32..600, 8),
        clock in 1_000_000u32..200_000_000,
        bitrate in 1_000u32..8_000_000,
    ) {
        let bytes: Vec<u8> = numbers.iter().flat_map(|n| n.to_le_bytes()).collect();
        if let Some(range) = Range::parse(&bytes, 0) {
            if let Some(segments) = range.find(clock, bitrate, SAMPLE_POINT) {
                prop_assert!(range.contains(segments), "{range:?} {segments:?}");
            }
        }
    }
}
