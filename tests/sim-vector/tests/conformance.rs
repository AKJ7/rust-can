//! The vector backend against the simulated XL Driver Library.
#![allow(unsafe_code)]

use std::sync::atomic::{AtomicU8, Ordering};
use std::time::{Duration, SystemTime};

use canbus::conformance::Harness;
use canbus::conformance::asynchronous::AsyncHarness;
use canbus::{
    BitTiming, Bus, BusConfig, BusState, Capabilities, Channel, ControllerState, DataFrame,
    Direction, DynAsyncBus, ErrorKind, FdConfig, FdFrame, Frame, ProtocolViolation, RemoteFrame,
    Segments, Timestamp, Timing, id, open, open_async,
};
use sim_core::testing::PrivateLibrary;

canbus::vendor_library! {
    /// What the simulator has besides the real library's functions.
    struct Sim("the simulated XL Driver Library") {
        env: "",
        names: [],
        locations: [],
        abi: "system",
        required {
            fn sim_bus_off(channel: u8);
            fn sim_ack_error(channel: u8);
            fn sim_tx_full(count: u32);
            fn sim_unplug();
            fn sim_bitrates(channel: u8) -> u64;
            fn sim_silent(channel: u8) -> bool;
            fn sim_open_count() -> u32;
        }
    }
}

/// Eight channels on a cable of their own.
struct Adapters {
    library: PrivateLibrary,
    fd: bool,
    next: AtomicU8,
}

const LONG: Option<Duration> = Some(Duration::from_secs(2));
const SHORT: Option<Duration> = Some(Duration::from_millis(100));

impl Adapters {
    fn new(fd: bool) -> Self {
        Self {
            library: PrivateLibrary::new("sim_vector"),
            fd,
            next: AtomicU8::new(0),
        }
    }

    /// The configuration for the next channel.
    fn config(&self) -> BusConfig {
        let number = self.next.fetch_add(1, Ordering::Relaxed);
        BusConfig {
            bitrate: Some(500_000),
            fd: self.fd.then_some(FdConfig {
                data_bitrate: Some(2_000_000),
            }),
            ..BusConfig::new("vector", number.to_string())
        }
        .with_extra("library", self.library.path().to_str().unwrap())
    }

    fn bus(&self) -> Box<dyn Bus> {
        open(self.config()).unwrap()
    }

    fn sim(&self) -> &'static Sim {
        Sim::load(Some(self.library.path())).unwrap()
    }

    fn bitrates(&self, channel: u8) -> (u64, u64) {
        // SAFETY: takes a number.
        let both = unsafe { (self.sim().sim_bitrates)(channel) };
        (both >> 32, both & 0xFFFF_FFFF)
    }

    fn open_count(&self) -> u32 {
        // SAFETY: takes nothing.
        unsafe { (self.sim().sim_open_count)() }
    }
}

impl Harness for Adapters {
    fn open(&self, receive_own_messages: bool) -> Box<dyn Bus> {
        let config = BusConfig {
            receive_own_messages,
            ..self.config()
        };
        open(config).unwrap()
    }
}

impl AsyncHarness for Adapters {
    async fn open(&self, receive_own_messages: bool) -> Box<dyn DynAsyncBus> {
        let config = BusConfig {
            receive_own_messages,
            ..self.config()
        };
        open_async(config).await.unwrap()
    }
}

mod fd {
    use super::*;

    canbus::conformance_tests!(Adapters::new(true));
    canbus::async_conformance_tests!(Adapters::new(true));
}

mod classic {
    use super::*;

    canbus::conformance_tests!(Adapters::new(false));
    canbus::async_conformance_tests!(Adapters::new(false));
}

fn frame(data: u8) -> Frame {
    DataFrame::new(id::standard(1).unwrap(), &[data])
        .unwrap()
        .into()
}

#[test]
fn bitrates_reach_the_driver() {
    let adapters = Adapters::new(true);
    let bus = adapters.bus();
    assert_eq!(adapters.bitrates(0), (500_000, 2_000_000));
    assert_eq!(bus.info().bitrate, Some(500_000));
    assert_eq!(bus.info().data_bitrate, Some(2_000_000));

    let adapters = Adapters::new(false);
    let mut config = adapters.config();
    config.bitrate = Some(125_000);
    let _bus = open(config).unwrap();
    assert_eq!(adapters.bitrates(0).0, 125_000);
}

#[test]
fn every_kind_of_frame() {
    for fd in [false, true] {
        let adapters = Adapters::new(fd);
        let (a, b) = (adapters.bus(), adapters.bus());
        let ext = id::extended(0x1FFF_FFFF).unwrap();
        let mut frames: Vec<Frame> = vec![
            RemoteFrame::new(ext, 5).unwrap().into(),
            DataFrame::new(id::standard(0).unwrap(), &[])
                .unwrap()
                .into(),
            DataFrame::new(ext, &[1, 2, 3, 4, 5, 6, 7, 8])
                .unwrap()
                .into(),
        ];
        if fd {
            let long = FdFrame::new(ext, &[7; 48]).unwrap();
            let short = FdFrame::new(ext, &[7; 3]).unwrap().with_brs(true);
            frames.extend([long.into(), short.into()]);
        }
        for frame in &frames {
            a.send(frame, LONG).unwrap();
            let msg = b.recv(LONG).unwrap().unwrap();
            assert_eq!(&msg.frame, frame);
            assert_eq!(msg.channel, Some(Channel::Index(1)));
            let now = Timestamp::from(SystemTime::now()).as_nanos();
            assert!(now.abs_diff(msg.timestamp.as_nanos()) < 1_000_000_000);
        }
    }
}

#[test]
fn finding_channels() {
    let adapters = Adapters::new(false);
    let bus = |channel: &str, option: &str, value: &str| {
        let config = BusConfig {
            channel: channel.into(),
            ..adapters.config()
        };
        open(config.with_extra(option, value))
    };
    let device = |bus: Box<dyn Bus>| bus.info().device.clone().unwrap();
    let second = "VN1630A Channel 2, S/N 1001";
    assert_eq!(device(bus("3", "app_name", "CANalyzer").unwrap()), second);
    assert_eq!(device(bus("4", "app_name", "Reversed").unwrap()), second);
    assert_eq!(device(bus("3", "app_name", "").unwrap()), second);
    assert_eq!(device(bus("1", "serial", "1001").unwrap()), second);
    assert_eq!(device(bus("0", "channel_index", "3").unwrap()), second);

    for (channel, option, value) in [
        // Assigned to an adapter that isn't there.
        ("8", "app_name", "CANalyzer"),
        ("0", "app_name", "Unknown"),
        ("8", "app_name", ""),
        ("2", "serial", "1001"),
        ("0", "serial", "5"),
        ("0", "channel_index", "8"),
    ] {
        let err = bus(channel, option, value).err().unwrap();
        assert_eq!(err.kind(), ErrorKind::Initialization, "{option}: {err}");
    }
    // Nothing stays open, also after errors.
    assert_eq!(adapters.open_count(), 0);
}

#[test]
fn another_program_set_the_channel_up() {
    for fd in [false, true] {
        let adapters = Adapters::new(fd);
        let config = adapters.config();
        let first = open(config.clone()).unwrap();
        assert!(first.info().capabilities.contains(Capabilities::CONFIGURE));

        let same = open(config.clone()).unwrap();
        let caps = same.info().capabilities;
        assert!(!caps.intersects(Capabilities::CONFIGURE | Capabilities::LISTEN_ONLY));
        let err = same.set_state(BusState::ListenOnly).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::Unsupported);
        first.send(&frame(1), LONG).unwrap();
        assert_eq!(same.recv(LONG).unwrap().unwrap().frame, frame(1));

        let count = adapters.open_count();
        let different = BusConfig {
            bitrate: Some(250_000),
            ..config.clone()
        };
        let err = open(different).err().unwrap();
        assert_eq!(err.kind(), ErrorKind::Initialization);
        assert!(err.message().contains("at 500000"), "{err}");
        assert!(open(config.clone().with_extra("listen_only", true)).is_err());
        assert_eq!(adapters.open_count(), count);
        assert_eq!(adapters.bitrates(0).0, 500_000);

        // Once it is closed, the next one may.
        drop(first);
        let next = open(config).unwrap();
        assert!(next.info().capabilities.contains(Capabilities::CONFIGURE));
    }
}

#[test]
fn a_bus_without_a_bitrate_takes_the_channel_as_it_is() {
    let adapters = Adapters::new(false);
    let config = adapters.config();
    let first = open(config.clone()).unwrap();
    let watching = BusConfig {
        bitrate: None,
        ..config
    };
    let second = open(watching).unwrap();
    assert_eq!(second.info().bitrate, Some(500_000));
    second.send(&frame(1), LONG).unwrap();
    assert_eq!(first.recv(LONG).unwrap().unwrap().frame, frame(1));
}

#[test]
fn exact_timing() {
    let adapters = Adapters::new(false);
    let segments = |tseg1, tseg2| Segments {
        brp: 1,
        tseg1,
        tseg2,
        sjw: 1,
    };
    let with = |segments| BusConfig {
        bitrate: None,
        timing: Some(Timing::Classic(
            BitTiming::new(8_000_000, segments).unwrap(),
        )),
        channel: "0".into(),
        ..adapters.config()
    };
    let _first = open(with(segments(13, 2))).unwrap();
    assert_eq!(adapters.bitrates(0).0, 500_000);
    assert!(open(with(segments(13, 2))).is_ok());
    assert!(open(with(segments(11, 4))).is_err());
}

#[test]
fn own_messages() {
    for fd in [false, true] {
        let adapters = Adapters::new(fd);
        let bus = open(BusConfig {
            receive_own_messages: true,
            ..adapters.config()
        })
        .unwrap();
        bus.send(&frame(1), LONG).unwrap();
        let msg = bus.recv(LONG).unwrap().unwrap();
        assert_eq!((msg.frame, msg.direction), (frame(1), Direction::Tx));
    }
}

#[test]
fn listen_only() {
    let adapters = Adapters::new(false);
    // SAFETY: takes a number.
    let silent = || unsafe { (adapters.sim().sim_silent)(0) };
    let quiet = open(adapters.config().with_extra("listen_only", true)).unwrap();
    let other = adapters.bus();
    assert!(silent());
    assert_eq!(quiet.state().unwrap(), BusState::ListenOnly);
    assert!(quiet.send(&frame(1), LONG).is_err());
    other.send(&frame(2), LONG).unwrap();
    assert_eq!(quiet.recv(LONG).unwrap().unwrap().frame, frame(2));

    quiet.set_state(BusState::Active).unwrap();
    assert!(!silent());
    quiet.send(&frame(3), LONG).unwrap();
    assert_eq!(other.recv(LONG).unwrap().unwrap().frame, frame(3));

    // A program that went before doesn't leave the channel silent.
    quiet.set_state(BusState::ListenOnly).unwrap();
    drop(quiet);
    let config = BusConfig {
        channel: "0".into(),
        ..adapters.config()
    };
    let _bus = open(config).unwrap();
    assert!(!silent());
}

#[test]
fn bus_off_and_recovery() {
    for fd in [false, true] {
        let adapters = Adapters::new(fd);
        let (a, b) = (adapters.bus(), adapters.bus());
        assert_eq!(a.state().unwrap(), BusState::Active);
        // The answer to that is not for the program.
        assert!(a.recv(SHORT).unwrap().is_none());
        // SAFETY: takes a number.
        unsafe { (adapters.sim().sim_bus_off)(0) };
        let Frame::Error(e) = a.recv(LONG).unwrap().unwrap().frame else {
            panic!("no error frame");
        };
        assert_eq!(e.controller_state, Some(ControllerState::BusOff));
        assert_eq!((e.tx_error_count, e.rx_error_count), (Some(255), Some(0)));
        assert_eq!(a.state().unwrap(), BusState::BusOff);
        assert!(a.recv(SHORT).unwrap().is_none());
        let err = a.send(&frame(1), SHORT).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::Timeout);
        // Also while another thread is receiving.
        std::thread::scope(|s| {
            let waiting = s.spawn(|| a.recv(None).unwrap().unwrap().frame);
            std::thread::sleep(Duration::from_millis(50));
            a.set_state(BusState::Active).unwrap();
            assert_eq!(a.state().unwrap(), BusState::Active);
            b.send(&frame(2), LONG).unwrap();
            assert_eq!(waiting.join().unwrap(), frame(2));
        });
    }
}

#[test]
fn errors_on_the_bus() {
    let adapters = Adapters::new(true);
    let bus = adapters.bus();
    // SAFETY: takes a number.
    unsafe { (adapters.sim().sim_ack_error)(0) };
    let Frame::Error(e) = bus.recv(LONG).unwrap().unwrap().frame else {
        panic!("no error frame");
    };
    assert_eq!(e.protocol_violation, Some(ProtocolViolation::Ack));

    // A classic controller doesn't understand CAN FD.
    let classic = open(BusConfig {
        fd: None,
        ..adapters.config()
    })
    .unwrap();
    let long = FdFrame::new(id::standard(1).unwrap(), &[0; 64]).unwrap();
    bus.send(&long.into(), LONG).unwrap();
    let msg = classic.recv(LONG).unwrap().unwrap();
    assert!(matches!(msg.frame, Frame::Error(_)));
}

#[test]
fn full_queues() {
    for (fd, size) in [(false, 16), (true, 8192)] {
        let adapters = Adapters::new(fd);
        let a = adapters.bus();
        let b = open(adapters.config().with_extra("rx_queue_size", size)).unwrap();
        let sim = adapters.sim();
        // SAFETY: takes a number.
        unsafe { (sim.sim_tx_full)(3) };
        a.send(&frame(1), LONG).unwrap();
        // SAFETY: takes a number.
        unsafe { (sim.sim_tx_full)(1_000_000) };
        let err = a.send(&frame(1), SHORT).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::Timeout);
        // SAFETY: takes a number.
        unsafe { (sim.sim_tx_full)(0) };
        a.flush_tx().unwrap();

        for _ in 0..size {
            a.send(&frame(2), LONG).unwrap();
        }
        assert_eq!(b.recv(LONG).unwrap_err().kind(), ErrorKind::Operation);
        // The message that said so is not lost itself.
        assert_eq!(b.recv(LONG).unwrap().unwrap().frame, frame(1));
        assert_eq!(b.recv(LONG).unwrap().unwrap().frame, frame(2));
    }
}

#[test]
fn unplugging_closes_the_bus() {
    let adapters = Adapters::new(false);
    let bus = adapters.bus();
    // SAFETY: takes nothing.
    unsafe { (adapters.sim().sim_unplug)() };
    let err = bus.recv(None).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Closed);
    assert!(err.message().contains("XL_ERR_HW_NOT_PRESENT"), "{err}");
    drop(bus);
    assert_eq!(adapters.open_count(), 0);
}
