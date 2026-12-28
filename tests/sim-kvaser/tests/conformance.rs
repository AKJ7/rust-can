//! The kvaser backend against the simulated CANlib.
#![allow(unsafe_code)]

use std::sync::atomic::{AtomicI32, Ordering};
use std::time::{Duration, SystemTime};

use canbus::conformance::Harness;
use canbus::conformance::asynchronous::AsyncHarness;
use canbus::{
    Bus, BusConfig, BusState, Capabilities, Channel, DataFrame, Direction, DynAsyncBus, ErrorKind,
    FdConfig, FdFrame, Frame, ProtocolViolation, RemoteFrame, Timestamp, id, open, open_async,
};
use sim_core::testing::PrivateLibrary;

canbus::vendor_library! {
    /// What the simulator has besides the real library's functions.
    struct Sim("the simulated CANlib") {
        env: "",
        names: [],
        locations: [],
        abi: "system",
        required {
            fn sim_bus_off(channel: i32);
            fn sim_tx_full(count: u32);
            fn sim_unplug();
            fn sim_bitrates(channel: i32) -> u64;
            fn sim_silent(channel: i32) -> bool;
        }
    }
}

/// Eight channels on a cable of their own.
struct Adapters {
    library: PrivateLibrary,
    fd: bool,
    next: AtomicI32,
}

const LONG: Option<Duration> = Some(Duration::from_secs(2));
const SHORT: Option<Duration> = Some(Duration::from_millis(100));

impl Adapters {
    fn new(fd: bool) -> Self {
        Self {
            library: PrivateLibrary::new("sim_kvaser"),
            fd,
            next: AtomicI32::new(0),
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
            ..BusConfig::new("kvaser", number.to_string())
        }
        .with_extra("library", self.library.path().to_str().unwrap())
    }

    fn bus(&self) -> Box<dyn Bus> {
        open(self.config()).unwrap()
    }

    fn sim(&self) -> &'static Sim {
        Sim::load(Some(self.library.path())).unwrap()
    }

    fn bitrates(&self, channel: i32) -> (u64, u64) {
        // SAFETY: takes a number.
        let both = unsafe { (self.sim().sim_bitrates)(channel) };
        (both >> 32, both & 0xFFFF_FFFF)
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
    let mut config = adapters.config();
    config.fd = Some(FdConfig {
        data_bitrate: Some(5_000_000),
    });
    let _bus = open(config).unwrap();
    assert_eq!(adapters.bitrates(1), (500_000, 5_000_000));

    let adapters = Adapters::new(false);
    for (channel, bitrate) in [(0, 125_000), (1, 200_000)] {
        let mut config = adapters.config();
        config.bitrate = Some(bitrate);
        let _bus = open(config).unwrap();
        assert_eq!(adapters.bitrates(channel).0, u64::from(bitrate));
    }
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
        }
    }
}

/// The simulated clocks start again 0.3 s after the library was loaded.
#[test]
fn timestamps_go_on_when_the_counter_starts_again() {
    let adapters = Adapters::new(false);
    let (a, b) = (adapters.bus(), adapters.bus());
    let mut last = None;
    for _ in 0..10 {
        a.send(&frame(1), LONG).unwrap();
        let time = b.recv(LONG).unwrap().unwrap().timestamp;
        let now = Timestamp::from(SystemTime::now()).as_nanos();
        assert!(now.abs_diff(time.as_nanos()) < 1_000_000_000);
        assert!(last < Some(time));
        last = Some(time);
        std::thread::sleep(Duration::from_millis(60));
    }
}

#[test]
fn channels_are_found_by_serial_number() {
    let adapters = Adapters::new(false);
    let named = |channel: &str| BusConfig {
        channel: channel.into(),
        ..adapters.config()
    };
    let bus = open(named("serial:1002/2")).unwrap();
    assert_eq!(
        bus.info().device.as_deref(),
        Some("Kvaser Simulator Pro 2xHS, S/N 1002 (#2)")
    );
    assert_eq!(adapters.bitrates(5).0, 500_000);
    for missing in ["serial:1002/3", "serial:5", "99"] {
        let err = open(named(missing)).err().unwrap();
        assert_eq!(err.kind(), ErrorKind::Initialization, "{missing}");
    }
}

#[test]
fn sharing_a_channel() {
    let adapters = Adapters::new(false);
    let config = adapters.config();
    let first = open(config.clone()).unwrap();
    let watching = BusConfig {
        receive_own_messages: true,
        ..config.clone()
    };
    let second = open(watching.with_extra("no_init_access", true)).unwrap();
    let caps = second.info().capabilities;
    assert!(!caps.contains(Capabilities::CONFIGURE));
    assert_eq!(second.info().bitrate, None);
    assert!(second.set_state(BusState::ListenOnly).is_err());
    first.send(&frame(1), LONG).unwrap();
    let msg = second.recv(LONG).unwrap().unwrap();
    assert_eq!((msg.frame, msg.direction), (frame(1), Direction::Tx));
    second.send(&frame(2), LONG).unwrap();
    assert!(first.recv(SHORT).unwrap().is_none());

    let exclusive = adapters.config().with_extra("exclusive", true);
    let _bus = open(exclusive.clone()).unwrap();
    let err = open(exclusive).err().unwrap();
    assert_eq!(err.kind(), ErrorKind::Initialization);
}

#[test]
fn listen_only() {
    let adapters = Adapters::new(false);
    // SAFETY: takes a number.
    let silent = || unsafe { (adapters.sim().sim_silent)(0) };
    let quiet = open(adapters.config().with_extra("driver_mode", false)).unwrap();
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

    // Rather than disturbing the bus.
    let config = adapters.config().with_extra("driver_mode", false);
    assert!(open(config.with_extra("no_init_access", true)).is_err());
}

#[test]
fn bus_off_and_recovery() {
    let adapters = Adapters::new(false);
    let (a, b) = (adapters.bus(), adapters.bus());
    assert_eq!(a.state().unwrap(), BusState::Active);
    // SAFETY: takes a number.
    unsafe { (adapters.sim().sim_bus_off)(0) };
    assert_eq!(a.state().unwrap(), BusState::BusOff);
    assert!(a.send(&frame(1), SHORT).is_err());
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

#[test]
fn a_classic_controller_reports_fd_frames_as_errors() {
    let adapters = Adapters::new(false);
    let classic = adapters.bus();
    let fd = open(BusConfig {
        fd: Some(FdConfig::default()),
        ..adapters.config()
    })
    .unwrap();
    let long = FdFrame::new(id::standard(1).unwrap(), &[0; 64]).unwrap();
    fd.send(&long.into(), LONG).unwrap();
    let Frame::Error(e) = classic.recv(LONG).unwrap().unwrap().frame else {
        panic!("no error frame");
    };
    assert_eq!(e.protocol_violation, Some(ProtocolViolation::Form));
}

#[test]
fn full_queues() {
    let adapters = Adapters::new(false);
    let (a, b) = (adapters.bus(), adapters.bus());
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

    for _ in 0..sim_kvaser::QUEUE_SIZE {
        a.send(&frame(2), LONG).unwrap();
    }
    assert_eq!(b.recv(LONG).unwrap_err().kind(), ErrorKind::Operation);
    // The message that said so is not lost itself.
    assert_eq!(b.recv(LONG).unwrap().unwrap().frame, frame(1));
    assert_eq!(b.recv(LONG).unwrap().unwrap().frame, frame(2));
}

#[test]
fn unplugging_closes_the_bus() {
    let adapters = Adapters::new(false);
    let bus = adapters.bus();
    // SAFETY: takes nothing.
    unsafe { (adapters.sim().sim_unplug)() };
    let err = bus.recv(None).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Closed);
    assert!(err.message().contains("Handle is invalid"), "{err}");
}
