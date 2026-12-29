//! The j2534 backend against the simulated driver.
#![allow(unsafe_code)]

use std::time::{Duration, SystemTime};

use canbus::conformance::Harness;
use canbus::conformance::asynchronous::AsyncHarness;
use canbus::{
    Bus, BusConfig, DataFrame, Direction, DynAsyncBus, ErrorKind, Frame, RemoteFrame, Timestamp,
    id, open, open_async,
};
use sim_core::testing::PrivateLibrary;

canbus::vendor_library! {
    /// What the simulator has besides the real API.
    struct Sim("the simulated J2534 driver") {
        env: "",
        names: [],
        locations: [],
        abi: "system",
        required {
            fn sim_unplug();
            fn sim_standard_only();
            fn sim_no_loopback();
            fn sim_tx_full(count: u32);
            fn sim_bitrate() -> u32;
            fn sim_open_count() -> u32;
        }
    }
}

const LONG: Option<Duration> = Some(Duration::from_secs(2));
const SHORT: Option<Duration> = Some(Duration::from_millis(100));

/// Devices on a cable of their own.
struct Devices(PrivateLibrary);

impl Devices {
    fn new() -> Self {
        Self(PrivateLibrary::new("sim_j2534"))
    }

    fn config(&self) -> BusConfig {
        BusConfig::new("j2534", self.0.path().to_str().unwrap())
    }

    fn bus(&self) -> Box<dyn Bus> {
        open(self.config()).unwrap()
    }

    fn own(&self) -> BusConfig {
        BusConfig {
            receive_own_messages: true,
            ..self.config()
        }
    }

    fn sim(&self) -> &'static Sim {
        Sim::load(Some(self.0.path())).unwrap()
    }
}

impl Harness for Devices {
    fn open(&self, receive_own_messages: bool) -> Box<dyn Bus> {
        open(BusConfig {
            receive_own_messages,
            ..self.config()
        })
        .unwrap()
    }
}

impl AsyncHarness for Devices {
    async fn open(&self, receive_own_messages: bool) -> Box<dyn DynAsyncBus> {
        let config = BusConfig {
            receive_own_messages,
            ..self.config()
        };
        open_async(config).await.unwrap()
    }
}

canbus::conformance_tests!(Devices::new());
canbus::async_conformance_tests!(Devices::new());

fn frame(data: u8) -> Frame {
    DataFrame::new(id::standard(1).unwrap(), &[data])
        .unwrap()
        .into()
}

#[test]
fn opening_and_closing() {
    let devices = Devices::new();
    let sim = devices.sim();
    let (count, bitrate) = (sim.sim_open_count, sim.sim_bitrate);
    let config = BusConfig {
        bitrate: Some(250_000),
        ..devices.config()
    };
    let bus = open(config).unwrap();
    // SAFETY: takes nothing.
    assert_eq!(unsafe { bitrate() }, 250_000);
    assert_eq!(bus.info().bitrate, Some(250_000));
    let device = bus.info().device.clone().unwrap();
    assert!(device.ends_with("firmware 1.17, driver 3.02"), "{device}");
    bus.close().unwrap();
    let wrong = BusConfig {
        bitrate: Some(123_456),
        ..devices.config()
    };
    let err = open(wrong).err().unwrap();
    assert_eq!(err.kind(), ErrorKind::Initialization);
    assert!(
        err.message().contains("invalid bitrate (simulated)"),
        "{err}"
    );
    // SAFETY: takes nothing.
    assert_eq!(unsafe { count() }, 0);
}

#[test]
fn remote_frames_are_refused() {
    let bus = Devices::new().bus();
    let remote = RemoteFrame::new(id::standard(1).unwrap(), 2).unwrap();
    let err = bus.send(&remote.into(), LONG).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::InvalidInput);
}

/// The simulated clocks start again 0.3 s after the driver was loaded.
#[test]
fn timestamps_go_on_when_the_counter_starts_again() {
    let devices = Devices::new();
    let (a, b) = (devices.bus(), devices.bus());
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
fn own_messages_without_loopback() {
    let devices = Devices::new();
    // SAFETY: takes nothing.
    unsafe { (devices.sim().sim_no_loopback)() };
    let bus = open(devices.own()).unwrap();
    bus.send(&frame(1), LONG).unwrap();
    let msg = bus.recv(LONG).unwrap().unwrap();
    assert_eq!((msg.frame, msg.direction), (frame(1), Direction::Tx));
    assert!(bus.recv(SHORT).unwrap().is_none());
}

#[test]
fn devices_for_one_kind_of_identifier() {
    let devices = Devices::new();
    let sender = devices.bus();
    // SAFETY: takes nothing.
    unsafe { (devices.sim().sim_standard_only)() };
    let bus = devices.bus();
    let extended = DataFrame::new(id::extended(1).unwrap(), &[]).unwrap();
    sender.send(&extended.into(), LONG).unwrap();
    sender.send(&frame(2), LONG).unwrap();
    assert_eq!(bus.recv(LONG).unwrap().unwrap().frame, frame(2));
}

#[test]
fn full_queues() {
    let devices = Devices::new();
    let (a, b) = (devices.bus(), devices.bus());
    let full = devices.sim().sim_tx_full;
    // SAFETY: takes a number.
    unsafe { full(3) };
    a.send(&frame(1), LONG).unwrap();
    // SAFETY: takes a number.
    unsafe { full(1_000_000) };
    let err = a.send(&frame(1), SHORT).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Timeout);
    // SAFETY: takes a number.
    unsafe { full(0) };
    for _ in 0..sim_j2534::QUEUE_SIZE {
        a.send(&frame(2), LONG).unwrap();
    }
    assert_eq!(b.recv(LONG).unwrap_err().kind(), ErrorKind::Operation);
    // The messages that came with the error are not lost.
    assert_eq!(b.recv(LONG).unwrap().unwrap().frame, frame(1));
    for _ in 1..sim_j2534::QUEUE_SIZE {
        assert_eq!(b.recv(LONG).unwrap().unwrap().frame, frame(2));
    }
    assert!(b.recv(SHORT).unwrap().is_none());
}

#[test]
fn unplugging_closes_the_bus() {
    let devices = Devices::new();
    let bus = devices.bus();
    // SAFETY: takes nothing.
    unsafe { (devices.sim().sim_unplug)() };
    assert_eq!(bus.recv(None).unwrap_err().kind(), ErrorKind::Closed);
    let err = bus.send(&frame(1), LONG).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Closed);
    let err = open(devices.config()).err().unwrap();
    assert_eq!(err.kind(), ErrorKind::Initialization);
}
