//! The `tosun_lin` backend against the simulated `libTSCAN`.
#![allow(unsafe_code)]

use std::any::Any;
use std::sync::atomic::{AtomicU8, Ordering};
use std::time::Duration;

use canbus::conformance::lin::LinHarness;
use canbus::lin::{self, LinBus, LinErrorKind, LinEvent, LinFrame, LinId, LinMode};
use canbus::{BusConfig, ErrorKind};
use sim_core::testing::PrivateLibrary;

canbus::vendor_library! {
    /// What the simulator has besides the real library's functions.
    struct Sim("the simulated libTSCAN") {
        env: "",
        names: [],
        locations: [],
        abi: "system",
        required {
            fn sim_answer(id: u8, data: *const u8, len: usize);
            fn sim_error();
            fn sim_connected() -> u32;
        }
    }
}

const LONG: Option<Duration> = Some(Duration::from_secs(2));

/// Two devices with four channels each on a cable of their own.
struct Devices {
    library: PrivateLibrary,
    next: AtomicU8,
}

impl Devices {
    fn new() -> Self {
        Self {
            library: PrivateLibrary::new("sim_tosun"),
            next: AtomicU8::new(0),
        }
    }

    fn config(&self, channel: &str) -> BusConfig {
        BusConfig::new("tosun_lin", channel)
            .with_extra("library", self.library.path().to_str().unwrap())
    }

    fn sim(&self) -> &'static Sim {
        Sim::load(Some(self.library.path())).unwrap()
    }

    fn connected(&self) -> u32 {
        // SAFETY: takes nothing.
        unsafe { (self.sim().sim_connected)() }
    }
}

impl LinHarness for Devices {
    fn open(&self, mode: LinMode, own_messages: bool) -> Box<dyn LinBus> {
        let number = self.next.fetch_add(1, Ordering::Relaxed);
        let config = BusConfig {
            receive_own_messages: own_messages,
            ..self.config(&format!("SIM{}:{}@{mode}", number % 2, number / 2))
        };
        lin::open(&config).unwrap()
    }

    fn answer(&self, frame: &LinFrame) -> Box<dyn Any> {
        let data = frame.data();
        // SAFETY: there are as many data as given.
        unsafe { (self.sim().sim_answer)(frame.id().as_raw(), data.as_ptr(), data.len()) };
        Box::new(())
    }

    fn slaves_answer(&self) -> bool {
        false
    }
}

canbus::lin_conformance_tests!(Devices::new());

#[test]
fn channels_share_a_device() {
    let devices = Devices::new();
    let first = lin::open(&devices.config("SIM1:0@slave")).unwrap();
    let second = lin::open(&devices.config("SIM1:1")).unwrap();
    assert_eq!(devices.connected(), 1);
    drop(first);
    assert_eq!(devices.connected(), 1);
    second.send_header(LinId::MAX, None).unwrap();
    drop(second);
    assert_eq!(devices.connected(), 0);
}

#[test]
fn opening_fails_cleanly() {
    let devices = Devices::new();
    let error = |channel| lin::open(&devices.config(channel)).err().unwrap();
    let err = error("NONE:0");
    assert_eq!(err.kind(), ErrorKind::Initialization);
    assert!(err.message().contains("device not found"), "{err}");
    assert!(error("SIM0:4").message().contains("4 LIN channels"));
    assert_eq!(devices.connected(), 0);
}

#[test]
fn errors_and_slaves() {
    let devices = Devices::new();
    let bus = devices.open(LinMode::Slave, false);
    // SAFETY: takes nothing.
    unsafe { (devices.sim().sim_error)() };
    let LinEvent::Error(e) = bus.recv(LONG).unwrap().unwrap().frame else {
        panic!("no error");
    };
    assert_eq!(e.kind(), LinErrorKind::Other(Some(7)));
    let err = bus.set_response(&LinFrame::new(LinId::MAX, &[1]).unwrap());
    assert_eq!(err.unwrap_err().kind(), ErrorKind::Unsupported);
}
