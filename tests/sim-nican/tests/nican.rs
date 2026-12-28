//! The `nican` backend against the simulated `nican.dll`.
#![allow(unsafe_code)]

use canbus::{BusState, Capabilities, ErrorKind, Frame, open};
use suite::{Adapters, Kind, LONG, frame};

#[path = "../../suite.rs"]
mod suite;

canbus::vendor_library! {
    /// What the simulator has besides the real library's functions.
    struct Sim("the simulated NI-CAN") {
        env: "",
        names: [],
        locations: [],
        abi: "system",
        required {
            fn sim_error();
            fn sim_bus_off(handle: u32);
        }
    }
}

const KIND: Kind = Kind {
    interface: "nican",
    simulator: "sim_nican",
    channel: |n| format!("CAN{n}"),
    extra: |_| Vec::new(),
    unplugged: Some(ErrorKind::Operation),
    says_losses: false,
    queue_size: 1024,
};

suite::suite!(KIND);

#[test]
fn settings_reach_the_driver() {
    const BAUD_RATE: &str = "80000007";
    const LOG_ERRORS: &str = "8001000A";
    let adapters = Adapters::new(KIND, false);
    let mut config = adapters.config();
    config.bitrate = None;
    let bus = open(config).unwrap();
    // Then it is what NI's explorer has.
    assert_eq!(bus.info().bitrate, None);
    assert_eq!(adapters.setting(BAUD_RATE), None);
    assert_eq!(adapters.setting(LOG_ERRORS), Some(1));
    for mask in ["80010002", "80010004"] {
        assert_eq!(adapters.setting(mask), Some(0));
    }
    let bus = open(adapters.config().with_extra("log_errors", false)).unwrap();
    assert_eq!(adapters.setting(BAUD_RATE), Some(500_000));
    assert_eq!(adapters.setting(LOG_ERRORS), Some(0));
    let capabilities = bus.info().capabilities;
    assert!(!capabilities.contains(Capabilities::ERROR_FRAMES));

    let err = open(adapters.channel("CAN9")).err().unwrap();
    assert_eq!(err.kind(), ErrorKind::Initialization);
    assert!(err.message().contains("no such interface"), "{err}");
}

#[test]
fn errors_and_recovery() {
    let adapters = Adapters::new(KIND, false);
    let (a, b) = (adapters.bus(), adapters.bus());
    let sim = Sim::load(Some(adapters.library.path())).unwrap();
    // SAFETY: takes nothing.
    unsafe { (sim.sim_error)() };
    let received = a.recv(LONG).unwrap().unwrap().frame;
    assert!(matches!(received, Frame::Error(_)));
    b.recv(LONG).unwrap();
    // SAFETY: takes a number.
    unsafe { (sim.sim_bus_off)(1) };
    assert!(a.send(&frame(1), LONG).is_err());
    a.set_state(BusState::Active).unwrap();
    a.send(&frame(2), LONG).unwrap();
    assert_eq!(b.recv(LONG).unwrap().unwrap().frame, frame(2));
}
