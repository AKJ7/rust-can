//! The `nixnet` backend against the simulated NI-XNET.
#![allow(unsafe_code)]

use canbus::{BitTiming, BusState, ErrorKind, Frame, Timing, open};
use suite::{Adapters, Kind, LONG, frame};

#[path = "../../suite.rs"]
mod suite;

canbus::vendor_library! {
    /// What the simulator has besides the real library's functions.
    struct Sim("the simulated NI-XNET") {
        env: "",
        names: [],
        locations: [],
        abi: "C",
        required {
            fn sim_error();
            fn sim_bus_off(interface: u32);
        }
    }
}

const KIND: Kind = Kind {
    interface: "nixnet",
    simulator: "sim_nixnet",
    channel: |n| format!("CAN{}", n + 1),
    extra: |_| Vec::new(),
    unplugged: Some(ErrorKind::Operation),
    says_losses: true,
    queue_size: sim_nixnet::QUEUE_SIZE,
};

suite::suite!(KIND, fd);

#[test]
fn settings_reach_the_driver() {
    let adapters = Adapters::new(KIND, true);
    drop(open(adapters.config().with_extra("can_termination", true)).unwrap());
    for (name, value) in [
        ("bitrate", 500_000),
        ("data_bitrate", 2_000_000),
        ("listen_only", 0),
        ("errors", 1),
        ("echo", 0),
        ("termination", 1),
    ] {
        assert_eq!(adapters.setting(name), Some(value), "{name}");
    }

    let adapters = Adapters::new(KIND, false);
    let timing = BitTiming::from_sample_point(40_000_000, 500_000, 80.0).unwrap();
    let mut config = adapters.config();
    config.timing = Some(Timing::Classic(timing));
    drop(open(config).unwrap());
    let bitrate = adapters.setting("bitrate").unwrap();
    assert_eq!(bitrate >> 32, i64::try_from(timing.tq()).unwrap());
    assert_eq!(adapters.setting("termination"), Some(0));

    let err = open(adapters.channel("CAN9")).err().unwrap();
    assert_eq!(err.kind(), ErrorKind::Initialization);
    assert!(err.message().contains("no such interface"), "{err}");
    assert_eq!(adapters.setting("open"), Some(0));
}

#[test]
fn errors_and_recovery() {
    let adapters = Adapters::new(KIND, false);
    let (a, b) = (adapters.bus(), adapters.bus());
    let sim = Sim::load(Some(adapters.library.path())).unwrap();
    // SAFETY: takes nothing.
    unsafe { (sim.sim_error)() };
    for bus in [&a, &b] {
        let received = bus.recv(LONG).unwrap().unwrap().frame;
        assert!(matches!(received, Frame::Error(_)));
    }
    // SAFETY: takes a number.
    unsafe { (sim.sim_bus_off)(1) };
    assert_eq!(a.state().unwrap(), BusState::BusOff);
    assert!(a.send(&frame(1), LONG).is_err());
    a.set_state(BusState::Active).unwrap();
    assert_eq!(a.state().unwrap(), BusState::Active);
    a.send(&frame(2), LONG).unwrap();
    assert_eq!(b.recv(LONG).unwrap().unwrap().frame, frame(2));
}
