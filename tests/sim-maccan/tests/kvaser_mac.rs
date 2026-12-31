//! The `kvaser_mac` backend against the simulated `MacCAN` driver.
#![allow(unsafe_code)]

use canbus::{BitTiming, BusState, Direction, ErrorKind, Frame, Timing, open};
use suite::{Adapters, Kind, LONG, frame, refused};

#[path = "../../suite.rs"]
mod suite;

canbus::vendor_library! {
    /// What the simulator has besides the real library's functions.
    struct Sim("the simulated MacCAN driver") {
        env: "",
        names: [],
        locations: [],
        abi: "system",
        required {
            fn sim_status(channel: i32, status: u8);
            fn sim_error(channel: i32);
        }
    }
}

const KIND: Kind = Kind {
    interface: "kvaser_mac",
    simulator: "sim_maccan",
    channel: |n| n.to_string(),
    extra: |_| Vec::new(),
    unplugged: Some(ErrorKind::Closed),
    says_losses: true,
    queue_size: 512,
};

suite::suite!(KIND, fd);

#[test]
fn bitrates() {
    let adapters = Adapters::new(KIND, false);
    let mut config = adapters.config();
    for (bitrate, preset) in [(250_000, 1), (10_000, 1), (83_333, 0), (33_333, 0)] {
        config.bitrate = Some(bitrate);
        let bus = open(config.clone()).unwrap();
        let actual = adapters.setting("bitrate").unwrap();
        assert!((actual - i64::from(bitrate)).abs() <= 1, "{actual}");
        assert_eq!(adapters.setting("preset"), Some(preset));
        assert_eq!(bus.info().bitrate, Some(bitrate));
    }
    config.bitrate = Some(2_000_000);
    assert_eq!(refused(config.clone()), ErrorKind::InvalidInput);
    config.bitrate = None;
    let timing = BitTiming::from_sample_point(80_000_000, 500_000, 75.0).unwrap();
    config.timing = Some(Timing::Classic(timing));
    let _bus = open(config).unwrap();
    assert_eq!(adapters.setting("brp"), Some(timing.brp().into()));
    assert_eq!(adapters.setting("tseg1"), Some(timing.tseg1().into()));
    assert_eq!(adapters.setting("tseg2"), Some(timing.tseg2().into()));
}

#[test]
fn channels() {
    let adapters = Adapters::new(KIND, false);
    let _bus = open(adapters.channel("0")).unwrap();
    // In use, not there, and never there.
    assert_eq!(refused(adapters.channel("0")), ErrorKind::Initialization);
    assert_eq!(refused(adapters.channel("5")), ErrorKind::Initialization);
    assert_eq!(refused(adapters.channel("8")), ErrorKind::InvalidInput);
    assert_eq!(refused(adapters.channel("x")), ErrorKind::InvalidInput);
    // None of them stayed open.
    assert_eq!(adapters.setting("open"), Some(1));
}

#[test]
fn states_and_errors() {
    let adapters = Adapters::new(KIND, false);
    let bus = open(adapters.channel("0")).unwrap();
    let sim = Sim::load(Some(adapters.library.path())).unwrap();
    for (status, state) in [
        (0x20, BusState::Warning),
        (0x60, BusState::BusOff),
        (0x0C, BusState::Active),
    ] {
        // SAFETY: takes numbers.
        unsafe { (sim.sim_status)(0, status) };
        assert_eq!(bus.state().unwrap(), state);
    }
    // SAFETY: takes a number.
    unsafe { (sim.sim_error)(0) };
    let msg = bus.recv(LONG).unwrap().unwrap();
    assert!(matches!(msg.frame, Frame::Error(_)));
}

#[test]
fn own_messages_say_so() {
    let adapters = Adapters::new(KIND, false);
    let bus = open(adapters.config().with_receive_own_messages(true)).unwrap();
    bus.send(&frame(1), LONG).unwrap();
    let msg = bus.recv(LONG).unwrap().unwrap();
    assert_eq!((msg.frame, msg.direction), (frame(1), Direction::Tx));
}
