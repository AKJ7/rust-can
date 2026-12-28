//! The `etas` backend against the simulated BOA.
#![allow(unsafe_code)]

use canbus::{BitTimingFd, BusState, ErrorKind, Timing, open};
use suite::{Adapters, Kind, LONG, frame, refused};

#[path = "../../suite.rs"]
mod suite;

canbus::vendor_library! {
    /// What the simulator has besides the real library's functions.
    struct Sim("the simulated BOA") {
        env: "",
        names: [],
        locations: [],
        abi: "system",
        required {
            fn sim_bus_off();
        }
    }
}

const KIND: Kind = Kind {
    interface: "etas",
    simulator: "sim_etas",
    channel: |n| format!("ETAS://USB/ES582.1:12345/CAN:{}", n + 1),
    extra: |_| Vec::new(),
    unplugged: Some(ErrorKind::Closed),
    says_losses: false,
    queue_size: sim_etas::QUEUE_SIZE,
};

suite::suite!(KIND, fd);

fn settings(adapters: &Adapters, expected: &[(&str, i64)]) {
    for (name, value) in expected {
        assert_eq!(adapters.setting(name), Some(*value), "{name}");
    }
}

#[test]
fn settings_reach_the_driver() {
    let adapters = Adapters::new(KIND, true);
    let mut config = adapters.config();
    drop(open(config.clone()).unwrap());
    settings(
        &adapters,
        &[
            ("bitrate", 500_000),
            ("sample_point", 80),
            ("samples", 1),
            ("cycles", 10),
            ("sjw", 1),
            ("listen_only", 0),
            ("data_bitrate", 2_000_000),
            ("data_sample_point", 80),
            ("data_cycles", 10),
            ("data_sjw", 1),
        ],
    );
    let timing = BitTimingFd::from_sample_point(80_000_000, 250_000, 75.0, 1_000_000, 80.0);
    let timing = timing.unwrap();
    config.timing = Some(Timing::Fd(timing));
    // The simulator adapts this one, which is not an error.
    let config = config.with_extra("sjw", 9).with_extra("data_sjw", 3);
    let bus = open(config).unwrap();
    assert_eq!(bus.info().data_bitrate, Some(1_000_000));
    let expected = [
        ("bitrate", 250_000),
        ("sample_point", 75),
        ("cycles", timing.nbt().into()),
        ("sjw", 9),
        ("data_sample_point", 80),
        ("data_cycles", timing.dbt().into()),
        ("data_sjw", 3),
    ];
    settings(&adapters, &expected);
}

#[test]
fn controllers_that_can_do_less() {
    let last = "ETAS://USB/ES582.1:12345/CAN:4";
    let adapters = Adapters::new(KIND, true);
    assert_eq!(refused(adapters.channel(last)), ErrorKind::Unsupported);
    let mut fast = adapters.config();
    fast.fd.as_mut().unwrap().data_bitrate = Some(10_000_000);
    let err = open(fast).err().unwrap();
    assert!(err.message().contains("8000000"), "{err}");
    settings(&adapters, &[("open", 0)]);

    let adapters = Adapters::new(KIND, false);
    drop(open(adapters.channel(last)).unwrap());
    settings(&adapters, &[("samples", 2), ("open", 0)]);
}

#[test]
fn failing_to_open() {
    let adapters = Adapters::new(KIND, false);
    let config = adapters.config();
    let bus = open(config.clone()).unwrap();
    let err = open(config.clone()).err().unwrap();
    assert_eq!(err.kind(), ErrorKind::Initialization);
    assert!(err.message().contains("another program"), "{err}");
    let missing = adapters.channel("ETAS://USB/ES1/CAN:1");
    assert_eq!(refused(missing), ErrorKind::Initialization);
    assert_eq!(refused(adapters.channel("")), ErrorKind::InvalidInput);
    let bad = config.with_extra("btl_cycles", 0);
    assert_eq!(refused(bad), ErrorKind::InvalidInput);
    bus.flush_tx().unwrap();
    settings(&adapters, &[("flushed", 1)]);
    drop(bus);
    settings(&adapters, &[("open", 0)]);
}

#[test]
fn bus_off() {
    let adapters = Adapters::new(KIND, false);
    let bus = adapters.bus();
    let sim = Sim::load(Some(adapters.library.path())).unwrap();
    // SAFETY: takes nothing.
    unsafe { (sim.sim_bus_off)() };
    assert_eq!(bus.state().unwrap(), BusState::BusOff);
    let err = bus.send(&frame(1), LONG).unwrap_err();
    assert!(err.message().contains("Something is wrong."), "{err}");
    let err = bus.set_state(BusState::Active).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Unsupported);
}
