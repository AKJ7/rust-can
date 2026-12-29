//! The `toomoss` backend against the simulated USB2XXX library.
#![allow(unsafe_code)]

use canbus::{BitTiming, BitTimingFd, ErrorKind, Timing, open};
use suite::{Adapters, Kind, LONG, frame, refused};

#[path = "../../suite.rs"]
mod suite;

const KIND: Kind = Kind {
    interface: "toomoss",
    simulator: "sim_toomoss",
    channel: |n| format!("{}:{}", n / 2, n % 2),
    extra: |_| Vec::new(),
    // What it says is that reading from USB failed.
    unplugged: Some(ErrorKind::Operation),
    says_losses: false,
    queue_size: 1024,
};

suite::suite!(KIND, fd);

#[test]
fn settings_reach_the_driver() {
    let adapters = Adapters::new(KIND, true);
    let bus = adapters.bus();
    assert_eq!(
        bus.info().device.as_deref(),
        Some("Toomoss adapter 0, CAN1")
    );
    let check = |expected: &[(&str, i64)]| {
        for (name, value) in expected {
            assert_eq!(adapters.setting(name), Some(*value), "{name}");
        }
    };
    check(&[
        ("bitrate", 500_000),
        ("data_bitrate", 2_000_000),
        ("mode", 0),
        ("iso", 1),
        ("retry", 1),
        ("termination", 1),
    ]);
    let timing =
        BitTimingFd::from_sample_point(80_000_000, 250_000, 80.0, 4_000_000, 80.0).unwrap();
    let mut config = adapters.config().with_extra("termination", false);
    config.timing = Some(Timing::Fd(timing));
    let _bus = open(config).unwrap();
    check(&[
        ("bitrate", 250_000),
        ("data_bitrate", 4_000_000),
        ("termination", 0),
    ]);

    let adapters = Adapters::new(KIND, false);
    let mut config = adapters.config();
    config.bitrate = Some(125_000);
    drop(open(config).unwrap());
    assert_eq!(adapters.setting("bitrate"), Some(125_000));
}

#[test]
fn what_cannot_be_opened() {
    let adapters = Adapters::new(KIND, false);
    assert_eq!(refused(adapters.channel("7")), ErrorKind::Initialization);
    assert_eq!(refused(adapters.channel("0:2")), ErrorKind::Initialization);
    let mut odd = adapters.config();
    odd.bitrate = Some(777_777);
    assert_eq!(refused(odd), ErrorKind::Initialization);
    let mut exact = adapters.config();
    let timing = BitTiming::from_sample_point(8_000_000, 500_000, 87.5).unwrap();
    exact.timing = Some(Timing::Classic(timing));
    assert_eq!(refused(exact), ErrorKind::Unsupported);
    assert_eq!(adapters.setting("open"), Some(0));
}

#[test]
fn channels_share_an_adapter() {
    let adapters = Adapters::new(KIND, false);
    let (a, b) = (adapters.bus(), adapters.bus());
    let other = adapters.bus();
    assert_eq!(adapters.setting("open"), Some(2));
    a.close().unwrap();
    b.send(&frame(1), LONG).unwrap();
    assert_eq!(other.recv(LONG).unwrap().unwrap().frame, frame(1));
    b.close().unwrap();
    assert_eq!(adapters.setting("open"), Some(1));
}
