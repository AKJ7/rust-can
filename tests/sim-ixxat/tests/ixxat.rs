//! The `ixxat` backend against the simulated VCI for classic CAN. What both VCIs do is in
//! `common`.
#![allow(unsafe_code)]

use canbus::{BitTiming, ErrorKind, Timing, open};
use suite::{Adapters, refused};

#[path = "../../suite.rs"]
mod suite;

mod common;

const KIND: suite::Kind = common::kind("sim_ixxat");
const FD: bool = false;

suite::suite!(KIND);

#[test]
fn settings_reach_the_driver() {
    let adapters = Adapters::new(KIND, false);
    let mut config = adapters.config();
    drop(open(config.clone()).unwrap());
    for (name, value) in [
        ("btr", 0x1C),
        ("mode", 7),
        ("rx_size", 1024),
        ("tx_size", 128),
    ] {
        assert_eq!(adapters.setting(name), Some(value), "{name}");
    }
    let other = config.clone().with_extra("extended", false);
    drop(open(other.with_extra("rx_fifo_size", 16)).unwrap());
    assert_eq!(adapters.setting("mode"), Some(5));
    assert_eq!(adapters.setting("rx_size"), Some(16));

    // One that python-can has no registers for.
    config.bitrate = Some(200_000);
    drop(open(config.clone()).unwrap());
    let registers = |n: i64| n.to_be_bytes();
    let [.., btr0, btr1] = registers(adapters.setting("btr").unwrap());
    let timing = BitTiming::from_registers(8_000_000, btr0, btr1).unwrap();
    assert_eq!(timing.bitrate(), 200_000);

    let timing = BitTiming::from_registers(8_000_000, 0x41, 0x23).unwrap();
    config.timing = Some(Timing::Classic(timing));
    let bus = open(config.clone()).unwrap();
    assert_eq!(bus.info().bitrate, Some(timing.bitrate()));
    assert_eq!(adapters.setting("btr"), Some(0x4123));

    let none = config.with_extra("rx_fifo_size", 0);
    assert_eq!(refused(none), ErrorKind::InvalidInput);
}
