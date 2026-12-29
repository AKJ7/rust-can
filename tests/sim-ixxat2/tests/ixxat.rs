//! The `ixxat` backend against the simulated VCI for CAN FD. What both VCIs do is in
//! `common`.
#![allow(unsafe_code)]

use canbus::{BitTimingFd, ErrorKind, FdConfig, Timing, open};
use suite::{Adapters, refused};

#[path = "../../suite.rs"]
mod suite;

#[path = "../../sim-ixxat/tests/common/mod.rs"]
mod common;

const KIND: suite::Kind = common::kind("sim_ixxat2");
const FD: bool = true;

mod fd {
    use super::*;

    suite::suite!(@ KIND, true);
}

#[test]
fn settings_reach_the_driver() {
    let adapters = Adapters::new(KIND, true);
    let config = adapters.config();
    let settings = |expected: &[(&str, i64)]| {
        for (name, value) in expected {
            assert_eq!(adapters.setting(name), Some(*value), "{name}");
        }
    };
    drop(open(config.clone()).unwrap());
    settings(&[
        ("mode", 7),
        ("extended_mode", 3),
        ("bitrate", 500_000),
        ("tseg1", 6400),
        ("tseg2", 1600),
        ("sjw", 1600),
        ("ssp", 0),
        ("data_bitrate", 2_000_000),
        ("data_tseg1", 1600),
        ("data_tseg2", 400),
        ("data_sjw", 400),
        ("data_ssp", 1600),
    ]);

    let mut fast = config.clone();
    fast.fd = Some(FdConfig {
        data_bitrate: Some(8_000_000),
    });
    drop(open(fast.with_extra("ssp_dbr", 300)).unwrap());
    settings(&[("data_tseg1", 400), ("data_ssp", 300)]);

    let options = config.clone().with_extra("tseg1_dbr", 7);
    assert_eq!(refused(options.clone()), ErrorKind::InvalidInput);
    let options = options.with_extra("tseg2_dbr", 3).with_extra("sjw_dbr", 2);
    drop(open(options).unwrap());
    settings(&[
        ("data_tseg1", 7),
        ("data_tseg2", 3),
        ("data_sjw", 2),
        ("data_ssp", 7),
    ]);

    let timing = BitTimingFd::from_sample_point(80_000_000, 250_000, 75.0, 1_000_000, 80.0);
    let timing = timing.unwrap();
    let mut exact = config;
    exact.timing = Some(Timing::Fd(timing));
    let bus = open(exact).unwrap();
    assert_eq!(bus.info().bitrate, Some(250_000));
    assert_eq!(bus.info().data_bitrate, Some(1_000_000));
    let get = |name| adapters.setting(name).unwrap();
    assert_eq!(get("tseg1") * 25, get("tseg2") * 75);
    assert_eq!(get("data_tseg1") * 20, get("data_tseg2") * 80);
    settings(&[("bitrate", 250_000), ("data_bitrate", 1_000_000)]);
}
