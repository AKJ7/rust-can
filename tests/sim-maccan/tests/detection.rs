//! Detection with the simulated library.
#![allow(unsafe_code)]

use std::env;
use std::path::Path;
use std::process::Command;

use canbus::detect::{DetectOptions, Outcome, detect};
use canbus::open;

#[path = "../../detection.rs"]
mod detection;

canbus::vendor_library! {
    /// What the simulator has besides the real library's functions.
    struct Sim("the simulated MacCAN driver") {
        env: "",
        names: [],
        locations: [],
        abi: "system",
        required {
            fn sim_test_failure(only_one: bool, code: i32);
        }
    }
}

#[test]
fn channels_are_found() {
    let channels = ["0", "1", "2", "3"];
    detection::finds("channels_are_found", "kvaser_mac", "sim_maccan", &channels);
}

/// One adapter that can't be asked doesn't hide the others, but a driver that doesn't work
/// is an error. In a process of its own, as in `detection::finds`.
#[test]
fn failures() {
    const VARIABLE: &str = "RUST_CAN_KVASER_MAC_LIBRARY";
    let Some(path) = env::var_os(VARIABLE) else {
        let output = Command::new(env::current_exe().unwrap())
            .args(["--exact", "failures", "--nocapture"])
            .env(VARIABLE, sim_core::testing::library("sim_maccan"))
            .output()
            .unwrap();
        let errors = String::from_utf8_lossy(&output.stderr);
        assert!(output.status.success(), "{errors}");
        return;
    };
    let sim = Sim::load(Some(Path::new(&path))).unwrap();
    let options = DetectOptions::default().with_interfaces(["kvaser_mac"]);
    let _bus = open(canbus::BusConfig::new("kvaser_mac", "2")).unwrap();
    // SAFETY: takes plain values.
    unsafe { (sim.sim_test_failure)(true, -90) };
    let report = detect(&options);
    let found: Vec<_> = report.channels().map(|c| c.description.as_str()).collect();
    let expected = [
        "Kvaser adapter 0",
        "Kvaser adapter 2 (in use)",
        "Kvaser adapter 3",
    ];
    assert_eq!(found, expected);
    // SAFETY: as above.
    unsafe { (sim.sim_test_failure)(false, -99) };
    let report = detect(&options);
    let outcome = &report.backends[0].outcome;
    assert!(matches!(outcome, Outcome::Failed(_)), "{outcome:?}");
}
