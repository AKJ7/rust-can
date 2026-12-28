//! Detection with the simulated library.

use std::env;

use canbus::detect::{DetectOptions, check, detect};
use canbus::open;
use sim_core::testing::library;

const LIBRARY: &str = "RUST_CAN_VECTOR_LIBRARY";

/// Every channel that is found opens. Runs in a process with the library in its
/// environment, as changing that of a running program isn't safe.
#[test]
fn channels_are_found() {
    let Some(path) = env::var_os(LIBRARY) else {
        let output = std::process::Command::new(env::current_exe().unwrap())
            .args(["--exact", "channels_are_found", "--nocapture"])
            .env(LIBRARY, library("sim_vector"))
            .output()
            .unwrap();
        let errors = String::from_utf8_lossy(&output.stderr);
        assert!(output.status.success(), "{errors}");
        return;
    };
    let report = detect(&DetectOptions::default().with_interfaces(["vector"]));
    let channels: Vec<_> = report.channels().collect();
    assert!(channels.len() > 1, "{report:?}");
    for channel in channels {
        let bus = open(channel.config.clone()).unwrap();
        let device = bus.info().device.as_ref();
        assert_eq!(device, Some(&channel.description));
    }
    let checks = check(None);
    let check = checks.iter().find(|c| c.interface == "vector").unwrap();
    let uses = check.result.as_ref().unwrap();
    assert!(uses.starts_with(path.to_str().unwrap()), "{uses}");
}
