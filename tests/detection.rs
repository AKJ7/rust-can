//! Detection with a simulated library. Each package that has one includes this file.

use std::env;
use std::process::Command;

use canbus::detect::{DetectOptions, check, detect};
use canbus::open;
use sim_core::testing::library;

/// These channels are found, and each opens. `test` is the name of the test that calls this.
///
/// It runs in a process with the library in its environment, as changing that of a running
/// program isn't safe.
pub fn finds(test: &str, interface: &str, simulator: &str, channels: &[&str]) {
    let variable = format!("RUST_CAN_{}_LIBRARY", interface.to_uppercase());
    let Some(path) = env::var_os(&variable) else {
        let output = Command::new(env::current_exe().unwrap())
            .args(["--exact", test, "--nocapture"])
            .env(variable, library(simulator))
            .output()
            .unwrap();
        let errors = String::from_utf8_lossy(&output.stderr);
        assert!(output.status.success(), "{errors}");
        return;
    };
    let report = detect(&DetectOptions::default().with_interfaces([interface]));
    let found: Vec<_> = report.channels().collect();
    let names: Vec<_> = found.iter().map(|c| c.config.channel.as_str()).collect();
    assert_eq!(names, channels, "{report:?}");
    for channel in found {
        let bus = open(channel.config.clone()).unwrap();
        assert_eq!(bus.info().interface, interface);
    }
    let checks = check(None);
    let check = checks.iter().find(|c| c.interface == interface).unwrap();
    let uses = check.result.as_ref().unwrap();
    assert!(uses.starts_with(path.to_str().unwrap()), "{uses}");
}
