//! Detection with a vendor's library: in this process, and in one of its own, which is this
//! test program again.

use std::env;
use std::time::Duration;

use canbus::detect::{DetectOptions, Detected, Isolation, Outcome, check, detect};
use canbus::{BusConfig, open};
use sim_core::testing::library;

const LIBRARY: &str = "RUST_CAN_PCAN_LIBRARY";
const STAGE: &str = "SIM_PCAN_STAGE";
const HANG: &str = "SIM_PCAN_HANG";

fn isolation() -> Isolation {
    let arguments = ["--exact", "answers", "--nocapture"];
    Isolation::new(env::current_exe().unwrap(), arguments)
}

/// Not a test, but what the isolated process runs.
#[test]
fn answers() {
    let question = env::args().next_back().unwrap_or_default();
    if question.contains(':') {
        if env::var_os(HANG).is_some() {
            std::thread::sleep(Duration::from_secs(30));
        }
        Isolation::serve(&question);
    }
}

/// Runs one of the parts below in a process with this environment, as changing that of a
/// running program isn't safe.
fn stage(name: &str, more: &[(&str, &str)]) {
    let output = std::process::Command::new(env::current_exe().unwrap())
        .args(["--exact", "stages", "--nocapture"])
        .env(LIBRARY, library("sim_pcan"))
        .env(STAGE, name)
        .envs(more.iter().copied())
        .output()
        .unwrap();
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
}

fn pcan(isolated: bool, timeout: u64) -> Outcome {
    let mut options = DetectOptions::default()
        .with_interfaces(["pcan"])
        .with_timeout(Duration::from_secs(timeout));
    if isolated {
        options = options.with_isolation(isolation());
    }
    detect(&options).backends.remove(0).outcome
}

#[test]
fn stages() {
    match env::var(STAGE).unwrap_or_default().as_str() {
        "works" => {
            let first = open(BusConfig::new("pcan", "PCAN_USBBUS1")).unwrap();
            let here = pcan(false, 10);
            let channels = here.channels();
            assert_eq!(channels.len(), 8, "{here:?}");
            let hint = |d: &Detected| d.hint.clone().unwrap_or_default();
            assert!(hint(&channels[0]).contains("another program"));
            assert_eq!(channels[1].config, BusConfig::new("pcan", "PCAN_USBBUS2"));
            assert_eq!(channels[1].description, "PCAN-USB FD, device ID 2");
            assert_eq!(channels[1].hint, None);
            open(channels[1].config.clone()).unwrap();
            drop(first);
            // The simulated adapters are in the other process too, where all are free.
            assert_eq!(pcan(true, 10), pcan(false, 10));

            for isolation in [None, Some(isolation())] {
                let checks = check(isolation.as_ref());
                let pcan = checks.iter().find(|c| c.interface == "pcan").unwrap();
                let library = pcan.result.as_ref().unwrap();
                assert!(library.ends_with(", version 4.9.0.0"), "{library}");
            }
        }
        "crashes" => {
            let outcome = pcan(true, 10);
            let crashed = matches!(&outcome, Outcome::Failed(why) if why.contains("crashed"));
            assert!(crashed, "{outcome:?}");
        }
        "hangs" => assert_eq!(pcan(true, 1), Outcome::TimedOut),
        "missing" => {
            for isolated in [false, true] {
                let outcome = pcan(isolated, 10);
                let missing =
                    matches!(&outcome, Outcome::Unavailable(why) if why.contains("/no/such"));
                assert!(missing, "{outcome:?}");
            }
        }
        _ => {}
    }
}

#[test]
fn adapters_are_found() {
    stage("works", &[]);
}

#[test]
fn a_crash_is_survived() {
    stage("crashes", &[("SIM_PCAN_CRASH", "1")]);
}

#[test]
fn a_hanging_library_is_given_up() {
    stage("hangs", &[(HANG, "1")]);
}

#[test]
fn a_missing_library_is_named() {
    stage("missing", &[(LIBRARY, "/no/such/library.so")]);
}
