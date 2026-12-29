//! The program on the kernel's virtual CAN interfaces. Does nothing unless
//! `CANBUS_TEST_VCAN` is set, which `tools/test-vcan.sh` does.
#![cfg(target_os = "linux")]

use std::path::Path;
use std::process::{Child, Command, Stdio};
use std::thread;
use std::time::{Duration, Instant};

use socketcan::CanInterface;
use socketcan::nl::Mtu;

/// Interfaces that exist as long as this does.
struct Interfaces(Vec<CanInterface>);

impl Interfaces {
    /// `None` if these tests are off.
    fn new(names: &[&str]) -> Option<Self> {
        if std::env::var_os("CANBUS_TEST_VCAN").is_none() {
            eprintln!("skipped: run tools/test-vcan.sh");
            return None;
        }
        let create = |name: &&str| {
            let interface = CanInterface::create_vcan(name, None).unwrap();
            interface.set_mtu(Mtu::Fd).unwrap();
            interface.bring_up().unwrap();
            interface
        };
        Some(Self(names.iter().map(create).collect()))
    }
}

impl Drop for Interfaces {
    fn drop(&mut self) {
        for interface in self.0.drain(..) {
            let _ = interface.delete();
        }
    }
}

fn can(args: &str) -> Command {
    let mut command = Command::new(env!("CARGO_BIN_EXE_can"));
    command.args(args.split_whitespace());
    command
}

fn succeeds(args: &str) {
    assert!(can(args).status().unwrap().success(), "{args}");
}

/// As Ctrl+C does.
#[allow(unsafe_code)]
fn interrupt(mut child: Child) {
    let pid = i32::try_from(child.id()).unwrap();
    // SAFETY: only sends a signal, to a child that was not waited for yet.
    assert_eq!(unsafe { libc::kill(pid, libc::SIGINT) }, 0);
    assert!(child.wait().unwrap().success());
}

fn wait_for(path: &Path) {
    let end = Instant::now() + Duration::from_secs(10);
    while !path.exists() {
        assert!(Instant::now() < end);
        thread::sleep(Duration::from_millis(10));
    }
    // The file is there right before receiving starts.
    thread::sleep(Duration::from_millis(100));
}

#[test]
fn recording_what_is_played_and_bridged() {
    let Some(_interfaces) = Interfaces::new(&["cli0", "cli1"]) else {
        return;
    };
    let dir = std::env::temp_dir().join(format!("canbus-cli-vcan-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../canbus-io/tests/data/python-can.blf");
    let recorded = dir.join("out.blf");

    let bridge = can("bridge -i socketcan -c cli0 --fd --to -i socketcan -c cli1 --fd")
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    let record = format!(
        "logger -i socketcan -c cli1 --fd -f {}",
        recorded.to_str().unwrap()
    );
    let logger = can(&record).spawn().unwrap();
    wait_for(&recorded);
    let source = source.to_str().unwrap();
    succeeds(&format!("player -i socketcan -c cli0 --fd {source}"));
    succeeds("send -i socketcan -c cli1 7FF#C0FFEE");
    thread::sleep(Duration::from_millis(200));
    // Both end properly: the bridge without an error, the logger with a complete file.
    interrupt(logger);
    interrupt(bridge);

    let frames = |path: &Path| -> Vec<canbus::Frame> {
        let messages = canbus_io::read(path).unwrap().map(|m| m.unwrap().frame);
        messages
            .filter(|f| !matches!(f, canbus::Frame::Error(_)))
            .collect()
    };
    let mut expected = frames(Path::new(source));
    expected.push(canbus_io::parse_frame("7FF#C0FFEE").unwrap());
    assert_eq!(frames(&recorded), expected);
    let header = *canbus_io::blf::Reader::open(&recorded).unwrap().header();
    assert_eq!(header.objects as usize, expected.len());
    std::fs::remove_dir_all(&dir).unwrap();
}

/// The bridge stands for the cable.
#[test]
fn testing_two_interfaces() {
    let Some(_interfaces) = Interfaces::new(&["cli2", "cli3"]) else {
        return;
    };
    let bridge = can("bridge -i socketcan -c cli2 --fd --to -i socketcan -c cli3 --fd")
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    thread::sleep(Duration::from_millis(500));
    let report = std::env::temp_dir().join(format!("canbus-hwtest-{}.json", std::process::id()));
    let test = can("hwtest socketcan:cli2@500k/2M socketcan:cli3@500k/2M --seconds 1 --report")
        .arg(&report)
        .output()
        .unwrap();
    interrupt(bridge);
    let printed = String::from_utf8(test.stdout).unwrap();
    assert!(test.status.success(), "{printed}");
    let written = std::fs::read_to_string(&report).unwrap();
    std::fs::remove_file(&report).unwrap();
    let json: serde_json::Value = serde_json::from_str(&written).unwrap();
    assert_eq!(json["passed"], true);
    let skipped: Vec<_> = json["results"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|result| result["result"] == "skipped")
        .map(|result| result["check"].as_str().unwrap())
        .collect();
    let expected = ["listen_only", "bus_errors", "bus_off"].map(|name| [name; 2]);
    assert_eq!(skipped, expected.concat(), "{printed}");
    assert!(!written.contains("cli2"), "{written}");
}
