//! Against Linux's own J1939, on its virtual CAN interfaces. Does nothing unless
//! `CANBUS_TEST_VCAN` is set, which `tools/test-vcan.sh j1939` does. Needs the `can-j1939`
//! kernel module, Python, and `j1939acd` of can-utils.
//!
//! When a program ended in the middle of a message, Linux 7.0 was seen to never let go of the
//! interface, until the next restart. So better run these on a virtual machine.
#![cfg(all(feature = "std", target_os = "linux"))]

use std::io::{BufRead as _, BufReader};
use std::process::{Child, Command, Stdio};
use std::thread;
use std::time::Duration;

use canbus::BusConfig;
use canbus_j1939::{Config, J1939, J1939Message, Name, Pgn};
use socketcan::CanInterface;

/// Has address 90, and sends back what it receives, to where it came from or to all.
const ECHO: &str = r#"
import socket, sys
s = socket.socket(socket.AF_CAN, socket.SOCK_DGRAM, socket.CAN_J1939)
s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
s.bind((sys.argv[1], socket.J1939_NO_NAME, socket.J1939_NO_PGN, 0x90))
print("ready", flush=True)
while True:
    data, ancillary, _, (_, _, pgn, source) = s.recvmsg(1 << 20, 100)
    if pgn == 0xEE00 or source == 0x90: # an address claim, or its own
        continue
    kinds = {kind: value for _, kind, value in ancillary}
    everyone = kinds.get(1, b"\xff") == b"\xff" # SCM_J1939_DEST_ADDR
    address = socket.J1939_NO_ADDR if everyone else source
    s.sendto(data, (sys.argv[1], socket.J1939_NO_NAME, pgn, address))
"#;

/// An interface that exists as long as this does.
struct Interface(Option<CanInterface>);

impl Interface {
    /// `None` if these tests are off.
    fn new(name: &str) -> Option<Self> {
        if std::env::var_os("CANBUS_TEST_VCAN").is_none() {
            eprintln!("skipped: run tools/test-vcan.sh");
            return None;
        }
        let interface = CanInterface::create_vcan(name, None).unwrap();
        interface.bring_up().unwrap();
        Some(Self(Some(interface)))
    }
}

impl Drop for Interface {
    fn drop(&mut self) {
        if let Some(interface) = self.0.take() {
            let _ = interface.delete();
        }
    }
}

/// A program that ends with this.
struct Program(Child);

impl Drop for Program {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

fn open(interface: &str, name: u64) -> J1939 {
    let bus = canbus::open(BusConfig::new("socketcan", interface)).unwrap();
    let config = Config::default().with_address(0x80);
    J1939::open(bus, Name::from_raw(name), config).unwrap()
}

/// Sends messages, and expects them back.
fn exchange(interface: &str, destination: Option<u8>, sizes: &[usize]) {
    let Some(_interface) = Interface::new(interface) else {
        return;
    };
    let mut child = Command::new("python3")
        .args(["-c", ECHO, interface])
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let mut line = String::new();
    let mut output = BufReader::new(child.stdout.take().unwrap());
    let _program = Program(child);
    output.read_line(&mut line).unwrap();
    assert_eq!(line.trim(), "ready");

    let node = open(interface, 5);
    for &len in sizes {
        eprintln!("{len} bytes");
        let data: Vec<u8> = (0..=255).cycle().take(len).collect();
        let mut message = J1939Message::new(Pgn::new(0xEF00).unwrap(), data);
        message.destination = destination;
        node.send(&message).unwrap();
        let answer = node.recv(Some(Duration::from_secs(20))).unwrap().unwrap();
        assert_eq!((answer.source, answer.pgn), (0x90, message.pgn));
        assert_eq!(answer.destination, destination.map(|_| 0x80));
        assert_eq!(answer.data, message.data);
    }
}

#[test]
fn to_one_node() {
    exchange(
        "j1939a",
        Some(0x90),
        // The last ones with the extended transport protocol
        &[1, 8, 9, 14, 15, 112, 113, 1000, 1785, 1786, 5000, 100_000],
    );
}

#[test]
fn to_every_node() {
    exchange("j1939b", None, &[1, 8, 9, 14, 15, 100]);
}

/// can-utils' daemon and a node both want address 80, and the lower NAME gets it.
fn contention(interface: &str, ours: u64, theirs: &str, expected: (u8, u8)) {
    let Some(_interface) = Interface::new(interface) else {
        return;
    };
    if Command::new("j1939acd").output().is_err() {
        eprintln!("skipped: can-utils is not installed");
        return;
    }
    let node = open(interface, ours);
    let daemon = Command::new("j1939acd")
        .args(["-r", "128-130", "-a", "128", theirs, interface])
        .spawn()
        .unwrap();
    let _program = Program(daemon);
    thread::sleep(Duration::from_secs(3)); // it listens for a while first
    assert_eq!(node.address(), Some(expected.0));
    let name = Name::from_raw(u64::from_str_radix(theirs, 16).unwrap());
    assert_eq!(node.others(), [(expected.1, name)]);
}

#[test]
fn a_lower_name_keeps_its_address() {
    contention(
        "j1939c",
        0x8000_0000_0000_0001,
        "8000000000000002",
        (0x80, 0x81),
    );
}

#[test]
fn a_higher_name_moves() {
    contention(
        "j1939d",
        0x8000_0000_0000_0002,
        "8000000000000001",
        (0x81, 0x80),
    );
}
