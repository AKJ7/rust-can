//! Against Linux's own ISO-TP, on its virtual CAN interfaces. Does nothing unless
//! `CANBUS_TEST_VCAN` is set, which `tools/test-vcan.sh` does. Needs the `can-isotp` kernel
//! module, and `isotpsend` and `isotprecv` of can-utils.
#![cfg(all(feature = "std", target_os = "linux"))]

use std::fmt::Write as _;
use std::io::Write as _;
use std::process::{Command, Stdio};
use std::thread;
use std::time::Duration;

use canbus::{BusConfig, FdConfig, id};
use canbus_isotp::{Address, Config, Format, IsoTp};
use socketcan::CanInterface;
use socketcan::nl::Mtu;

/// An interface that exists as long as this does.
struct Interface(Option<CanInterface>);

impl Interface {
    fn new(name: &str) -> Self {
        let interface = CanInterface::create_vcan(name, None).unwrap();
        interface.set_mtu(Mtu::Fd).unwrap();
        interface.bring_up().unwrap();
        Self(Some(interface))
    }
}

impl Drop for Interface {
    fn drop(&mut self) {
        if let Some(interface) = self.0.take() {
            let _ = interface.delete();
        }
    }
}

fn hex(data: &[u8]) -> String {
    data.iter().fold(String::new(), |mut out, byte| {
        let _ = write!(out, "{byte:02X} ");
        out
    })
}

/// The kernel receives a message, then sends one.
fn exchange(mut link: IsoTp, interface: &str, options: &[&str], len: usize) {
    let message: Vec<u8> = (0..=255).cycle().take(len).collect();
    let program = |name: &str, options: &[&str]| {
        let mut command = Command::new(name);
        command.args(["-s", "7E8", "-d", "7E0"]);
        command.args(options).arg(interface);
        command
    };

    let mut receive = options.to_vec();
    receive.extend(["-b", "5", "-m", "1"]);
    let receiver = program("isotprecv", &receive)
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    thread::sleep(Duration::from_millis(200)); // until it listens
    link.send(&message).unwrap();
    let output = receiver.wait_with_output().unwrap();
    let output = String::from_utf8(output.stdout).unwrap();
    assert_eq!(output.trim(), hex(&message).trim());

    let mut send = options.to_vec();
    send.push("-b");
    let mut sender = program("isotpsend", &send)
        .stdin(Stdio::piped())
        .spawn()
        .unwrap();
    let mut stdin = sender.stdin.take().unwrap();
    stdin.write_all(hex(&message).as_bytes()).unwrap();
    drop(stdin);
    let answer = link.recv(Some(Duration::from_secs(5))).unwrap();
    assert_eq!(answer.unwrap(), message);
    assert!(sender.wait().unwrap().success());
}

const FD: Format = Format::Fd {
    max_len: 64,
    brs: true,
};

/// Messages of many lengths, on an interface of their own.
fn check(interface: &str, extended: bool, format: Format, padding: Option<u8>) {
    if std::env::var_os("CANBUS_TEST_VCAN").is_none() {
        eprintln!("skipped: run tools/test-vcan.sh");
        return;
    }
    if Command::new("isotpsend").output().is_err() {
        eprintln!("skipped: can-utils is not installed");
        return;
    }
    let _interface = Interface::new(interface);
    let (tx, rx) = (id::standard(0x7E0).unwrap(), id::standard(0x7E8).unwrap());
    let mut options = Vec::new();
    let address = if extended {
        options.extend(["-x", "F1:10"]);
        Address::extended(tx, rx, 0xF1, 0x10)
    } else {
        Address::normal(tx, rx)
    };
    let mut bus = BusConfig::new("socketcan", interface);
    if format == FD {
        options.extend(["-L", "72:64:1"]);
        bus.fd = Some(FdConfig::default());
    }
    let config = Config::default()
        .with_format(format)
        .with_padding(padding)
        .with_block_size(7)
        .with_separation_time(Duration::from_micros(100))
        .with_max_receive_len(5000);
    // Around the limits of single frames and of the short length.
    for len in [1, 6, 7, 8, 61, 62, 63, 500, 4095, 4096] {
        eprintln!("{len} bytes");
        let bus = canbus::open(bus.clone()).unwrap();
        let link = IsoTp::new(bus, address, config.clone()).unwrap();
        exchange(link, interface, &options, len);
    }
}

#[test]
fn classic() {
    check("isotp0", false, Format::Classic, Some(0xCC));
}

#[test]
fn classic_unpadded() {
    check("isotp1", false, Format::Classic, None);
}

#[test]
fn classic_extended() {
    check("isotp2", true, Format::Classic, Some(0xCC));
}

#[test]
fn classic_extended_unpadded() {
    check("isotp3", true, Format::Classic, None);
}

#[test]
fn fd() {
    check("isotp4", false, FD, Some(0xCC));
}

#[test]
fn fd_unpadded() {
    check("isotp5", false, FD, None);
}

#[test]
fn fd_extended() {
    check("isotp6", true, FD, Some(0xCC));
}

#[test]
fn fd_extended_unpadded() {
    check("isotp7", true, FD, None);
}
