//! Against `doipclient`, and the tester and simulated vehicle of `CANExplorer`.
//!
//! The first runs if `CANBUS_TEST_PYTHON` is a Python that has doipclient, and the others if
//! `CANEXPLORER_SOURCE` is `CANExplorer`'s folder, with a `.venv` that has what it needs.

use std::env;
use std::io::{BufRead as _, BufReader};
use std::path::PathBuf;
use std::process::{Command, Stdio};

use canbus_doip::{Announcement, Config, Connection, Discovery, Gateway, RunningGateway};
use canbus_uds::{Client, DataItem, Server};
use std::time::Duration;

const VIN: &str = "WVWZZZ1JZXW000001";

fn gateway() -> RunningGateway {
    let engine = Server::new().with_data(0xF190, DataItem::new(VIN));
    Gateway::new(Announcement::new(VIN, 0x1000))
        .with_server(0x1001, engine)
        .start("127.0.0.1:0")
        .unwrap()
}

fn script(python: PathBuf, name: &str) -> Command {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/python");
    let mut command = Command::new(python);
    command
        .arg(path.join(name))
        .env("PYTHONDONTWRITEBYTECODE", "1");
    command
}

fn canexplorer() -> Option<Command> {
    let Some(source) = env::var_os("CANEXPLORER_SOURCE") else {
        eprintln!("skipped: CANEXPLORER_SOURCE is not set");
        return None;
    };
    let python = PathBuf::from(source).join(".venv/bin/python");
    Some(script(python, "canexplorer_doip.py"))
}

#[track_caller]
fn assert_ok(command: &mut Command) {
    let output = command.output().unwrap();
    assert!(output.status.success(), "{output:?}");
    assert_eq!(output.stdout.trim_ascii(), b"ok");
}

#[test]
fn doipclient_asks_our_gateway() {
    let Some(python) = env::var_os("CANBUS_TEST_PYTHON") else {
        eprintln!("skipped: CANBUS_TEST_PYTHON is not set");
        return;
    };
    let gateway = gateway();
    let port = gateway.address().port().to_string();
    assert_ok(script(python.into(), "doipclient_tester.py").args(["127.0.0.1", &port]));
}

#[test]
fn canexplorer_asks_our_gateway() {
    let Some(mut command) = canexplorer() else {
        return;
    };
    let gateway = gateway();
    let port = gateway.address().port().to_string();
    assert_ok(command.args(["tester", &port]));
}

#[test]
fn we_ask_the_vehicle_of_canexplorer() {
    let Some(mut command) = canexplorer() else {
        return;
    };
    let mut child = command
        .arg("entity")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let mut port = String::new();
    BufReader::new(child.stdout.take().unwrap())
        .read_line(&mut port)
        .unwrap();
    let address = format!("127.0.0.1:{}", port.trim()).parse().unwrap();
    let found = Discovery::default()
        .at(address)
        .timeout(Duration::from_millis(300))
        .run()
        .unwrap();
    assert_eq!(found[0].announcement.vin(), "WDB1234567890ABCD");
    let connection = Connection::open(address, Config::default()).unwrap();
    assert_eq!(connection.entity(), 0x1000);
    let engine = Client::new(connection.target(0x1001).unwrap());
    let answer = engine.request_raw(&[0x22, 1, 2, 3]).unwrap();
    assert_eq!(answer.unwrap(), [0x62, 1, 2, 3]);
    // Its input ends, and so does it.
    drop(child.stdin.take());
    assert!(child.wait().unwrap().success());
}
