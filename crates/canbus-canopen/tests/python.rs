//! Against the Python package `canopen`, in both roles. The tests run if
//! `CANBUS_TEST_PYTHON` is a Python that has canopen, python-can and msgpack.

#[allow(unused)]
mod sim;

use std::env;
use std::fs;
use std::io::{BufRead as _, BufReader, Lines};
use std::path::PathBuf;
use std::process::{Child, ChildStdout, Command, Stdio};
use std::sync::Arc;
use std::sync::atomic::{AtomicU16, Ordering};
use std::time::{Duration, Instant};

use canbus::{Bus, BusConfig};
use canbus_canopen::{
    CanOpenError, Eds, Mapping, MasterConfig, MasterEvent, Network, NmtCommand, NmtState, Node,
    NodeConfig, PdoConfig, PdoKind, error_code,
};
use sim::{IDENTITY, dictionary, id, ms};

const GROUP: &str = "239.74.163.2";
const LONG: Duration = Duration::from_secs(20);

const CONNECT: &str = r#"
import sys, threading, time, can, canopen
# Wi-Fi may hold multicast messages back for longer than the usual 0.3 s.
canopen.sdo.client.SdoClient.RESPONSE_TIMEOUT = 5
network = canopen.Network()
network.connect(interface="udp_multicast", channel=sys.argv[1], port=int(sys.argv[2]), fd=False)
eds = sys.argv[3]
"#;

/// Settings for a slow network.
fn patient() -> NodeConfig {
    NodeConfig {
        sdo_timeout: ms(5000),
        ..NodeConfig::default()
    }
}

struct Python {
    child: Child,
    lines: Lines<BufReader<ChildStdout>>,
    network: Network,
    eds: PathBuf,
}

impl Python {
    /// Runs a script on a bus of its own, and waits until it says that it is ready.
    fn run(name: &str, script: &str) -> Option<Self> {
        static NEXT: AtomicU16 = AtomicU16::new(0);
        let Some(python) = env::var_os("CANBUS_TEST_PYTHON") else {
            eprintln!("skipped: CANBUS_TEST_PYTHON is not set");
            return None;
        };
        // A few for each process, so that several can run at the same time.
        let start = 30_000 + u16::try_from(std::process::id() % 4000).unwrap() * 4;
        let port = start + NEXT.fetch_add(1, Ordering::Relaxed);
        let config = BusConfig::new("udp_multicast", GROUP).with_extra("port", u32::from(port));
        let bus: Arc<dyn Bus> = canbus::open(config).unwrap().into();
        let config = MasterConfig {
            sdo_timeout: ms(2000),
            ..MasterConfig::default()
        };
        let network = Network::open_with(bus, config).unwrap();

        let eds = Eds {
            objects: dictionary(),
            ..Eds::default()
        };
        let path = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(format!("{name}-{port}.eds"));
        fs::write(&path, eds.to_eds()).unwrap();
        let mut child = Command::new(python)
            .args([
                "-c",
                &format!("{CONNECT}{script}"),
                GROUP,
                &port.to_string(),
            ])
            .arg(&path)
            .stdout(Stdio::piped())
            .spawn()
            .unwrap();
        let lines = BufReader::new(child.stdout.take().unwrap()).lines();
        let mut this = Self {
            child,
            lines,
            network,
            eds: path,
        };
        this.expect("ready");
        Some(this)
    }

    /// Waits until the script prints this.
    fn expect(&mut self, line: &str) {
        let next = self.lines.next().expect("the script ended").unwrap();
        assert_eq!(next, line);
    }

    fn finish(mut self) {
        assert!(self.child.wait().unwrap().success());
    }
}

impl Drop for Python {
    fn drop(&mut self) {
        // After a failure, it may still wait for something.
        let _ = self.child.kill();
        let _ = self.child.wait();
        let _ = fs::remove_file(&self.eds);
    }
}

fn expect(network: &Network, is_it: impl Fn(&MasterEvent) -> bool) {
    let start = Instant::now();
    while start.elapsed() < LONG {
        if network
            .recv_event(Some(ms(100)))
            .unwrap()
            .is_some_and(|e| is_it(&e))
        {
            return;
        }
    }
    panic!("the event didn't come");
}

#[test]
fn a_python_master_controls_a_device() {
    const SCRIPT: &str = r#"
node = network.add_node(5, eds)
assert node.object_dictionary["Limited"].min == -10
assert node.object_dictionary[0x1014].default == 0x85, node.object_dictionary[0x1014].default
# wait_for_bootup() misses what comes before it is called.
booted = threading.Event()
node.nmt.add_heartbeat_callback(lambda state: state == 0 and booted.set())
print("ready", flush=True)
assert booted.wait(10)

# SDO
assert node.sdo["Speed"].raw == 1500
node.sdo["Speed"].raw = 0x1234
assert node.sdo["Speed"].raw == 0x1234
node.sdo["Name"].raw = "A rather long name"
assert node.sdo["Name"].raw == "A rather long name"
data = bytes(i * 7 % 251 for i in range(3000))
for block in False, True:
    with node.sdo["Program"].open("wb", size=len(data), block_transfer=block) as f:
        f.write(data)
    with node.sdo["Program"].open("rb", block_transfer=block) as f:
        assert f.read() == data
try:
    node.sdo["Limited"].raw = 11
    assert False
except canopen.SdoAbortedError as e:
    assert e.code == 0x06090031, e

# NMT and heartbeats
node.sdo["Producer heartbeat time"].raw = 50
node.nmt.state = "OPERATIONAL"
for _ in range(20):
    if node.nmt.wait_for_heartbeat(5) == "OPERATIONAL":
        break
assert node.nmt.state == "OPERATIONAL"

# PDO
node.nmt.state = "PRE-OPERATIONAL"
node.tpdo.read()
node.rpdo.read()
node.tpdo[1].clear()
node.tpdo[1].add_variable("Speed")
node.tpdo[1].cob_id = 0x1AB
node.tpdo[1].trans_type = 1
node.tpdo[1].enabled = True
node.tpdo[1].save()
node.rpdo[1].clear()
node.rpdo[1].add_variable("Mode")
node.rpdo[1].add_variable("Speed")
node.rpdo[1].enabled = True
node.rpdo[1].save()
node.nmt.state = "OPERATIONAL"
node.rpdo[1]["Mode"].raw = 3
node.rpdo[1]["Speed"].raw = 777
node.rpdo[1].transmit()
network.sync.start(0.02)
for _ in range(20):
    assert node.tpdo[1].wait_for_reception(5) is not None
    if node.tpdo[1]["Speed"].raw == 777:
        break
assert node.tpdo[1]["Speed"].raw == 777
network.sync.stop()
assert node.sdo["Mode"].raw == 3

# EMCY
print("error", flush=True)
error = node.emcy.wait(0x4000, 10)
assert (error.register, error.data) == (9, b"\1\2\3\4\5"), error

# The device is found
network.scanner.reset()
network.scanner.search()
time.sleep(0.5)
assert network.scanner.nodes == [5], network.scanner.nodes
network.disconnect()
"#;
    let Some(mut python) = Python::run("python-master", SCRIPT) else {
        return;
    };
    let node = Node::new(Some(id(5)), dictionary(), patient()).unwrap();
    let device = python.network.add_device(node);
    python.expect("error");
    device.with(|n, _| n.raise_error(error_code::TEMPERATURE, 8, [1, 2, 3, 4, 5]));
    python.finish();
}

#[test]
fn a_python_master_gives_a_device_its_id() {
    const SCRIPT: &str = r#"
print("ready", flush=True)
time.sleep(1)  # until the device is there
lss = network.lss
found, identity = lss.fast_scan()
assert found
print(*(f"{part:X}" for part in identity), flush=True)
assert lss.inquire_node_id() == 0xFF
assert lss.inquire_lss_address(0x5A) == identity[0]
lss.configure_node_id(5)
lss.store_configuration()
lss.send_switch_state_global(lss.WAITING_STATE)
node = network.add_node(5, eds)
time.sleep(0.2)
assert node.sdo["Speed"].raw == 1500
assert lss.send_switch_state_selective(*identity)
assert lss.inquire_node_id() == 5
network.disconnect()
"#;
    let Some(mut python) = Python::run("python-lss", SCRIPT) else {
        return;
    };
    let node = Node::new(None, dictionary(), patient()).unwrap();
    let device = python.network.add_device(node);
    let identity = IDENTITY;
    python.expect(&format!(
        "{:X} {:X} {:X} {:X}",
        identity.vendor, identity.product, identity.revision, identity.serial
    ));
    python.finish();
    assert_eq!(device.with(|n, _| n.id()), Some(id(5)));
}

#[test]
fn a_python_device_is_controlled() {
    const SCRIPT: &str = r#"
node = network.create_node(6, eds)
print("ready", flush=True)
time.sleep(0.5)
node.nmt.send_command(0)  # boot-up
while node.nmt.state != "OPERATIONAL":
    time.sleep(0.01)
node.emcy.send(0x5000, 1, b"\1\2\3\4\5")
print("operational", flush=True)
while node.sdo["Speed"].raw != 9:
    time.sleep(0.01)
assert node.sdo["Name"].raw == "A rather long name"
canopen.export_od(node.object_dictionary, eds + ".python.eds")
network.disconnect()
"#;
    let Some(mut python) = Python::run("python-device", SCRIPT) else {
        return;
    };
    let node = python.network.node(id(6));
    expect(&python.network, |e| *e == MasterEvent::BootUp(id(6)));
    assert_eq!(node.read::<u32>(0x1000, 0).unwrap(), 0x0002_0192);
    let name = "A rather long name".to_string();
    node.write(0x2003, 0, &name).unwrap();
    assert_eq!(node.read::<String>(0x2003, 0).unwrap(), name);
    let error = node.read::<u8>(0x3000, 0).unwrap_err();
    let source = std::error::Error::source(&error).unwrap();
    assert!(matches!(
        source.downcast_ref(),
        Some(CanOpenError::Aborted { index: 0x3000, .. })
    ));

    let config = PdoConfig::new(
        canbus::id::standard(0x1AB).unwrap(),
        [Mapping::new(0x2000, 0, 16)],
    );
    node.configure_pdo(PdoKind::Transmit, 1, &config).unwrap();
    assert_eq!(
        node.pdo_config(PdoKind::Transmit, 1).unwrap().mapping,
        config.mapping
    );

    node.write(0x1017, 0, &50_u16).unwrap();
    node.command(NmtCommand::Start);
    python.expect("operational");
    assert!(node.wait_for(NmtState::Operational, LONG).unwrap());
    expect(
        &python.network,
        |e| matches!(e, MasterEvent::Emergency(n, e) if *n == id(6) && e.code == 0x5000 && e.data == [1, 2, 3, 4, 5]),
    );
    assert_eq!(python.network.scan().unwrap(), [id(6)]);
    node.write(0x2000, 0, &9_u16).unwrap();

    // Its EDS can be read, too.
    let path = PathBuf::from(format!("{}.python.eds", python.eds.display()));
    python.finish();
    let eds = Eds::from_bytes(&fs::read(&path).unwrap()).unwrap();
    fs::remove_file(path).unwrap();
    for (index, object) in dictionary().objects() {
        let read = eds
            .objects
            .object(index)
            .unwrap_or_else(|| panic!("no {index:X}"));
        let subs = |o: &canbus_canopen::Object| o.entries.keys().copied().collect::<Vec<_>>();
        assert_eq!(subs(read), subs(object), "{index:X}");
    }
}
