//! Against pyXCP, and the masters and simulated slaves of `CANExplorer`.
//!
//! The first runs if `CANBUS_TEST_PYTHON` is a Python that has pyXCP, and the others if
//! `CANEXPLORER_SOURCE` is `CANExplorer`'s folder, with a `.venv` that has what it needs.

use std::env;
use std::io::{BufRead as _, BufReader};
use std::net::UdpSocket;
use std::path::PathBuf;
use std::process::{Child, Command, Stdio};
use std::time::Duration;

use canbus::Timestamp;
use canbus_xcp::{
    DaqConfig, ProgramConfig, Resources, Signal, Slave, Tcp, Transport, Udp, Xcp, XcpError, ccp,
};

const MS: Duration = Duration::from_millis(1);

fn memory() -> Vec<u8> {
    (0..0x1_0000_u32)
        .map(|i| (i * 7 % 251).to_le_bytes()[0])
        .collect()
}

fn invert(seed: &[u8]) -> Vec<u8> {
    seed.iter().map(|byte| !byte).collect()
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
    Some(script(python, "canexplorer_xcp.py"))
}

#[track_caller]
fn assert_ok(command: &mut Command) {
    let output = command.output().unwrap();
    assert!(output.status.success(), "{output:?}");
    assert!(output.stdout.trim_ascii().ends_with(b"ok"), "{output:?}");
}

/// A slave of `CANExplorer`. It ends with its input.
struct Theirs {
    child: Child,
    port: u16,
}

impl Theirs {
    fn start(arguments: &[&str]) -> Option<Self> {
        let mut child = canexplorer()?
            .args(arguments)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .unwrap();
        let mut line = String::new();
        let output = BufReader::new(child.stdout.take().unwrap()).read_line(&mut line);
        output.unwrap();
        let port = line.trim().parse().unwrap();
        Some(Self { child, port })
    }
}

impl Drop for Theirs {
    fn drop(&mut self) {
        drop(self.child.stdin.take());
        let _ = self.child.wait();
    }
}

#[test]
fn pyxcp_asks_our_slave() {
    let Some(python) = env::var_os("CANBUS_TEST_PYTHON") else {
        eprintln!("skipped: CANBUS_TEST_PYTHON is not set");
        return;
    };
    let slave = || {
        Slave::new(memory())
            .with_name("engine")
            .with_max_len(255, 1000)
            .with_event("10 ms", 10 * MS)
    };
    let udp = Udp::listen("127.0.0.1:0").unwrap();
    let port = udp.local_addr().unwrap().port().to_string();
    let _slave = slave().start(udp);
    assert_ok(script(python.clone().into(), "pyxcp_master.py").args(["UDP", &port]));
    let tcp = Tcp::listen("127.0.0.1:0").unwrap();
    let port = tcp.local_addr().unwrap().port().to_string();
    let _slave = slave().start(tcp);
    assert_ok(script(python.into(), "pyxcp_master.py").args(["TCP", &port]));
}

#[test]
fn canexplorer_asks_our_slave() {
    let slave = |granularity, kind| {
        let slave = Slave::new(memory())
            .with_name("engine")
            .with_granularity(granularity)
            .with_id_field(kind)
            .with_max_len(255, 1000)
            .with_event("10 ms", 10 * MS)
            .with_sector(0x8000, 0x1000)
            .with_block_mode();
        let protected = Resources::CALIBRATION | Resources::DAQ | Resources::PROGRAMMING;
        slave.with_key(protected, [1, 2, 3], |_, seed| invert(seed))
    };
    for (granularity, kind, big_endian) in
        [(1, 0, false), (2, 1, true), (4, 2, false), (1, 3, true)]
    {
        let Some(mut command) = canexplorer() else {
            return;
        };
        let udp = Udp::listen("127.0.0.1:0").unwrap();
        let port = udp.local_addr().unwrap().port().to_string();
        let mut slave = slave(granularity, kind);
        if big_endian {
            slave = slave.with_big_endian();
        }
        let _slave = slave.start(udp);
        assert_ok(command.args(["master", &port]));
    }
}

#[test]
fn we_ask_the_slave_of_canexplorer() {
    for options in [
        "{}",
        "{'byte_order': 'big', 'identification_field': 1, 'timestamp_size': 2}",
        "{'address_granularity': 2, 'identification_field': 2, 'slave_block_mode': True}",
        "{'address_granularity': 4, 'identification_field': 3, 'master_block_mode': True}",
        "{'static_daq': DEFAULT_STATIC_LISTS, 'max_cto': 8, 'max_dto': 8}",
        "{'protected': 0x1D, 'max_cto': 8, 'max_dto': 8}",
    ] {
        for protocol in ["udp", "tcp"] {
            let Some(slave) = Theirs::start(&["slave", protocol, options]) else {
                return;
            };
            let address = ("127.0.0.1", slave.port);
            let transport: Box<dyn Transport> = match protocol {
                "udp" => Box::new(Udp::connect(address).unwrap()),
                _ => Box::new(Tcp::connect(address).unwrap()),
            };
            ask(transport, options);
        }
    }
}

fn ask(transport: Box<dyn Transport>, options: &str) {
    let mut xcp = Xcp::connect(transport).unwrap();
    if options.contains("protected") {
        let result = xcp.write(0, &[1]);
        assert!(matches!(result, Err(XcpError::Locked(_))), "{result:?}");
        xcp.set_key(|_, seed| Some(invert(seed)));
    }
    let g = xcp.info().granularity;
    let address = |bytes: usize| u32::try_from(bytes / g).unwrap();
    let memory = memory();
    assert_eq!(xcp.id(1).unwrap(), b"example", "{options}");
    assert_eq!(
        xcp.read(address(0x100), 700).unwrap(),
        memory[0x100..][..700]
    );
    xcp.write(address(0x200), &[7; 301]).unwrap();
    assert_eq!(xcp.read(address(0x200), 301).unwrap(), [7; 301]);
    assert_eq!(
        xcp.verify(address(0x3000), &memory[0x3000..0x3100])
            .unwrap(),
        Some(true)
    );

    let signals = [
        Signal::new("a", address(0x1000), 2),
        Signal::new("b", address(0x1100), 9),
        Signal::new("c", address(0x1200), 4).at(1),
    ];
    let config = DaqConfig::default().with_stimuli([Signal::new("d", address(0x1300), 4)]);
    let mut daq = xcp.measure(&signals, &config).unwrap();
    daq.stimulate("d", b"four").unwrap();
    let tables = daq.record(400 * MS).unwrap();
    assert_eq!(daq.lost(), canbus_xcp::Lost::default());
    daq.stop().unwrap();
    assert!(
        tables[0].times.len() > 10 && tables[1].times.len() > 1,
        "{options}"
    );
    for (table, columns) in tables.iter().zip([&[0x1000, 0x1100][..], &[0x1200]]) {
        for (column, &start) in table.columns.iter().zip(columns) {
            let expected = &memory[start..start + column.size];
            assert!(column.values().all(|value| value == expected), "{options}");
        }
    }
    assert_eq!(xcp.read(address(0x1300), 4).unwrap(), b"four");

    let data = vec![0x33; 0x1234];
    let parts = [(address(0x8000), &data[..])];
    xcp.program(&parts, &ProgramConfig::default(), |_| {})
        .unwrap();
}

/// CAN frames with one identifier each way, as datagrams.
struct Frames(UdpSocket);

impl Transport for Frames {
    fn send(&mut self, packet: &[u8]) -> canbus_xcp::Result<()> {
        self.0.send(packet).unwrap();
        Ok(())
    }

    fn recv(&mut self, timeout: Duration) -> canbus_xcp::Result<Option<(Timestamp, Vec<u8>)>> {
        let mut data = [0; 8];
        self.0.set_read_timeout(Some(timeout.max(MS))).unwrap();
        let received = self.0.recv(&mut data).ok();
        Ok(received.map(|n| (Timestamp::now(), data[..n].to_vec())))
    }

    fn max_len(&self) -> usize {
        8
    }
}

#[test]
fn ccp_with_canexplorer() {
    for big_endian in [false, true] {
        let order = if big_endian { "big" } else { "little" };
        let Some(theirs) = Theirs::start(&["ccp-slave", order]) else {
            return;
        };
        let socket = UdpSocket::bind("127.0.0.1:0").unwrap();
        socket.connect(("127.0.0.1", theirs.port)).unwrap();
        let mut config = ccp::Config::new(0x0001);
        if big_endian {
            config = config.with_big_endian();
        }
        let mut master = ccp::Ccp::connect(Frames(socket), config).unwrap();
        master.set_key(|_, seed| Some(invert(seed)));
        let memory = memory();
        assert_eq!(master.identity().unwrap().id, b"example");
        assert_eq!(master.read(0x100, 40).unwrap(), memory[0x100..0x128]);
        master.write(0x100, &[9; 20]).unwrap();
        assert_eq!(master.read(0x100, 21).unwrap()[..20], [9; 20]);
        let signals = [
            Signal::new("a", 0x1000, 11),
            Signal::new("b", 0x2000, 2).at(1),
        ];
        let mut daq = master.measure(&signals, 1).unwrap();
        let tables = daq.record(400 * MS).unwrap();
        assert_eq!(daq.lost(), 0);
        drop(daq);
        assert!(tables[0].times.len() > 10 && tables[1].times.len() > 1);
        let mut values = tables[0].columns[0].values();
        assert!(values.all(|value| value == &memory[0x1000..0x100B]));

        let socket = UdpSocket::bind("127.0.0.1:0").unwrap();
        let theirs = UdpSocket::bind("127.0.0.1:0").unwrap();
        let ports = [&socket, &theirs].map(|socket| socket.local_addr().unwrap().port());
        drop(theirs);
        socket.connect(("127.0.0.1", ports[1])).unwrap();
        let mut slave = ccp::Slave::new(0x0001, memory)
            .with_name("engine")
            .with_event(10 * MS)
            .with_key(ccp::Resources::all(), [1, 2, 3, 4], |_, seed| invert(seed));
        if big_endian {
            slave = slave.with_big_endian();
        }
        let _slave = slave.start(Frames(socket));
        let ports = ports.map(|port| port.to_string());
        let mut command = canexplorer().unwrap();
        assert_ok(command.args(["ccp-master", order, &ports[1], &ports[0]]));
    }
}
