//! [`Connection`] against [`Gateway`].

use std::io::{Read as _, Write as _};
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::thread;
use std::time::{Duration, Instant};

use canbus::{BusConfig, ErrorKind, id};
use canbus_doip::{
    ActivationCode, ActivationType, Announcement, Config, Connection, DiagnosticNackCode,
    Discovery, DoipError, Gateway, Identification, Message, NackCode, PowerMode, RunningGateway,
    Version, entity_status, power_mode,
};
use canbus_isotp::{Address, IsoTp};
use canbus_uds::{Client, DataItem, Server, Session, Transport as _, UdsError};

const VIN: &str = "WVWZZZ1JZXW000001";
const SECOND: Duration = Duration::from_secs(1);

fn server(number: u8) -> Server {
    Server::new().with_data(0xF18C, DataItem::new([number]))
}

fn gateway() -> Gateway {
    Gateway::new(Announcement::new(VIN, 0x1000).with_eid([2, 0, 0, 0, 0, 1]))
        .with_server(0x1001, server(1))
        .with_server(0x1002, server(2))
        .with_functional(0xE400, None)
}

fn start(gateway: Gateway) -> RunningGateway {
    gateway.start("127.0.0.1:0").unwrap()
}

fn open(gateway: &RunningGateway) -> Connection {
    Connection::open(gateway.address(), Config::default()).unwrap()
}

/// Until something is true, as other threads have to notice it first.
#[track_caller]
fn eventually(mut is_true: impl FnMut() -> bool) {
    let start = Instant::now();
    while !is_true() {
        assert!(start.elapsed() < 5 * SECOND, "it never happened");
        thread::sleep(Duration::from_millis(5));
    }
}

#[test]
fn several_control_units_over_one_connection() {
    let gateway = start(gateway());
    let connection = open(&gateway);
    assert_eq!(connection.entity(), 0x1000);
    let clients = [0x1001, 0x1002].map(|a| Client::new(connection.target(a).unwrap()));
    thread::scope(|scope| {
        for (number, client) in (1..).zip(&clients) {
            scope.spawn(move || {
                client.session(Session::EXTENDED).unwrap();
                for _ in 0..50 {
                    assert_eq!(client.read_data(0xF18C).unwrap(), [number]);
                }
            });
        }
    });
    let taken = connection.target(0x1001).unwrap_err();
    assert!(matches!(taken, DoipError::Transport(e) if e.kind() == ErrorKind::InvalidInput));
    gateway
        .server(0x1001)
        .unwrap()
        .set_data(0xF18C, vec![7; 5000]);
    assert_eq!(clients[0].read_data(0xF18C).unwrap(), [7; 5000]);
    // A target keeps the connection open.
    drop(connection);
    clients[0].read_data(0xF18C).unwrap();
    assert_eq!(gateway.testers(), 1);
    drop(clients);
    eventually(|| gateway.testers() == 0);
}

#[test]
fn all_control_units_at_once() {
    let gateway = start(gateway());
    let connection = open(&gateway);
    let mut answers = connection
        .request_all(0xE400, &[0x22, 0xF1, 0x8C], SECOND / 2)
        .unwrap();
    answers.sort();
    let expected = [1, 2].map(|n| (0x1000 + u16::from(n), vec![0x62, 0xF1, 0x8C, n]));
    assert_eq!(answers, expected);
}

#[test]
fn a_control_unit_that_is_not_there() {
    let gateway = start(gateway());
    let connection = open(&gateway);
    let mut nobody = connection.target(0x2000).unwrap();
    let Err(UdsError::Transport(e)) = nobody.send(&[0x3E, 0]) else {
        panic!("it was sent");
    };
    let source = std::error::Error::source(&e).unwrap();
    let Some(DoipError::Diagnostic { target, code }) = source.downcast_ref() else {
        panic!("{source}");
    };
    assert_eq!(
        (*target, *code),
        (0x2000, DiagnosticNackCode::UNKNOWN_TARGET)
    );
    // The connection is still good.
    let engine = Client::new(connection.target(0x1001).unwrap());
    engine.tester_present().unwrap();
}

#[test]
fn testers_that_are_refused() {
    let gateway = start(gateway().with_max_sockets(2));
    let refused = |config| match Connection::open(gateway.address(), config) {
        Err(DoipError::NotActivated(code)) => code,
        other => panic!("{other:?}"),
    };
    let config = Config::default();
    assert_eq!(
        refused(config.clone().with_source(0x1234)),
        ActivationCode::UNKNOWN_SOURCE
    );
    let security = ActivationType::CENTRAL_SECURITY;
    assert_eq!(
        refused(config.clone().with_activation(security, None)),
        ActivationCode::UNSUPPORTED_TYPE
    );
    let _first = open(&gateway);
    // The first one says that it is still there.
    assert_eq!(refused(config.clone()), ActivationCode::SOURCE_IN_USE);
    let second = Connection::open(gateway.address(), config.clone().with_source(0x0E01)).unwrap();
    assert_eq!(
        refused(config.clone().with_source(0x0E02)),
        ActivationCode::ALL_SOCKETS_ACTIVE
    );
    drop(second);
    eventually(|| gateway.testers() == 1);
    Connection::open(gateway.address(), config.with_source(0x0E02)).unwrap();
}

#[test]
fn a_tester_that_was_cut_off_can_come_back() {
    let gateway = start(gateway());
    // It never answers whether it is there.
    let mut silent = TcpStream::connect(gateway.address()).unwrap();
    let request = Message::ActivationRequest {
        source: 0x0E00,
        kind: ActivationType::DEFAULT,
        oem: None,
    };
    silent.write_all(&request.encode(Version::V2012)).unwrap();
    eventually(|| gateway.testers() == 1);
    let connection = open(&gateway);
    assert!(connection.is_open());
    assert_eq!(gateway.testers(), 1);
}

#[test]
fn connections_that_do_nothing_are_closed() {
    let short = Duration::from_millis(50);
    let gateway = start(gateway().with_timeouts(short, 4 * short));
    let mut silent = TcpStream::connect(gateway.address()).unwrap();
    assert_eq!(silent.read(&mut [0; 10]).unwrap(), 0);
    let connection = open(&gateway);
    eventually(|| !connection.is_open());
    let mut target = connection.target(0x1001).unwrap();
    let error = target.recv(None).unwrap_err();
    assert!(matches!(error, UdsError::Transport(e) if e.kind() == ErrorKind::Closed));
}

/// Passes bytes on, a few at a time.
fn proxy(to: SocketAddr, size: usize) -> SocketAddr {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let address = listener.local_addr().unwrap();
    thread::spawn(move || {
        let (tester, _) = listener.accept().unwrap();
        let vehicle = TcpStream::connect(to).unwrap();
        for stream in [&tester, &vehicle] {
            stream.set_nodelay(true).unwrap();
        }
        let copy = move |mut from: TcpStream, mut to: TcpStream| {
            let mut bytes = vec![0; size];
            while let Ok(n @ 1..) = from.read(&mut bytes) {
                if to.write_all(&bytes[..n]).is_err() {
                    break;
                }
            }
            let _ = to.shutdown(std::net::Shutdown::Both);
        };
        let back = (vehicle.try_clone().unwrap(), tester.try_clone().unwrap());
        thread::spawn(move || copy(back.0, back.1));
        copy(tester, vehicle);
    });
    address
}

#[test]
fn messages_in_pieces() {
    let gateway = start(gateway());
    for size in 1..20 {
        let address = proxy(gateway.address(), size);
        let source = 0x0E00 + u16::try_from(size).unwrap();
        let config = Config::default().with_source(source);
        let connection = Connection::open(address, config).unwrap();
        let engine = Client::new(connection.target(0x1001).unwrap());
        assert_eq!(engine.read_data(0xF18C).unwrap(), [1], "pieces of {size}");
    }
}

#[test]
fn nonsense_ends_the_connection() {
    let gateway = start(gateway());
    let mut stream = TcpStream::connect(gateway.address()).unwrap();
    stream.write_all(b"GET / HTTP/1.1\r\n\r\n").unwrap();
    let mut answer = Vec::new();
    // Closing with unread bytes resets the connection on some systems.
    let _ = stream.read_to_end(&mut answer);
    if !answer.is_empty() {
        let expected = Message::Nack(NackCode::INCORRECT_PATTERN).encode(Version::V2012);
        assert_eq!(answer, expected);
    }
    open(&gateway);
}

#[test]
fn messages_that_are_too_long() {
    let gateway = start(gateway().with_max_len(100));
    let connection = open(&gateway);
    let mut engine = connection.target(0x1001).unwrap();
    let error = engine.send(&[0x3E; 101]).unwrap_err().to_string();
    assert!(error.contains("too large"), "{error}");
    engine.send(&[0x3E; 100]).unwrap();
}

#[test]
fn asking_by_udp() {
    let gateway = start(gateway().with_power_mode(PowerMode::NOT_READY));
    let address = gateway.address();
    let find = |which| {
        let search = Discovery::default().at(address).only(which);
        search.timeout(SECOND / 5).run().unwrap()
    };
    let found = find(Identification::All);
    assert_eq!(found.len(), 1);
    assert_eq!((found[0].host, found[0].version), (address, Version::V2012));
    assert_eq!(found[0].announcement.vin(), VIN);
    let vin = *b"WVWZZZ1JZXW000001";
    assert_eq!(find(Identification::Vin(vin)).len(), 1);
    assert_eq!(find(Identification::Vin([b'X'; 17])), []);
    assert_eq!(find(Identification::Eid([2, 0, 0, 0, 0, 1])).len(), 1);

    let _tester = open(&gateway);
    let status = entity_status(address, SECOND).unwrap();
    assert_eq!((status.open_sockets, status.max_sockets), (1, 8));
    let mode = power_mode(address, SECOND).unwrap();
    assert_eq!(mode, PowerMode::NOT_READY);
}

#[test]
fn a_control_unit_on_a_can_bus() {
    let (request, response) = (id::standard(0x7E0).unwrap(), id::standard(0x7E8).unwrap());
    let isotp = |address| {
        let bus = canbus::open(BusConfig::virtual_("doip-gateway")).unwrap();
        IsoTp::new(bus, address, canbus_isotp::Config::default()).unwrap()
    };
    let data = DataItem::new(vec![5; 300]);
    let _ecu = Server::new()
        .with_data(0xF190, data)
        .start(isotp(Address::normal(response, request)))
        .unwrap();
    let gateway = gateway().with_transport(0x1003, isotp(Address::normal(request, response)));
    let gateway = start(gateway);
    let connection = open(&gateway);
    let ecu = Client::new(connection.target(0x1003).unwrap());
    assert_eq!(ecu.read_data(0xF190).unwrap(), [5; 300]);
}

#[test]
fn nobody_there() {
    let closed = TcpListener::bind("127.0.0.1:0").unwrap();
    let address = closed.local_addr().unwrap();
    let config = Config::default().with_timeout(SECOND / 10);
    // It accepts, but never answers.
    let error = Connection::open(address, config.clone()).unwrap_err();
    assert!(matches!(error, DoipError::Timeout(_)), "{error}");
    drop(closed);
    let error = Connection::open(address, config).unwrap_err();
    assert!(matches!(error, DoipError::Transport(_)), "{error}");
    let taken = gateway().with_server(0x1001, Server::new());
    assert!(taken.start("127.0.0.1:0").is_err());
}
