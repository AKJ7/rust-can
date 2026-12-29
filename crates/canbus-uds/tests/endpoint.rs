//! Several control units on one bus.

use std::time::{Duration, Instant};

use canbus::{BusConfig, Id, id};
use canbus_isotp::{Address, Config, Format};
use canbus_uds::{
    Client, Connection, DataItem, Endpoint, FUNCTIONAL, Nrc, Request, Response, RunningServer,
    Server, Service, Session, Timing, Transport, UdsError,
};

const fn ms(ms: u64) -> Duration {
    Duration::from_millis(ms)
}

fn standard(id: u16) -> Id {
    id::standard(id).unwrap()
}

fn endpoint(name: &str) -> Endpoint {
    Endpoint::new(canbus::open(BusConfig::virtual_(name)).unwrap()).unwrap()
}

fn connect(endpoint: &Endpoint, tx: u16, rx: u16) -> Connection {
    let address = Address::normal(standard(tx), standard(rx));
    endpoint.connect(address, Config::default()).unwrap()
}

/// A control unit that receives from `0x7E0 + number` and from [`FUNCTIONAL`].
fn ecu(endpoint: &Endpoint, number: u8, server: Server) -> RunningServer {
    let number = u16::from(number);
    let physical = connect(endpoint, 0x7E8 + number, 0x7E0 + number);
    let functional = connect(endpoint, 0x7E8 + number, 0x7DF);
    server.start_with_functional(physical, functional).unwrap()
}

#[test]
fn each_control_unit_has_its_connection() {
    let ecus = endpoint("uds-endpoint");
    let _servers: Vec<_> = (0..4)
        .map(|n| {
            ecu(
                &ecus,
                n,
                Server::new().with_data(1, DataItem::new([n; 200])),
            )
        })
        .collect();
    let tester = endpoint("uds-endpoint");
    std::thread::scope(|scope| {
        for n in 0..4_u8 {
            let client = Client::new(connect(&tester, 0x7E0 + u16::from(n), 0x7E8 + u16::from(n)));
            scope.spawn(move || {
                for _ in 0..20 {
                    assert_eq!(client.read_data(1).unwrap(), [n; 200]);
                }
            });
        }
    });
}

#[test]
fn a_request_to_all_has_every_answer() {
    let ecus = endpoint("uds-functional");
    let refuses = Server::new().with_handler(|request| {
        matches!(request, Request::SessionControl(_)).then_some(Err(Nrc::CONDITIONS_NOT_CORRECT))
    });
    let silent = Server::new().with_handler(|_| Some(Err(Nrc::SERVICE_NOT_SUPPORTED)));
    let servers = [
        ecu(&ecus, 0, Server::new()),
        ecu(
            &ecus,
            1,
            Server::new().with_delay(Service::SESSION_CONTROL, ms(800)),
        ),
        ecu(&ecus, 2, refuses),
        ecu(&ecus, 3, silent),
    ];
    let tester = endpoint("uds-functional");
    let clients: Vec<_> = (0..4)
        .map(|n| Client::new(connect(&tester, 0x7E0 + n, 0x7E8 + n)))
        .collect();
    let timing = Timing::default().with_p2(ms(300));
    let request = Request::SessionControl(Session::EXTENDED);
    let start = Instant::now();
    let mut answers = tester.request_all(FUNCTIONAL, &request, timing).unwrap();
    assert!(start.elapsed() >= ms(800));
    let raw = |id: Id| match id {
        Id::Standard(id) => u32::from(id.as_raw()),
        Id::Extended(id) => id.as_raw(),
    };
    answers.sort_by_key(|answer| raw(answer.address.rx()));
    let from: Vec<_> = answers
        .iter()
        .map(|answer| raw(answer.address.rx()))
        .collect();
    assert_eq!(from, [0x7E8, 0x7E9, 0x7EA]);
    for answer in &answers[..2] {
        let response = answer.response.as_ref().unwrap();
        assert!(
            matches!(response, Response::SessionControl { .. }),
            "{response:?}"
        );
    }
    let refusal = answers[2].response.as_ref().unwrap_err();
    assert_eq!(refusal.code(), Some(Nrc::CONDITIONS_NOT_CORRECT));
    assert_eq!(servers[1].lock().session(), Session::EXTENDED);

    // Without a response, only refusals come.
    let quiet = tester.request_all_without_response(FUNCTIONAL, &Request::TesterPresent, timing);
    assert!(quiet.unwrap().is_empty());
    // And the connections go on as before.
    assert_eq!(clients[0].read_data(0xF186).unwrap(), [3]);
}

#[test]
fn a_request_to_all_has_to_fit_into_a_frame() {
    let tester = endpoint("uds-too-long");
    let _connection = connect(&tester, 0x7E0, 0x7E8);
    let request = Request::ReadData(vec![1, 2, 3, 4]);
    let result = tester.request_all(FUNCTIONAL, &request, Timing::default());
    assert!(matches!(result, Err(UdsError::Invalid(_))), "{result:?}");
}

#[test]
fn addresses_and_formats_are_checked() {
    let tester = endpoint("uds-addresses");
    let address = Address::normal(standard(1), standard(2));
    let connection = tester.connect(address, Config::default()).unwrap();
    let again = tester.connect(address, Config::default());
    assert!(matches!(again, Err(UdsError::Invalid(_))));
    drop(connection);
    let mut connection = tester.connect(address, Config::default()).unwrap();
    let fd = Config::default().with_format(Format::Fd {
        max_len: 64,
        brs: true,
    });
    let other = Address::normal(standard(3), standard(4));
    assert!(matches!(
        tester.connect(other, fd),
        Err(UdsError::Invalid(_))
    ));

    // Nobody answers a long message.
    assert!(matches!(
        connection.send(&[0; 20]),
        Err(UdsError::Transport(_))
    ));
    // The connection outlives the endpoint.
    drop(tester);
    assert!(connection.recv(Some(ms(10))).unwrap().is_none());
    connection.send(&[1]).unwrap();
}
