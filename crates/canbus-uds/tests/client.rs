//! [`Client`] against [`Server`] over the virtual bus.

use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use canbus::{Bus, BusConfig, BusInfo, Filter, Frame, Message, id};
use canbus_isotp::{Address, Config, IsoTp};
use canbus_uds::{
    AuthenticationRequest, Client, CommunicationControl, CommunicationType, DataItem, DataPart,
    Dtc, DtcCode, DtcQuery, DtcReport, Event, EventRequest, FileRequest, FileUpload, Flash,
    FlashStep, Image, IoControl, MemoryArea, Nrc, PeriodicRate, Proof, Protect, Protection,
    Request, Reset, Response, Result, RoutineControl, RunningServer, Secured, SecuredMessage,
    Server, Service, Session, StatusMask, Timing, UdsError, scaling, snapshots,
};

const VIN: &[u8] = b"WVWZZZ1JZXW000001";

type Tester = Client<IsoTp>;

const fn ms(ms: u64) -> Duration {
    Duration::from_millis(ms)
}

fn transports(channel: &str) -> (IsoTp, IsoTp) {
    static NEXT: AtomicU32 = AtomicU32::new(0);
    let number = NEXT.fetch_add(1, Ordering::Relaxed);
    let name = format!("uds-{channel}-{number}");
    let open = || canbus::open(BusConfig::virtual_(&*name)).unwrap();
    let (tx, rx) = (id::standard(0x7E0).unwrap(), id::standard(0x7E8).unwrap());
    let isotp = |tx, rx| IsoTp::new(open(), Address::normal(tx, rx), Config::default()).unwrap();
    (isotp(tx, rx), isotp(rx, tx))
}

fn start(server: Server) -> (Tester, RunningServer) {
    let (client, ecu) = transports("client");
    (Client::new(client), server.start(ecu).unwrap())
}

fn code(raw: u32) -> DtcCode {
    DtcCode::new(raw).unwrap()
}

#[track_caller]
fn assert_refused<T: std::fmt::Debug>(result: Result<T>, code: Nrc) {
    match result {
        Err(e) if e.code() == Some(code) => {}
        other => panic!("{other:?} instead of {code}"),
    }
}

/// The key is the inverted seed.
#[allow(clippy::unnecessary_wraps)] // as the client needs it
fn key(seed: &[u8]) -> Result<Vec<u8>> {
    Ok(seed.iter().map(|byte| !byte).collect())
}

fn with_key(server: Server) -> Server {
    server.with_security([0x12, 0x34], |_, seed| key(seed).unwrap())
}

#[test]
fn data_is_read_and_written() {
    let server = with_key(Server::new())
        .with_data(0xF190, DataItem::new(VIN))
        .with_data(0x0100, DataItem::new([1, 2]).writable())
        .with_data(
            0x0101,
            DataItem::new([3]).with_level(1).with_scaling([0x01]),
        );
    let (client, server) = start(server);
    assert_eq!(client.read_data(0xF190).unwrap(), VIN);
    let several = client
        .read_several(&[0x0100, 0xF190], |_| Some(2))
        .unwrap_err();
    assert!(matches!(several, UdsError::Malformed(_)), "{several}");
    let several = client.read_several(&[0x0100, 0xF190], |id| (id == 0x0100).then_some(2));
    assert_eq!(several.unwrap()[1].1, VIN);
    assert_refused(client.read_data(0x0999), Nrc::OUT_OF_RANGE);

    client.write_data(0x0100, [8, 9]).unwrap();
    assert_eq!(server.lock().data(0x0100).unwrap(), [8, 9]);
    assert_refused(client.write_data(0x0100, [8]), Nrc::WRONG_LENGTH);
    assert_refused(client.write_data(0xF190, VIN), Nrc::OUT_OF_RANGE);
    assert_refused(client.write_data(0x0101, [9]), Nrc::SECURITY_ACCESS_DENIED);

    client.session(Session::EXTENDED).unwrap();
    assert_refused(client.security_access(1, |_| Ok(vec![0])), Nrc::INVALID_KEY);
    client.security_access(1, key).unwrap();
    client
        .security_access(1, |_| panic!("it is unlocked"))
        .unwrap();
    client.write_data(0x0101, [9]).unwrap();
    assert_eq!(client.read_scaling(0x0101).unwrap(), [0x01]);
    assert_eq!(scaling(&[0x01]).unwrap()[0].length, 1);
}

#[test]
fn too_many_wrong_keys_lock_the_control_unit() {
    let (client, _server) = start(with_key(Server::new()));
    assert_refused(client.security_access(1, key), Nrc::SERVICE_NOT_IN_SESSION);
    client.session(Session::EXTENDED).unwrap();
    let wrong = || client.security_access(1, |_| Ok(vec![]));
    assert_refused(wrong(), Nrc::INVALID_KEY);
    assert_refused(wrong(), Nrc::INVALID_KEY);
    assert_refused(wrong(), Nrc::TOO_MANY_ATTEMPTS);
    assert_refused(client.security_access(1, key), Nrc::DELAY_NOT_EXPIRED);
    assert!(matches!(
        client.security_access(2, key),
        Err(UdsError::Invalid(_))
    ));
}

#[test]
fn sessions_change_and_end() {
    let (client, server) = start(Server::new());
    let timing = client.session(Session::EXTENDED).unwrap().unwrap();
    assert_eq!((timing.p2, timing.p2_extended), (ms(50), ms(5000)));
    assert_eq!(client.read_data(0xF186).unwrap(), [3]);
    client.tester_present().unwrap();
    client
        .request_without_response(&Request::TesterPresent)
        .unwrap();
    let kind = CommunicationType::NORMAL;
    client
        .control_communication(CommunicationControl::DISABLE, kind)
        .unwrap();
    assert_eq!(server.lock().communication(), CommunicationControl::DISABLE);
    client.reset(Reset::HARD).unwrap();
    assert_eq!(server.lock().session(), Session::DEFAULT);
    assert_eq!(server.lock().communication(), CommunicationControl::ENABLE);
    assert_refused(
        client.session(Session(0x60)),
        Nrc::SUB_FUNCTION_NOT_SUPPORTED,
    );
}

#[test]
fn keeping_alive_keeps_the_session() {
    // Both wait for longer than a session lasts, at the same time.
    let (kept, kept_server) = start(Server::new());
    let (left, left_server) = start(Server::new());
    kept.session(Session::EXTENDED).unwrap();
    left.session(Session::EXTENDED).unwrap();
    kept.keep_alive(ms(1000)).unwrap();
    std::thread::sleep(ms(5500));
    assert_eq!(kept_server.lock().session(), Session::EXTENDED);
    assert_eq!(left_server.lock().session(), Session::DEFAULT);
    // Nobody hears of its messages, and it ends.
    assert!(kept.listen(ms(50)).unwrap().is_none());
    kept.stop_keep_alive();
    assert!(matches!(kept.keep_alive(ms(0)), Err(UdsError::Invalid(_))));
}

#[test]
fn fault_codes_are_reported_and_cleared() {
    let (first, second) = (code(0x0A_9B17), code(0xC1_0000));
    let confirmed = StatusMask::CONFIRMED | StatusMask::FAILED_SINCE_CLEAR;
    let server = Server::new()
        .with_dtc(
            Dtc::new(first)
                .with_status(confirmed)
                .with_severity(0x40)
                .with_fault_counter(5),
        )
        .with_dtc(Dtc::new(second).with_status(StatusMask::PENDING))
        .with_snapshot(first, 1, [(0xF190, vec![7]), (0x0100, vec![8, 9])])
        .with_extended_data(first, 2, [0xAB]);
    let (client, server) = start(server);
    let codes = |dtcs: Vec<Dtc>| dtcs.iter().map(|dtc| dtc.code).collect::<Vec<_>>();
    assert_eq!(
        codes(client.read_dtcs(StatusMask::CONFIRMED).unwrap()),
        [first]
    );
    assert_eq!(
        codes(client.read_dtcs(StatusMask::all()).unwrap()),
        [first, second]
    );

    let list = |query| match client.query_dtcs(query).unwrap() {
        DtcReport::List { dtcs, .. } => dtcs,
        other => panic!("{other:?}"),
    };
    assert_eq!(list(DtcQuery::Snapshots)[0].record, Some(1));
    assert_eq!(list(DtcQuery::FaultCounters)[0].fault_counter, Some(5));
    assert_eq!(list(DtcQuery::Severity(first))[0].severity, Some(0x40));
    assert_eq!(list(DtcQuery::Supported).len(), 2);
    assert_eq!(codes(list(DtcQuery::Permanent)), [first]);
    assert_eq!(codes(list(DtcQuery::FirstFailed)), [first]);
    assert_eq!(codes(list(DtcQuery::LastConfirmed)), [first]);
    let wwh = DtcQuery::WwhObd {
        group: 0x33,
        status: StatusMask::all(),
        severity: 0x40,
    };
    assert_eq!(codes(list(wwh)), [first]);

    let count = client
        .query_dtcs(DtcQuery::CountByStatus(StatusMask::PENDING))
        .unwrap();
    assert!(
        matches!(count, DtcReport::Count { count: 1, .. }),
        "{count:?}"
    );
    let details = |query| match client.query_dtcs(query).unwrap() {
        DtcReport::Details { records, .. } => records,
        other => panic!("{other:?}"),
    };
    let records = details(DtcQuery::Snapshot {
        code: first,
        record: 0xFF,
    });
    let split = snapshots(&records, |id| Some(if id == 0x0100 { 2 } else { 1 })).unwrap();
    assert_eq!(split[0].values[1], (0x0100, vec![8, 9]));
    let records = details(DtcQuery::ExtendedData {
        code: first,
        record: 2,
    });
    assert_eq!(records, [2, 0xAB]);

    client.session(Session::EXTENDED).unwrap();
    client.control_dtc_setting(false).unwrap();
    server.lock().set_dtc(code(1), StatusMask::CONFIRMED);
    assert_eq!(server.lock().dtcs().len(), 2);
    client.control_dtc_setting(true).unwrap();
    client.clear_dtcs(second).unwrap();
    assert_refused(client.clear_dtcs(second), Nrc::OUT_OF_RANGE);
    client.clear_dtcs(DtcCode::ALL).unwrap();
    assert!(client.read_dtcs(StatusMask::all()).unwrap().is_empty());
}

#[test]
fn inputs_outputs_and_routines_are_controlled() {
    let running = Arc::new(Mutex::new(false));
    let server = Server::new()
        .with_data(0x9B00, DataItem::new([10]).writable())
        .with_routine(0x0201, {
            let running = Arc::clone(&running);
            move |control, data| {
                let mut running = running.lock().unwrap();
                match control {
                    RoutineControl::START => *running = true,
                    RoutineControl::STOP if !*running => return Err(Nrc::REQUEST_SEQUENCE_ERROR),
                    RoutineControl::STOP => *running = false,
                    _ => {}
                }
                Ok([&[u8::from(*running)], data].concat())
            }
        });
    let (client, _server) = start(server);
    client.session(Session::EXTENDED).unwrap();
    assert_eq!(
        client.control_io(0x9B00, IoControl::ADJUST, [60]).unwrap(),
        [60]
    );
    assert_eq!(client.read_data(0x9B00).unwrap(), [60]);
    assert_eq!(
        client
            .control_io(0x9B00, IoControl::RETURN_CONTROL, [])
            .unwrap(),
        [10]
    );

    assert_refused(client.stop_routine(0x0201), Nrc::REQUEST_SEQUENCE_ERROR);
    assert_eq!(client.start_routine(0x0201, [7]).unwrap(), [1, 7]);
    assert_eq!(client.routine_results(0x0201).unwrap(), [1]);
    assert_eq!(client.stop_routine(0x0201).unwrap(), [0]);
    assert_refused(client.start_routine(0x0202, []), Nrc::OUT_OF_RANGE);
}

#[test]
fn memory_is_transferred() {
    let start_data: Vec<u8> = (0..=255).cycle().take(3000).collect();
    let server = Server::new()
        .with_memory(0x1000, start_data.clone())
        .with_max_block_len(100);
    let (client, server) = start(server);
    let area = MemoryArea::new(0x1010, 16);
    assert_eq!(client.read_memory(area).unwrap(), start_data[16..32]);
    client.session(Session::EXTENDED).unwrap();
    client.write_memory(area, [9; 16]).unwrap();
    assert_eq!(server.lock().memory(0x1000).unwrap()[16..32], [9; 16]);
    assert_refused(client.upload(area, 0, |_| {}), Nrc::SERVICE_NOT_IN_SESSION);

    client.session(Session::PROGRAMMING).unwrap();
    let new: Vec<u8> = (0..=250).cycle().take(3000).collect();
    let all = MemoryArea::new(0x1000, 3000);
    let mut steps = Vec::new();
    client
        .download(all, 0, &new, |done| steps.push(done))
        .unwrap();
    assert_eq!((steps[0], steps.len(), steps.last()), (98, 31, Some(&3000)));
    assert_eq!(client.upload(all, 0, |_| {}).unwrap(), new);
    // More than 255 blocks, so that the counter starts again.
    let client = client.with_max_block_len(10);
    client.download(all, 0, &start_data, |_| {}).unwrap();
    assert_eq!(server.lock().memory(0x1000).unwrap(), start_data);
    assert_refused(
        client.read_memory(MemoryArea::new(0x1000, 3001)),
        Nrc::OUT_OF_RANGE,
    );
}

#[test]
fn files_are_transferred() {
    let data = vec![0xA5; 2500];
    let (client, server) = start(Server::new().with_file("/logs/a", [1, 2, 3]));
    client.session(Session::EXTENDED).unwrap();
    assert_eq!(client.read_file("/logs/a", |_| {}).unwrap(), [1, 2, 3]);
    client.write_file("/logs/b", &data, false, |_| {}).unwrap();
    assert_eq!(server.lock().file("/logs/b").unwrap(), data);
    assert_refused(
        client.write_file("/logs/b", &data, false, |_| {}),
        Nrc::OUT_OF_RANGE,
    );
    client.write_file("/logs/b", &[7], true, |_| {}).unwrap();
    assert_eq!(
        client.read_directory("/logs").unwrap(),
        b"/logs/a\n/logs/b\n"
    );
    client.delete_file("/logs/a").unwrap();
    assert_refused(client.read_file("/logs/a", |_| {}), Nrc::OUT_OF_RANGE);

    // Interrupted after one block, as the session changes.
    let file = FileUpload::new("/logs/c", data.len() as u64);
    client.request_file(FileRequest::Add(file)).unwrap();
    client.transfer_data(1, &data[..1000]).unwrap();
    client.session(Session::EXTENDED).unwrap();
    let mut first = None;
    client
        .resume_file("/logs/c", &data, |done| _ = first.get_or_insert(done))
        .unwrap();
    assert_eq!(first, Some(1024));
    assert_eq!(server.lock().file("/logs/c").unwrap(), data);
}

#[test]
fn defined_data_comes_periodically() {
    let server = Server::new()
        .with_data(0x0100, DataItem::new([1, 2, 3, 4]))
        .with_data(0x0101, DataItem::new([5]).authenticated())
        .with_memory(0x10, [0xAA, 0xBB]);
    let (client, _server) = start(server);
    client.session(Session::EXTENDED).unwrap();
    let part = |id, position, size| DataPart { id, position, size };
    client.define_data(0xF201, [part(0x0100, 2, 2)]).unwrap();
    client
        .define_memory(0xF201, [MemoryArea::new(0x11, 1)])
        .unwrap();
    assert_eq!(client.read_data(0xF201).unwrap(), [2, 3, 0xBB]);
    assert_refused(
        client.define_data(0xF202, [part(0x0100, 4, 2)]),
        Nrc::OUT_OF_RANGE,
    );
    assert_refused(
        client.define_data(0x0100, [part(0x0100, 1, 1)]),
        Nrc::OUT_OF_RANGE,
    );
    let hidden = client.define_data(0xF202, [part(0x0101, 1, 1)]);
    assert_refused(hidden, Nrc::AUTHENTICATION_REQUIRED);

    client.read_periodic(PeriodicRate::FAST, [1]).unwrap();
    for _ in 0..3 {
        let message = client.listen(ms(1000)).unwrap().unwrap();
        let Response::PeriodicData { id: 1, data } = message else {
            panic!("{message:?}");
        };
        assert_eq!(data, [2, 3, 0xBB]);
    }
    // Requests in between have their own answers.
    assert_eq!(client.read_data(0x0100).unwrap(), [1, 2, 3, 4]);
    client.stop_periodic([]).unwrap();
    while client.listen(ms(150)).unwrap().is_some() {}
    client.clear_definition(None).unwrap();
    assert_refused(client.read_data(0xF201), Nrc::OUT_OF_RANGE);
}

#[test]
fn events_send_answers() {
    let (client, server) = start(Server::new().with_data(0x0100, DataItem::new([1])));
    let set_up = |event, response: &[u8]| {
        client.control_events(EventRequest::new(event).with_response(response))
    };
    assert_refused(
        client.control_events(EventRequest::new(Event::Start)),
        Nrc::REQUEST_SEQUENCE_ERROR,
    );
    // An event must not do more than read.
    let write = set_up(Event::OnChange(0x0100), &[0x2E, 1, 0, 5]);
    assert_refused(write, Nrc::OUT_OF_RANGE);
    set_up(Event::OnChange(0x0100), &[0x22, 1, 0]).unwrap();
    set_up(Event::OnDtcStatus(StatusMask::CONFIRMED), &[0x19, 2, 8]).unwrap();
    let report = client
        .control_events(EventRequest::new(Event::Report))
        .unwrap();
    assert_eq!((report.count, report.window), (2, None));
    server.lock().set_data(0x0100, [2]);
    assert!(client.listen(ms(50)).unwrap().is_none());

    client
        .control_events(EventRequest::new(Event::Start))
        .unwrap();
    server.lock().set_data(0x0100, [3]);
    server.lock().set_dtc(code(0x12), StatusMask::CONFIRMED);
    let Some(Response::ReadData(data)) = client.listen(ms(1000)).unwrap() else {
        panic!("the data changed");
    };
    assert_eq!(data.single(0x0100).unwrap(), [3]);
    let message = client.listen(ms(1000)).unwrap();
    assert!(
        matches!(message, Some(Response::ReadDtcs(_))),
        "{message:?}"
    );
    client
        .control_events(EventRequest::new(Event::Stop))
        .unwrap();
    server.lock().set_data(0x0100, [4]);
    assert!(client.listen(ms(50)).unwrap().is_none());
}

#[test]
fn clients_authenticate() {
    let server = Server::new()
        .with_data(0x0100, DataItem::new([1]).authenticated())
        .with_authentication(|certificate, challenge, proof| {
            proof == [certificate, challenge].concat()
        });
    let (client, _server) = start(server);
    assert_refused(client.read_data(0x0100), Nrc::AUTHENTICATION_REQUIRED);
    let refused = client.authenticate(*b"me", |_| Ok(vec![0]));
    assert_refused(refused, Nrc::OWNERSHIP_VERIFICATION_FAILED);
    let sign = |challenge: &[u8]| Ok([b"me", challenge].concat());
    assert_eq!(client.authenticate(*b"me", sign).unwrap().result, 0x12);
    assert_eq!(client.read_data(0x0100).unwrap(), [1]);
    client
        .authentication(AuthenticationRequest::Deauthenticate)
        .unwrap();
    assert_refused(client.read_data(0x0100), Nrc::AUTHENTICATION_REQUIRED);

    let algorithm = [1; 16];
    let request = AuthenticationRequest::RequestChallenge {
        configuration: 0,
        algorithm,
    };
    let proof = Proof {
        algorithm,
        proof: client.authentication(request).unwrap().challenge,
        challenge: vec![],
        additional: vec![],
    };
    client
        .authentication(AuthenticationRequest::AnswerChallenge(proof))
        .unwrap();
    assert_eq!(client.read_data(0x0100).unwrap(), [1]);
}

/// Signs with a sum and a counter, which protects from nothing.
struct Sum {
    flags: Protection,
    sent: u16,
    received: u16,
}

impl Protect for Sum {
    fn protect(&mut self, message: &[u8]) -> Result<SecuredMessage> {
        self.sent += 1;
        let sum = message
            .iter()
            .fold(self.sent, |sum, b| sum.wrapping_add((*b).into()));
        Ok(SecuredMessage {
            protection: self.flags | Protection::SIGNED,
            algorithm: 1,
            counter: self.sent,
            message: message.to_vec(),
            signature: sum.to_be_bytes().to_vec(),
        })
    }

    fn unprotect(&mut self, message: &SecuredMessage) -> Result<Vec<u8>> {
        let sum = |sum: u16, b: &u8| sum.wrapping_add((*b).into());
        let sum = message.message.iter().fold(message.counter, sum);
        if message.counter <= self.received || message.signature != sum.to_be_bytes() {
            return Err(UdsError::Invalid("the signature is wrong".into()));
        }
        self.received = message.counter;
        Ok(message.message.clone())
    }
}

#[test]
fn protected_requests_reach_protected_data() {
    let sum = |flags| Sum {
        flags,
        sent: 0,
        received: 0,
    };
    let server = Server::new()
        .with_data(0x0100, DataItem::new([1]).secured())
        .with_protection(sum(Protection::empty()));
    let (transport, ecu) = transports("secured");
    let _server = server.start(ecu).unwrap();
    let client = Client::new(Secured::new(transport, sum(Protection::REQUEST)));
    assert_eq!(client.read_data(0x0100).unwrap(), [1]);
    assert_refused(client.read_data(0x0200), Nrc::OUT_OF_RANGE);

    let (client, _server) = start(
        Server::new()
            .with_data(0x0100, DataItem::new([1]).secured())
            .with_protection(sum(Protection::empty())),
    );
    assert_refused(client.read_data(0x0100), Nrc::SECURE_DATA_REQUIRED);
    let mut message = sum(Protection::REQUEST).protect(&[0x22, 1, 0]).unwrap();
    message.signature[0] ^= 1;
    let forged = client.request(&Request::Secured(message));
    assert_refused(forged, Nrc::SECURE_DATA_VERIFICATION_FAILED);
}

#[test]
fn bitrates_are_verified_before_they_change() {
    use canbus_uds::LinkControl;
    let (client, _server) = start(Server::new());
    client.session(Session::EXTENDED).unwrap();
    let change = Request::LinkControl(LinkControl::Transition);
    let early = client.request_without_response(&change);
    assert_refused(early, Nrc::REQUEST_SEQUENCE_ERROR);
    client.verify_bitrate(500_000).unwrap();
    client.request_without_response(&change).unwrap();
}

#[test]
fn slow_and_busy_control_units_are_waited_for() {
    let busy = Mutex::new(3);
    let server = Server::new()
        .with_data(0x0100, DataItem::new([1]))
        .with_delay(Service::READ_DATA, ms(1500))
        .with_handler(move |request| {
            let mut busy = busy.lock().unwrap();
            if !matches!(request, Request::TesterPresent) || *busy == 0 {
                return None;
            }
            *busy -= 1;
            Some(Err(Nrc::BUSY))
        });
    let (client, _server) = start(server);
    let start = Instant::now();
    // Longer than P2.
    assert_eq!(client.read_data(0x0100).unwrap(), [1]);
    assert!(start.elapsed() >= ms(1500));
    client.tester_present().unwrap();
    let client = client.with_timing(Timing::default().with_p2_extended(ms(100)));
    assert!(matches!(client.read_data(0x0100), Err(UdsError::Timeout)));
    // The late answer is not taken for one to another request, but isn't lost.
    std::thread::sleep(ms(1600));
    client.tester_present().unwrap();
    let late = client.listen(ms(0)).unwrap();
    assert!(matches!(late, Some(Response::ReadData(_))), "{late:?}");
}

/// Loses a frame of a client.
struct Lossy {
    bus: Box<dyn Bus>,
    /// Which received frame is lost, counted down.
    lose: Arc<AtomicU32>,
}

impl Bus for Lossy {
    fn info(&self) -> &BusInfo {
        self.bus.info()
    }

    fn send(&self, frame: &Frame, timeout: Option<Duration>) -> canbus::Result<()> {
        self.bus.send(frame, timeout)
    }

    fn recv(&self, timeout: Option<Duration>) -> canbus::Result<Option<Message>> {
        let message = self.bus.recv(timeout)?;
        if message.is_some() {
            let left = self.lose.load(Ordering::Relaxed);
            self.lose.store(left.saturating_sub(1), Ordering::Relaxed);
            if left == 1 {
                return Ok(None);
            }
        }
        Ok(message)
    }

    fn set_filters(&self, filters: &[Filter]) -> canbus::Result<()> {
        self.bus.set_filters(filters)
    }
}

fn lossy(name: &str, server: Server) -> (Client<IsoTp<Lossy>>, RunningServer, Arc<AtomicU32>) {
    let open = || canbus::open(BusConfig::virtual_(name)).unwrap();
    let (tx, rx) = (id::standard(0x7E0).unwrap(), id::standard(0x7E8).unwrap());
    let lose = Arc::new(AtomicU32::new(0));
    let bus = Lossy {
        bus: open(),
        lose: Arc::clone(&lose),
    };
    let client = IsoTp::new(bus, Address::normal(tx, rx), Config::default()).unwrap();
    let ecu = IsoTp::new(open(), Address::normal(rx, tx), Config::default()).unwrap();
    let timing = Timing::default().with_p2(ms(200));
    let client = Client::new(client).with_timing(timing);
    (client, server.start(ecu).unwrap(), lose)
}

#[test]
fn a_lost_frame_fails_one_request() {
    let server = Server::new().with_data(0xF190, DataItem::new(VIN));
    let (client, _server, lose) = lossy("uds-lossy", server);
    for frame in 1..=3 {
        lose.store(frame, Ordering::Relaxed);
        let result = client.read_data(0xF190);
        assert!(
            matches!(result, Err(UdsError::Timeout | UdsError::Transport(_))),
            "frame {frame}: {result:?}"
        );
        // The control unit may still wait for permission to go on.
        std::thread::sleep(ms(1100));
        assert_eq!(client.read_data(0xF190).unwrap(), VIN);
    }
}

fn program(address: u64, size: usize) -> Image {
    Image::new([(address, vec![0x42; size])]).unwrap()
}

#[test]
fn control_units_are_flashed() {
    let checked = Arc::new(AtomicU32::new(0));
    let server = with_key(Server::new())
        .with_memory(0x1000, vec![0; 0x1000])
        .with_routine(0xFF01, {
            let checked = Arc::clone(&checked);
            move |_, _| {
                checked.fetch_add(1, Ordering::Relaxed);
                Ok(vec![0])
            }
        });
    let (client, server) = start(server);
    let image = Image::new([(0x1000, vec![1; 1500]), (0x1800, vec![2; 10])]).unwrap();
    let mut steps = Vec::new();
    let mut flash = Flash::new().with_security(1, key).with_check(0xFF01);
    let report = |p: canbus_uds::FlashProgress| steps.push((p.step, p.done, p.total));
    assert_eq!(flash.run(&client, &image, report).unwrap(), [0]);
    let kinds: Vec<_> = steps.iter().map(|(step, ..)| *step).collect();
    assert_eq!(
        kinds[..3],
        [
            FlashStep::Session,
            FlashStep::Unlock,
            FlashStep::Erase(0x1000)
        ]
    );
    assert_eq!(
        kinds[kinds.len() - 2..],
        [FlashStep::Check, FlashStep::Reset]
    );
    assert_eq!(steps.last().unwrap().1, 1510);
    assert_eq!(checked.load(Ordering::Relaxed), 1);
    {
        let server = server.lock();
        let memory = server.memory(0x1000).unwrap();
        assert_eq!(memory[..1500], [1; 1500]);
        // Only what the image covers was erased.
        assert_eq!((memory[1500], memory[0x800], memory[0x80A]), (0, 2, 0));
        assert_eq!(server.session(), Session::DEFAULT);
    }
    // Again, from the start.
    flash.run(&client, &image, |_| {}).unwrap();
}

#[test]
fn a_failed_flash_stops_there() {
    let (client, server) = start(Server::new().with_memory(0x1000, vec![0; 0x100]));
    let mut flash = Flash::new();
    assert!(matches!(
        flash.run(&client, &Image::default(), |_| {}),
        Err(UdsError::Invalid(_))
    ));
    // An address that doesn't fit is found before anything happens.
    let mut short = Flash::new().with_lengths(1, 1);
    let result = short.run(&client, &program(0x1000, 4), |_| {
        panic!("nothing may happen")
    });
    assert!(matches!(result, Err(UdsError::Invalid(_))), "{result:?}");
    let mut last = None;
    let result = flash.run(&client, &program(0x2000, 4), |p| last = Some(p.step));
    assert_refused(result, Nrc::OUT_OF_RANGE);
    assert_eq!(last, Some(FlashStep::Erase(0x2000)));
    assert_eq!(server.lock().session(), Session::PROGRAMMING);
}

#[test]
fn blocks_are_only_repeated_if_asked_for() {
    // The answers are single frames, so the 6th is that to the second block.
    let server = || {
        Server::new()
            .with_memory(0, vec![0; 100])
            .with_max_block_len(12)
    };
    let image = program(0, 40);
    let (client, _server, lose) = lossy("uds-no-retry", server());
    lose.store(8, Ordering::Relaxed);
    let result = Flash::new().run(&client, &image, |_| {});
    assert!(
        matches!(result, Err(UdsError::Timeout | UdsError::Transport(_))),
        "{result:?}"
    );

    let (client, running, lose) = lossy("uds-retry", server());
    let count = AtomicU32::new(0);
    // Not the flow control in the middle of a block, but the answer to it.
    let mut flash = Flash::new().with_transfer_retries(1);
    let result = flash.run(&client, &image, |p| {
        if p.done == 10 && count.fetch_add(1, Ordering::Relaxed) == 0 {
            lose.store(2, Ordering::Relaxed);
        }
    });
    result.unwrap();
    assert_eq!(lose.load(Ordering::Relaxed), 0);
    assert_eq!(
        running.lock().memory(0).unwrap()[..41],
        [&[0x42; 40][..], &[0]].concat()
    );
}

#[test]
fn several_threads_share_a_client() {
    let mut server = Server::new();
    for id in 0..8 {
        server = server.with_data(id, DataItem::new([u8::try_from(id).unwrap(); 20]));
    }
    let (client, _server) = start(server);
    std::thread::scope(|scope| {
        for id in 0..8_u16 {
            let client = &client;
            scope.spawn(move || {
                for _ in 0..20 {
                    assert_eq!(client.read_data(id).unwrap()[..], [id.to_be_bytes()[1]; 20]);
                }
            });
        }
    });
}
