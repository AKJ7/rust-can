//! KWP2000, TP 2.0, KW1281 and GMLAN against simulated modules on the virtual bus, and against
//! `CANExplorer` in both directions, if `CANEXPLORER_SOURCE` is its folder, with a `.venv`.

use std::io::{BufRead as _, BufReader, Write as _};
use std::path::PathBuf;
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex, mpsc};
use std::thread;
use std::time::{Duration, Instant};

use canbus::{Bus, BusConfig, DataFrame, ErrorKind, FdConfig, FdFrame, Frame, id};
use canbus_isotp::{Address, Config, IsoTp};
use canbus_uds::gmlan::{Gmlan, GmlanAddress, GmlanStatus, ProgrammedState};
use canbus_uds::kw1281::{Kw1281Client, Title};
use canbus_uds::kwp::{self, DtcGroup, KLine, KwpClient};
use canbus_uds::tp20::{self, Channel, Event, Tp20, Tp20Error};
use canbus_uds::{Timing, Transport, UdsError};
use proptest::prelude::*;

const fn ms(ms: u64) -> Duration {
    Duration::from_millis(ms)
}

/// Opens the same virtual bus several times.
struct Wire(String);

impl Wire {
    fn new() -> Self {
        static NEXT: AtomicU32 = AtomicU32::new(0);
        Self(format!(
            "before-uds-{}",
            NEXT.fetch_add(1, Ordering::Relaxed)
        ))
    }

    fn open(&self) -> Box<dyn Bus> {
        canbus::open(BusConfig::virtual_(&*self.0)).unwrap()
    }

    fn open_fd(&self) -> Box<dyn Bus> {
        canbus::open(BusConfig::virtual_(&*self.0).with_fd(FdConfig::default())).unwrap()
    }
}

fn frame(id: u16, data: &[u8]) -> Frame {
    DataFrame::new(id::standard(id).unwrap(), data)
        .unwrap()
        .into()
}

/// What was sent on an identifier so far.
fn sent(bus: &dyn Bus, id: u32) -> Vec<Vec<u8>> {
    let mut all = Vec::new();
    while let Some(msg) = bus.recv(Some(ms(50))).unwrap() {
        if msg.frame.id().map(|id| canbus::IdExt::as_raw(&id)) == Some(id) {
            all.push(msg.frame.data().to_vec());
        }
    }
    all
}

/// Answers requests until the transport is closed or 5 s nothing comes.
fn serve(mut transport: impl Transport + Send + 'static) -> Arc<Mutex<Vec<Vec<u8>>>> {
    let requests = Arc::new(Mutex::new(Vec::new()));
    let log = Arc::clone(&requests);
    thread::spawn(move || {
        while let Ok(Some(request)) = transport.recv(Some(ms(20_000))) {
            log.lock().unwrap().push(request.clone());
            for answer in kwp_module(&request) {
                if transport.send(&answer).is_err() {
                    return;
                }
            }
        }
    });
    requests
}

/// A control unit with KWP2000.
fn kwp_module(request: &[u8]) -> Vec<Vec<u8>> {
    let one = |answer: &[u8]| vec![answer.to_vec()];
    match *request {
        [0x10, session] => one(&[0x50, session]),
        [0x11 | 0x20, ..] => one(&[request[0] + 0x40]),
        [0x3E] => one(&[0x7E]),
        [0x1A, 0x9B] => one(b"\x5A\x9B1J0906032"),
        [0x21, 1] => vec![
            vec![0x7F, 0x21, 0x78],
            vec![0x61, 1, 1, 200, 21, 5, 10, 180, 0x25, 0, 0, 8, 4, 90],
        ],
        [0x22, a, b] => one(&[0x62, a, b, 7]),
        [0x3B, id, ..] => one(&[0x7B, id]),
        [0x23, _, _, _, len] => one(&[&[0x63][..], &vec![0xAB; len.into()]].concat()),
        [0x18, 2, 0xFF, 0] => one(&[0x58, 2, 0x04, 0x20, 0x60, 0x46, 0x57, 0x23]),
        [0x14, a, b] => one(&[0x54, a, b]),
        [0x27, 1] => one(&[0x67, 1, 0x12, 0x34]),
        [0x27, 2, 0x34, 0x12] => one(&[0x67, 2, 0x34]),
        [0x27, 2, ..] => one(&[0x7F, 0x27, 0x35]),
        [0x31, id, ..] => one(&[0x71, id, 9]),
        [0x33, _] => one(&[0x7F, 0x33, 0x23]),
        [0x34, ..] => one(&[0x74, 0x40]),
        [0x36, ..] => one(&[0x76]),
        [0x37] => one(&[0x77]),
        [0x28, 2] => Vec::new(),
        _ => one(&[0x7F, request[0], 0x11]),
    }
}

fn use_all_of_kwp<T: Transport>(client: &KwpClient<T>) {
    client.start_session(0x89).unwrap();
    assert_eq!(client.read_identification(0x9B).unwrap(), b"1J0906032");
    let values = client.measured_values(1).unwrap();
    let values: Vec<_> = values.iter().map(ToString::to_string).collect();
    assert_eq!(values, ["840 /min", "80 °C", "formula 37: 0 0", "36"]);
    assert_eq!(client.read_common(0x0102).unwrap(), [7]);
    client.write_local(5, &[1, 2, 3]).unwrap();
    assert_eq!(client.read_memory(0x01_0203, 40).unwrap(), [0xAB; 40]);

    let dtcs = client.dtcs(DtcGroup::All).unwrap();
    let text: Vec<_> = dtcs.iter().map(|d| d.sae().to_string()).collect();
    assert_eq!(text, ["P0420", "C0657"]);
    client.clear_dtcs(DtcGroup::All).unwrap();

    let refused = client
        .security_access(1, |seed| Ok(seed.to_vec()))
        .unwrap_err();
    assert!(matches!(
        refused,
        UdsError::Kwp {
            service: kwp::Service::SECURITY_ACCESS,
            code: kwp::Nrc::INVALID_KEY
        }
    ));
    let reversed = |seed: &[u8]| Ok(seed.iter().rev().copied().collect());
    client.security_access(1, reversed).unwrap();
    assert_eq!(client.start_routine(3, &[1]).unwrap(), [9]);
    let running = client.routine_results(3).unwrap_err();
    assert_eq!(
        running.to_string(),
        "RequestRoutineResultsByLocalIdentifier was refused: routineNotComplete-serviceInProgress"
    );
    assert_eq!(client.request_download(0x8000, 0, 3).unwrap(), Some(0x40));
    client.transfer_data(&[1, 2, 3]).unwrap();
    client.transfer_exit(&[]).unwrap();
    assert_eq!(client.request_raw(&[0x28, 2]).unwrap(), None);
    client.stop_session().unwrap();
    for (address, len) in [(0x0100_0000, 1), (0, 0x0100_0000)] {
        let invalid = client.request_download(address, 0, len);
        assert!(matches!(invalid, Err(UdsError::Invalid(_))));
    }
}

fn fast() -> Timing {
    Timing::default().with_p2(ms(500)).with_refusal(ms(20))
}

#[test]
fn kwp_over_isotp() {
    let wire = Wire::new();
    let (tx, rx) = (id::standard(0x7E0).unwrap(), id::standard(0x7E8).unwrap());
    let isotp =
        |tx, rx| IsoTp::new(wire.open(), Address::normal(tx, rx), Config::default()).unwrap();
    serve(isotp(rx, tx));
    use_all_of_kwp(&KwpClient::new(isotp(tx, rx)).with_timing(fast()));
}

#[test]
fn kwp_over_tp20() {
    let wire = Wire::new();
    let config = tp20::Config::default().with_times(ms(100), Duration::ZERO);
    serve(Tp20::module(wire.open(), 1, 0x740, config.clone().with_block_size(3)).unwrap());
    let tester = Tp20::connect_with(wire.open(), 1, config).unwrap();
    use_all_of_kwp(&KwpClient::new(tester).with_timing(fast()));
}

/// A K-Line as rust-can's interfaces present it.
struct KLineModule(Box<dyn Bus>);

impl Transport for KLineModule {
    fn send(&mut self, message: &[u8]) -> canbus_uds::Result<()> {
        let id = 0x0080_F111 | (u32::try_from(message.len()).unwrap() << 16);
        let id = id::extended(id).unwrap();
        let frame = if message.len() > 8 {
            FdFrame::new(id, message).unwrap().into()
        } else {
            DataFrame::new(id, message).unwrap().into()
        };
        Ok(self.0.send(&frame, None)?)
    }

    fn recv(&mut self, timeout: Option<Duration>) -> canbus_uds::Result<Option<Vec<u8>>> {
        let Some(msg) = self.0.recv(timeout)? else {
            return Ok(None);
        };
        let id = canbus::IdExt::as_raw(&msg.frame.id().unwrap());
        assert_eq!(id & 0xFFC0_FFFF, 0x0080_11F1);
        let len = usize::try_from(id >> 16 & 0x3F).unwrap();
        Ok(Some(msg.frame.data()[..len].to_vec()))
    }
}

#[test]
fn kwp_over_kline() {
    let wire = Wire::new();
    serve(KLineModule(wire.open_fd()));
    let kline = KLine::new(wire.open_fd(), 0x11).unwrap();
    let client = KwpClient::new(kline).with_timing(fast());
    use_all_of_kwp(&client);
    let long = client.request(kwp::Service::TRANSFER_DATA, &[0; 63]);
    assert!(matches!(long, Err(UdsError::Invalid(_))));
}

/// The exchange that the description of TP 2.0 has as its example: <https://jazdw.net/tp20>.
#[test]
fn tp20_follows_the_example() {
    let config = tp20::Config::default().with_keep_alive(Duration::ZERO);
    let mut channel = Channel::open(1, config).unwrap();
    let mut now = Duration::ZERO;
    let mut step = |channel: &mut Channel, received: Option<(u16, &[u8])>| {
        now += ms(20);
        if let Some((id, data)) = received {
            channel.on_frame(&frame(id, data), now);
        }
        channel.on_timeout(now);
        let mut frames = Vec::new();
        while let Some(frame) = channel.poll_transmit(now) {
            frames.push((
                canbus::IdExt::as_raw(&frame.id().unwrap()),
                frame.data().to_vec(),
            ));
        }
        frames
    };
    let setup = step(&mut channel, None);
    assert_eq!(setup, [(0x200, vec![0x01, 0xC0, 0, 0x10, 0, 3, 1])]);
    let answer = [0x00, 0xD0, 0x00, 0x03, 0x40, 0x07, 0x01];
    let parameters = step(&mut channel, Some((0x201, &answer)));
    let expected = vec![0xA0, 0x0F, 0x8A, 0xFF, 0x32, 0xFF];
    assert_eq!(parameters, [(0x740, expected)]);
    let answer = [0xA1, 0x0F, 0x8A, 0xFF, 0x4A, 0xFF];
    assert!(step(&mut channel, Some((0x300, &answer))).is_empty());
    assert_eq!(channel.poll_event(), Some(Event::Open));

    channel.send(&[0x10, 0x89]).unwrap();
    assert_eq!(channel.send(&[1]), Err(Tp20Error::Busy));
    let request = step(&mut channel, None);
    assert_eq!(request, [(0x740, vec![0x10, 0, 2, 0x10, 0x89])]);
    assert!(step(&mut channel, Some((0x300, &[0xB1]))).is_empty());
    assert_eq!(channel.poll_event(), Some(Event::Sent));
    let confirmed = step(&mut channel, Some((0x300, &[0x10, 0, 2, 0x50, 0x89])));
    assert_eq!(confirmed, [(0x740, vec![0xB1])]);
    assert_eq!(
        channel.poll_event(),
        Some(Event::Received(vec![0x50, 0x89]))
    );

    // The same packet again: only the confirmation was lost.
    let again = step(&mut channel, Some((0x300, &[0x10, 0, 2, 0x50, 0x89])));
    assert_eq!((again, channel.poll_event()), (confirmed, None));
    // A late confirmation, then "not ready", then the right one.
    channel.send(&[0x21, 1]).unwrap();
    assert_eq!(step(&mut channel, None)[0].1[0], 0x11);
    for (data, event) in [(0xB1, None), (0x92, None), (0xB2, Some(Event::Sent))] {
        step(&mut channel, Some((0x300, &[data])));
        assert_eq!(channel.poll_event(), event, "{data:X}");
    }
    let tested = step(&mut channel, Some((0x300, &[0xA3])));
    assert_eq!(tested[0].1[0], 0xA1);
    // A packet is missing.
    step(&mut channel, Some((0x300, &[0x21, 0, 9, 1, 2, 3, 4, 5])));
    step(&mut channel, Some((0x300, &[0x13, 6, 7, 8, 9])));
    let lost = Event::ReceiveFailed(Tp20Error::PacketLost);
    assert_eq!(channel.poll_event(), Some(lost));
    assert_eq!(channel.poll_event(), None);
    channel.close();
    assert_eq!(step(&mut channel, None), [(0x740, vec![0xA8])]);
    assert_eq!(channel.poll_event(), Some(Event::Closed(None)));
}

fn tp20_error(result: canbus_uds::Result<impl std::fmt::Debug>) -> Tp20Error {
    let UdsError::Transport(e) = result.unwrap_err() else {
        panic!("not an error of the transport");
    };
    let source = std::error::Error::source(&e).unwrap();
    *source.downcast_ref::<Tp20Error>().unwrap()
}

#[test]
fn tp20_channels_fail() {
    let wire = Wire::new();
    let config = tp20::Config::default().with_timeout(ms(100));
    let nobody = Tp20::connect_with(wire.open(), 1, config.clone());
    assert_eq!(tp20_error(nobody), Tp20Error::NoAnswer(1));

    let module = wire.open();
    let refuse = thread::spawn(move || {
        module.recv(Some(ms(2000))).unwrap().unwrap();
        let refusal = [0, 0xD6, 0, 0x10, 0, 0x10, 1];
        module.send(&frame(0x201, &refusal), None).unwrap();
    });
    let refused = Tp20::connect_with(wire.open(), 1, config.clone());
    assert_eq!(tp20_error(refused), Tp20Error::Refused(0xD6));
    refuse.join().unwrap();

    let module = Tp20::module(wire.open(), 1, 0x740, config.clone()).unwrap();
    let mut tester = Tp20::connect_with(wire.open(), 1, config.clone()).unwrap();
    assert!(tester.is_open());
    assert_eq!(tp20_error(tester.send(&[])), Tp20Error::Length(0));
    drop(module);
    assert_eq!(
        tp20_error(tester.recv(Some(ms(2000)))),
        Tp20Error::Disconnected
    );
    assert_eq!(tp20_error(tester.send(&[1])), Tp20Error::Disconnected);

    let invalid = Channel::open(1, config.with_block_size(0));
    assert_eq!(invalid.unwrap_err(), Tp20Error::Config);
}

#[test]
fn tp20_channels_are_kept_open() {
    let wire = Wire::new();
    let watcher = wire.open();
    let config = tp20::Config::default().with_keep_alive(ms(50));
    let quiet = config.clone().with_keep_alive(Duration::ZERO);
    let module = Tp20::module(wire.open(), 1, 0x740, quiet).unwrap();
    let tester = Tp20::connect_with(wire.open(), 1, config).unwrap();
    thread::sleep(ms(400));
    assert!(tester.is_open() && module.is_open());
    drop(tester);
    let frames = sent(&*watcher, 0x740);
    assert!(frames.iter().filter(|f| f[..] == [0xA3]).count() >= 3);
    assert_eq!(frames.last().unwrap(), &[0xA8]);
}

#[test]
fn tp20_notices_that_the_module_is_gone() {
    let mut channel = Channel::open(1, tp20::Config::default()).unwrap();
    channel.poll_transmit(ms(0));
    channel.on_frame(&frame(0x201, &[0, 0xD0, 0, 3, 0x40, 7, 1]), ms(1));
    channel.poll_transmit(ms(1));
    channel.on_frame(&frame(0x300, &[0xA1, 15, 0x8A, 0xFF, 0x32, 0xFF]), ms(2));
    assert_eq!(channel.poll_event(), Some(Event::Open));
    let mut tests = 0;
    while let Some(next) = channel.next_wakeup() {
        assert!(next < ms(10_000));
        channel.on_timeout(next);
        tests += u32::from(channel.poll_transmit(next).is_some());
    }
    assert_eq!(tests, 3);
    let lost = Event::Closed(Some(Tp20Error::Lost));
    assert_eq!(channel.poll_event(), Some(lost));
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]

    /// Two channels exchange messages, whatever their block sizes.
    #[test]
    fn tp20_messages_arrive(
        messages in prop::collection::vec(prop::collection::vec(any::<u8>(), 1..400), 1..4),
        sizes in (1..=15_u8, 1..=15_u8),
    ) {
        let config = |size| tp20::Config::default().with_block_size(size);
        let mut tester = Channel::open(1, config(sizes.0)).unwrap();
        let mut module = Channel::module(1, 0x740, config(sizes.1)).unwrap();
        let mut now = Duration::ZERO;
        let mut left = messages.iter();
        let mut received = Vec::new();
        while received.len() < messages.len() {
            now += ms(1);
            prop_assert!(now < ms(60_000));
            while let Some(frame) = tester.poll_transmit(now) {
                module.on_frame(&frame, now);
            }
            while let Some(frame) = module.poll_transmit(now) {
                tester.on_frame(&frame, now);
            }
            tester.on_timeout(now);
            module.on_timeout(now);
            while let Some(event) = tester.poll_event() {
                match event {
                    Event::Open | Event::Sent => {
                        if let Some(message) = left.next() {
                            tester.send(message).unwrap();
                        }
                    }
                    other => prop_assert!(false, "{other:?}"),
                }
            }
            while let Some(event) = module.poll_event() {
                match event {
                    Event::Open => {}
                    Event::Received(message) => received.push(message),
                    other => prop_assert!(false, "{other:?}"),
                }
            }
        }
        prop_assert_eq!(received, messages);
    }

    /// Whatever arrives, there is no panic, and little is kept.
    #[test]
    fn tp20_survives_anything(
        frames in prop::collection::vec(
            (prop::sample::select(vec![0x200_u16, 0x201, 0x300, 0x740]),
             prop::collection::vec(any::<u8>(), 0..=8)),
            0..200,
        ),
        module: bool,
    ) {
        let config = tp20::Config::default();
        let mut channel = if module {
            Channel::module(1, 0x740, config).unwrap()
        } else {
            Channel::open(1, config).unwrap()
        };
        if module {
            channel.on_frame(&frame(0x200, &[1, 0xC0, 0, 0x10, 0, 3, 1]), ms(0));
        }
        for (index, (id, data)) in (1..).zip(&frames) {
            channel.on_frame(&frame(*id, data), ms(index));
            channel.on_timeout(ms(index));
            // Not always, so that some frames wait.
            if index % 3 == 0 {
                while channel.poll_transmit(ms(index)).is_some() {}
            }
            let _ = channel.send(data);
            channel.next_wakeup();
        }
    }
}

/// A KW1281 module, as `kline_raw` presents it.
fn kw1281_module(bus: Box<dyn Bus>) {
    let post = move |bus: &dyn Bus, flag: u32, title: u8, data: &[u8]| {
        let id = id::extended(0x1281_0017 | flag).unwrap();
        let data = [&[title], data].concat();
        let frame: Frame = if data.len() > 8 {
            FdFrame::new(id, &data).unwrap().into()
        } else {
            DataFrame::new(id, &data).unwrap().into()
        };
        bus.send(&frame, None).unwrap();
    };
    thread::spawn(move || {
        let mut awake = false;
        while let Some(msg) = bus.recv(Some(ms(20_000))).unwrap() {
            let (title, data) = msg.frame.data().split_first().unwrap();
            if !std::mem::replace(&mut awake, true) {
                post(&*bus, 0x100, 0xF6, b"\xB1J0920905L  ");
                post(&*bus, 0x100, 0x09, &[]);
            }
            let answers: &[(u8, &[u8])] = match (*title, data) {
                (0x00, _) => &[
                    (0xF6, b"1J0920905L  "),
                    (0xF6, b"KOMBI"),
                    (0xF6, &[0, 0x03, 0x21, 0x86, 0x9F]),
                ],
                (0x07, _) => &[
                    (
                        0xFC,
                        &[0x01, 0xF4, 0x23, 0x02, 0x80, 0xA3, 0x46, 0x57, 0x01],
                    ),
                    (0xFC, &[0x46, 0x58, 0x01]),
                ],
                (0x05, _) | (0x29, [2]) | (0x2B, [0x30, 0x39, 0x01, 0x86, 0x9F]) => &[],
                (0x29, [1]) => &[(0xE7, &[1, 200, 21, 5, 10, 180, 7, 100, 50])],
                (0x21, [4]) => &[(0xE6, &[4, 0x01, 0x02, 9])],
                (0x22, [4, 0, 9]) | (0x2A, [4, 0, 9, 0, 0, 7]) => &[(0xE6, &[4, 0, 9])],
                (0x22, _) => &[(0xE6, &[5, 0, 9])],
                (0x06, _) => {
                    awake = false;
                    continue;
                }
                _ => &[(0x0A, &[])],
            };
            for (title, data) in answers {
                post(&*bus, 0, *title, data);
            }
            if answers.first().is_none_or(|(title, _)| *title != 0x0A) {
                post(&*bus, 0, 0x09, &[]);
            }
        }
    });
}

#[test]
fn kw1281() {
    let wire = Wire::new();
    kw1281_module(wire.open_fd());
    let client = Kw1281Client::new(wire.open_fd(), 0x17).unwrap();
    let mut client = client.with_timeout(ms(1000));
    let ident = client.identification().unwrap();
    assert_eq!(ident.texts, ["1J0920905L", "KOMBI"]);
    assert_eq!((ident.coding, ident.workshop), (Some(400), Some(99999)));

    let faults = client.faults().unwrap();
    let codes: Vec<_> = faults.iter().map(|f| f.code).collect();
    assert_eq!(codes, [500, 640, 18007, 18008]);
    client.clear_faults().unwrap();

    let values = client.measured_values(1).unwrap();
    let values: Vec<_> = values.iter().map(ToString::to_string).collect();
    assert_eq!(values, ["840 /min", "80 °C", "50 km/h"]);
    assert!(client.measured_values(2).unwrap().is_empty());

    client.login(12345, 99999).unwrap();
    let refused = client.login(1, 0).unwrap_err();
    assert!(matches!(refused, UdsError::Kw1281(Title::LOGIN)));
    assert_eq!(canbus::Error::from(refused).kind(), ErrorKind::Operation);

    assert_eq!(client.read_adaptation(4).unwrap(), 0x0102);
    assert_eq!(client.test_adaptation(4, 9).unwrap(), 9);
    assert_eq!(client.save_adaptation(4, 9, 7).unwrap(), 9);
    // The answer is about another channel.
    let other = client.test_adaptation(6, 9);
    assert!(matches!(other, Err(UdsError::Malformed(_))));
    let invalid = client.save_adaptation(4, 9, 1 << 24);
    assert!(matches!(invalid, Err(UdsError::Invalid(_))));
    client.end().unwrap();
    client.clear_faults().unwrap();

    let nobody = Kw1281Client::new(wire.open_fd(), 0x01).unwrap();
    let nobody = nobody.with_timeout(ms(50)).faults();
    assert!(matches!(nobody, Err(UdsError::Timeout)));
    assert!(Kw1281Client::new(wire.open_fd(), 0x80).is_err());
}

/// A control unit with GMLAN, on `241`, `641` and `541`.
fn gmlan_module(wire: &Wire) -> Arc<Mutex<Vec<Vec<u8>>>> {
    let packets = wire.open();
    let address = Address::normal(id::standard(0x641).unwrap(), id::standard(0x241).unwrap());
    let mut isotp = IsoTp::new(wire.open(), address, Config::default()).unwrap();
    let requests = Arc::new(Mutex::new(Vec::new()));
    let log = Arc::clone(&requests);
    thread::spawn(move || {
        let mut busy = true;
        while let Ok(Some(request)) = isotp.recv(Some(ms(20_000))) {
            log.lock().unwrap().push(request.clone());
            let packet = |data: &[u8]| packets.send(&frame(0x541, data), None).unwrap();
            let answer: &[u8] = match request[..] {
                [0x1A, 0x90] => b"\x5A\x90W0L0AHL4865000001",
                [0x3B, id, ..] => &[0x7B, id],
                [0x22, a, b] => &[0x62, a, b, 0x55],
                [service @ (0x04 | 0x10 | 0x20 | 0x28 | 0x3E), ..] => &[service + 0x40],
                [0xA9, 0x81, 0x12] if std::mem::take(&mut busy) => &[0x7F, 0xA9, 0x21],
                [0xA9, 0x81, 0x12] => {
                    isotp.send(&[0x7F, 0xA9, 0x78]).unwrap();
                    thread::sleep(ms(50));
                    // Of something else.
                    packet(&[0x07, 1, 2]);
                    packet(&[0x81, 0x01, 0x23, 0x04, 0x12, 0, 0, 0]);
                    packet(&[0x81, 0xD1, 0x00, 0x71, 0x10, 0, 0, 0]);
                    packet(&[0x81, 0, 0, 0, 0, 0, 0, 0]);
                    continue;
                }
                [0xAA, 1, first, second] => {
                    packet(&[second, 9]);
                    packet(&[first, 1, 2, 3, 4, 5, 6, 7]);
                    continue;
                }
                [0x27, 1] => &[0x67, 1, 0x12, 0x34],
                [0x27, 2, 0x34, 0x12] => &[0x67, 2],
                [0xA2] => &[0xE2, 0x02],
                [0xA5, 1] => &[0xE5],
                [0xA5, 3] => continue,
                [0xAE, id, ..] => &[0xEE, id],
                _ => &[0x7F, request[0], 0x31],
            };
            isotp.send(answer).unwrap();
        }
    });
    requests
}

#[test]
fn gmlan() {
    let wire = Wire::new();
    let requests = gmlan_module(&wire);
    let client = Gmlan::new(wire.open(), GmlanAddress::from_request(0x241).unwrap()).unwrap();
    let client = client.with_timing(fast().with_busy(ms(10), 2));
    assert_eq!(client.read_data(0x90).unwrap(), b"W0L0AHL4865000001");
    assert_eq!(client.read_parameter(0x1234).unwrap(), [0x55]);
    client.write_data(0x90, b"W0L0AHL4865000002").unwrap();
    client.disable_dtcs().unwrap();
    client.disable_communication().unwrap();

    let dtcs = client
        .dtcs(GmlanStatus::CURRENT | GmlanStatus::HISTORY)
        .unwrap();
    let text: Vec<_> = dtcs.iter().map(ToString::to_string).collect();
    assert_eq!(text, ["P0123-04", "U1100-71"]);
    assert_eq!(dtcs[1].status, GmlanStatus::HISTORY);
    let refused = client.dtcs(GmlanStatus::SUPPORTED).unwrap_err();
    assert!(matches!(refused, UdsError::Gmlan { code, .. } if code.0 == 0x31));
    client.clear_dtcs().unwrap();

    let packets = client.read_packets(&[1, 2]).unwrap();
    assert_eq!(packets, [(2, vec![9]), (1, vec![1, 2, 3, 4, 5, 6, 7])]);
    assert!(client.read_packets(&[]).unwrap().is_empty());

    client
        .security_access(1, |seed| Ok(seed.iter().rev().copied().collect()))
        .unwrap();
    assert_eq!(
        client.programmed_state().unwrap(),
        ProgrammedState::NO_CALIBRATION
    );
    client.device_control(0x10, &[1]).unwrap();
    client.start_programming(false).unwrap();
    client.return_to_normal().unwrap();

    client.keep_alive(ms(20)).unwrap();
    let start = Instant::now();
    while requests
        .lock()
        .unwrap()
        .iter()
        .filter(|r| r[..] == [0x3E])
        .count()
        < 3
    {
        assert!(start.elapsed() < ms(5000));
        thread::sleep(ms(10));
    }
    client.stop_keep_alive();
}

/// `CANExplorer` on a virtual bus.
struct Explorer {
    child: Child,
    /// What it prints besides frames.
    lines: mpsc::Receiver<String>,
}

impl Explorer {
    fn start(wire: &Wire, what: &str) -> Option<Self> {
        let Some(folder) = std::env::var_os("CANEXPLORER_SOURCE") else {
            eprintln!("skipped: CANEXPLORER_SOURCE is not set");
            return None;
        };
        let folder = PathBuf::from(folder);
        let script = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/tests/python/canexplorer_modules.py"
        );
        let mut child = Command::new(folder.join(".venv/bin/python"))
            .arg(script)
            .arg(folder)
            .arg(what)
            .env("PYTHONDONTWRITEBYTECODE", "1")
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .unwrap();
        let mut input = child.stdin.take().unwrap();
        let output = BufReader::new(child.stdout.take().unwrap());
        // The same one, so that it doesn't get its own frames back.
        let from_script: Arc<dyn Bus> = wire.open_fd().into();
        let to_script = Arc::clone(&from_script);
        thread::spawn(move || {
            while let Ok(received) = to_script.recv(Some(ms(5000))) {
                let Some(msg) = received else { continue };
                let id = msg.frame.id().unwrap();
                let kind = if canbus::IdExt::is_extended(&id) {
                    "x"
                } else {
                    "s"
                };
                let data: Vec<_> = msg
                    .frame
                    .data()
                    .iter()
                    .map(|b| format!("{b:02x}"))
                    .collect();
                let data = data.concat();
                let id = canbus::IdExt::as_raw(&id);
                if writeln!(input, "{id:x} {kind} {data}").is_err() {
                    return;
                }
            }
        });
        let (sender, lines) = mpsc::channel();
        thread::spawn(move || {
            for line in output.lines().map_while(Result::ok) {
                let parts: Vec<_> = line.split(' ').collect();
                let [id, kind, data] = parts[..] else {
                    let _ = sender.send(line);
                    continue;
                };
                let id = u32::from_str_radix(id, 16).unwrap();
                let id = if kind == "x" {
                    id::extended(id)
                } else {
                    id::standard(id.try_into().unwrap())
                };
                let data: Vec<_> = (0..data.len())
                    .step_by(2)
                    .map(|i| u8::from_str_radix(&data[i..i + 2], 16).unwrap())
                    .collect();
                let frame: Frame = if data.len() > 8 {
                    FdFrame::new(id.unwrap(), &data).unwrap().into()
                } else {
                    DataFrame::new(id.unwrap(), &data).unwrap().into()
                };
                from_script.send(&frame, None).unwrap();
            }
        });
        Some(Self { child, lines })
    }

    #[track_caller]
    fn expect(&self, line: &str) {
        let received = self.lines.recv_timeout(Duration::from_secs(60));
        assert_eq!(received.as_deref(), Ok(line));
    }
}

impl Drop for Explorer {
    fn drop(&mut self) {
        // It may have ended already.
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

#[test]
fn clients_use_the_modules_of_canexplorer() {
    fn check(client: &KwpClient<impl Transport>) {
        client.start_session(0x89).unwrap();
        let ident = client.read_identification(0x9B).unwrap();
        assert_eq!(ident, b"4B0907551K  ENGINE");
        let values = client.measured_values(1).unwrap();
        assert_eq!(values[0].to_string(), "960 /min");
        // With the service, a length that CAN FD has, as CANExplorer doesn't drop the zeros.
        let data: Vec<u8> = (0..47).collect();
        let back: Vec<u8> = data.iter().rev().copied().collect();
        assert_eq!(client.transfer_data(&data).unwrap(), back);
        let refused = client.reset(1).unwrap_err();
        assert!(matches!(refused, UdsError::Kwp { code, .. } if code.0 == 0x11));
    }
    let wire = Wire::new();
    let Some(explorer) = Explorer::start(&wire, "modules") else {
        return;
    };
    explorer.expect("ready");
    let tp20 = Tp20::connect(wire.open(), 1).unwrap();
    check(&KwpClient::new(tp20));
    check(&KwpClient::new(KLine::new(wire.open_fd(), 0x11).unwrap()));
    let address = Address::normal(id::standard(0x7E0).unwrap(), id::standard(0x7E8).unwrap());
    let isotp = IsoTp::new(wire.open(), address, Config::default()).unwrap();
    check(&KwpClient::new(isotp));

    let mut client = Kw1281Client::new(wire.open_fd(), 0x17).unwrap();
    let ident = client.identification().unwrap();
    assert_eq!(
        ident.to_string(),
        "1J0920905L KOMBI (coding 00400, workshop 99999)"
    );
    assert_eq!(client.faults().unwrap().len(), 2);
    let values = client.measured_values(1).unwrap();
    assert_eq!(
        (values.len(), values[0].to_string()),
        (2, "960 /min".into())
    );
    client.login(12345, 99999).unwrap();
    assert!(matches!(
        client.read_adaptation(1),
        Err(UdsError::Kw1281(_))
    ));
}

#[test]
fn canexplorer_uses_the_modules() {
    let wire = Wire::new();
    let config = tp20::Config::default();
    let tp20 = Tp20::module(wire.open(), 1, 0x740, config).unwrap();
    serve(tp20);
    let Some(explorer) = Explorer::start(&wire, "tp20") else {
        return;
    };
    explorer.expect("done");

    let wire = Wire::new();
    serve(KLineModule(wire.open_fd()));
    Explorer::start(&wire, "kline").unwrap().expect("done");
    let wire = Wire::new();
    kw1281_module(wire.open_fd());
    Explorer::start(&wire, "kw1281").unwrap().expect("done");
    let wire = Wire::new();
    gmlan_module(&wire);
    Explorer::start(&wire, "gmlan").unwrap().expect("done");
}
