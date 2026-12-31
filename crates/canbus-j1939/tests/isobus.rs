//! An implement and the other side, simulated byte by byte. The layouts are those of
//! AgIsoStack++. Its own servers were not run against this.
#![cfg(feature = "isobus")]

use std::time::Duration;

use canbus_j1939::isobus::{
    Activation, Capabilities, Ddop, DdopError, Device, DeviceElement, ElementType, Key,
    ProcessData, Property, TcClient, TcError, TcEvent, Trigger, Unit, VtClient, VtError, VtEvent,
};
use canbus_j1939::{J1939Message, Name, Pgn};
use proptest::prelude::*;

const S: Duration = Duration::from_secs(1);
const MS: Duration = Duration::from_millis(1);
const SPRAYER: &[u8] = include_bytes!("data/sprayer.ddop");

/// To the implement with the address 80.
fn message(pgn: u32, data: &[u8]) -> J1939Message {
    let mut message = J1939Message::new(Pgn::new(pgn).unwrap(), data).with_destination(0x80);
    message.source = 0x26;
    message
}

fn to_all(pgn: u32, data: &[u8]) -> J1939Message {
    let mut message = message(pgn, data);
    message.destination = None;
    message
}

fn vt_status(busy: u8) -> J1939Message {
    to_all(0xE600, &[0xFE, 0x80, 1, 0, 2, 0, busy, 0xFF])
}

struct Vt {
    client: VtClient,
    now: Duration,
}

impl Vt {
    fn new(client: VtClient) -> Self {
        Self {
            client,
            now: Duration::ZERO,
        }
    }

    fn sent(&mut self) -> Vec<Vec<u8>> {
        let messages = std::iter::from_fn(|| self.client.poll_transmit(self.now));
        messages.map(|m| m.data).collect()
    }

    fn events(&mut self) -> Vec<VtEvent> {
        std::iter::from_fn(|| self.client.poll_event()).collect()
    }

    /// What it sends when this comes.
    fn answer(&mut self, data: &[u8]) -> Vec<Vec<u8>> {
        self.client.on_message(&message(0xE600, data), self.now);
        self.sent()
    }

    /// With the terminal's status every second.
    fn wait(&mut self, time: Duration) {
        let end = self.now + time;
        while self.now < end {
            self.now += 250 * MS;
            self.client.on_message(&vt_status(0), self.now);
            self.client.on_timeout(self.now);
        }
    }

    fn arrived(&mut self, pool: &[u8], arrived: bool) -> Vec<Vec<u8>> {
        let sent = message(0xE700, &[&[0x11], pool].concat());
        self.client.on_sent(&sent, arrived, self.now);
        self.sent()
    }

    /// One whose pool is on a terminal of this version.
    fn connected(version: u8) -> Self {
        let mut vt = Self::new(VtClient::new([7; 20]));
        vt.client.on_message(&vt_status(0), S);
        vt.now = S;
        vt.sent();
        vt.answer(&[0xC0, version, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]);
        vt.arrived(&[7; 20], true);
        vt.answer(&[0x12, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0, 0xFF]);
        assert_eq!(vt.events(), [VtEvent::Connected { version }]);
        vt
    }
}

#[test]
fn uploading_a_pool() {
    let pool = [7; 20];
    let mut vt = Vt::new(VtClient::new(pool));
    assert_eq!(vt.sent(), <[Vec<u8>; 0]>::default());
    vt.now = 5 * S;
    vt.client.on_message(&vt_status(0), vt.now);
    let first = vt.client.poll_transmit(vt.now).unwrap();
    assert_eq!((first.pgn.as_raw(), first.destination), (0xFE0D, None));
    assert_eq!(first.data, [1, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]);
    let next = vt.client.poll_transmit(vt.now).unwrap();
    assert_eq!((next.pgn.as_raw(), next.destination), (0xE700, Some(0x26)));
    assert_eq!(next.data, [0xFF, 1, 6, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]);
    assert_eq!(vt.sent(), [[0xC0, 0xFF, 20, 0, 0, 0, 0xFF, 0xFF]]);

    let upload = vt.answer(&[0xC0, 4, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]);
    assert_eq!(upload, [[&[0x11], &pool[..]].concat()]);
    // It takes a while, and the terminal has to know that the implement is still there.
    vt.wait(10 * S);
    assert_eq!(
        vt.sent(),
        vec![[0xFF, 0, 6, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]; 10]
    );
    let end = [0x12, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF];
    assert_eq!(vt.arrived(&pool, true), [end]);
    assert!(!vt.client.is_connected());
    vt.answer(&[0x12, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0, 0xFF]);
    assert!(vt.client.is_connected());
    vt.wait(S);
    let shown = VtEvent::Shown {
        ours: true,
        mask: 1,
        soft_key_mask: 2,
    };
    assert_eq!(vt.events(), [VtEvent::Connected { version: 4 }, shown]);

    // It goes away, and comes back.
    vt.client.on_timeout(vt.now + 3 * S);
    assert_eq!(vt.events(), [VtEvent::Disconnected(VtError::Timeout)]);
    vt.sent();
    vt.client.on_message(&vt_status(0), vt.now + 4 * S);
    assert_eq!(vt.sent().len(), 3);
}

#[test]
fn a_stored_pool() {
    let client = || VtClient::new([7; 20]).with_version_label(*b"SEED002");
    for (has_it, function) in [(true, 0xD1), (false, 0x11)] {
        let mut vt = Vt::new(client());
        vt.client.on_message(&vt_status(0), Duration::ZERO);
        vt.sent();
        let query = vt.answer(&[0xC0, 4, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]);
        assert_eq!(query, [[0xDF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]]);
        let mut labels = b"\xE0\x02SEED001".to_vec();
        labels.extend(if has_it { b"SEED002" } else { b"SEED003" });
        let next = vt.answer(&labels);
        assert_eq!(next[0][0], function);
        if has_it {
            assert_eq!(&next[0][1..], b"SEED002");
            vt.answer(&[0xD1, 0xFF, 0xFF, 0xFF, 0xFF, 0, 0xFF, 0xFF]);
        } else {
            vt.arrived(&[7; 20], true);
            let store = vt.answer(&[0x12, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0, 0xFF]);
            assert_eq!(store, [b"\xD0SEED002"]);
            vt.answer(&[0xD0, 0xFF, 0xFF, 0xFF, 0xFF, 0, 0xFF, 0xFF]);
        }
        assert_eq!(vt.events(), [VtEvent::Connected { version: 4 }]);
    }
}

#[test]
fn a_refused_pool() {
    let mut vt = Vt::new(VtClient::new([7; 20]));
    vt.client.on_message(&vt_status(0), vt.now);
    vt.sent();
    vt.answer(&[0xC0, 4, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]);
    vt.arrived(&[7; 20], true);
    vt.answer(&[0x12, 1, 1, 0, 0x10, 0x27, 2, 0xFF]);
    let error = VtError::InvalidPool {
        error: 1,
        object_error: 2,
        object: 10_000,
        parent: 1,
    };
    assert_eq!(vt.events(), [VtEvent::Disconnected(error)]);
    // The same terminal would refuse it again.
    vt.wait(60 * S);
    assert_eq!(vt.sent(), <[Vec<u8>; 0]>::default());
    vt.now += 5 * S;
    vt.client.on_timeout(vt.now);
    vt.client.on_message(&vt_status(0), vt.now);
    assert_eq!(vt.sent().len(), 3);
}

#[test]
fn errors_on_the_way() {
    let start = || {
        let mut vt = Vt::new(VtClient::new([7; 20]));
        vt.client.on_message(&vt_status(0), vt.now);
        vt.sent();
        vt
    };
    let mut vt = start();
    vt.answer(&[0xC0, 4, 1, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]);
    assert_eq!(vt.events(), [VtEvent::Disconnected(VtError::OutOfMemory)]);
    let mut vt = start();
    vt.wait(3 * S);
    assert_eq!(vt.events(), [VtEvent::Disconnected(VtError::Timeout)]);
    let mut vt = start();
    let refusal = message(0xE800, &[1, 0xFF, 0xFF, 0xFF, 0x80, 0, 0xE7, 0]);
    vt.client.on_message(&refusal, vt.now);
    assert_eq!(vt.events(), [VtEvent::Disconnected(VtError::Refused)]);
    let mut vt = start();
    vt.answer(&[0xC0, 4, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]);
    assert_eq!(vt.arrived(&[7; 20], false), <[Vec<u8>; 0]>::default());
    let failed = VtEvent::Disconnected(VtError::TransferFailed);
    assert_eq!(vt.events(), [failed]);
    // It tries again after some seconds.
    vt.wait(6 * S);
    assert_eq!(vt.sent()[1][0], 0xFF);
}

/// A large pool can take the terminal longer than answers may take.
#[test]
fn a_slow_terminal() {
    let mut vt = Vt::new(VtClient::new([7; 20]));
    vt.client.on_message(&vt_status(0), vt.now);
    vt.sent();
    vt.answer(&[0xC0, 4, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]);
    vt.arrived(&[7; 20], true);
    for _ in 0..20 {
        vt.now += S;
        vt.client.on_message(&vt_status(0x10), vt.now);
        vt.client.on_timeout(vt.now);
    }
    vt.answer(&[0x12, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0, 0xFF]);
    assert!(vt.client.is_connected());
}

#[test]
fn changes_go_one_by_one() {
    let mut vt = Vt::connected(4);
    vt.client.change_numeric_value(0x1234, 5);
    vt.client.change_string_value(0x1235, b"Hello world");
    vt.client.show(7, true);
    vt.client.show(7, false);
    vt.client.enable(8, true);
    vt.client.change_active_mask(0, 1001);
    vt.client.change_soft_key_mask(true, 1001, 4001);
    vt.client.change_attribute(9, 3, 0x0102_0304);
    let answers: [(&[u8], &[u8]); 7] = [
        (
            &[0xA8, 0x34, 0x12, 0xFF, 5, 0, 0, 0],
            &[0xA8, 0x34, 0x12, 0, 5, 0, 0, 0],
        ),
        (
            b"\xB3\x35\x12\x0B\x00Hello world",
            &[0xB3, 0xFF, 0xFF, 0x35, 0x12, 4, 0xFF, 0xFF],
        ),
        (
            &[0xA0, 7, 0, 0, 0xFF, 0xFF, 0xFF, 0xFF],
            &[0xA0, 7, 0, 0, 0, 0xFF, 0xFF, 0xFF],
        ),
        (
            &[0xA1, 8, 0, 1, 0xFF, 0xFF, 0xFF, 0xFF],
            &[0xFD, 0xA1, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF],
        ),
        (
            &[0xAD, 0, 0, 0xE9, 3, 0xFF, 0xFF, 0xFF],
            &[0xAD, 0xE9, 3, 0, 0xFF, 0xFF, 0xFF, 0xFF],
        ),
        (
            &[0xAE, 2, 0xE9, 3, 0xA1, 0xF, 0xFF, 0xFF],
            &[0xAE, 0xE9, 3, 0xA1, 0xF, 1, 0xFF, 0xFF],
        ),
        (
            &[0xAF, 9, 0, 3, 4, 3, 2, 1],
            &[0xAF, 9, 0, 3, 0, 0xFF, 0xFF, 0xFF],
        ),
    ];
    let mut next = vt.sent();
    for (command, answer) in answers {
        assert_eq!(next, [command]);
        next = vt.answer(answer);
    }
    let failed = |command, object, error| VtEvent::CommandFailed {
        command,
        object,
        error,
    };
    assert_eq!(
        vt.events(),
        [
            failed(0xB3, 0x1235, Some(4)),
            failed(0xA1, 8, None),
            failed(0xAE, 1001, Some(1)),
        ]
    );
    vt.client.change_numeric_value(1, 1);
    vt.client.change_numeric_value(2, 2);
    assert_eq!(vt.sent().len(), 1);
    vt.client.on_timeout(vt.now + 1500 * MS);
    assert_eq!(vt.events(), [failed(0xA8, 1, None)]);
    assert!(vt.sent().iter().any(|data| data[..2] == [0xA8, 2]));
}

#[test]
fn keys_and_inputs() {
    let key = Key {
        object: 0x1234,
        parent: 1000,
        code: 9,
        activation: Activation::Pressed,
    };
    for (version, last) in [(4, 0xFF), (6, 0x5F)] {
        let mut vt = Vt::connected(version);
        let pressed = [0, 1, 0x34, 0x12, 0xE8, 3, 9, 0x5F];
        let mut expected = pressed;
        expected[7] = last;
        assert_eq!(vt.answer(&pressed), [expected]);
        assert_eq!(vt.events(), [VtEvent::SoftKey(key)]);

        let answer = vt.answer(&[5, 1, 0, 0x5F, 0xFE, 0xFF, 0, 0]);
        assert_eq!(answer, [[5, 1, 0, last, 0xFE, 0xFF, 0, 0]]);
        let number = VtEvent::NumericValue {
            object: 1,
            value: 0xFFFE,
        };
        assert_eq!(vt.events(), [number]);

        let answer = vt.answer(&[3, 1, 0, 1, 1, 0xFF, 0xFF, 0x5F]);
        assert_eq!(answer, [[3, 1, 0, 1, 1, 0xFF, 0xFF, last]]);
        let selected = VtEvent::InputSelected {
            object: 1,
            selected: true,
            open: true,
        };
        assert_eq!(vt.events(), [selected]);

        assert_eq!(
            vt.answer(b"\x08\x02\x00\x0512345"),
            [[8, 0xFF, 0xFF, 2, 0, 0xFF, 0xFF, 0xFF]]
        );
        let text = VtEvent::StringValue {
            object: 2,
            value: b"12345".to_vec(),
        };
        assert_eq!(vt.events(), [text]);

        let answer = vt.answer(&[6, 0xE8, 3, 0x24, 5, 0, 6, 0]);
        assert_eq!(answer, [[6, 0xE8, 3, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]]);
        let error = VtEvent::MaskError {
            mask: 1000,
            error: 0x24,
        };
        assert_eq!(vt.events(), [error]);
        // Cut off, and one that the client doesn't know
        assert_eq!(
            vt.answer(b"\x08\x02\x00\x0612345"),
            <[Vec<u8>; 0]>::default()
        );
        let unknown = vt.answer(&[0x24, 0, 0, 0, 0, 0, 0, 0]);
        assert_eq!(unknown.len(), usize::from(version > 4));
        assert_eq!(vt.events(), []);
    }
}

fn tc_status(active: u8) -> J1939Message {
    to_all(0xCB00, &[0xFE, 0xFF, 0xFF, 0xFF, active, 0, 0, 0])
}

struct Tc {
    client: TcClient,
    now: Duration,
}

/// The first bytes of commands about element 0x123 and the value 0x0102
const ABOUT: [u8; 3] = [0x12, 2, 1];

impl Tc {
    /// After the start, when it has seen a task controller.
    fn new(pool: impl Into<Vec<u8>>) -> Self {
        let mut client = TcClient::new(pool).unwrap();
        client.on_timeout(Duration::ZERO);
        client.on_message(&tc_status(0), S);
        assert!(client.poll_transmit().is_none());
        client.on_timeout(6 * S);
        client.on_message(&tc_status(0), 6 * S);
        Self { client, now: 6 * S }
    }

    fn sent(&mut self) -> Vec<Vec<u8>> {
        let messages = std::iter::from_fn(|| self.client.poll_transmit());
        messages.map(|m| m.data).collect()
    }

    fn events(&mut self) -> Vec<TcEvent> {
        std::iter::from_fn(|| self.client.poll_event()).collect()
    }

    fn answer(&mut self, data: &[u8]) -> Vec<Vec<u8>> {
        self.client.on_message(&message(0xCB00, data), self.now);
        self.sent()
    }

    /// A command with a number, about element 0x123 and the value 0x0102.
    fn command(&mut self, command: u8, value: i32) -> Vec<Vec<u8>> {
        let head = [0x30 | command];
        self.answer(&[&head[..], &ABOUT, &value.to_le_bytes()].concat())
    }

    /// Until it asks for the structure label.
    fn greeted(pool: impl Into<Vec<u8>>, version: u8) -> Self {
        let mut tc = Self::new(pool);
        tc.sent();
        assert!(tc.answer(&[0x10, version, 5, 0x1F, 0, 1, 16, 2]).is_empty());
        let answers = tc.answer(&[0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]);
        assert_eq!(answers[0], [0x10, 4, 0xFF, 1, 0, 0, 0, 0]);
        assert_eq!(answers[1][0], 0x01);
        tc
    }

    fn connected(version: u8) -> Self {
        let mut pool = Ddop::new(Device::new("Test", *b"TEST001", Name::from_raw(1)));
        let mut part = DeviceElement::new(1, ElementType::Function, "Part", 0x123, 0);
        part.objects = vec![2, 3, 4];
        pool.elements.push(part);
        let mut data = ProcessData::new(2, 0x0102, "Rate").with_trigger(Trigger::Change);
        (data.settable, data.is_default) = (true, true);
        pool.process_data.push(data);
        pool.process_data
            .push(ProcessData::new(3, 0x0103, "Read only"));
        pool.properties.push(Property::new(4, 0x0104, -7, "Width"));
        let mut tc = Self::greeted(pool.encode(4).unwrap(), version);
        let label = tc.answer(b"\x11TEST001");
        assert_eq!(label[0][0], 0x21);
        let label = tc.answer(&[0x31, b'e', b'n', 0x40, 0, 0, 0, 0xFF]);
        assert_eq!(label[0][0], 0x81);
        tc.answer(&[0x91, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0, 0xFF]);
        let [TcEvent::Connected(capabilities)] = tc.events()[..] else {
            panic!("not connected");
        };
        assert_eq!(capabilities.version, version);
        assert_eq!((capabilities.booms, capabilities.sections), (1, 16));
        tc
    }
}

#[test]
fn uploading_a_description() {
    let mut tc = Tc::new(SPRAYER);
    assert_eq!(
        tc.sent(),
        [
            [1, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF],
            [0xFF, 0xFF, 0xFF, 0xFF, 0, 0, 0, 0],
            [0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF],
        ]
    );
    let mut tc = Tc::greeted(SPRAYER, 4);
    let next = tc.answer(&[0x11, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]);
    let [low, high, ..] = SPRAYER.len().to_le_bytes();
    assert_eq!(next, [[0x41, low, high, 0, 0, 0xFF, 0xFF, 0xFF]]);
    let next = tc.answer(&[0x51, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]);
    assert_eq!(next, [[&[0x61], SPRAYER].concat()]);
    tc.client.on_sent(&message(0xCB00, &next[0]), true, tc.now);
    let next = tc.answer(&[0x71, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]);
    assert_eq!(next, [[0x81, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]]);
    tc.answer(&[0x91, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0, 0xFF]);
    assert!(tc.client.is_connected());
    tc.events();

    tc.client.on_message(&tc_status(1), tc.now);
    assert_eq!(tc.events(), [TcEvent::Task { active: true }]);
    tc.client.on_timeout(tc.now + 2 * S);
    assert_eq!(tc.sent(), [[0xFF, 0xFF, 0xFF, 0xFF, 1, 0, 0, 0]]);
    tc.client.on_timeout(tc.now + 6 * S);
    assert_eq!(tc.events(), [TcEvent::Disconnected(TcError::Timeout)]);
}

#[test]
fn another_description_is_replaced() {
    let mut tc = Tc::greeted(SPRAYER, 3);
    let next = tc.answer(b"\x11ANOTHER");
    assert_eq!(next[0][0], 0xA1);
    let next = tc.answer(&[0xB1, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]);
    assert_eq!(next[0][0], 0x41);
    tc.answer(&[0x51, 1, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]);
    assert_eq!(tc.events(), [TcEvent::Disconnected(TcError::OutOfMemory)]);
}

#[test]
fn values_that_are_asked_for() {
    let mut tc = Tc::connected(4);
    assert!(tc.command(2, 0).is_empty());
    let (element, ddi) = (0x123, 0x0102);
    assert_eq!(tc.events(), [TcEvent::ValueMissing { element, ddi }]);
    tc.client.set_value(element, ddi, -2);
    assert_eq!(tc.sent(), [[0x33, 0x12, 2, 1, 0xFE, 0xFF, 0xFF, 0xFF]]);
    tc.client.set_value(element, ddi, 5);
    assert!(tc.sent().is_empty());
    assert_eq!(tc.command(2, 0), [[0x33, 0x12, 2, 1, 5, 0, 0, 0]]);
    // A property, all that is there by default, an unknown value, and an unknown part
    let ask = |tc: &mut Tc, head: [u8; 4]| tc.answer(&[&head[..], &[0; 4]].concat());
    let width = [0x33, 0x12, 4, 1, 0xF9, 0xFF, 0xFF, 0xFF];
    assert_eq!(ask(&mut tc, [0x32, 0x12, 4, 1]), [width]);
    let default = ask(&mut tc, [2, 0, 0xFF, 0xDF]);
    assert_eq!(default, [[0x33, 0x12, 2, 1, 5, 0, 0, 0]]);
    assert_eq!(tc.events(), [TcEvent::DefaultsRequested]);
    let unknown = ask(&mut tc, [0x32, 0x12, 9, 9]);
    assert_eq!(unknown, [[0x3D, 0x12, 9, 9, 4, 0xF2, 0xFF, 0xFF]]);
    let unknown = ask(&mut tc, [0x42, 0x12, 9, 9]);
    assert_eq!(unknown, [[0x4D, 0x12, 9, 9, 2, 0xF2, 0xFF, 0xFF]]);
}

#[test]
fn values_that_are_set() {
    for (version, about) in [(3, 0xFF), (4, 0xFA)] {
        let mut tc = Tc::connected(version);
        assert!(tc.command(3, 70).is_empty());
        let answer = tc.command(0xA, -70);
        assert_eq!(answer, [[0x3D, 0x12, 2, 1, 0, about, 0xFF, 0xFF]]);
        let set = |value| TcEvent::ValueSet {
            element: 0x123,
            ddi: 0x0102,
            value,
        };
        assert_eq!(tc.events(), [set(70), set(-70)]);
        let read_only = tc.answer(&[0x3A, 0x12, 3, 1, 0, 0, 0, 0]);
        assert_eq!(read_only[0][4], 0x10);
        assert_eq!(tc.events(), []);
    }
}

#[test]
fn values_that_are_due() {
    let mut tc = Tc::connected(4);
    let values = |sent: Vec<Vec<u8>>| -> Vec<i32> {
        let numbers = sent.iter().map(|data| data[4..].try_into().unwrap());
        numbers.map(i32::from_le_bytes).collect()
    };
    let put = |tc: &mut Tc, value| {
        tc.client.set_value(0x123, 0x0102, value);
        values(tc.sent())
    };
    assert!(put(&mut tc, 10).is_empty());
    // After a change by 5. The first one goes at once.
    assert_eq!(values(tc.command(8, 5)), [10]);
    let sent = [12, 14, 15, 11, 10].map(|value| put(&mut tc, value));
    assert_eq!(sent.concat(), [15, 10]);

    let mut tc = Tc::connected(4);
    assert!(tc.command(6, 100).is_empty());
    let sent = [100, 101, 102, 100, 103, 99, 104].map(|value| put(&mut tc, value));
    assert_eq!(sent.concat(), [101, 104]);

    let mut tc = Tc::connected(4);
    put(&mut tc, 7);
    assert!(tc.command(4, 500).is_empty());
    let mut count = 0;
    for _ in 0..20 {
        tc.now += 100 * MS;
        tc.client.on_message(&tc_status(0), tc.now);
        tc.client.on_timeout(tc.now);
        // The first one goes at once.
        count += tc.sent().iter().filter(|data| data[0] == 0x33).count();
    }
    assert_eq!(count, 5);
    tc.command(4, 0);
    assert!(tc.client.next_wakeup().unwrap() > tc.now + 500 * MS);
    // By distance, which the client doesn't know
    let refused = tc.command(5, 500);
    assert_eq!(refused, [[0x3D, 0x12, 2, 1, 8, 0xF5, 0xFF, 0xFF]]);
}

#[test]
fn a_real_description() {
    let pool = Ddop::decode(SPRAYER).unwrap();
    pool.check().unwrap();
    assert!(pool.elements.len() > 5);
    let version = if pool.device.extended_label.is_empty() {
        3
    } else {
        4
    };
    let encoded = pool.encode(version).unwrap();
    assert_eq!(encoded.len(), SPRAYER.len());
    assert_eq!(Ddop::decode(&encoded).unwrap(), pool);
}

#[test]
fn descriptions_with_mistakes() {
    let device = Device::new("Größe", *b"ABCDEFG", Name::from_raw(1));
    let mut pool = Ddop::new(device);
    let old = pool.encode(3).unwrap();
    let new = pool.encode(4).unwrap();
    // UTF-8 has two bytes more, and there is the length of a longer label.
    assert_eq!(new.len(), old.len() + 3);
    assert_eq!(Ddop::decode(&old), Ok(pool.clone()));
    assert_eq!(Ddop::decode(&new), Ok(pool.clone()));
    pool.units.push(Unit::new(5, 0.1, 1, "€"));
    assert_eq!(pool.encode(3), Err(DdopError::InvalidText(5)));
    pool.elements
        .push(DeviceElement::new(5, ElementType::Bin, "", 0, 0));
    assert_eq!(pool.check(), Err(DdopError::DuplicateObject(5)));
    pool.elements[0].id = 6;
    pool.elements[0].objects.push(9);
    let missing = DdopError::MissingObject {
        in_object: 6,
        id: 9,
    };
    assert_eq!(pool.check(), Err(missing));
    pool.elements[0].number = 4096;
    assert_eq!(pool.check(), Err(DdopError::InvalidElementNumber(4096)));
    assert_eq!(Ddop::decode(&[]), Err(DdopError::NoSingleDevice));
    let cut = &new[..new.len() - 5];
    let position = 0;
    assert_eq!(
        Ddop::decode(cut),
        Err(DdopError::InvalidObject { position })
    );
}

/// Both clients on a bus, with threads. The pool needs the extended transport protocol.
#[cfg(feature = "std")]
#[test]
fn an_implement_on_a_bus() {
    use canbus::BusConfig;
    use canbus_j1939::isobus::{Implement, ImplementEvent};
    use canbus_j1939::{Config, J1939};

    let pool = include_bytes!("data/seeder.iop");
    let open = |name, address| {
        let bus = canbus::open(BusConfig::virtual_("isobus-implement")).unwrap();
        let config = Config::default().with_address(address);
        J1939::open(bus, Name::from_raw(name), config).unwrap()
    };
    let server = open(2, 0x26);
    let vt = VtClient::new(pool);
    let tc = TcClient::new(SPRAYER).unwrap();
    let implement = Implement::start(open(1, 0x80), Some(vt), Some(tc)).unwrap();
    let mut uploaded = Vec::new();
    let answer = |pgn, data: &[u8]| {
        let message = J1939Message::new(Pgn::new(pgn).unwrap(), data);
        server.send(&message.with_destination(0x80)).unwrap();
    };
    let start = std::time::Instant::now();
    let mut last_status = None;
    while !implement.with_vt(|vt| vt.is_connected()).unwrap() {
        assert!(start.elapsed() < 30 * S);
        if last_status.is_none_or(|at: std::time::Instant| at.elapsed() >= S) {
            last_status = Some(std::time::Instant::now());
            server.send(&vt_status(0)).unwrap();
        }
        let Some(message) = server.recv(Some(100 * MS)).unwrap() else {
            continue;
        };
        match (message.pgn.as_raw(), message.data[0]) {
            (0xE700, 0xC0) => answer(0xE600, &[0xC0, 4, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]),
            (0xE700, 0x11) => uploaded = message.data[1..].to_vec(),
            (0xE700, 0x12) => answer(0xE600, &[0x12, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0, 0xFF]),
            _ => {}
        }
    }
    assert_eq!(uploaded, pool);
    // Straight away, not when the thread wakes up
    implement.with_vt(|vt| vt.change_numeric_value(5, 6));
    let changed = std::iter::from_fn(|| server.recv(Some(S)).unwrap());
    let changed = changed.map(|message| message.data);
    assert!(
        changed
            .into_iter()
            .any(|data| data == [0xA8, 5, 0, 0xFF, 6, 0, 0, 0])
    );
    let mut events = std::iter::from_fn(|| implement.recv(Some(S)).unwrap());
    let connected = ImplementEvent::Vt(VtEvent::Connected { version: 4 });
    assert!(events.any(|event| event == connected));
}

proptest! {
    #[test]
    fn any_message(
        messages in prop::collection::vec(
            (0..4_u8, any::<bool>(), any::<u8>(), prop::collection::vec(any::<u8>(), 0..20), 0..3000_u64),
            0..200,
        ),
    ) {
        let mut vt = VtClient::new([7; 20]).with_version_label(*b"LABEL12");
        let capabilities = Capabilities::default().with_section_control(1, 5);
        let mut tc = TcClient::new(SPRAYER).unwrap().with_capabilities(capabilities);
        let mut now = Duration::ZERO;
        for (kind, global, first, mut data, wait) in messages {
            data.insert(0, first);
            let mut message = match kind {
                0 => vt_status(first),
                1 => tc_status(first),
                2 => message(0xE600, &data),
                _ => message(0xCB00, &data),
            };
            if global {
                message.destination = None;
            }
            now += MS * u32::try_from(wait).unwrap();
            vt.on_message(&message, now);
            tc.on_message(&message, now);
            tc.set_value(u16::from(first), 1, i32::from(kind));
            vt.on_timeout(now);
            tc.on_timeout(now);
            while let Some(message) = vt.poll_transmit(now) {
                vt.on_sent(&message, first & 1 != 0, now);
            }
            while let Some(message) = tc.poll_transmit() {
                tc.on_sent(&message, first & 1 != 0, now);
            }
            while vt.poll_event().is_some() || tc.poll_event().is_some() {}
        }
    }

    #[test]
    fn any_description(cut in 0..SPRAYER.len(), at in 0..SPRAYER.len(), byte: u8) {
        let mut data = SPRAYER.to_vec();
        data[at] = byte;
        data.truncate(cut);
        if let Ok(pool) = Ddop::decode(&data) {
            if let Ok(encoded) = pool.encode(4) {
                let again = Ddop::decode(&encoded).unwrap();
                prop_assert_eq!(again.elements, pool.elements);
            }
        }
    }
}
