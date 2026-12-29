//! The same for [`LinBus`]: what every LIN backend must do the same way.
//!
//! ```ignore
//! canbus::lin_conformance_tests!(MyHarness::new());
//! ```

use std::any::Any;
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use super::ARRIVAL_TIMEOUT;
use crate::lin::{
    Checksum, LinAsCan, LinBus, LinEvent, LinFrame, LinId, LinMessage, LinMode, Schedule,
};
use crate::{Bus as _, DataFrame, Direction, ErrorKind, Filter, Frame, RemoteFrame, id};

/// A test setup that opens LIN channels on one cable.
pub trait LinHarness {
    /// Opens a channel. Those opened from one harness are on the same bus. With
    /// `own_messages`, it also receives the responses that it gives.
    fn open(&self, mode: LinMode, own_messages: bool) -> Box<dyn LinBus>;

    /// Has another node answer with this frame, for as long as the result lives. Only
    /// backends whose slaves can't answer need another way than a slave.
    fn answer(&self, frame: &LinFrame) -> Box<dyn Any> {
        let slave = self.open(LinMode::Slave, false);
        slave.set_response(frame).expect("set_response failed");
        Box::new(slave)
    }

    /// Whether slaves can answer.
    fn slaves_answer(&self) -> bool {
        true
    }
}

fn frame(raw: u8, data: &[u8]) -> LinFrame {
    LinFrame::new(LinId::new(raw).unwrap(), data).unwrap()
}

fn next(bus: &dyn LinBus) -> LinMessage {
    bus.recv(Some(ARRIVAL_TIMEOUT))
        .expect("recv failed")
        .expect("nothing arrived")
}

fn nothing_arrives(bus: &dyn LinBus) -> bool {
    let timeout = Some(Duration::from_millis(100));
    bus.recv(timeout).expect("recv failed").is_none()
}

/// What a master publishes arrives at a slave: unchanged, in order, and with its checksum.
pub fn publish(h: &impl LinHarness) {
    let slave = h.open(LinMode::Slave, false);
    let master = h.open(LinMode::Master, false);
    let sent: Vec<_> = (1..=8)
        .map(|n| frame(n, &[n; 8][..usize::from(n)]))
        .chain([frame(0x3C, &[0x7F; 8])])
        .collect();
    for f in &sent {
        master.publish(f).expect("publish failed");
    }
    let mut last = None;
    for f in &sent {
        let msg = next(&*slave);
        assert_eq!(msg.frame, LinEvent::Frame(*f));
        assert_eq!(msg.direction, Direction::Rx);
        assert!(last <= Some(msg.timestamp), "times must not go backwards");
        last = Some(msg.timestamp);
    }
    assert!(nothing_arrives(&*master), "a master got its own response");
}

/// A slave's response arrives at the master, and can be changed.
pub fn answers(h: &impl LinHarness) {
    let master = h.open(LinMode::Master, false);
    let first = frame(0x21, &[1, 2, 3]);
    let _answering = h.answer(&first);
    for len in [None, Some(3)] {
        master.send_header(first.id(), len).expect("no header sent");
        let msg = next(&*master);
        assert_eq!(msg.frame, LinEvent::Frame(first));
        assert_eq!(msg.direction, Direction::Rx);
    }
    if !h.slaves_answer() {
        return;
    }
    let slave = h.open(LinMode::Slave, false);
    for n in 0..3 {
        let response = frame(0x22, &[n]);
        slave.set_response(&response).expect("set_response failed");
        master.send_header(response.id(), None).expect("no header");
        assert_eq!(next(&*master).frame, LinEvent::Frame(response));
    }
}

/// A header that nobody answers is reported.
pub fn no_response(h: &impl LinHarness) {
    let master = h.open(LinMode::Master, false);
    let id = LinId::new(0x30).unwrap();
    master.send_header(id, None).expect("no header sent");
    assert_eq!(next(&*master).frame, LinEvent::NoResponse(id));
}

/// Own responses arrive as `Tx` if asked for.
pub fn own_messages(h: &impl LinHarness) {
    let master = h.open(LinMode::Master, true);
    let sent = frame(5, &[5; 5]);
    master.publish(&sent).expect("publish failed");
    let msg = next(&*master);
    assert_eq!(msg.frame, LinEvent::Frame(sent));
    assert_eq!(msg.direction, Direction::Tx);
}

/// Waiting takes as long as asked for, and polling no time.
pub fn timeouts(h: &impl LinHarness) {
    let bus = h.open(LinMode::Slave, false);
    for (timeout, longest) in [(0, 200), (100, 1100)] {
        let start = Instant::now();
        let timeout = Duration::from_millis(timeout);
        assert_eq!(bus.recv(Some(timeout)).expect("recv failed"), None);
        let waited = start.elapsed();
        assert!(waited >= timeout.mul_f32(0.9), "only waited {waited:?}");
        assert!(waited < Duration::from_millis(longest), "took {waited:?}");
    }
}

/// Each mode does its own part, and lengths are checked.
pub fn refuses(h: &impl LinHarness) {
    let (master, slave) = (
        h.open(LinMode::Master, false),
        h.open(LinMode::Slave, false),
    );
    let f = frame(1, &[1]);
    for result in [
        slave.publish(&f),
        slave.send_header(f.id(), None),
        master.set_response(&f),
    ] {
        assert_eq!(
            result.expect_err("not refused").kind(),
            ErrorKind::Unsupported
        );
    }
    for len in [0, 9] {
        let err = master.send_header(f.id(), Some(len)).expect_err("sent");
        assert_eq!(err.kind(), ErrorKind::InvalidInput);
    }
    // Per frame, or refused.
    match master.publish(&f.with_checksum(Checksum::Classic)) {
        Ok(()) => {
            let LinEvent::Frame(got) = next(&*slave).frame else {
                panic!("no frame arrived");
            };
            assert_eq!(got.checksum_type(), Checksum::Classic);
        }
        Err(e) => assert_eq!(e.kind(), ErrorKind::InvalidInput),
    }
}

/// One thread can receive while another sends.
pub fn concurrent(h: &impl LinHarness) {
    const COUNT: u8 = 100;
    let (master, slave) = (h.open(LinMode::Master, true), h.open(LinMode::Slave, false));
    thread::scope(|s| {
        for bus in [&master, &slave] {
            s.spawn(move || {
                for n in 0..COUNT {
                    assert_eq!(next(&**bus).frame, LinEvent::Frame(frame(9, &[n])));
                }
            });
        }
        for n in 0..COUNT {
            master.publish(&frame(9, &[n])).expect("publish failed");
        }
    });
}

/// A schedule sends its slots in turn, until it is stopped.
pub fn schedule(h: &impl LinHarness) {
    let slave = h.open(LinMode::Slave, false);
    let master: Arc<dyn LinBus> = h.open(LinMode::Master, false).into();
    let slot = Duration::from_millis(15);
    let (first, id) = (frame(0x10, &[1]), LinId::new(0x31).unwrap());
    let start = Instant::now();
    let task = Schedule::new()
        .publish(first, slot)
        .header(id, None, slot)
        .run(&master)
        .expect("the schedule doesn't run");
    for _ in 0..3 {
        assert_eq!(next(&*slave).frame, LinEvent::Frame(first));
        assert_eq!(next(&*slave).frame, LinEvent::NoResponse(id));
    }
    assert!(start.elapsed() >= slot * 4, "the slots were too short");
    let second = frame(0x10, &[2]);
    task.update(&second).expect("update failed");
    assert!(task.update(&frame(0x11, &[2])).is_err());
    let deadline = Instant::now() + ARRIVAL_TIMEOUT;
    while next(&*slave).frame != LinEvent::Frame(second) {
        assert!(Instant::now() < deadline, "the update never arrived");
    }
    assert!(task.sent() >= 6 && task.failed() == 0 && task.is_running());
    task.stop();
    while slave.recv(Some(slot)).expect("recv failed").is_some() {}
    assert!(nothing_arrives(&*slave), "a stopped schedule still sends");
}

/// The bus also works as CAN frames.
pub fn as_can(h: &impl LinHarness) {
    let slave = LinAsCan::new(h.open(LinMode::Slave, false));
    let master = LinAsCan::new(h.open(LinMode::Master, false));
    let can = |raw| id::standard(raw).unwrap();
    let data = |raw, bytes: &[u8]| Frame::from(DataFrame::new(can(raw), bytes).unwrap());
    let header = |raw| Frame::from(RemoteFrame::new(can(raw), 0).unwrap());
    let next = |bus: &LinAsCan| {
        let msg = bus.recv(Some(ARRIVAL_TIMEOUT)).expect("recv failed");
        msg.expect("nothing arrived").frame
    };

    master.send(&data(0x12, &[1, 2]), None).expect("not sent");
    assert_eq!(next(&slave), data(0x12, &[1, 2]));
    let answer = frame(0x13, &[3]);
    let _answering = h.answer(&answer);
    master.send(&header(0x13), None).expect("not sent");
    assert_eq!(next(&master), data(0x13, &[3]));
    assert_eq!(next(&slave), data(0x13, &[3]));
    master.send(&header(0x14), None).expect("not sent");
    assert_eq!(next(&master), header(0x14));
    assert_eq!(next(&slave), header(0x14));
    for wrong in [data(0x40, &[1]), data(1, &[])] {
        let err = master.send(&wrong, None).expect_err("it was sent");
        assert_eq!(err.kind(), ErrorKind::InvalidInput);
    }
    slave
        .set_filters(&[Filter::standard(0x15, 0x7FF)])
        .expect("set_filters failed");
    for raw in [0x14, 0x15] {
        master.send(&data(raw, &[9]), None).expect("not sent");
    }
    assert_eq!(next(&slave), data(0x15, &[9]));
}

/// Generates one `#[test]` per check, in a module named `lin_conformance`.
#[macro_export]
macro_rules! lin_conformance_tests {
    ($harness:expr) => {
        mod lin_conformance {
            #[allow(unused_imports)]
            use super::*;

            $crate::lin_conformance_tests!(@tests $harness;
                publish, answers, no_response, own_messages, timeouts, refuses, concurrent,
                schedule, as_can);
        }
    };
    (@tests $harness:expr; $($check:ident),*) => {
        $(
            #[test]
            fn $check() {
                $crate::conformance::lin::$check(&$harness);
            }
        )*
    };
}
