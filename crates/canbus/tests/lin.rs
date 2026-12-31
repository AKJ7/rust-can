//! The virtual LIN bus, and what a schedule does besides its slots.

use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};
use std::thread;
use std::time::Duration;

use canbus::conformance::lin::LinHarness;
use canbus::lin::{
    self, LinBus, LinErrorKind, LinEvent, LinFrame, LinId, LinMode, Schedule, ScheduleTask,
};
use canbus::{BusConfig, Direction, ErrorKind};

struct Virtual(String);

impl Virtual {
    fn new() -> Self {
        static NEXT: AtomicU32 = AtomicU32::new(0);
        Self(format!("lin-{}", NEXT.fetch_add(1, Ordering::Relaxed)))
    }
}

impl LinHarness for Virtual {
    fn open(&self, mode: LinMode, own_messages: bool) -> Box<dyn LinBus> {
        let mut config = BusConfig::new("virtual", format!("{}@{mode}", self.0));
        config.receive_own_messages = own_messages;
        lin::open(&config).unwrap()
    }
}

canbus::lin_conformance_tests!(Virtual::new());

const SLOT: Duration = Duration::from_millis(10);

fn id(raw: u8) -> LinId {
    LinId::new(raw).unwrap()
}

fn frame(raw: u8, data: &[u8]) -> LinFrame {
    LinFrame::new(id(raw), data).unwrap()
}

fn next(bus: &dyn LinBus) -> LinEvent {
    let msg = bus.recv(Some(Duration::from_secs(5))).unwrap();
    msg.expect("nothing arrived").frame
}

fn run(h: &Virtual, schedule: Schedule) -> (Arc<dyn LinBus>, ScheduleTask) {
    let master: Arc<dyn LinBus> = h.open(LinMode::Master, false).into();
    let task = schedule.run(&master).unwrap();
    (master, task)
}

#[test]
fn responses_that_are_given_once_come_first() {
    let h = Virtual::new();
    let (master, slave) = (h.open(LinMode::Master, false), h.open(LinMode::Slave, true));
    slave.set_response(&frame(0x3D, &[9])).unwrap();
    let once = [frame(0x3D, &[1]), frame(0x3D, &[2])];
    slave.respond_once(id(0x3D), &[frame(0x3D, &[7])]).unwrap();
    slave.respond_once(id(0x3D), &once).unwrap();
    for expected in [1, 2, 9, 9] {
        master.send_header(id(0x3D), None).unwrap();
        assert_eq!(next(&*master), frame(0x3D, &[expected]).into());
        let own = slave.recv(Some(SLOT)).unwrap().unwrap();
        assert_eq!(own.direction, Direction::Tx);
    }
    let wrong = slave.respond_once(id(0x3C), &once).unwrap_err();
    assert_eq!(wrong.kind(), ErrorKind::InvalidInput);
    let wrong = master.respond_once(id(0x3D), &once).unwrap_err();
    assert_eq!(wrong.kind(), ErrorKind::Unsupported);
}

#[test]
fn slaves_that_answer_differently_collide() {
    let h = Virtual::new();
    let master = h.open(LinMode::Master, false);
    let slaves = [1, 2].map(|_| h.open(LinMode::Slave, false));
    for slave in &slaves {
        slave.set_response(&frame(6, &[1])).unwrap();
    }
    master.send_header(id(6), None).unwrap();
    assert_eq!(next(&*master), frame(6, &[1]).into());
    slaves[1].set_response(&frame(6, &[2])).unwrap();
    master.send_header(id(6), None).unwrap();
    let LinEvent::Error(error) = next(&*master) else {
        panic!("no collision");
    };
    assert_eq!(
        (error.kind(), error.id()),
        (LinErrorKind::Checksum, Some(id(6)))
    );
}

#[test]
fn sporadic_frames_are_sent_once_after_a_change() {
    let h = Virtual::new();
    let slave = h.open(LinMode::Slave, false);
    let schedule = Schedule::new()
        .publish(frame(1, &[0]), SLOT)
        .sporadic([frame(2, &[0]), frame(3, &[0])], SLOT);
    assert_eq!(schedule.len(), 2);
    let (_master, task) = run(&h, schedule);
    for _ in 0..3 {
        assert_eq!(next(&*slave), frame(1, &[0]).into());
    }
    // The first one in the list goes first.
    task.update(&frame(3, &[3])).unwrap();
    task.update(&frame(2, &[2])).unwrap();
    let mut sporadic = Vec::new();
    for _ in 0..8 {
        let event = next(&*slave);
        if event.id() != Some(id(1)) {
            sporadic.push(event);
        }
    }
    let expected = [frame(2, &[2]), frame(3, &[3])].map(LinEvent::from);
    // The second change may be too late for the first slot.
    sporadic.sort_by_key(LinEvent::id);
    assert_eq!(sporadic, expected);
}

#[test]
fn frames_go_between_the_slots() {
    let h = Virtual::new();
    let slave = h.open(LinMode::Slave, false);
    slave.set_response(&frame(0x3D, &[5])).unwrap();
    let schedule = Schedule::new()
        .publish(frame(1, &[1]), SLOT)
        .publish(frame(2, &[2]), SLOT);
    let (_master, task) = run(&h, schedule);
    let between = task.between();
    thread::scope(|s| {
        for _ in 0..2 {
            s.spawn(|| {
                between.publish(&frame(0x3C, &[4])).unwrap();
                between.send_header(id(0x3D), None).unwrap();
            });
        }
    });
    assert_eq!(next(&between), frame(0x3D, &[5]).into());
    let mut seen = Vec::new();
    while let Some(msg) = slave.recv(Some(Duration::ZERO)).unwrap() {
        seen.push(msg.frame.id().unwrap());
    }
    // The schedule goes on, one slot after the other, and is never left out.
    let normal: Vec<_> = seen.iter().filter(|id| !id.is_diagnostic()).collect();
    assert!(normal.windows(2).all(|pair| pair[0] != pair[1]), "{seen:?}");
    let pairs = seen.windows(2);
    assert!(
        pairs
            .into_iter()
            .all(|pair| !(pair[0].is_diagnostic() && pair[1].is_diagnostic())),
        "{seen:?}"
    );
    assert_eq!(seen.iter().filter(|id| id.is_diagnostic()).count(), 2);

    task.stop();
    let late = between.publish(&frame(0x3C, &[4])).unwrap_err();
    assert_eq!(late.kind(), ErrorKind::Closed);
}
