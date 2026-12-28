//! Periodic sending by the software scheduler, on the virtual bus.
#![cfg(feature = "virtual")]

use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use canbus::{
    Bus, BusConfig, BusState, DataFrame, ErrorKind, FdFrame, Frame, IdExt as _, Message, Periodic,
    id,
};

const MS: Duration = Duration::from_millis(1);

fn bus(channel: &str) -> Arc<dyn Bus> {
    canbus::open(BusConfig::virtual_(channel)).unwrap().into()
}

fn frame(id: u16, data: &[u8]) -> Frame {
    DataFrame::new(id::standard(id).unwrap(), data)
        .unwrap()
        .into()
}

fn receive_all(bus: &dyn Bus) -> Vec<Message> {
    std::iter::from_fn(|| bus.recv(Some(Duration::ZERO)).unwrap()).collect()
}

#[test]
fn invalid_input() {
    let bus = bus("p-invalid");
    let kind = |frames: &[Frame], period| {
        let spawned = Periodic::start(&bus, frames, period).spawn();
        spawned.unwrap_err().kind()
    };
    let fd = FdFrame::new(id::standard(1).unwrap(), &[]).unwrap().into();
    assert_eq!(kind(&[], MS), ErrorKind::InvalidInput);
    assert_eq!(
        kind(&[frame(1, &[])], Duration::ZERO),
        ErrorKind::InvalidInput
    );
    assert_eq!(kind(&[fd], MS), ErrorKind::InvalidInput);

    let task = Periodic::start(&bus, &[frame(1, &[])], MS).spawn().unwrap();
    assert!(!task.is_on_adapter());
    let err = task.update(&[frame(1, &[]), frame(2, &[])]).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::InvalidInput);
}

#[test]
fn a_duration_gives_a_number_of_frames() {
    let (a, b) = (bus("p-duration"), bus("p-duration"));
    let task = Periodic::start(&a, &[frame(1, &[]), frame(2, &[])], 40 * MS)
        .duration(180 * MS)
        .spawn()
        .unwrap();
    assert!(task.is_running());
    thread::sleep(400 * MS);
    let ids: Vec<u32> = receive_all(&*b)
        .iter()
        .map(|m| m.frame.id().unwrap().as_raw())
        .collect();
    // At 0, 40, 80, 120 and 160 ms, or fewer on a computer that is too busy.
    assert!((1..=5).contains(&ids.len()), "{ids:?}");
    assert_eq!(ids, [1, 2, 1, 2, 1][..ids.len()]);
    assert!(!task.is_running());
    assert_eq!(task.stats().unwrap().sent, ids.len() as u64);
    let err = task.update(&[frame(1, &[]), frame(2, &[])]).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Closed);
}

#[test]
fn a_modifier_counts() {
    let (a, b) = (bus("p-modifier"), bus("p-modifier"));
    let _task = Periodic::start(&a, &[frame(1, &[0])], MS)
        .modifier(|f| *f = frame(1, &[f.data()[0].wrapping_add(1)]))
        .spawn()
        .unwrap();
    for n in 1..20 {
        let msg = b.recv(Some(1000 * MS)).unwrap().unwrap();
        assert_eq!(msg.frame.data(), [n]);
    }
}

#[test]
fn a_panicking_modifier_ends_only_its_own_task() {
    let (a, b) = (bus("p-panic"), bus("p-panic"));
    let good = Periodic::start(&a, &[frame(1, &[])], MS).spawn().unwrap();
    let bad = Periodic::start(&a, &[frame(2, &[])], MS)
        .modifier(|_| panic!("on purpose"))
        .spawn()
        .unwrap();
    thread::sleep(50 * MS);
    receive_all(&*b);
    assert!(b.recv(Some(1000 * MS)).unwrap().is_some());
    assert!(good.is_running());
    assert!(!bad.is_running());
}

/// Tasks can be started and stopped while others run, and nothing is sent after `stop`
/// or a drop, nor anything old after `update`.
#[test]
fn many_tasks_on_one_thread() {
    let (a, b) = (bus("p-many"), bus("p-many"));
    let tasks: Vec<_> = (0..500)
        .map(|n| {
            Periodic::start(&a, &[frame(n, &[0])], 20 * MS)
                .spawn()
                .unwrap()
        })
        .collect();
    #[cfg(target_os = "linux")]
    {
        let threads = std::fs::read_dir("/proc/self/task")
            .unwrap()
            .filter_map(|t| std::fs::read_to_string(t.ok()?.path().join("comm")).ok())
            .filter(|name| name.starts_with("canbus-periodic"))
            .count();
        // Those of other tests, too.
        assert!(threads < 20, "{threads} threads");
    }
    thread::sleep(100 * MS);
    for (n, task) in (0..).zip(&tasks) {
        task.update(&[frame(n, &[1])]).unwrap();
        assert!(task.stats().unwrap().sent > 0);
    }
    receive_all(&*b);
    thread::sleep(100 * MS);
    let received = receive_all(&*b);
    assert!(received.len() >= 500, "{}", received.len());
    assert!(received.iter().all(|m| m.frame.data() == [1]));
    drop(tasks);
    receive_all(&*b);
    assert!(b.recv(Some(50 * MS)).unwrap().is_none());
}

/// A task with a long period must not delay one that is started later, and stopping it
/// must not take until it is due.
#[test]
fn long_periods_do_not_get_in_the_way() {
    let (a, b) = (bus("p-long"), bus("p-long"));
    let hour = Duration::from_secs(3600);
    let long = Periodic::start(&a, &[frame(1, &[])], hour).spawn().unwrap();
    b.recv(Some(1000 * MS)).unwrap().unwrap();
    let start = Instant::now();
    let _short = Periodic::start(&a, &[frame(2, &[])], 5 * MS)
        .spawn()
        .unwrap();
    for _ in 0..5 {
        assert_eq!(
            b.recv(Some(1000 * MS)).unwrap().unwrap().frame,
            frame(2, &[])
        );
    }
    long.stop().unwrap();
    assert!(start.elapsed() < Duration::from_secs(5));
}

#[test]
fn failures_are_counted_and_sending_goes_on() {
    let (a, b) = (bus("p-fail"), bus("p-fail"));
    a.set_state(BusState::ListenOnly).unwrap();
    let task = Periodic::start(&a, &[frame(1, &[])], MS).spawn().unwrap();
    thread::sleep(50 * MS);
    let stats = task.stats().unwrap();
    assert!(stats.failed > 0 && stats.sent == 0, "{stats:?}");
    a.set_state(BusState::Active).unwrap();
    assert!(b.recv(Some(1000 * MS)).unwrap().is_some());
}

#[test]
fn closing_the_bus_ends_its_tasks() {
    let (a, b) = (bus("p-close"), bus("p-close"));
    let task = Periodic::start(&a, &[frame(1, &[])], MS).spawn().unwrap();
    b.recv(Some(1000 * MS)).unwrap().unwrap();
    drop(a);
    thread::sleep(100 * MS);
    assert!(!task.is_running());
    receive_all(&*b);
    assert!(b.recv(Some(20 * MS)).unwrap().is_none());
    task.stop().unwrap();
}

/// Not a check, as it depends on the computer: prints how precise periods are.
///
/// `cargo test --release -p rust-can --test periodic -- --ignored --nocapture jitter`
#[test]
#[ignore = "a benchmark"]
fn jitter() {
    for (tasks, period) in [(1, MS), (1, 10 * MS), (500, 10 * MS)] {
        let (a, b) = (bus("p-jitter"), bus("p-jitter"));
        let running: Vec<_> = (0..tasks)
            .map(|n| {
                Periodic::start(&a, &[frame(n, &[])], period)
                    .spawn()
                    .unwrap()
            })
            .collect();
        // Not so long that the receive queue overflows.
        thread::sleep(Duration::from_secs(1));
        let latest = running.iter().map(|t| t.stats().unwrap().max_lateness);
        let latest = latest.max().unwrap();
        drop(running);
        let times: Vec<u64> = receive_all(&*b)
            .iter()
            .filter(|m| m.frame.id() == frame(0, &[]).id())
            .map(|m| m.timestamp.as_nanos())
            .collect();
        #[allow(clippy::cast_possible_truncation)] // milliseconds
        let period_nanos = period.as_nanos() as u64;
        let mut errors: Vec<u64> = times
            .windows(2)
            .map(|w| (w[1] - w[0]).abs_diff(period_nanos))
            .collect();
        errors.sort_unstable();
        let at = |percent: usize| errors[(errors.len() - 1) * percent / 100] / 1000;
        println!(
            "{tasks:3} tasks every {period:?}: {} frames, period off by {} µs (median), \
             {} µs (99%), {} µs (worst); latest {latest:?}",
            times.len(),
            at(50),
            at(99),
            at(100),
        );
    }
}
