//! The conformance suite: what every backend must do the same way.
//!
//! A backend implements [`Harness`] for its test setup (a simulated driver
//! library, a `vcan` interface, or real hardware on a shared bus) and generates the
//! tests with [`conformance_tests!`](crate::conformance_tests):
//!
//! ```ignore
//! canbus::conformance_tests!(MyHarness::new());
//! ```
//!
//! Each check panics with a description of what went wrong. Checks for optional
//! features (CAN FD, own messages) only run when the bus reports the capability.
//!
//! With the `tokio` feature, `conformance::asynchronous` has the same for
//! [`AsyncBus`](crate::AsyncBus), and with `lin`, `conformance::lin` for LIN buses.

// Every check panics on failure; that is how it reports.
#![allow(clippy::missing_panics_doc)]

use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use crate::{
    Bus, BusExt as _, Capabilities, DataFrame, Direction, ErrorClass, ErrorFrame, ErrorKind,
    FdFrame, Filter, Frame, Message, Periodic, Protocol, id,
};

#[cfg(feature = "tokio")]
pub mod asynchronous;
#[cfg(all(feature = "lin", any(unix, windows)))]
pub mod lin;

/// How long a check waits for a frame that should arrive.
pub const ARRIVAL_TIMEOUT: Duration = Duration::from_secs(2);

/// A test setup that opens buses on one shared medium.
pub trait Harness {
    /// Opens a bus. Every bus opened from one harness must receive what the others
    /// send. With `receive_own_messages`, the bus also receives its own frames.
    fn open(&self, receive_own_messages: bool) -> Box<dyn Bus>;
}

fn std_frame(raw: u16, data: &[u8]) -> Frame {
    DataFrame::new(id::standard(raw).unwrap(), data)
        .unwrap()
        .into()
}

fn ext_frame(raw: u32, data: &[u8]) -> Frame {
    DataFrame::new(id::extended(raw).unwrap(), data)
        .unwrap()
        .into()
}

/// Receives frames until `timeout` passes without one.
fn drain(bus: &dyn Bus, timeout: Duration) -> Vec<Frame> {
    let mut frames = Vec::new();
    while let Some(msg) = bus.recv(Some(timeout)).expect("recv failed") {
        frames.push(msg.frame);
    }
    frames
}

/// A frame sent on one bus arrives on another, unchanged, as received, in order.
pub fn send_and_receive(h: &impl Harness) {
    let (a, b) = (h.open(false), h.open(false));
    let sent: Vec<Frame> = (0..10u8)
        .map(|i| {
            if i % 2 == 0 {
                std_frame(0x100 + u16::from(i), &[i; 8])
            } else {
                ext_frame(0x1_0000 + u32::from(i), &[i])
            }
        })
        .collect();
    for frame in &sent {
        a.send(frame, Some(ARRIVAL_TIMEOUT)).expect("send failed");
    }
    let mut last = None;
    for frame in &sent {
        let msg = b
            .recv(Some(ARRIVAL_TIMEOUT))
            .expect("recv failed")
            .expect("frame did not arrive");
        assert_eq!(
            &msg.frame, frame,
            "frames must arrive unchanged and in order"
        );
        assert_eq!(msg.direction, Direction::Rx);
        if let Some(prev) = last {
            assert!(msg.timestamp >= prev, "timestamps must not go backwards");
        }
        last = Some(msg.timestamp);
    }
}

/// `recv` with a timeout and nothing to receive waits that long, then returns `None`.
pub fn recv_times_out(h: &impl Harness) {
    let bus = h.open(false);
    let timeout = Duration::from_millis(100);
    let start = Instant::now();
    assert!(bus.recv(Some(timeout)).expect("recv failed").is_none());
    let waited = start.elapsed();
    // Some timers wake a little early; none should wake a lot late.
    assert!(
        waited >= timeout.mul_f32(0.9),
        "returned after {waited:?}, before the {timeout:?} timeout"
    );
    assert!(
        waited < timeout + Duration::from_secs(1),
        "returned after {waited:?} for a {timeout:?} timeout"
    );
}

/// `recv` with a zero timeout returns at once.
pub fn recv_polls(h: &impl Harness) {
    let (a, b) = (h.open(false), h.open(false));
    let start = Instant::now();
    assert!(b.recv(Some(Duration::ZERO)).expect("recv failed").is_none());
    assert!(
        start.elapsed() < Duration::from_millis(200),
        "a poll took {:?}",
        start.elapsed()
    );

    let frame = std_frame(0x10, &[1]);
    a.send(&frame, Some(ARRIVAL_TIMEOUT)).expect("send failed");
    let deadline = Instant::now() + ARRIVAL_TIMEOUT;
    loop {
        if let Some(msg) = b.recv(Some(Duration::ZERO)).expect("recv failed") {
            assert_eq!(msg.frame, frame);
            break;
        }
        assert!(
            Instant::now() < deadline,
            "polling never returned the frame"
        );
        thread::sleep(Duration::from_millis(1));
    }
}

/// `recv_batch` receives the same messages as `recv`, in the same order, also when the two
/// alternate and with filters. It waits only for the first, and never gives more than asked.
pub fn batches(h: &impl Harness) {
    let (a, b) = (h.open(false), h.open(false));
    let mut messages = Vec::new();
    let start = Instant::now();
    let nothing = b.recv_batch(&mut messages, 10, Some(Duration::from_millis(50)));
    assert_eq!(nothing.expect("recv_batch failed"), 0);
    assert!(
        start.elapsed() >= Duration::from_millis(40),
        "recv_batch didn't wait"
    );

    let sent: Vec<Frame> = (0..60u16)
        .map(|i| std_frame(0x100 + i, &i.to_le_bytes()))
        .collect();
    let send_all = || {
        for frame in &sent {
            a.send(frame, Some(ARRIVAL_TIMEOUT)).expect("send failed");
        }
    };
    let receive = |messages: &mut Vec<Message>, count: usize| {
        while messages.len() < count {
            let before = messages.len();
            let max = (count - before).min(7);
            let new = b
                .recv_batch(messages, max, Some(ARRIVAL_TIMEOUT))
                .expect("recv_batch failed");
            assert_ne!(new, 0, "a frame did not arrive");
            assert_eq!(messages.len() - before, new, "a wrong count");
            assert!(new <= max, "asked for {max}, got {new}");
            if messages.len() < count {
                let msg = b.recv(Some(ARRIVAL_TIMEOUT)).expect("recv failed");
                messages.push(msg.expect("a frame did not arrive"));
            }
        }
    };
    send_all();
    receive(&mut messages, sent.len());
    let got: Vec<Frame> = messages.drain(..).map(|m| m.frame).collect();
    assert_eq!(got, sent, "frames received in batches");

    b.set_filters(&[Filter::standard(0x101, 0x701)])
        .expect("set_filters failed");
    send_all();
    receive(&mut messages, sent.len() / 2);
    let got: Vec<Frame> = messages.drain(..).map(|m| m.frame).collect();
    let odd: Vec<Frame> = sent.iter().skip(1).step_by(2).cloned().collect();
    assert_eq!(got, odd, "filtered frames received in batches");
    let rest = b.recv_batch(&mut messages, 10, Some(Duration::from_millis(100)));
    assert_eq!(rest.expect("recv_batch failed"), 0, "{messages:?}");
    b.stats().expect("stats failed");
}

/// Filters pass only matching identifiers of the right format; no filters pass
/// everything.
pub fn filters(h: &impl Harness) {
    let (a, b) = (h.open(false), h.open(false));
    b.set_filters(&[
        Filter::standard(0x100, 0x7F0),
        Filter::extended(0x1_0000, 0x1FFF_FF00),
    ])
    .expect("set_filters failed");
    let frames = [
        std_frame(0x105, &[1]),    // passes
        std_frame(0x205, &[2]),    // wrong identifier
        ext_frame(0x105, &[3]),    // right identifier, wrong format
        ext_frame(0x1_0042, &[4]), // passes
        std_frame(0x10F, &[5]),    // passes
    ];
    for frame in &frames {
        a.send(frame, Some(ARRIVAL_TIMEOUT)).expect("send failed");
    }
    let got = drain(&*b, Duration::from_millis(300));
    assert_eq!(
        got,
        vec![frames[0].clone(), frames[3].clone(), frames[4].clone()],
        "filtered frames"
    );

    b.set_filters(&[]).expect("set_filters failed");
    for frame in &frames {
        a.send(frame, Some(ARRIVAL_TIMEOUT)).expect("send failed");
    }
    assert_eq!(
        drain(&*b, Duration::from_millis(300)),
        frames.to_vec(),
        "without filters everything passes"
    );
}

/// With own messages asked for, a bus receives what it sent as `Tx`; without, it
/// does not.
pub fn own_messages(h: &impl Harness) {
    let quiet = h.open(false);
    let frame = std_frame(0x55, &[5]);
    quiet
        .send(&frame, Some(ARRIVAL_TIMEOUT))
        .expect("send failed");
    assert!(
        quiet
            .recv(Some(Duration::from_millis(200)))
            .expect("recv failed")
            .is_none(),
        "a bus opened without own messages received its own frame"
    );

    let echo = h.open(true);
    if !echo
        .info()
        .capabilities
        .contains(Capabilities::OWN_MESSAGES)
    {
        return;
    }
    echo.send(&frame, Some(ARRIVAL_TIMEOUT))
        .expect("send failed");
    let msg = echo
        .recv(Some(ARRIVAL_TIMEOUT))
        .expect("recv failed")
        .expect("own frame did not arrive");
    assert_eq!(msg.frame, frame);
    assert_eq!(msg.direction, Direction::Tx);
}

/// FD frames round-trip on FD buses, and are refused on classic ones.
pub fn fd_frames(h: &impl Harness) {
    let (a, b) = (h.open(false), h.open(false));
    let frame: Frame = FdFrame::new(id::extended(0x1ABC).unwrap(), &[0xA5; 64])
        .unwrap()
        .with_brs(true)
        .into();
    if a.info().protocol >= Protocol::Fd {
        a.send(&frame, Some(ARRIVAL_TIMEOUT)).expect("send failed");
        let msg = b
            .recv(Some(ARRIVAL_TIMEOUT))
            .expect("recv failed")
            .expect("FD frame did not arrive");
        assert_eq!(msg.frame, frame);
    } else {
        let err = a
            .send(&frame, Some(ARRIVAL_TIMEOUT))
            .expect_err("a classic bus accepted an FD frame");
        assert!(
            matches!(err.kind(), ErrorKind::InvalidInput | ErrorKind::Unsupported),
            "an FD frame on a classic bus gave {err}"
        );
    }
}

/// Error frames can't be sent.
pub fn error_frames_are_not_sent(h: &impl Harness) {
    let bus = h.open(false);
    let err = bus
        .send(
            &ErrorFrame::new(ErrorClass::BUS_OFF).into(),
            Some(ARRIVAL_TIMEOUT),
        )
        .expect_err("an error frame was sent");
    assert_eq!(err.kind(), ErrorKind::InvalidInput);
}

/// One thread can receive while another sends on the same bus.
pub fn concurrent_send_and_receive(h: &impl Harness) {
    let (a, b) = (h.open(false), h.open(false));
    let count = 200u16;
    thread::scope(|s| {
        let receiver = s.spawn(|| {
            (0..count)
                .map(|_| {
                    b.recv(Some(ARRIVAL_TIMEOUT))
                        .expect("recv failed")
                        .expect("frame did not arrive")
                        .frame
                })
                .collect::<Vec<_>>()
        });
        // While b's receiver waits, b also sends to a.
        for i in 0..count {
            b.send(&std_frame(0x200, &i.to_le_bytes()), Some(ARRIVAL_TIMEOUT))
                .expect("send failed");
        }
        for i in 0..count {
            a.send(&std_frame(0x100, &i.to_le_bytes()), Some(ARRIVAL_TIMEOUT))
                .expect("send failed");
        }
        let got = receiver.join().expect("receiver panicked");
        let want: Vec<_> = (0..count)
            .map(|i| std_frame(0x100, &i.to_le_bytes()))
            .collect();
        assert_eq!(got, want, "frames received while sending");
    });
    let at_a = drain(&*a, Duration::from_millis(300));
    assert_eq!(
        at_a.len(),
        usize::from(count),
        "frames sent while receiving"
    );
}

/// The message iterator yields received messages.
pub fn iterates(h: &impl Harness) {
    let (a, b) = (h.open(false), h.open(false));
    for i in 0..3u8 {
        a.send(&std_frame(0x300, &[i]), Some(ARRIVAL_TIMEOUT))
            .expect("send failed");
    }
    let got: Vec<Frame> = b
        .iter()
        .take(3)
        .map(|m| m.expect("recv failed").frame)
        .collect();
    assert_eq!(
        got,
        (0..3u8).map(|i| std_frame(0x300, &[i])).collect::<Vec<_>>()
    );
}

/// Periodic frames arrive in turn, about once a period, until stopped, and the bus that
/// sends them doesn't receive them.
pub fn periodic(h: &impl Harness) {
    let (a, b) = (h.open(false), h.open(false));
    let a: Arc<dyn Bus> = a.into();
    let period = Duration::from_millis(20);
    let frames = [std_frame(0x101, &[1]), ext_frame(0x102, &[2, 2])];
    let start = Instant::now();
    let task = Periodic::start(&a, &frames, period)
        .spawn()
        .expect("can't send periodically");
    for frame in frames.iter().cycle().take(6) {
        let msg = b
            .recv(Some(ARRIVAL_TIMEOUT))
            .expect("recv failed")
            .expect("a periodic frame did not arrive");
        assert_eq!(&msg.frame, frame, "periodic frames must arrive in turn");
    }
    let elapsed = start.elapsed();
    assert!(
        elapsed >= period * 4,
        "six frames, each {period:?} after the last, took only {elapsed:?}"
    );

    let updated = [std_frame(0x101, &[3]), ext_frame(0x102, &[4, 4])];
    task.update(&updated).expect("update failed");
    drain(&*b, Duration::from_millis(5));
    let msg = b.recv(Some(ARRIVAL_TIMEOUT)).expect("recv failed");
    let msg = msg.expect("nothing arrived after an update");
    assert!(updated.contains(&msg.frame), "{:?} is not new", msg.frame);

    task.stop().expect("stop failed");
    drain(&*b, Duration::from_millis(10));
    assert!(
        b.recv(Some(period * 5)).expect("recv failed").is_none(),
        "a stopped task still sends"
    );
    assert!(
        a.recv(Some(Duration::ZERO)).expect("recv failed").is_none(),
        "a bus opened without own messages received its own periodic frames"
    );
}

/// Closing a bus succeeds and leaves the others working.
pub fn close(h: &impl Harness) {
    let (a, b, c) = (h.open(false), h.open(false), h.open(false));
    b.close().expect("close failed");
    let frame = std_frame(0x77, &[7]);
    a.send(&frame, Some(ARRIVAL_TIMEOUT))
        .expect("send failed after another bus closed");
    let msg = c
        .recv(Some(ARRIVAL_TIMEOUT))
        .expect("recv failed")
        .expect("frame did not arrive");
    assert_eq!(msg.frame, frame);
}

/// Every check, in order.
pub fn run_all(h: &impl Harness) {
    send_and_receive(h);
    recv_times_out(h);
    recv_polls(h);
    batches(h);
    filters(h);
    own_messages(h);
    fd_frames(h);
    error_frames_are_not_sent(h);
    concurrent_send_and_receive(h);
    iterates(h);
    periodic(h);
    close(h);
}

/// Generates one `#[test]` per conformance check, each with a fresh harness from
/// `$harness`, in a module named `conformance`.
#[macro_export]
macro_rules! conformance_tests {
    ($harness:expr) => {
        mod conformance {
            #[allow(unused_imports)]
            use super::*;

            $crate::conformance_tests!(@tests $harness;
                send_and_receive, recv_times_out, recv_polls, batches, filters, own_messages,
                fd_frames,                error_frames_are_not_sent, concurrent_send_and_receive, iterates, periodic, close);
        }
    };
    (@tests $harness:expr; $($check:ident),*) => {
        $(
            #[test]
            fn $check() {
                $crate::conformance::$check(&$harness);
            }
        )*
    };
}
