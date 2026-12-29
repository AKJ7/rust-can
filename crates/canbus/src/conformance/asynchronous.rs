//! The conformance suite for async buses.
//!
//! ```ignore
//! canbus::async_conformance_tests!(MyAsyncHarness::new());
//! ```

use std::future::Future;
use std::sync::Arc;
use std::sync::atomic::{AtomicU16, Ordering};
use std::time::Duration;

use tokio::time::timeout;

use super::{ARRIVAL_TIMEOUT, ext_frame, std_frame};
use crate::{
    AsyncBus, Capabilities, Direction, DynAsyncBus, ErrorClass, ErrorFrame, ErrorKind, FdFrame,
    Filter, Frame, Message, Periodic, Protocol, id,
};

/// How long a check waits for a frame that should not arrive.
const QUIET: Duration = Duration::from_millis(300);

/// A test setup that opens async buses on one shared medium.
pub trait AsyncHarness {
    /// Opens a bus, under the same rules as [`Harness::open`](super::Harness::open).
    fn open(&self, receive_own_messages: bool) -> impl Future<Output = Box<dyn DynAsyncBus>>;
}

/// Runs a check in a tokio runtime with several threads.
pub fn block_on(check: impl Future<Output = ()>) {
    tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .expect("can't start tokio")
        .block_on(check);
}

async fn send(bus: &impl AsyncBus, frame: &Frame) {
    timeout(ARRIVAL_TIMEOUT, bus.send(frame))
        .await
        .expect("send did not finish")
        .expect("send failed");
}

async fn recv(bus: &impl AsyncBus) -> Message {
    timeout(ARRIVAL_TIMEOUT, bus.recv())
        .await
        .expect("frame did not arrive")
        .expect("recv failed")
}

/// Receives frames until none arrives for a while.
async fn drain(bus: &impl AsyncBus) -> Vec<Frame> {
    let mut frames = Vec::new();
    while let Ok(msg) = timeout(QUIET, bus.recv()).await {
        frames.push(msg.expect("recv failed").frame);
    }
    frames
}

/// Frames arrive on another bus, unchanged, as received, in order.
pub async fn send_and_receive(h: &impl AsyncHarness) {
    let (a, b) = (h.open(false).await, h.open(false).await);
    let sent = [
        std_frame(0x100, &[1; 8]),
        ext_frame(0x1_0000, &[2]),
        std_frame(0x7FF, &[]),
    ];
    for frame in &sent {
        send(&a, frame).await;
    }
    for frame in &sent {
        let msg = recv(&b).await;
        assert_eq!(&msg.frame, frame, "frames must arrive unchanged, in order");
        assert_eq!(msg.direction, Direction::Rx);
    }
}

/// `recv_batch` receives the same messages as `recv`, in the same order.
pub async fn batches(h: &impl AsyncHarness) {
    let (a, b) = (h.open(false).await, h.open(false).await);
    let sent: Vec<Frame> = (0..60u16)
        .map(|i| std_frame(0x100 + i, &i.to_le_bytes()))
        .collect();
    b.set_filters(&[Filter::standard(0x101, 0x701)])
        .expect("set_filters failed");
    for frame in &sent {
        send(&a, frame).await;
    }
    let (mut messages, count) = (Vec::new(), sent.len() / 2);
    while messages.len() < count {
        let max = (count - messages.len()).min(7);
        let before = messages.len();
        let new = timeout(ARRIVAL_TIMEOUT, b.recv_batch(&mut messages, max))
            .await
            .expect("a frame did not arrive")
            .expect("recv_batch failed");
        assert!((1..=max).contains(&new), "asked for {max}, got {new}");
        assert_eq!(messages.len() - before, new, "a wrong count");
        if messages.len() < count {
            messages.push(recv(&b).await);
        }
    }
    let got: Vec<Frame> = messages.drain(..).map(|m| m.frame).collect();
    let odd: Vec<Frame> = sent.iter().skip(1).step_by(2).cloned().collect();
    assert_eq!(got, odd, "frames received in batches");
    let rest = timeout(QUIET, b.recv_batch(&mut messages, 10)).await;
    assert!(rest.is_err(), "received {messages:?} as well");
    b.stats().expect("stats failed");
}

/// Filters pass only matching frames, and no filters pass everything.
pub async fn filters(h: &impl AsyncHarness) {
    let (a, b) = (h.open(false).await, h.open(false).await);
    let frames = [
        std_frame(0x105, &[1]),
        std_frame(0x205, &[2]),
        ext_frame(0x105, &[3]),
    ];
    b.set_filters(&[Filter::standard(0x100, 0x7F0)])
        .expect("set_filters failed");
    for frame in &frames {
        send(&a, frame).await;
    }
    assert_eq!(drain(&b).await, frames[..1], "filtered frames");

    b.set_filters(&[]).expect("set_filters failed");
    for frame in &frames {
        send(&a, frame).await;
    }
    assert_eq!(drain(&b).await, frames, "without filters everything passes");
}

/// A bus receives its own frames, as `Tx`, only when asked to.
pub async fn own_messages(h: &impl AsyncHarness) {
    let frame = std_frame(0x55, &[5]);
    let quiet = h.open(false).await;
    send(&quiet, &frame).await;
    assert!(
        timeout(QUIET, quiet.recv()).await.is_err(),
        "a bus opened without own messages received its own frame"
    );

    let echo = h.open(true).await;
    if echo
        .info()
        .capabilities
        .contains(Capabilities::OWN_MESSAGES)
    {
        send(&echo, &frame).await;
        let msg = recv(&echo).await;
        assert_eq!((msg.frame, msg.direction), (frame, Direction::Tx));
    }
}

/// FD frames round-trip on FD buses and are refused on classic ones; error frames are
/// always refused.
pub async fn frame_kinds(h: &impl AsyncHarness) {
    let (a, b) = (h.open(false).await, h.open(false).await);
    let frame: Frame = FdFrame::new(id::extended(0x1ABC).unwrap(), &[0xA5; 64])
        .unwrap()
        .with_brs(true)
        .into();
    if a.info().protocol >= Protocol::Fd {
        send(&a, &frame).await;
        assert_eq!(recv(&b).await.frame, frame);
    } else {
        let err = a
            .send(&frame)
            .await
            .expect_err("a classic bus accepted an FD frame");
        assert!(
            matches!(err.kind(), ErrorKind::InvalidInput | ErrorKind::Unsupported),
            "an FD frame on a classic bus gave {err}"
        );
    }
    let err = a
        .send(&ErrorFrame::new(ErrorClass::BUS_OFF).into())
        .await
        .expect_err("an error frame was sent");
    assert_eq!(err.kind(), ErrorKind::InvalidInput);
}

/// Dropping `recv` futures, before or after a frame arrives, loses no frame.
pub async fn cancelled_recv_loses_nothing(h: &impl AsyncHarness) {
    let (a, b) = (h.open(false).await, h.open(false).await);
    let count = 2000u16;
    let last_received = AtomicU16::new(0);
    let sender = async {
        for i in 0..count {
            send(&a, &std_frame(0x100, &i.to_le_bytes())).await;
            // Receive queues are finite, so don't get further ahead than any would hold.
            while i - last_received.load(Ordering::Relaxed) >= 64 {
                tokio::task::yield_now().await;
            }
        }
    };
    let mut cancelled = 0u32;
    let receiver = async {
        for i in 0..count {
            let want = std_frame(0x100, &i.to_le_bytes());
            let deadline = tokio::time::Instant::now() + ARRIVAL_TIMEOUT;
            let msg = loop {
                tokio::select! {
                    biased;
                    msg = b.recv() => break msg.expect("recv failed"),
                    // Ready after one more poll, so this often wins the race.
                    () = tokio::task::yield_now() => cancelled += 1,
                }
                assert!(
                    tokio::time::Instant::now() < deadline,
                    "frame {i} went missing"
                );
            };
            assert_eq!(msg.frame, want, "a frame went missing");
            last_received.store(i, Ordering::Relaxed);
        }
    };
    tokio::join!(sender, receiver);
    assert!(
        cancelled > 0,
        "no recv was cancelled, so nothing was tested"
    );
}

/// Periodic frames arrive until stopped, and the bus that sends them doesn't receive them.
pub async fn periodic(h: &impl AsyncHarness) {
    let (a, b) = (h.open(false).await, h.open(false).await);
    let a: Arc<dyn DynAsyncBus> = a.into();
    let frame = std_frame(0x101, &[1]);
    let period = Duration::from_millis(20);
    let start = tokio::time::Instant::now();
    let task = Periodic::start_async(&a, std::slice::from_ref(&frame), period)
        .spawn()
        .expect("can't send periodically");
    for _ in 0..5 {
        assert_eq!(recv(&b).await.frame, frame);
    }
    task.stop().expect("stop failed");
    // Those from before may still be on their way, as many as the time allowed.
    let sent = start.elapsed().as_millis() / period.as_millis() + 1;
    let rest = timeout(ARRIVAL_TIMEOUT, drain(&b)).await;
    let rest = rest.expect("a stopped task still sends").len();
    assert!(5 + rest as u128 <= sent, "a stopped task still sends");
    assert!(
        timeout(Duration::from_millis(20), a.dyn_recv())
            .await
            .is_err(),
        "a bus opened without own messages received its own periodic frames"
    );
}

/// Closing a bus succeeds and leaves the others working.
pub async fn close(h: &impl AsyncHarness) {
    let (a, b, c) = (
        h.open(false).await,
        h.open(false).await,
        h.open(false).await,
    );
    timeout(ARRIVAL_TIMEOUT, b.close())
        .await
        .expect("close did not finish")
        .expect("close failed");
    let frame = std_frame(0x77, &[7]);
    send(&a, &frame).await;
    assert_eq!(recv(&c).await.frame, frame);
}

/// Generates one `#[test]` per async conformance check, each with a fresh harness from
/// `$harness`, in a module named `async_conformance`.
#[macro_export]
macro_rules! async_conformance_tests {
    ($harness:expr) => {
        mod async_conformance {
            #[allow(unused_imports)]
            use super::*;

            $crate::async_conformance_tests!(@tests $harness;
                send_and_receive, batches, filters, own_messages, frame_kinds,
                cancelled_recv_loses_nothing, periodic, close);
        }
    };
    (@tests $harness:expr; $($check:ident),*) => {
        $(
            #[test]
            fn $check() {
                use $crate::conformance::asynchronous;
                asynchronous::block_on(async { asynchronous::$check(&$harness).await });
            }
        )*
    };
}
