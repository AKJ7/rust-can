//! The threaded async adapter with buses that misbehave, and the stream adapters.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::time::Duration;

use canbus::{
    AsyncBus, AsyncBusExt, Bus, BusConfig, BusInfo, DataFrame, Error, ErrorKind, Filter, Frame,
    Message, Protocol, Result, Threaded, id, open_async,
};
use futures_util::{SinkExt, StreamExt};
use tokio::time::timeout;

fn frame(n: u16) -> Frame {
    DataFrame::new(id::standard(n).unwrap(), &[])
        .unwrap()
        .into()
}

/// A bus whose transmit queue is always full, and whose `recv` fails twice, then
/// delivers a frame, then reports that the adapter is gone.
struct Broken {
    info: BusInfo,
    calls: AtomicU32,
    dropped: Arc<AtomicBool>,
}

impl Broken {
    fn new() -> (Self, Arc<AtomicBool>) {
        let dropped = Arc::new(AtomicBool::new(false));
        let bus = Self {
            info: BusInfo::new("broken", "", Protocol::Classic),
            calls: AtomicU32::new(0),
            dropped: Arc::clone(&dropped),
        };
        (bus, dropped)
    }
}

impl Drop for Broken {
    fn drop(&mut self) {
        self.dropped.store(true, Ordering::SeqCst);
    }
}

impl Bus for Broken {
    fn info(&self) -> &BusInfo {
        &self.info
    }

    fn send(&self, _: &Frame, timeout: Option<Duration>) -> Result<()> {
        std::thread::sleep(timeout.expect("would block forever"));
        Err(Error::new(ErrorKind::Timeout, "full"))
    }

    fn recv(&self, _: Option<Duration>) -> Result<Option<Message>> {
        match self.calls.fetch_add(1, Ordering::SeqCst) {
            0 | 1 => Err(Error::new(ErrorKind::Operation, "glitch")),
            2 => Ok(Some(Message::now(frame(7)))),
            _ => Err(Error::new(ErrorKind::Closed, "unplugged")),
        }
    }

    fn set_filters(&self, _: &[Filter]) -> Result<()> {
        Ok(())
    }

    fn close(self: Box<Self>) -> Result<()> {
        Err(Error::new(ErrorKind::Operation, "close failed"))
    }
}

#[tokio::test]
async fn receiving_goes_on_after_errors_until_closed() {
    let bus = Threaded::new(Broken::new().0).unwrap();
    for _ in 0..2 {
        assert_eq!(bus.recv().await.unwrap_err().kind(), ErrorKind::Operation);
    }
    assert_eq!(bus.recv().await.unwrap().frame, frame(7));
    assert_eq!(bus.recv().await.unwrap_err().message(), "unplugged");
    assert_eq!(bus.recv().await.unwrap_err().kind(), ErrorKind::Closed);
}

#[tokio::test]
async fn a_blocked_send_can_be_cancelled_and_the_bus_closed() {
    let (bus, dropped) = Broken::new();
    let bus = Threaded::new(bus).unwrap();
    // Several polls long: a full queue is waited for, not reported.
    let send = timeout(Duration::from_millis(200), bus.send(&frame(1))).await;
    assert!(send.is_err(), "send must wait while the queue is full");
    // The cancelled send lets go of the bus, and closing passes on its error.
    let err = bus.close().await.unwrap_err();
    assert_eq!(err.message(), "close failed");
    assert!(dropped.load(Ordering::SeqCst));
}

#[tokio::test]
async fn dropping_closes_the_bus() {
    let (bus, dropped) = Broken::new();
    drop(Threaded::new(bus).unwrap());
    timeout(Duration::from_secs(2), async {
        while !dropped.load(Ordering::SeqCst) {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    })
    .await
    .expect("the bus stayed open");
}

#[tokio::test]
async fn new_filters_apply_to_frames_already_read() {
    let a = open_async(BusConfig::virtual_("read-ahead")).await.unwrap();
    let b = open_async(BusConfig::virtual_("read-ahead")).await.unwrap();
    a.send(&frame(1)).await.unwrap();
    a.send(&frame(2)).await.unwrap();
    // Let b's thread read both.
    tokio::time::sleep(Duration::from_millis(100)).await;
    b.set_filters(&[Filter::standard(2, 0x7FF)]).unwrap();
    assert_eq!(b.recv().await.unwrap().frame, frame(2));
}

#[tokio::test]
async fn closing_with_a_full_read_ahead_buffer() {
    let a = open_async(BusConfig::virtual_("backlog")).await.unwrap();
    let b = open_async(BusConfig::virtual_("backlog")).await.unwrap();
    for n in 0..1500 {
        a.send(&frame(n)).await.unwrap();
    }
    timeout(Duration::from_secs(2), b.close())
        .await
        .expect("close hung")
        .unwrap();
}

#[tokio::test]
async fn stream_and_sink() {
    let a = open_async(BusConfig::virtual_("stream")).await.unwrap();
    let b = open_async(BusConfig::virtual_("stream")).await.unwrap();
    let mut sink = a.sink();
    for n in 0..4 {
        sink.send(frame(n)).await.unwrap();
    }
    // A new stream each time loses nothing.
    assert_eq!(b.stream().next().await.unwrap().unwrap().frame, frame(0));
    let rest: Vec<Frame> = b.stream().take(3).map(|m| m.unwrap().frame).collect().await;
    assert_eq!(rest, [frame(1), frame(2), frame(3)]);

    let broken = Threaded::new(Broken::new().0).unwrap();
    let items: Vec<_> = broken.stream().collect().await;
    assert_eq!(items.len(), 1, "a stream ends after its first error");
    assert!(items[0].is_err());
}
