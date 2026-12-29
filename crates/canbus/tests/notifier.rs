//! The notifier and its listeners, on the virtual bus.
#![cfg(feature = "virtual")]

use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex, mpsc};
use std::thread;
use std::time::{Duration, Instant};

use canbus::{
    BufferedReader, Bus, BusConfig, BusInfo, Channel, DataFrame, Error, ErrorClass, ErrorFrame,
    ErrorKind, FdFrame, Filter, Frame, Listener, Message, Notifier, Protocol, Redirect, Result,
    Source, id,
};

const SECOND: Option<Duration> = Some(Duration::from_secs(1));

fn bus(channel: &str) -> Arc<dyn Bus> {
    canbus::open(BusConfig::virtual_(channel)).unwrap().into()
}

fn frame(n: u32) -> Frame {
    DataFrame::new(id::extended(n).unwrap(), &[])
        .unwrap()
        .into()
}

fn frames(reader: &BufferedReader) -> Vec<Frame> {
    std::iter::from_fn(|| reader.recv(Some(Duration::ZERO)))
        .map(|m| m.frame)
        .collect()
}

/// Records everything it is told.
#[derive(Clone, Default)]
struct Recorder(Arc<Mutex<Vec<String>>>);

impl Recorder {
    fn add(&self, entry: String) {
        self.0.lock().unwrap().push(entry);
    }

    fn entries(&self) -> Vec<String> {
        self.0.lock().unwrap().clone()
    }

    fn wait_for(&self, entry: &str) {
        let deadline = Instant::now() + Duration::from_secs(5);
        while !self.entries().iter().any(|e| e == entry) {
            assert!(Instant::now() < deadline, "{:?}", self.entries());
            thread::sleep(Duration::from_millis(1));
        }
    }
}

impl Listener for Recorder {
    fn on_message(&mut self, _: &Message) {
        unreachable!("on_message_from is implemented");
    }

    fn on_message_from(&mut self, source: Source<'_>, msg: &Message) {
        let channel = msg.channel.as_ref().map(Channel::to_string);
        self.add(format!("{} {channel:?} {:?}", source.index, msg.frame));
    }

    fn on_error(&mut self, error: &Error) {
        self.add(error.message().to_owned());
    }

    fn stop(&mut self) -> Result<()> {
        self.add("stop".to_owned());
        Ok(())
    }
}

/// A bus that yields the given results, then nothing.
struct Scripted {
    info: BusInfo,
    results: Mutex<Vec<Result<Message>>>,
}

fn scripted(mut results: Vec<Result<Message>>) -> Arc<dyn Bus> {
    results.reverse();
    Arc::new(Scripted {
        info: BusInfo::new("scripted", "script", Protocol::Classic),
        results: Mutex::new(results),
    })
}

impl Bus for Scripted {
    fn info(&self) -> &BusInfo {
        &self.info
    }

    fn send(&self, _: &Frame, _: Option<Duration>) -> Result<()> {
        Err(Error::new(ErrorKind::Timeout, "full"))
    }

    fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message>> {
        let next = self.results.lock().unwrap().pop();
        if next.is_none() {
            thread::sleep(timeout.unwrap());
        }
        next.transpose()
    }

    fn set_filters(&self, _: &[Filter]) -> Result<()> {
        Ok(())
    }
}

#[test]
fn every_listener_gets_every_message_in_order() {
    let other = bus("fan-out");
    let (inline, queued) = (BufferedReader::new(), BufferedReader::new());
    let count = Arc::new(AtomicU32::new(0));
    let notifier = Notifier::new([bus("fan-out")])
        .with_inline(inline.clone())
        .with(queued.clone())
        .with({
            let count = Arc::clone(&count);
            move |_: &Message| {
                count.fetch_add(1, Ordering::Relaxed);
            }
        })
        .start()
        .unwrap();
    let sent: Vec<Frame> = (0..1000).map(frame).collect();
    for frame in &sent {
        other.send(frame, None).unwrap();
    }
    // Until all were received; stopping only waits for the listeners.
    for frame in &sent {
        assert_eq!(&inline.recv(SECOND).unwrap().frame, frame);
    }
    assert!(!queued.is_stopped());
    notifier.stop().unwrap();
    assert_eq!(frames(&queued), sent);
    assert_eq!(count.load(Ordering::Relaxed), 1000);
    assert!(inline.is_stopped());
    assert!(inline.recv(None).is_none());
}

#[test]
fn messages_say_which_bus_they_are_from() {
    let recorder = Recorder::default();
    let notifier = Notifier::new([
        bus("from-a"),
        // Its messages have no channel.
        scripted(vec![Ok(Message::now(frame(2)))]),
    ])
    .with(recorder.clone())
    .start()
    .unwrap();
    bus("from-a").send(&frame(1), None).unwrap();
    recorder.wait_for("0 Some(\"from-a\") Data(DataFrame(00000001#))");
    recorder.wait_for("1 Some(\"script\") Data(DataFrame(00000002#))");
    notifier.stop().unwrap();
    assert_eq!(recorder.entries().last().unwrap(), "stop");
}

#[test]
fn errors_are_reported_and_a_closed_bus_leaves_the_others() {
    let recorder = Recorder::default();
    let notifier = Notifier::new([
        scripted(vec![
            Err(Error::new(ErrorKind::Operation, "glitch")),
            Ok(Message::now(frame(1))),
            Err(Error::new(ErrorKind::Closed, "unplugged")),
            Ok(Message::now(frame(2))),
        ]),
        bus("survivor"),
    ])
    .with_inline(recorder.clone())
    .start()
    .unwrap();
    recorder.wait_for("unplugged");
    assert_eq!(recorder.entries().len(), 3, "{:?}", recorder.entries());
    assert_eq!(notifier.open_buses(), 1);
    bus("survivor").send(&frame(3), None).unwrap();
    recorder.wait_for("1 Some(\"survivor\") Data(DataFrame(00000003#))");
    notifier.stop().unwrap();
}

#[test]
fn a_slow_listener_misses_messages_and_hears_of_it() {
    /// Handles messages only once allowed to.
    struct Slow(mpsc::Receiver<()>, Recorder);
    impl Listener for Slow {
        fn on_message(&mut self, _: &Message) {
            self.1.add("start".to_owned());
            let _ = self.0.recv();
            self.1.add("message".to_owned());
        }
        fn on_error(&mut self, error: &Error) {
            self.1.on_error(error);
        }
    }

    let other = bus("slow");
    let (go, gate) = mpsc::channel();
    let recorder = Recorder::default();
    let fast = BufferedReader::new();
    let notifier = Notifier::new([bus("slow")])
        .with(Slow(gate, recorder.clone()))
        .with_inline(fast.clone())
        .queue_size(10)
        .start()
        .unwrap();
    other.send(&frame(0), None).unwrap();
    recorder.wait_for("start");
    for n in 1..100 {
        other.send(&frame(n), None).unwrap();
    }
    for _ in 0..100 {
        assert!(fast.recv(SECOND).is_some(), "a slow listener blocks others");
    }
    // It has one, and ten wait.
    assert_eq!(notifier.missed(), 89);
    drop(go);
    notifier.stop().unwrap();
    let entries = recorder.entries();
    assert!(entries.contains(&"a listener was too slow and missed 89 messages".to_owned()));
    let handled = entries.iter().filter(|e| *e == "message").count();
    assert_eq!(handled, 11);
}

#[test]
fn a_panicking_listener_is_left_out() {
    for inline in [false, true] {
        let calls = Arc::new(AtomicU32::new(0));
        let bad = {
            let calls = Arc::clone(&calls);
            move |_: &Message| {
                calls.fetch_add(1, Ordering::Relaxed);
                panic!("on purpose");
            }
        };
        let good = BufferedReader::new();
        let notifier = Notifier::new([bus("panic")]);
        let notifier = if inline {
            notifier.with_inline(bad)
        } else {
            notifier.with(bad)
        };
        let notifier = notifier.with_inline(good.clone()).start().unwrap();
        let other = bus("panic");
        for n in 0..5 {
            other.send(&frame(n), None).unwrap();
            assert!(good.recv(SECOND).is_some());
        }
        let err = notifier.stop().unwrap_err();
        assert!(err.message().contains("panicked"), "{err}");
        assert_eq!(calls.load(Ordering::Relaxed), 1);
    }
}

#[test]
fn stopping_reports_errors_and_dropping_stops() {
    struct Failing;
    impl Listener for Failing {
        fn on_message(&mut self, _: &Message) {}
        fn stop(&mut self) -> Result<()> {
            Err(Error::new(ErrorKind::Operation, "disk full"))
        }
    }
    let recorder = Recorder::default();
    let notifier = Notifier::new([bus("stop")])
        .with(Failing)
        .with(recorder.clone())
        .start()
        .unwrap();
    assert_eq!(notifier.stop().unwrap_err().message(), "disk full");
    assert_eq!(recorder.entries(), ["stop"]);

    let reader = BufferedReader::new();
    let notifier = Notifier::new([bus("stop")]).with(reader.clone()).start();
    drop(notifier);
    assert!(reader.is_stopped());
}

#[test]
fn gateways_in_both_directions_do_not_loop() {
    let own = |channel: &str| -> Arc<dyn Bus> {
        canbus::open(BusConfig::virtual_(channel).with_receive_own_messages(true))
            .unwrap()
            .into()
    };
    let (a, b) = (own("gateway-a"), own("gateway-b"));
    let to_b = Notifier::new([Arc::clone(&a)]).with(Redirect::to(Arc::clone(&b)));
    let to_a = Notifier::new([Arc::clone(&b)]).with(Redirect::to(Arc::clone(&a)));
    let (to_b, to_a) = (to_b.start().unwrap(), to_a.start().unwrap());
    let (at_a, at_b) = (bus("gateway-a"), bus("gateway-b"));
    at_a.send(&frame(1), None).unwrap();
    assert_eq!(at_b.recv(SECOND).unwrap().unwrap().frame, frame(1));
    at_b.send(&frame(2), None).unwrap();
    assert_eq!(at_a.recv(SECOND).unwrap().unwrap().frame, frame(2));
    let quiet = Some(Duration::from_millis(50));
    assert!(at_a.recv(quiet).unwrap().is_none());
    assert!(at_b.recv(quiet).unwrap().is_none());
    to_a.stop().unwrap();
    to_b.stop().unwrap();
}

#[test]
fn redirecting_what_the_other_bus_can_not_carry_is_an_error() {
    let fd = FdFrame::new(id::standard(1).unwrap(), &[0; 64]).unwrap();
    let errors = ErrorFrame::new(ErrorClass::BUS_ERROR);
    let reader = BufferedReader::new();
    let source = scripted(vec![
        Ok(Message::now(errors.into())),
        Ok(Message::now(fd.into())),
        Ok(Message::now(frame(1))),
    ]);
    let notifier = Notifier::new([source])
        .with(Redirect::to(bus("classic")))
        .with_inline(reader.clone())
        .start()
        .unwrap();
    for _ in 0..3 {
        reader.recv(SECOND).unwrap();
    }
    let err = notifier.stop().unwrap_err();
    assert!(err.message().starts_with("1 of 2 messages"), "{err}");
}

#[test]
fn redirecting_to_a_stuck_bus_waits_only_once() {
    let messages = (0..100).map(|n| Ok(Message::now(frame(n)))).collect();
    let notifier = Notifier::new([scripted(messages)])
        .with(Redirect::to(scripted(Vec::new())))
        .start()
        .unwrap();
    thread::sleep(Duration::from_millis(100));
    let err = notifier.stop().unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Timeout);
    assert!(err.message().starts_with("100 of 100"), "{err}");
}

#[test]
fn a_full_reader_drops_the_oldest() {
    let mut reader = BufferedReader::with_capacity(2);
    for n in 0..5 {
        reader.on_message(&Message::now(frame(n)));
    }
    assert_eq!((reader.len(), reader.dropped()), (2, 3));
    assert_eq!(frames(&reader), [frame(3), frame(4)]);
    let start = Instant::now();
    assert!(reader.recv(Some(Duration::from_millis(30))).is_none());
    assert!(start.elapsed() >= Duration::from_millis(30));
}

#[cfg(all(feature = "tokio", feature = "futures"))]
mod asynchronous {
    use super::*;
    use canbus::{AsyncBus as _, AsyncNotifier, open_async};
    use futures_util::StreamExt as _;

    #[tokio::test(flavor = "multi_thread")]
    async fn messages_reach_async_readers() {
        let bus = open_async(BusConfig::virtual_("async-n")).await.unwrap();
        let other = open_async(BusConfig::virtual_("async-n")).await.unwrap();
        let (reader, queued) = (BufferedReader::new(), BufferedReader::new());
        let notifier = AsyncNotifier::new([bus])
            .with_inline(reader.clone())
            .with(queued.clone())
            .start()
            .unwrap();
        let receiver = tokio::spawn(async move { reader.stream().collect::<Vec<_>>().await });
        for n in 0..100 {
            other.send(&frame(n)).await.unwrap();
        }
        for n in 0..100 {
            assert_eq!(queued.recv_async().await.unwrap().frame, frame(n));
        }
        assert_eq!((notifier.open_buses(), notifier.missed()), (1, 0));
        notifier.stop().await.unwrap();
        // Stopping ends the stream.
        assert_eq!(receiver.await.unwrap().len(), 100);
        assert!(queued.recv_async().await.is_none());
    }

    #[tokio::test]
    async fn dropping_stops() {
        let bus = open_async(BusConfig::virtual_("async-d")).await.unwrap();
        let reader = BufferedReader::new();
        let notifier = AsyncNotifier::new([bus]).with(reader.clone()).start();
        drop(notifier);
        let stopped = tokio::time::timeout(Duration::from_secs(5), reader.recv_async()).await;
        assert!(stopped.expect("the reader was not stopped").is_none());
    }
}

#[test]
fn listeners_are_told_what_the_bus_lost() {
    #[derive(Default)]
    struct Slow(Arc<Mutex<(u32, Vec<String>)>>);
    impl Listener for Slow {
        fn on_message(&mut self, _: &Message) {
            thread::sleep(Duration::from_millis(1));
            self.0.lock().unwrap().0 += 1;
        }
        fn on_error(&mut self, error: &Error) {
            self.0.lock().unwrap().1.push(error.message().to_owned());
        }
    }
    let config = || BusConfig::virtual_("notifier-losses");
    let from = config().open().unwrap();
    let bus = config().with_extra("rx_queue_size", 10).open().unwrap();
    let slow = Slow::default();
    let seen = Arc::clone(&slow.0);
    let notifier = Notifier::new([bus]).with_inline(slow).start().unwrap();
    for i in 0..200_u8 {
        let frame = DataFrame::new(id::standard(1).unwrap(), &[i]).unwrap();
        from.send(&frame.into(), None).unwrap();
    }
    thread::sleep(Duration::from_millis(500));
    notifier.stop().unwrap();
    let seen = seen.lock().unwrap();
    let lost = seen.1.iter().map(|text| {
        let number = text.split(' ').next().unwrap();
        number.parse::<u32>().expect(text)
    });
    let lost: u32 = lost.sum();
    assert!(lost > 0);
    assert_eq!(seen.0 + lost, 200, "{:?}", seen.1);
}
