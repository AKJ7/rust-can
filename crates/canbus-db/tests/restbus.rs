//! The restbus on a virtual bus.
#![allow(clippy::float_cmp)] // values that are exact

use std::path::Path;
use std::sync::Arc;
use std::thread;
use std::time::Duration;

use canbus::{Bus, BusConfig, ErrorKind, Frame};
use canbus_db::{Database, Input, Restbus};

fn bus(channel: &str) -> Arc<dyn Bus> {
    canbus::open(BusConfig::virtual_(channel)).unwrap().into()
}

fn db() -> Database {
    let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/vehicle.dbc");
    Database::open(data).unwrap()
}

/// The frames that come within a time.
fn receive(bus: &dyn Bus, time: Duration) -> Vec<Frame> {
    thread::sleep(time);
    let messages = std::iter::from_fn(|| bus.recv(Some(Duration::ZERO)).unwrap());
    messages.map(|message| message.frame).collect()
}

#[test]
fn messages_of_a_node_are_sent() {
    let (a, b) = (bus("restbus-node"), bus("restbus-node"));
    let db = db();
    let task = Restbus::new(&db, &["Engine"]).start(&a).unwrap();
    assert_eq!(
        task.messages().collect::<Vec<_>>(),
        ["Counted", "EngineData"]
    );
    assert_eq!(task.not_sent(), ["Floats"]);

    let frames = receive(&*b, Duration::from_millis(300));
    let count = |name: &str| {
        let decoded = frames.iter().map(|frame| db.decode(frame).unwrap());
        decoded
            .filter(|decoded| decoded.message.name == name)
            .count()
    };
    // Every 10 and 20 ms, with much room for a busy computer
    let (fast, slow) = (count("EngineData"), count("Counted"));
    assert!((8..=35).contains(&fast), "{fast}");
    assert!((4..=18).contains(&slow), "{slow}");
    assert_eq!(fast + slow, frames.len());
    let first = db.decode(&frames[0]).unwrap();
    assert!(
        first
            .get("Torque")
            .is_none_or(|torque| torque.value() == 0.0)
    );

    // One value after the other, and those before stay.
    task.set("EngineData", &[("EngineSpeed", 1500.0)]).unwrap();
    task.set("EngineData", &[("Gear", "First")]).unwrap();
    receive(&*b, Duration::from_millis(30));
    let frames = receive(&*b, Duration::from_millis(100));
    let last = frames.iter().map(|frame| db.decode(frame).unwrap());
    let last = last.rev().find(|m| m.message.name == "EngineData").unwrap();
    assert_eq!(last.get("EngineSpeed").unwrap().value(), 1500.0);
    assert_eq!(last.get("Gear").unwrap().choice(), Some("First"));

    // A wrong value changes nothing.
    let error = task.set("EngineData", &[("EngineSpeed", 1e9)]).unwrap_err();
    assert_eq!(error.kind(), ErrorKind::InvalidInput);
    assert!(task.set("Multiplexed", &[("Mux", 1)]).is_err());
    task.set("EngineData", &[("Torque", 5)]).unwrap();

    assert!(task.stats("EngineData").unwrap().sent > 0);
    task.stop().unwrap();
    receive(&*b, Duration::from_millis(30));
    assert!(receive(&*b, Duration::from_millis(50)).is_empty());
}

#[test]
fn signals_wait_for_their_multiplexer() {
    let (a, b) = (bus("restbus-mux"), bus("restbus-mux"));
    let db = db();
    let task = Restbus::new(&db, &["Gateway"]).start(&a).unwrap();
    task.set("Multiplexed", &[("ValueA", 7)]).unwrap();
    task.set("Multiplexed", &[("Mux", 0)]).unwrap();
    receive(&*b, Duration::from_millis(120));
    let frames = receive(&*b, Duration::from_millis(250));
    let decoded = db.decode(frames.last().unwrap()).unwrap();
    assert_eq!(decoded.get("ValueA").unwrap().value(), 7.0);
}

#[test]
fn a_modifier_adds_counters_and_checksums() {
    let (a, b) = (bus("restbus-counter"), bus("restbus-counter"));
    let db = db();
    let (mut counter, inside) = (0, db.clone());
    let task = Restbus::new(&db, &["Engine"])
        .modifier(move |name, frame| {
            if name != "Counted" {
                return;
            }
            let message = inside.message(name).unwrap();
            let values = message.decode(frame.data());
            let mut values: Vec<(&str, Input)> = values
                .signals
                .iter()
                .map(|s| (s.signal.name.as_str(), Input::Raw(s.raw.clone())))
                .collect();
            values[1].1 = counter.into();
            values[0].1 = 0.into();
            let data = message.encode(&values).unwrap();
            values[0].1 = data.iter().fold(0, |sum: u8, byte| sum ^ byte).into();
            *frame = message.frame(&message.encode(&values).unwrap()).unwrap();
            counter = (counter + 1) % 15;
        })
        .start(&a)
        .unwrap();
    thread::sleep(Duration::from_millis(60));
    task.set("Counted", &[("Value", 1000)]).unwrap();
    let frames = receive(&*b, Duration::from_millis(400));
    let frames: Vec<_> = frames
        .iter()
        .map(|frame| db.decode(frame).unwrap())
        .collect();
    let mut sent = frames.iter().filter(|m| m.message.name == "Counted");
    let counters: Vec<f64> = sent
        .clone()
        .map(|m| m.get("Counter").unwrap().value())
        .collect();
    assert!(counters.len() > 5);
    assert!(
        counters.windows(2).all(|w| w[1] == (w[0] + 1.0) % 15.0),
        "{counters:?}"
    );
    assert_eq!(
        sent.next_back().unwrap().get("Value").unwrap().value(),
        1000.0
    );
}

#[test]
fn an_unknown_node_is_an_error() {
    let error = Restbus::new(&db(), &["Nobody"])
        .start(&bus("restbus-x"))
        .unwrap_err();
    assert_eq!(error.kind(), ErrorKind::InvalidInput);
}
