//! What `can hwtest` checks. Each check opens the buses anew, so that none depends on what
//! another left behind.

use std::fmt::Write as _;
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use canbus::{
    Bus, BusConfig, BusState, Capabilities, DataFrame, Direction, Error, ErrorClass, ErrorKind,
    FdFrame, Filter, Frame, Message, Periodic, Protocol, RemoteFrame, Timestamp, id,
};
use serde_json::{Map, Value, json};

use super::wire;
use crate::output::Stop;

/// How long a frame may take to arrive.
const ARRIVAL: Duration = Duration::from_secs(1);
/// How long to wait for what should not arrive.
const SILENCE: Duration = Duration::from_millis(150);
/// How many frames are on their way at a time, which every adapter has room for.
const WINDOW: usize = 8;
/// How many frames that should not arrive are taken at most, as they may never end.
const MORE: usize = 1000;
/// How long after the last frame was sent a load may go on arriving.
const BACKLOG: Duration = Duration::from_secs(5);
const PERIOD: Duration = Duration::from_millis(10);

/// Why a check did not pass.
#[derive(Debug)]
pub(super) enum Unpassed {
    Failed(String),
    Skipped(String),
}

impl From<Error> for Unpassed {
    fn from(e: Error) -> Self {
        Self::Failed(e.message().to_owned())
    }
}

/// What a check measured, by name.
pub(super) type Outcome = Result<Map<String, Value>, Unpassed>;

fn failed<T>(why: impl Into<String>) -> Result<T, Unpassed> {
    Err(Unpassed::Failed(why.into()))
}

fn skipped<T>(why: impl Into<String>) -> Result<T, Unpassed> {
    Err(Unpassed::Skipped(why.into()))
}

#[allow(clippy::unnecessary_wraps)] // as every check ends with it
fn measured<const N: usize>(values: [(&str, Value); N]) -> Outcome {
    Ok(values
        .map(|(name, value)| (name.to_owned(), value))
        .into_iter()
        .collect())
}

/// The two adapters, and how to test them.
pub(super) struct Rig {
    pub(super) configs: [BusConfig; 2],
    /// How long each check of a load takes.
    pub(super) duration: Duration,
    pub(super) stop: Stop,
}

/// One check. It runs once for each adapter: the first number is the one that it is about,
/// or that sends, and the second is the other.
pub(super) struct Check {
    pub(super) name: &'static str,
    pub(super) what: &'static str,
    pub(super) disruptive: bool,
    pub(super) run: fn(&Rig, usize, usize) -> Outcome,
}

const fn check(
    name: &'static str,
    what: &'static str,
    run: fn(&Rig, usize, usize) -> Outcome,
) -> Check {
    Check {
        name,
        what,
        disruptive: false,
        run,
    }
}

/// The first one says whether the others make sense.
pub(super) const CHECKS: &[Check] = &[
    check("silence", "nothing else is on the bus", silence),
    check("opening", "opens, closes and opens again", opening),
    check("classic_frames", "classic frames of every length", classic),
    check("identifiers", "every bit of the identifiers", identifiers),
    check("remote_frames", "remote frames of every length", remote),
    check("fd_frames", "CAN FD frames of every length", fd),
    check("load_50", "loses nothing at 50 % load", |r, a, b| {
        load(r, a, b, 50)
    }),
    check("load_90", "loses nothing at 90 % load", |r, a, b| {
        load(r, a, b, 90)
    }),
    check("timestamps", "timestamps go on as time does", timestamps),
    check(
        "own_messages",
        "receives its own only if asked",
        own_messages,
    ),
    check(
        "listen_only",
        "sends nothing when only listening",
        listen_only,
    ),
    check("filters", "filters pass what they should", filters),
    check("periodic", "sends periodically", periodic),
    Check {
        name: "bus_errors",
        what: "reports errors on the bus",
        disruptive: true,
        run: bus_errors,
    },
    Check {
        name: "bus_off",
        what: "recovers from bus-off",
        disruptive: true,
        run: bus_off,
    },
];

impl Rig {
    fn open(&self, number: usize) -> Result<Box<dyn Bus>, Unpassed> {
        self.open_with(number, |config| config)
    }

    fn open_with(
        &self,
        number: usize,
        change: impl FnOnce(BusConfig) -> BusConfig,
    ) -> Result<Box<dyn Bus>, Unpassed> {
        let config = change(
            self.configs[number]
                .clone()
                .with_receive_own_messages(false),
        );
        config
            .open()
            .or_else(|e| failed(format!("can't open the adapter: {}", e.message())))
    }

    /// The buses, the first of which sends.
    fn pair(&self, from: usize, to: usize) -> Result<[Box<dyn Bus>; 2], Unpassed> {
        // The one that receives comes first, so that what is sent is acknowledged.
        let to = self.open(to)?;
        Ok([self.open(from)?, to])
    }
}

fn standard(raw: u16, data: &[u8]) -> Result<Frame, Unpassed> {
    let frame = id::standard(raw).and_then(|id| DataFrame::new(id, data));
    Ok(frame.map_err(Error::from)?.into())
}

fn extended(raw: u32, data: &[u8]) -> Result<Frame, Unpassed> {
    let frame = id::extended(raw).and_then(|id| DataFrame::new(id, data));
    Ok(frame.map_err(Error::from)?.into())
}

/// Data that differs from frame to frame, and has every bit in both states.
fn pattern(seed: usize, length: usize) -> Vec<u8> {
    let byte = |i: usize| seed.wrapping_mul(37).wrapping_add(i * 91).to_le_bytes()[0];
    (0..length).map(byte).collect()
}

/// Receives until there were `count` frames, or none for `timeout`. Error frames don't count,
/// and are left out.
fn receive(bus: &dyn Bus, count: usize, timeout: Duration) -> Result<Vec<Message>, Unpassed> {
    let mut messages = Vec::new();
    let mut errors = 0;
    while messages.len() < count {
        match bus.recv(Some(timeout))? {
            Some(msg) if matches!(msg.frame, Frame::Error(_)) => {
                errors += 1;
                if errors > 1000 {
                    return failed(
                        "there are nothing but errors on the bus; check the cable, its termination and the bitrates",
                    );
                }
            }
            Some(msg) => messages.push(msg),
            None => break,
        }
    }
    Ok(messages)
}

/// A frame as candump writes it, but with at most eight bytes.
fn text(frame: &Frame) -> String {
    let id = match frame.id() {
        Some(canbus::Id::Standard(id)) => format!("{:03X}", id.as_raw()),
        Some(canbus::Id::Extended(id)) => format!("{:08X}", id.as_raw()),
        None => "error".to_owned(),
    };
    if let Frame::Remote(_) = frame {
        return format!("{id}#R{}", frame.dlc().unwrap_or(0));
    }
    let data = frame
        .data()
        .iter()
        .take(8)
        .fold(String::new(), |text, byte| text + &format!("{byte:02X}"));
    let more = if frame.len() > 8 { "…" } else { "" };
    let kind = if let Frame::Fd(_) = frame { "##" } else { "#" };
    format!("{id}{kind}{data}{more} ({} bytes)", frame.len())
}

/// Fails unless the same frames came in the same order.
fn compare(sent: &[Frame], got: &[Message]) -> Result<(), Unpassed> {
    if let Some(msg) = got.iter().find(|msg| msg.direction != Direction::Rx) {
        return failed(format!("{} was not marked as received", text(&msg.frame)));
    }
    if sent.iter().eq(got.iter().map(|msg| &msg.frame)) {
        return Ok(());
    }
    let mut rest: Vec<&Frame> = got.iter().map(|msg| &msg.frame).collect();
    let mut missing = Vec::new();
    for frame in sent {
        match rest.iter().position(|other| *other == frame) {
            Some(index) => drop(rest.swap_remove(index)),
            None => missing.push(frame),
        }
    }
    let count = sent.len();
    match (missing.first(), rest.first()) {
        (None, None) => failed("the frames arrived in another order"),
        (Some(first), None) => failed(format!(
            "{} of {count} frames did not arrive, the first of them {}",
            missing.len(),
            text(first)
        )),
        (None, Some(first)) if sent.contains(first) => failed(format!(
            "{} frames arrived more than once, such as {}",
            rest.len(),
            text(first)
        )),
        (None, Some(first)) => failed(format!("{} arrived, which nobody sent", text(first))),
        (Some(sent), Some(got)) => failed(format!(
            "{} was sent, and {} arrived",
            text(sent),
            text(got)
        )),
    }
}

/// Sends frames, and checks that the other adapter receives just them.
fn exchange(from: &dyn Bus, to: &dyn Bus, frames: &[Frame]) -> Result<(), Unpassed> {
    let (mut got, mut sent) = (Vec::with_capacity(frames.len()), 0);
    for window in frames.chunks(WINDOW) {
        for frame in window {
            from.send(frame, Some(ARRIVAL)).or_else(|e| {
                let why = format!("can't send {}: {}", text(frame), e.message());
                match e.kind() {
                    ErrorKind::Unsupported => skipped(why),
                    _ => failed(why),
                }
            })?;
        }
        sent += window.len();
        got.extend(receive(to, window.len(), ARRIVAL)?);
        if got.len() < sent {
            // Waiting for each of the rest would take long.
            break;
        }
    }
    got.extend(receive(to, MORE, SILENCE)?);
    compare(&frames[..sent], &got)
}

fn silence(rig: &Rig, number: usize, _: usize) -> Outcome {
    let bus = rig.open(number)?;
    // Some adapters give what arrived before they were opened.
    receive(&*bus, MORE, Duration::ZERO)?;
    let end = Instant::now() + SILENCE * 4;
    while let Some(left) = end.checked_duration_since(Instant::now()) {
        if let Some(msg) = bus.recv(Some(left))? {
            return failed(format!(
                "received {}; only the two adapters may be on the bus",
                text(&msg.frame)
            ));
        }
    }
    measured([])
}

fn opening(rig: &Rig, number: usize, other: usize) -> Outcome {
    let peer = rig.open(other)?;
    let mut longest = Duration::ZERO;
    for round in 0..3 {
        let start = Instant::now();
        let bus = rig.open(number)?;
        longest = longest.max(start.elapsed());
        exchange(&*bus, &*peer, &[standard(0x100, &[round])?])?;
        exchange(&*peer, &*bus, &[standard(0x101, &[round])?])?;
        bus.close()
            .or_else(|e| failed(format!("can't close the adapter: {}", e.message())))?;
    }
    measured([("longest_ms", json!(millis(longest)))])
}

fn classic(rig: &Rig, from: usize, to: usize) -> Outcome {
    let [from, to] = rig.pair(from, to)?;
    let mut frames = Vec::new();
    for round in 0..5 {
        for length in 0..=8 {
            let data = pattern(frames.len() + round, length);
            frames.push(standard(0x2A5, &data)?);
            frames.push(extended(0x1_2A5A, &data)?);
        }
    }
    exchange(&*from, &*to, &frames)?;
    measured([("frames", json!(frames.len()))])
}

fn identifiers(rig: &Rig, from: usize, to: usize) -> Outcome {
    let [from, to] = rig.pair(from, to)?;
    let mut frames = vec![
        standard(0, &[1])?,
        standard(0x7FF, &[2])?,
        extended(0, &[3])?,
        extended(0x7FF, &[4])?,
        extended(0x1FFF_FFFF, &[5])?,
    ];
    for bit in 0..11 {
        frames.push(standard(1 << bit, &[6, bit])?);
    }
    for bit in 0..29 {
        frames.push(extended(1 << bit, &[7, bit])?);
    }
    exchange(&*from, &*to, &frames)?;
    measured([("frames", json!(frames.len()))])
}

fn remote(rig: &Rig, from: usize, to: usize) -> Outcome {
    let [from, to] = rig.pair(from, to)?;
    let mut frames: Vec<Frame> = Vec::new();
    for dlc in 0..=8 {
        for id in [id::standard(0x321), id::extended(0x3_2100)] {
            let frame = id.and_then(|id| RemoteFrame::new(id, dlc));
            frames.push(frame.map_err(Error::from)?.into());
        }
    }
    exchange(&*from, &*to, &frames)?;
    measured([("frames", json!(frames.len()))])
}

fn fd(rig: &Rig, from: usize, to: usize) -> Outcome {
    let buses = rig.pair(from, to)?;
    for bus in &buses {
        let info = bus.info();
        if info.protocol < Protocol::Fd {
            return skipped(if info.capabilities.contains(Capabilities::FD) {
                "the bus was not opened with CAN FD, such as with @500k/2M"
            } else {
                "one of the adapters has no CAN FD"
            });
        }
    }
    let [from, to] = buses;
    let mut frames: Vec<Frame> = Vec::new();
    for length in [0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64] {
        for brs in [false, true] {
            let data = pattern(length, length);
            for id in [id::standard(0x2A5), id::extended(0x1_2A5A)] {
                let frame = id.and_then(|id| FdFrame::new(id, &data));
                frames.push(frame.map_err(Error::from)?.with_brs(brs).into());
            }
        }
    }
    exchange(&*from, &*to, &frames)?;
    measured([("frames", json!(frames.len()))])
}

/// The frame of a load test with this number.
fn numbered(number: u32) -> Result<Frame, Unpassed> {
    let mut data = [0; 8];
    data[..4].copy_from_slice(&number.to_le_bytes());
    data[4..].copy_from_slice(&number.wrapping_mul(0x9E37_79B1).to_le_bytes());
    // All have one identifier. With several, an adapter may rightly send them in another
    // order.
    standard(0x123, &data)
}

/// What became of numbered frames.
#[derive(Default)]
struct Tally {
    seen: Vec<bool>,
    last: Option<u32>,
    received: u32,
    repeated: u32,
    reordered: u32,
    changed: u32,
    errors: u32,
}

impl Tally {
    fn add(&mut self, frame: &Frame) -> Result<(), Unpassed> {
        if let Frame::Error(_) = frame {
            self.errors += 1;
            return Ok(());
        }
        let number = match frame.data() {
            [a, b, c, d, ..] => u32::from_le_bytes([*a, *b, *c, *d]),
            _ => u32::MAX,
        };
        let index = number as usize;
        if index >= self.seen.len() || numbered(number)? != *frame {
            self.changed += 1;
            return Ok(());
        }
        if self.seen[index] {
            self.repeated += 1;
            return Ok(());
        }
        self.seen[index] = true;
        self.received += 1;
        if self.last > Some(number) {
            self.reordered += 1;
        }
        self.last = self.last.max(Some(number));
        Ok(())
    }
}

/// Frames that make this load, when each is due, and how many bits they have.
fn schedule(
    duration: Duration,
    bitrate: u32,
    percent: u32,
) -> Result<(Vec<(Duration, Frame)>, u32), Unpassed> {
    // Bits per second.
    let rate = f64::from(bitrate) * f64::from(percent) / 100.0;
    let (mut frames, mut bits) = (Vec::new(), 0);
    while f64::from(bits) < duration.as_secs_f64() * rate {
        let frame = numbered(u32::try_from(frames.len()).unwrap_or(u32::MAX))?;
        let due = Duration::from_secs_f64(f64::from(bits) / rate);
        bits += wire::bits(&frame);
        frames.push((due, frame));
    }
    Ok((frames, bits))
}

fn load(rig: &Rig, from: usize, to: usize, percent: u32) -> Outcome {
    let configured = rig.configs[from].nominal_bitrate();
    let [from, to] = rig.pair(from, to)?;
    let Some(bitrate) = configured
        .or(from.info().bitrate)
        .or(to.info().bitrate)
        .filter(|bitrate| *bitrate > 0)
    else {
        return skipped("the bitrate is not known; add it, such as @500k");
    };

    let (frames, bits) = schedule(rig.duration, bitrate, percent)?;
    let start = Instant::now();
    let (sent, tally, end) = thread::scope(|scope| {
        let sender = scope.spawn(|| -> Result<u32, Unpassed> {
            let mut sent = 0;
            for (due, frame) in &frames {
                // A few that are due at once don't matter. Sleeping for each would take
                // longer than the frames do.
                let early = (start + *due).saturating_duration_since(Instant::now());
                if early > Duration::from_millis(1) {
                    thread::sleep(early);
                    if rig.stop.is_set() {
                        break;
                    }
                }
                from.send(frame, Some(ARRIVAL))
                    .or_else(|e| failed(format!("after {sent} frames: {}", e.message())))?;
                sent += 1;
            }
            Ok(sent)
        });
        let mut tally = Tally {
            seen: vec![false; frames.len()],
            ..Tally::default()
        };
        let (mut messages, mut last) = (Vec::new(), start);
        let mut deadline = None;
        let received = loop {
            // Asked before, so that what was sent last has its time.
            let over = sender.is_finished();
            if over && Instant::now() > *deadline.get_or_insert_with(|| Instant::now() + BACKLOG) {
                break Ok(());
            }
            match to.recv_batch(&mut messages, 1024, Some(ARRIVAL / 2)) {
                Ok(0) if over => break Ok(()),
                Ok(0) => continue,
                Ok(_) => last = Instant::now(),
                Err(e) => break Err(Unpassed::from(e)),
            }
            if let Err(e) = messages.drain(..).try_for_each(|msg| tally.add(&msg.frame)) {
                break Err(e);
            }
            if tally.received as usize == frames.len() {
                // Only what is too much can still come.
                match receive(&*to, MORE, SILENCE) {
                    Ok(more) if more.is_empty() => break Ok(()),
                    Ok(more) => tally.repeated += u32::try_from(more.len()).unwrap_or(u32::MAX),
                    Err(e) => break Err(e),
                }
                break Ok(());
            }
        };
        let sent = sender
            .join()
            .unwrap_or_else(|_| failed("sending panicked"))?;
        received?;
        Ok::<_, Unpassed>((sent, tally, last))
    })?;

    let lost = sent - tally.received.min(sent);
    let mut wrong = Vec::new();
    for (count, what) in [
        (lost, "were lost"),
        (tally.repeated, "came more than once"),
        (tally.reordered, "came in the wrong order"),
        (tally.changed, "were changed"),
    ] {
        if count > 0 {
            wrong.push(format!("{count} {what}"));
        }
    }
    if !wrong.is_empty() {
        let mut why = format!("of {sent} frames, {}", wrong.join(", "));
        let stats = to.stats()?;
        if let Some(dropped @ 1..) = stats.rx_dropped {
            let _ = write!(why, "; this computer dropped {dropped}");
        }
        if let Some(overruns @ 1..) = stats.rx_overruns {
            let _ = write!(why, "; the adapter reported {overruns} overruns");
        }
        return failed(why);
    }
    // Slow adapters and serial ports can't send as much. That is no loss, but has to be seen.
    let seconds = end.duration_since(start).as_secs_f64();
    let reached = f64::from(bits) / f64::from(bitrate) / seconds * 100.0;
    let mut map = measured([
        ("frames", json!(sent)),
        ("load_percent", json!(reached.min(100.0).round())),
    ])?;
    if tally.errors > 0 {
        map.insert("error_frames".into(), json!(tally.errors));
    }
    Ok(map)
}

fn timestamps(rig: &Rig, from: usize, to: usize) -> Outcome {
    let [from, to] = rig.pair(from, to)?;
    let mut times: Vec<(Timestamp, Instant)> = Vec::new();
    for number in 0..100 {
        from.send(&numbered(number)?, Some(ARRIVAL))?;
        let Some(msg) = receive(&*to, 1, ARRIVAL)?.pop() else {
            return failed("a frame did not arrive");
        };
        times.push((msg.timestamp, Instant::now()));
        thread::sleep(Duration::from_millis(5));
    }
    for (number, pair) in times.windows(2).enumerate() {
        let (before, after) = (pair[0].0.as_nanos(), pair[1].0.as_nanos());
        if after < before {
            return failed(format!(
                "frame {} is {:.3} ms older than the one before it",
                number + 2,
                millis(Duration::from_nanos(before - after))
            ));
        }
    }
    let ((first, start), (last, end)) = (times[0], times[times.len() - 1]);
    let by_adapter = Duration::from_nanos(last.as_nanos() - first.as_nanos());
    let here = end.duration_since(start);
    let difference = by_adapter.abs_diff(here);
    if difference > here / 20 + Duration::from_millis(20) {
        return failed(format!(
            "{:.1} ms passed by the timestamps, but {:.1} ms did",
            millis(by_adapter),
            millis(here)
        ));
    }
    measured([
        (
            "source",
            json!(format!("{:?}", first.source()).to_lowercase()),
        ),
        ("difference_ms", json!(millis(difference))),
    ])
}

fn own_messages(rig: &Rig, number: usize, other: usize) -> Outcome {
    let peer = rig.open(other)?;
    let frames = (0..10)
        .map(|i| standard(0x155, &[i, 0xAA]))
        .collect::<Result<Vec<_>, _>>()?;
    let bus = rig.open(number)?;
    exchange(&*bus, &*peer, &frames)?;
    if let Some(msg) = receive(&*bus, 1, SILENCE)?.first() {
        return failed(format!(
            "received its own {} without being asked",
            text(&msg.frame)
        ));
    }
    bus.close()?;

    let bus = rig.open_with(number, |config| config.with_receive_own_messages(true))?;
    if !bus.info().capabilities.contains(Capabilities::OWN_MESSAGES) {
        return skipped("it can't receive its own, and rightly doesn't");
    }
    exchange(&*bus, &*peer, &frames)?;
    let own = receive(&*bus, frames.len(), ARRIVAL)?;
    if own.iter().any(|msg| msg.direction != Direction::Tx) {
        return failed("its own frames are not marked as sent");
    }
    if !frames.iter().eq(own.iter().map(|msg| &msg.frame)) {
        return failed(format!(
            "received {} of its own {} frames",
            own.len(),
            frames.len()
        ));
    }
    measured([("frames", json!(frames.len()))])
}

fn listen_only(rig: &Rig, number: usize, other: usize) -> Outcome {
    let peer = rig.open(other)?;
    let mut bus = rig.open(number)?;
    if !bus.info().capabilities.contains(Capabilities::LISTEN_ONLY) {
        return skipped("it has no such mode, or can't change it");
    }
    match bus.set_state(BusState::ListenOnly) {
        Ok(()) => {}
        Err(e) if e.kind() == ErrorKind::Unsupported => {
            bus.close()?;
            bus = rig.open_with(number, |config| config.with_extra("listen_only", true))?;
        }
        Err(e) => return Err(e.into()),
    }
    let state = bus.state()?;
    if state != BusState::ListenOnly {
        return failed(format!(
            "its state is {state:?} after asking for listen-only"
        ));
    }
    // The peer doesn't send, as nobody would acknowledge that. This may be refused, or be
    // forgotten, but not arrive.
    let refused = bus.send(&standard(0x1AA, &[1])?, Some(SILENCE)).is_err();
    if let Some(msg) = receive(&*peer, 1, SILENCE * 2)?.first() {
        return failed(format!("{} was sent in listen-only mode", text(&msg.frame)));
    }
    bus.close()?;

    // It may have kept the frame until now.
    let bus = rig.open(number)?;
    receive(&*peer, MORE, SILENCE)?;
    exchange(&*bus, &*peer, &[standard(0x1AB, &[2])?])?;
    exchange(&*peer, &*bus, &[standard(0x1AC, &[3])?])?;
    measured([("refuses_to_send", json!(refused))])
}

fn filters(rig: &Rig, from: usize, to: usize) -> Outcome {
    let [from, to] = rig.pair(from, to)?;
    let frames = [
        standard(0x105, &[1])?,    // passes
        standard(0x205, &[2])?,    // another identifier
        extended(0x105, &[3])?,    // the right identifier in the wrong format
        extended(0x1_0042, &[4])?, // passes
        standard(0x10F, &[5])?,    // passes
        extended(0x2_0042, &[6])?, // another identifier
    ];
    let passing = [frames[0].clone(), frames[3].clone(), frames[4].clone()];
    to.set_filters(&[
        Filter::standard(0x100, 0x7F0),
        Filter::extended(0x1_0000, 0x1FFF_FF00),
    ])?;
    for frame in &frames {
        from.send(frame, Some(ARRIVAL))?;
    }
    compare(&passing, &receive(&*to, MORE, SILENCE * 2)?)
        .or_else(|e| explain("with filters", e))?;
    to.set_filters(&[])?;
    exchange(&*from, &*to, &frames).or_else(|e| explain("after removing the filters", e))?;
    let on_adapter = to
        .info()
        .capabilities
        .contains(Capabilities::HARDWARE_FILTERS);
    measured([("on_adapter", json!(on_adapter))])
}

fn explain<T>(when: &str, e: Unpassed) -> Result<T, Unpassed> {
    match e {
        Unpassed::Failed(why) => failed(format!("{when}: {why}")),
        Unpassed::Skipped(why) => skipped(why),
    }
}

fn periodic(rig: &Rig, from: usize, to: usize) -> Outcome {
    let [from, to] = rig.pair(from, to)?;
    let from: Arc<dyn Bus> = from.into();
    let duration = rig.duration.min(Duration::from_secs(5));
    let frame = standard(0x133, &[1, 2, 3])?;
    let task = Periodic::start(&from, std::slice::from_ref(&frame), PERIOD).spawn()?;
    let on_adapter = task.is_on_adapter();
    let mut times = Vec::new();
    let end = Instant::now() + duration;
    while Instant::now() < end && !rig.stop.is_set() {
        let Some(msg) = receive(&*to, 1, ARRIVAL)?.pop() else {
            return failed(format!("it stopped after {} frames", times.len()));
        };
        if msg.frame != frame {
            return failed(format!("{} arrived instead", text(&msg.frame)));
        }
        times.push(msg.timestamp.as_nanos());
    }
    task.stop()?;
    receive(&*to, MORE, PERIOD * 3 / 2)?;
    if !receive(&*to, 1, PERIOD * 5)?.is_empty() {
        return failed("it goes on after it was stopped");
    }

    let gaps: Vec<f64> = times
        .windows(2)
        .map(|pair| millis(Duration::from_nanos(pair[1].saturating_sub(pair[0]))))
        .collect();
    let Some(count) = u32::try_from(gaps.len()).ok().filter(|count| *count > 0) else {
        return failed("only one frame arrived");
    };
    let mean = gaps.iter().sum::<f64>() / f64::from(count);
    let period = millis(PERIOD);
    let jitter = gaps
        .iter()
        .map(|gap| (gap - period).abs())
        .fold(0.0, f64::max);
    if (mean - period).abs() > period / 20.0 {
        return failed(format!(
            "a frame came every {mean:.2} ms, not every {period:.0} ms"
        ));
    }
    measured([
        ("mean_ms", json!(round(mean))),
        ("jitter_ms", json!(round(jitter))),
        ("on_adapter", json!(on_adapter)),
    ])
}

/// Opens the other adapter with half the bitrate, so that it destroys what is sent.
fn disturber(rig: &Rig, other: usize) -> Result<Box<dyn Bus>, Unpassed> {
    let config = &rig.configs[other];
    let (Some(bitrate), None) = (config.bitrate, &config.timing) else {
        return skipped("needs a bitrate, such as @500k, to choose a wrong one");
    };
    let bus = rig.open_with(other, |config| {
        let mut config = config.with_bitrate(bitrate / 2);
        config.fd = None;
        config
    })?;
    if !bus.info().capabilities.contains(Capabilities::CONFIGURE) {
        return skipped("the other adapter's bitrate can't be changed from here");
    }
    Ok(bus)
}

/// Sends until the bus is in a state, or an error frame says that it is.
fn send_until(
    bus: &dyn Bus,
    timeout: Duration,
    reached: impl Fn(BusState, Option<&Frame>) -> bool,
) -> Result<bool, Unpassed> {
    let end = Instant::now() + timeout;
    while Instant::now() < end {
        // That this fails is what it is for.
        let _ = bus.send(&standard(0x1F0, &[0x55; 8])?, Some(Duration::ZERO));
        let msg = bus.recv(Some(Duration::from_millis(10))).ok().flatten();
        let frame = msg.as_ref().map(|msg| &msg.frame);
        if reached(bus.state()?, frame) {
            return Ok(true);
        }
    }
    Ok(false)
}

fn bus_errors(rig: &Rig, number: usize, other: usize) -> Outcome {
    let disturber = disturber(rig, other)?;
    let bus = rig.open(number)?;
    let told = send_until(&*bus, ARRIVAL, |state, frame| {
        matches!(frame, Some(Frame::Error(_))) || state != BusState::Active
    })?;
    if !told {
        if !bus.info().capabilities.contains(Capabilities::ERROR_FRAMES) {
            return skipped("it doesn't report errors");
        }
        return failed("it reported no error, although the other adapter has another bitrate");
    }
    drop((bus, disturber));
    measured([])
}

fn bus_off(rig: &Rig, number: usize, other: usize) -> Outcome {
    let disturber = disturber(rig, other)?;
    let bus = rig.open(number)?;
    let off = send_until(&*bus, ARRIVAL * 2, |state, frame| {
        let told = matches!(frame, Some(Frame::Error(e)) if e.class.contains(ErrorClass::BUS_OFF));
        told || state == BusState::BusOff
    })?;
    if !off {
        return skipped("it didn't report bus-off");
    }
    drop(disturber);
    let peer = rig.open(other)?;
    let works = |bus: &dyn Bus| -> Result<bool, Unpassed> {
        let probe = standard(0x1F1, &[1])?;
        let end = Instant::now() + ARRIVAL * 2;
        while Instant::now() < end {
            let _ = bus.send(&probe, Some(Duration::ZERO));
            if receive(&*peer, 1, SILENCE)?
                .iter()
                .any(|msg| msg.frame == probe)
            {
                return Ok(true);
            }
        }
        Ok(false)
    };
    if works(&*bus)? {
        return measured([("recovers", json!("by itself"))]);
    }
    drop(bus);
    if works(&*rig.open(number)?)? {
        return measured([("recovers", json!("when opened again"))]);
    }
    failed("it can't send any more, even after opening it again")
}

fn millis(duration: Duration) -> f64 {
    round(duration.as_secs_f64() * 1000.0)
}

fn round(value: f64) -> f64 {
    (value * 1000.0).round() / 1000.0
}
