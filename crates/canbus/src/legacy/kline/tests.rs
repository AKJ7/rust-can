//! Plain cables, against simulated control units that measure what the line does.

use std::collections::VecDeque;
use std::io;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use super::*;
use crate::legacy::Transport;
use crate::{DataFrame, Direction, FdFrame, id};

const SECOND: Option<Duration> = Some(Duration::from_secs(1));
const LONG: Option<Duration> = Some(Duration::from_secs(5));

fn ms(ms: u64) -> Duration {
    Duration::from_millis(ms)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Unit {
    Fast,
    Slow,
    Kw1281,
}

/// What KW1281 units do next.
#[derive(Debug, Default)]
struct Blocks {
    counter: u8,
    /// Blocks still to be said before the turn is given back.
    pending: VecDeque<Vec<u8>>,
    /// The rest of the block that is being said, and the byte to be confirmed.
    saying: VecDeque<u8>,
    confirm: Option<u8>,
    hearing: Vec<u8>,
    /// All that was heard, without keep-alives.
    heard: Vec<Vec<u8>>,
    keep_alives: usize,
    /// Stops saying anything.
    mute: bool,
}

struct State {
    unit: Unit,
    bit: Duration,
    address: u8,
    echo: bool,
    unplugged: bool,
    /// What the cable receives, and when.
    input: VecDeque<(Instant, u8)>,
    /// When the line changed, and whether it went low.
    levels: Vec<(Instant, bool)>,
    /// What was sent since the last pause or answer.
    sent: Vec<u8>,
    last: Instant,
    /// Between the bytes of one message.
    pauses: Vec<Duration>,
    awake: bool,
    wake_ups: usize,
    created: Instant,
    woken_up: Option<Instant>,
    blocks: Blocks,
}

/// A cable with one unit on it.
#[derive(Clone)]
struct Line(Arc<Mutex<State>>);

impl Line {
    fn new(unit: Unit, bit: Duration, address: u8) -> Self {
        Self(Arc::new(Mutex::new(State {
            unit,
            bit,
            address,
            echo: true,
            unplugged: false,
            input: VecDeque::new(),
            levels: Vec::new(),
            sent: Vec::new(),
            last: clock::now(),
            pauses: Vec::new(),
            awake: false,
            wake_ups: 0,
            created: clock::now(),
            woken_up: None,
            blocks: Blocks::default(),
        })))
    }

    fn with<T>(&self, f: impl FnOnce(&mut State) -> T) -> T {
        f(&mut self.0.lock().unwrap())
    }
}

impl State {
    fn say(&mut self, after: Duration, bytes: &[u8]) {
        let mut time = clock::now() + after;
        for byte in bytes {
            time += Duration::from_micros(200);
            self.input.push_back((time, *byte));
        }
        self.last = time;
    }

    /// Reads a byte at 5 baud, as soon as all of it is there.
    fn five_baud(&mut self) -> Option<u8> {
        let (start, _) = *self.levels.first()?;
        let middle = |bit: u32| start + self.bit * bit + self.bit / 2;
        if clock::now() < middle(9) {
            return None;
        }
        let low = |time| {
            let before = self.levels.iter().rev().find(|(t, _)| *t <= time);
            before.is_some_and(|(_, low)| *low)
        };
        assert!(low(middle(0)) && !low(middle(9)), "{:?}", self.levels);
        let byte = (0..8).fold(0, |byte, i| byte | u8::from(!low(middle(i + 1))) << i);
        self.levels.clear();
        Some(byte)
    }

    fn progress(&mut self) {
        if self.unit == Unit::Fast {
            return;
        }
        if let Some(address) = self.five_baud() {
            self.awake = false;
            self.sent.clear();
            let own = match self.unit {
                Unit::Kw1281 => address & 0x7F == self.address && address.count_ones() % 2 == 1,
                _ => address == self.address,
            };
            if own {
                let keys = if self.unit == Unit::Kw1281 {
                    [0x55, 0x01, 0x8A]
                } else {
                    [0x55, 0xEF, 0x8F]
                };
                // After the rest of the stop bit.
                self.say(self.bit / 2 + ms(20), &keys);
            }
        }
    }

    fn heard(&mut self, byte: u8) {
        if self.unit == Unit::Kw1281 {
            return self.heard_kw1281(byte);
        }
        let now = clock::now();
        if self.sent.is_empty() {
            if self.awake {
                let pause = now.saturating_duration_since(self.last);
                assert!(pause >= ms(55), "only {pause:?} before a message");
            }
        } else {
            self.pauses.push(now.saturating_duration_since(self.last));
        }
        self.last = now;
        self.sent.push(byte);
        if !self.awake && self.unit == Unit::Slow {
            assert_eq!(self.sent, [!0x8F]);
            self.sent.clear();
            self.wake_up();
            return self.say(ms(25), &[!self.address]);
        }
        let len = usize::from(self.sent[0] & 0x3F);
        if self.sent.len() < len + 4 {
            return;
        }
        let sent = std::mem::take(&mut self.sent);
        let (content, sum) = sent.split_at(len + 3);
        assert_eq!(
            content.iter().fold(0, |s: u8, b| s.wrapping_add(*b)),
            sum[0]
        );
        if content[1] != self.address {
            return;
        }
        let start = content[3..] == [0x81];
        if start && !self.awake {
            let [(low, true), (high, false)] = self.levels[..] else {
                panic!("{:?}", self.levels)
            };
            let (low, high) = (high - low, now - high);
            assert!(low >= ms(24) && low < ms(40), "low for {low:?}");
            assert!(high >= ms(24) && high < ms(80), "high for {high:?}");
            self.levels.clear();
            self.wake_up();
        }
        if !self.awake {
            return;
        }
        let long = [&[0x5A], &[7; 69][..]].concat();
        let answer: &[u8] = match content[3..] {
            [0x81] => &[0xC1, 0xEA, 0x8F],
            [0x82] => {
                self.awake = false;
                &[0xC2]
            }
            [0x1A, _] => &long,
            [0x3E, ..] => &[0x7E],
            _ => &[0x7F, content[3], 0x11],
        };
        self.answer(content[2], answer);
    }

    fn wake_up(&mut self) {
        self.awake = true;
        self.wake_ups += 1;
        self.woken_up = Some(clock::now());
    }

    fn answer(&mut self, to: u8, data: &[u8]) {
        let len = u8::try_from(data.len()).unwrap();
        let mut bytes = if len < 64 {
            vec![0x80 | len, to, self.address]
        } else {
            vec![0x80, to, self.address, len]
        };
        bytes.extend(data);
        bytes.push(bytes.iter().fold(0, |s: u8, b| s.wrapping_add(*b)));
        self.say(ms(26), &bytes);
    }

    fn heard_kw1281(&mut self, byte: u8) {
        if !self.awake {
            assert_eq!(byte, 0x75);
            self.wake_up();
            self.blocks = Blocks {
                pending: [
                    vec![0xF6, b'8', b'D', b'0'],
                    vec![0xF6, 0, 0, 2, 0, 1],
                    vec![0x09],
                ]
                .into(),
                heard: std::mem::take(&mut self.blocks.heard),
                ..Blocks::default()
            };
            return self.next_block(ms(20));
        }
        if let Some(said) = self.blocks.confirm.take() {
            assert_eq!(byte, !said);
            return self.say_next(ms(1));
        }
        let hearing = &mut self.blocks.hearing;
        hearing.push(byte);
        let len = usize::from(hearing[0]);
        if hearing.len() <= len {
            return self.say(ms(1), &[!byte]);
        }
        assert_eq!(byte, 3);
        let block = std::mem::take(hearing);
        self.blocks.counter = self.blocks.counter.wrapping_add(1);
        assert_eq!(block[1], self.blocks.counter);
        let block = &block[2..len];
        if block == [0x09] {
            if self.blocks.pending.is_empty() {
                self.blocks.keep_alives += 1;
                self.blocks.pending.push_back(vec![0x09]);
            }
            return self.next_block(ms(5));
        }
        self.blocks.heard.push(block.to_vec());
        let answers: &[&[u8]] = match block {
            [0x06] => {
                self.awake = false;
                return;
            }
            [0x07] => &[&[0xFC, 0x02, 0x01, 0x23, 0x44, 0x55, 0x66], &[0x09]],
            _ => &[&[0x0A]],
        };
        self.blocks.pending = answers.iter().map(|b| b.to_vec()).collect();
        self.next_block(ms(5));
    }

    fn next_block(&mut self, after: Duration) {
        let blocks = &mut self.blocks;
        if blocks.mute {
            return;
        }
        let Some(block) = blocks.pending.pop_front() else {
            return;
        };
        blocks.counter = blocks.counter.wrapping_add(1);
        let len = u8::try_from(block.len() + 2).unwrap();
        blocks.saying = [&[len, blocks.counter], &block[..], &[3]].concat().into();
        self.say_next(after);
    }

    fn say_next(&mut self, after: Duration) {
        let Some(byte) = self.blocks.saying.pop_front() else {
            return;
        };
        self.say(after, &[byte]);
        // Except for the end.
        if !self.blocks.saying.is_empty() {
            self.blocks.confirm = Some(byte);
        }
    }
}

impl Transport for Line {
    fn read(&mut self, bytes: &mut [u8], timeout: Duration) -> io::Result<usize> {
        let end = clock::now() + timeout;
        loop {
            let now = clock::now();
            let n = self.with(|state| {
                if state.unplugged {
                    return Err(io::ErrorKind::BrokenPipe.into());
                }
                state.progress();
                let mut n = 0;
                while n < bytes.len() && state.input.front().is_some_and(|(t, _)| *t <= now) {
                    bytes[n] = state.input.pop_front().unwrap().1;
                    n += 1;
                }
                Ok::<_, io::Error>(n)
            })?;
            if n > 0 {
                return Ok(n);
            }
            if now >= end {
                return Err(io::ErrorKind::TimedOut.into());
            }
            let left = end - now;
            let next = self.with(|state| state.input.front().map(|(t, _)| *t));
            if let Some(next) = next {
                clock::sleep(left.min(next - now));
            } else {
                // Nothing comes unless the test does something, which needs real time.
                let start = Instant::now();
                thread::sleep(left.min(ms(1)));
                clock::sleep(start.elapsed());
            }
        }
    }

    fn write(&mut self, bytes: &[u8]) -> io::Result<()> {
        self.with(|state| {
            state.progress();
            for byte in bytes {
                if state.echo {
                    state.input.push_back((clock::now(), *byte));
                }
                state.heard(*byte);
            }
        });
        Ok(())
    }

    fn set_break(&mut self, low: bool) -> io::Result<()> {
        self.with(|state| {
            let now = clock::now();
            state.levels.push((now, low));
            if low {
                // As serial ports receive it.
                state.input.push_back((now, 0));
            }
        });
        Ok(())
    }
}

fn kwp(line: &Line, wake_up: WakeUp, change: impl FnOnce(&mut RawKLineConfig)) -> RawKLine {
    let mut config = RawKLineConfig::new("simulated");
    config.wake_up = wake_up;
    config.timing.five_baud_bit = line.with(|state| state.bit);
    config.timing.idle_before_init = ms(30);
    config.timing.response_wait = ms(100);
    change(&mut config);
    config.open_on(Box::new(line.clone())).unwrap()
}

fn tester(data: &[u8]) -> KLineFrame {
    KLineFrame::physical(0x10, 0xF1, data).unwrap()
}

fn check_kwp(line: &Line, kline: &RawKLine) {
    let answer = |data: &[u8]| {
        let answer = kline
            .request(&tester(data), Duration::from_secs(5))
            .unwrap();
        answer.unwrap().data().to_vec()
    };
    assert_eq!(answer(&[0x3E, 1]), [0x7E]);
    assert_eq!(answer(&[0x1A, 0x90])[..3], [0x5A, 7, 7]);
    assert_eq!(answer(&[0x1A, 0x90]).len(), 70);
    assert_eq!(answer(&[0x22]), [0x7F, 0x22, 0x11]);
    line.with(|state| {
        assert_eq!(state.wake_ups, 1);
        assert!(
            state.pauses.iter().all(|p| *p >= ms(5)),
            "{:?}",
            state.pauses
        );
    });
}

#[test]
fn woken_up_fast() {
    let line = Line::new(Unit::Fast, ms(200), 0x10);
    let kline = kwp(&line, WakeUp::Fast, |_| {});
    check_kwp(&line, &kline);

    // After the end, and after a long pause, it is woken up again.
    let stop = kline.request(&tester(&[0x82]), Duration::from_secs(5));
    assert_eq!(stop.unwrap().unwrap().data(), [0xC2]);
    kline.send(&tester(&[0x3E]), None).unwrap();
    assert_eq!(line.with(|state| state.wake_ups), 2);
    assert_eq!(kline.recv(LONG).unwrap().unwrap().frame.data(), [0x7E]);

    // Nobody has this address.
    let err = kline.send(&KLineFrame::physical(0x11, 0xF1, &[1]).unwrap(), None);
    let err = err.unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Operation);
    assert!(
        err.to_string().contains("no answer to StartCommunication"),
        "{err}"
    );
}

#[test]
fn woken_up_after_a_pause() {
    let line = Line::new(Unit::Fast, ms(200), 0x10);
    let kline = kwp(&line, WakeUp::Fast, |config| config.timing.p3_max = ms(200));
    kline.send(&tester(&[0x3E]), None).unwrap();
    assert!(kline.recv(LONG).unwrap().is_some());
    thread::sleep(ms(600));
    line.with(|state| state.awake = false);
    kline.send(&tester(&[0x3E]), None).unwrap();
    assert_eq!(line.with(|state| state.wake_ups), 2);
}

#[test]
fn woken_up_at_5_baud() {
    let line = Line::new(Unit::Slow, ms(20), 0x10);
    let kline = kwp(&line, WakeUp::Slow, |_| {});
    check_kwp(&line, &kline);
    let err = kline.send(&KLineFrame::physical(0x33, 0xF1, &[1]).unwrap(), None);
    assert!(err.unwrap_err().to_string().contains("sync byte"));
}

#[test]
fn woken_up_at_5_baud_with_the_usual_times() {
    let line = Line::new(Unit::Slow, ms(200), 0x10);
    let kline = kwp(&line, WakeUp::Slow, |config| {
        config.timing = KLineTiming::default();
    });
    kline.send(&tester(&[0x3E]), None).unwrap();
    // The pause before, and ten bits.
    let took = line.with(|state| state.woken_up.unwrap() - state.created);
    assert!(took >= ms(2300) && took < ms(3000), "{took:?}");
    assert_eq!(kline.recv(LONG).unwrap().unwrap().frame.data(), [0x7E]);
}

#[test]
fn own_messages_and_other_errors() {
    let line = Line::new(Unit::Fast, ms(200), 0x10);
    let kline = kwp(&line, WakeUp::Fast, |config| {
        config.receive_own_messages = true;
    });
    kline.send(&tester(&[0x3E]), None).unwrap();
    let own = kline.recv(LONG).unwrap().unwrap();
    assert_eq!(
        (own.direction, &own.frame),
        (Direction::Tx, &tester(&[0x3E]))
    );
    assert_eq!(kline.recv(LONG).unwrap().unwrap().direction, Direction::Rx);

    let err = kline.send(&KLineFrame::new(0x68, 0x6A, 0xF1, &[1, 0]).unwrap(), None);
    assert_eq!(err.unwrap_err().kind(), ErrorKind::InvalidInput);

    line.with(|state| state.echo = false);
    let err = kline.send(&tester(&[0x3E]), None).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Operation);

    line.with(|state| state.unplugged = true);
    let err = kline.recv(SECOND).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Closed);
    let err = kline.send(&tester(&[0x3E]), None).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Closed);
}

#[test]
fn ports_without_a_break() {
    struct Plain;
    impl Transport for Plain {
        fn read(&mut self, _: &mut [u8], timeout: Duration) -> io::Result<usize> {
            thread::yield_now();
            clock::sleep(timeout);
            Err(io::ErrorKind::TimedOut.into())
        }
        fn write(&mut self, _: &[u8]) -> io::Result<()> {
            Ok(())
        }
    }
    let kline = RawKLineConfig::new("x").open_on(Box::new(Plain)).unwrap();
    let err = kline.send(&tester(&[0x3E]), None).unwrap_err();
    assert!(err.to_string().contains("can't hold the line low"), "{err}");
}

#[test]
fn as_can() {
    let line = Line::new(Unit::Fast, ms(200), 0x10);
    let bus = AsCan::kline(Box::new(kwp(&line, WakeUp::Fast, |_| {})));
    let id = id::extended(0x80_10F1).unwrap();
    bus.send(&DataFrame::new(id, &[0x1A, 0x90]).unwrap().into(), None)
        .unwrap();
    let frame = bus.recv(SECOND).unwrap();
    // 70 bytes don't fit.
    assert_eq!(frame, None);
    bus.send(&DataFrame::new(id, &[0x3E]).unwrap().into(), None)
        .unwrap();
    let frame = bus.recv(LONG).unwrap().unwrap().frame;
    let id = id::extended(0x81_F110).unwrap();
    assert_eq!(frame, DataFrame::new(id, &[0x7E]).unwrap().into());

    // The length in the format byte says that there are 9 bytes and not 12.
    let id = id::extended(0x89_10F1).unwrap();
    bus.send(&FdFrame::new(id, &[0x22; 9]).unwrap().into(), None)
        .unwrap();
    let frame = bus.recv(LONG).unwrap().unwrap().frame;
    assert_eq!(frame.data(), [0x7F, 0x22, 0x11]);
    let standard = DataFrame::new(id::standard(0x10).unwrap(), &[1]).unwrap();
    let err = bus.send(&standard.into(), None).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::InvalidInput);
}

fn kw1281(line: &Line, change: impl FnOnce(&mut Kw1281Config)) -> Kw1281 {
    let mut config = Kw1281Config::new("simulated");
    config.timing.five_baud_bit = line.with(|state| state.bit);
    config.timing.idle_before_init = ms(30);
    config.timing.sync_wait = ms(100);
    config.timing.block_timeout = ms(300);
    change(&mut config);
    config.open_on(Box::new(line.clone())).unwrap()
}

#[test]
fn blocks() {
    let line = Line::new(Unit::Kw1281, ms(20), 0x17);
    let kline = kw1281(&line, |config| config.receive_own_messages = true);
    let next = || {
        let msg = kline.recv(LONG).unwrap().unwrap();
        (msg.direction, msg.frame)
    };
    let block = |title, data: &[u8]| Kw1281Block::new(0x17, title, data).unwrap();
    let after_wake_up = |data: &[u8]| Kw1281Block {
        after_wake_up: true,
        ..block(Kw1281Block::TEXT, data)
    };
    let ask = block(Kw1281Block::READ_FAULTS, &[]);
    kline.send(&ask, None).unwrap();
    assert_eq!(next(), (Direction::Rx, after_wake_up(b"8D0")));
    assert_eq!(next(), (Direction::Rx, after_wake_up(&[0, 0, 2, 0, 1])));
    assert_eq!(next(), (Direction::Tx, ask));
    let faults = block(Kw1281Block::FAULTS, &[0x02, 0x01, 0x23, 0x44, 0x55, 0x66]);
    assert_eq!(next(), (Direction::Rx, faults));
    assert_eq!(next(), (Direction::Rx, block(Kw1281Block::ACK, &[])));

    // The connection is kept, which is not of interest to anybody.
    assert_eq!(kline.recv(Some(ms(600))).unwrap(), None);
    assert!(line.with(|state| state.blocks.keep_alives) >= 2);
    let refused = block(Kw1281Block::READ_GROUP, &[1]);
    kline.send(&refused, None).unwrap();
    assert_eq!(next(), (Direction::Tx, refused));
    assert_eq!(next(), (Direction::Rx, block(Kw1281Block::NAK, &[])));

    kline.send(&block(Kw1281Block::END, &[]), None).unwrap();
    assert_eq!(next().0, Direction::Tx);
    // There is nothing more to end.
    kline.send(&block(Kw1281Block::END, &[]), None).unwrap();
    assert_eq!(kline.recv(Some(ms(200))).unwrap(), None);
    line.with(|state| {
        assert_eq!(state.wake_ups, 1);
        assert_eq!(state.blocks.heard, [vec![0x07], vec![0x29, 1], vec![0x06]]);
    });
}

#[test]
fn a_module_that_goes_silent() {
    let line = Line::new(Unit::Kw1281, ms(20), 0x01);
    let kline = kw1281(&line, |_| {});
    let ask = Kw1281Block::new(1, Kw1281Block::READ_FAULTS, &[]).unwrap();
    kline.send(&ask, None).unwrap();
    while kline.recv(LONG).unwrap().unwrap().frame.title != Kw1281Block::ACK {}
    line.with(|state| state.blocks.mute = true);
    let err = kline.recv(LONG).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Operation);
    // It is woken up again.
    kline.send(&ask, None).unwrap();
    let first = kline.recv(LONG).unwrap().unwrap().frame;
    assert!(first.after_wake_up);
    drop(kline);

    let kline = kw1281(&line, |_| {});
    let other = Kw1281Block::new(2, Kw1281Block::READ_FAULTS, &[]).unwrap();
    let err = kline.send(&other, None).unwrap_err();
    assert!(err.to_string().contains("sync byte"), "{err}");
}

#[test]
fn closing_ends_the_connection() {
    let line = Line::new(Unit::Kw1281, ms(20), 0x01);
    // It ends without a word if it is the module's turn, as after a keep-alive.
    let kline = kw1281(&line, |config| config.timing.keep_alive = Duration::MAX);
    let ask = Kw1281Block::new(1, Kw1281Block::READ_FAULTS, &[]).unwrap();
    kline.send(&ask, None).unwrap();
    while kline.recv(LONG).unwrap().unwrap().frame.title != Kw1281Block::ACK {}
    drop(kline);
    line.with(|state| assert_eq!(state.blocks.heard, [vec![0x07], vec![0x06]]));
}

#[test]
fn blocks_as_can() {
    let line = Line::new(Unit::Kw1281, ms(20), 0x17);
    let bus = AsCan::kw1281(kw1281(&line, |_| {}));
    let ext = |raw| id::extended(raw).unwrap();
    let frame = DataFrame::new(ext(0x1281_0017), &[0x07]).unwrap();
    bus.send(&frame.into(), None).unwrap();
    let next = || bus.recv(LONG).unwrap().unwrap().frame;
    let text = DataFrame::new(ext(0x1281_0117), b"\xF68D0").unwrap();
    assert_eq!(next(), text.into());
    next();
    let faults = [0xFC, 0x02, 0x01, 0x23, 0x44, 0x55, 0x66];
    let faults = DataFrame::new(ext(0x1281_0017), &faults).unwrap();
    assert_eq!(next(), faults.into());
    let other = DataFrame::new(ext(0x1282_0017), &[0x07]).unwrap();
    let err = bus.send(&other.into(), None).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::InvalidInput);
}

#[test]
fn channels() {
    let open = |channel: &str| {
        let err = open_raw(&BusConfig::new("kline_raw", channel))
            .err()
            .unwrap();
        (err.kind(), err.to_string())
    };
    for bad in ["x@kwp", "x@kwp-fast:9600", "x@kw1281:abc", "x@kw1281:300"] {
        assert_eq!(open(bad).0, ErrorKind::InvalidInput, "{bad}");
    }
    for missing in ["/no/such/port@kw1281:9600", "/no/such/port@kwp-slow"] {
        let (kind, text) = open(missing);
        assert_eq!(kind, ErrorKind::Initialization);
        assert!(
            text.contains("/no/such/port") && !text.contains('@'),
            "{text}"
        );
    }
}
