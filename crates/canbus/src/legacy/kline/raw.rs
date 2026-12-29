//! ISO 14230-2 over a plain cable.

use std::time::{Duration, Instant};

use super::cable::{Cable, NAME, SYNC, failed};
use super::clock;
use super::{ADDRESSING, FUNCTIONAL, KLineFrame, KLineLink, LENGTH, PHYSICAL};
use crate::legacy::as_can::refused;
use crate::legacy::worker::{Driver, Sink, Worker};
use crate::legacy::{LinkInfo, Transport};
use crate::{Message, Result, Timestamp};

pub(super) const BAUD_RATE: u32 = 10_400;
/// How long a read takes when nothing is received, and so how long a request may wait.
const LISTEN: Duration = Duration::from_millis(10);
/// How long to wait for a pause in what others send.
const BUSY: Duration = Duration::from_secs(2);

const START_COMMUNICATION: u8 = 0x81;
const STOP_COMMUNICATION: u8 = 0x82;
const STARTED: u8 = 0xC1;
const NEGATIVE: u8 = 0x7F;

/// How the other side is woken up.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[non_exhaustive]
pub enum WakeUp {
    /// The line is low for 25 ms, and then `StartCommunication` is sent.
    #[default]
    Fast,
    /// The address is sent at 5 baud.
    Slow,
}

/// The times of ISO 14230-2, with their names in it.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct KLineTiming {
    /// How long a bit is at 5 baud.
    pub five_baud_bit: Duration,
    /// How long the line is left alone before waking up (W5).
    pub idle_before_init: Duration,
    /// How long the first byte may take after the address (W1).
    pub sync_wait: Duration,
    /// How long each of the two key bytes may take (W2, W3).
    pub keyword_wait: Duration,
    /// The pause before the second key byte is confirmed (W4).
    pub tester_keyword_delay: Duration,
    /// How long the address may take to come back after that (W4).
    pub address_wait: Duration,
    /// How long the line is low to wake up fast (`TiniL`).
    pub fast_low: Duration,
    /// How long it is high after that.
    pub fast_high: Duration,
    /// How long the answer to `StartCommunication` may take (P2).
    pub response_wait: Duration,
    /// The pause between bytes that are sent (P4).
    pub p4: Duration,
    /// The shortest pause before a request (P3).
    pub p3_min: Duration,
    /// The pause after which the other side has to be woken up again (P3).
    pub p3_max: Duration,
    /// A pause that ends an incomplete message.
    pub frame_gap: Duration,
    /// What the cable and its driver add to all that is received.
    pub latency: Duration,
}

impl Default for KLineTiming {
    fn default() -> Self {
        let ms = Duration::from_millis;
        Self {
            five_baud_bit: ms(200),
            idle_before_init: ms(300),
            sync_wait: ms(300),
            keyword_wait: ms(20),
            tester_keyword_delay: ms(30),
            address_wait: ms(50),
            fast_low: ms(25),
            fast_high: ms(25),
            response_wait: ms(500),
            p4: ms(5),
            p3_min: ms(55),
            p3_max: ms(5000),
            frame_gap: ms(50),
            latency: ms(50),
        }
    }
}

/// How to open a [`RawKLine`].
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct RawKLineConfig {
    /// The serial port of the cable.
    pub address: String,
    /// How the other side is woken up.
    pub wake_up: WakeUp,
    /// The times to keep.
    pub timing: KLineTiming,
    /// Whether to receive the messages this side sends.
    pub receive_own_messages: bool,
}

impl RawKLineConfig {
    /// A cable on a serial port, that wakes up the other side fast.
    pub fn new(address: impl Into<String>) -> Self {
        Self {
            address: address.into(),
            wake_up: WakeUp::default(),
            timing: KLineTiming::default(),
            receive_own_messages: false,
        }
    }

    /// Opens the cable. Nothing is sent yet.
    ///
    /// # Errors
    ///
    /// - [`ErrorKind::Unsupported`](crate::ErrorKind::Unsupported) for what isn't a serial port.
    /// - [`ErrorKind::Initialization`](crate::ErrorKind::Initialization) if it can't be opened.
    pub fn open(&self) -> Result<RawKLine> {
        self.open_on(super::open_cable(&self.address, BAUD_RATE)?)
    }

    /// Uses a connection that isn't built in. It has to be at 10400 baud, and to have
    /// [`Transport::set_break`]. The address is only for messages.
    ///
    /// # Errors
    ///
    /// If no thread can be started.
    pub fn open_on(&self, transport: Box<dyn Transport>) -> Result<RawKLine> {
        let info = LinkInfo {
            interface: NAME,
            channel: self.address.clone(),
            device: None,
            baud_rate: BAUD_RATE,
        };
        let driver = KwpDriver {
            cable: Cable::new(transport, BAUD_RATE, self.timing.latency),
            parser: Parser::new(self.timing.frame_gap),
            wake_up: self.wake_up,
            timing: self.timing.clone(),
            awake: None,
        };
        let own = self.receive_own_messages;
        Ok(RawKLine {
            worker: Worker::start(NAME, &info.channel, own, driver)?,
            info,
        })
    }
}

/// A K-Line with ISO 14230 through a plain cable.
///
/// The other side is woken up when needed, so [`KLineLink::send`] can take some seconds.
#[derive(Debug)]
pub struct RawKLine {
    worker: Worker<KLineFrame, KLineFrame>,
    info: LinkInfo,
}

impl KLineLink for RawKLine {
    fn info(&self) -> &LinkInfo {
        &self.info
    }

    fn send(&self, frame: &KLineFrame, timeout: Option<Duration>) -> Result<()> {
        if !matches!(frame.format() & ADDRESSING, PHYSICAL | FUNCTIONAL) {
            return Err(refused(
                "the format byte of an ISO 14230 message has to start at 80 or C0",
            ));
        }
        self.worker.send(frame.clone(), timeout)
    }

    fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message<KLineFrame>>> {
        self.worker.recv(timeout)
    }
}

struct KwpDriver {
    cable: Cable,
    parser: Parser,
    wake_up: WakeUp,
    timing: KLineTiming,
    /// The kind of address, the target and the source of the one that was woken up.
    awake: Option<[u8; 3]>,
}

impl KwpDriver {
    fn take(&mut self, timeout: Duration, out: &Sink<KLineFrame>) -> Result<bool> {
        let mut bytes = [0; 256];
        let bytes = self.cable.read(&mut bytes, timeout)?;
        for frame in self.parser.feed(bytes, clock::now()) {
            out.received(frame, Timestamp::now());
        }
        Ok(!bytes.is_empty())
    }

    /// Waits until nothing was on the line for this long.
    fn wait_quiet(&mut self, pause: Duration, out: &Sink<KLineFrame>) -> Result<()> {
        let end = clock::now() + BUSY;
        loop {
            let left = pause.saturating_sub(clock::since(self.cable.last_byte));
            // Also what was received but not read yet counts.
            if !self.take(left, out)? && clock::since(self.cable.last_byte) >= pause {
                return Ok(());
            }
            if clock::now() > end {
                return Err(failed("the line is busy"));
            }
        }
    }

    fn slow(&mut self, address: u8) -> Result<()> {
        let timing = &self.timing;
        self.cable.five_baud(address, timing.five_baud_bit)?;
        let sync = self.cable.expect("a sync byte", timing.sync_wait)?;
        if sync != SYNC {
            return Err(failed(format!("got {sync:02X} instead of a sync byte")));
        }
        let what = "its key bytes";
        let first = self.cable.expect(what, timing.keyword_wait)?;
        let second = self.cable.expect(what, timing.keyword_wait)?;
        clock::sleep(timing.tester_keyword_delay);
        self.cable.write(&[!second], timing.p4)?;
        let answer = self.cable.expect("its address", timing.address_wait)?;
        if answer != !address {
            return Err(failed(format!(
                "got {answer:02X} instead of the inverted address"
            )));
        }
        log::debug!("{NAME}: {address:02X} is awake, key bytes {first:02X} {second:02X}");
        Ok(())
    }

    fn fast(&mut self, [mode, target, source]: [u8; 3]) -> Result<()> {
        let timing = &self.timing;
        self.cable
            .levels(&[(true, timing.fast_low), (false, timing.fast_high)])?;
        let start = KLineFrame::new(mode, target, source, &[START_COMMUNICATION])?;
        self.cable.write(&encode(&start), timing.p4)?;
        let end = clock::now() + timing.response_wait + timing.latency;
        loop {
            let left = end.saturating_duration_since(clock::now());
            if left.is_zero() {
                return Err(failed("no answer to StartCommunication"));
            }
            let mut byte = [0];
            let bytes = self.cable.read(&mut byte, left)?;
            for frame in self.parser.feed(bytes, clock::now()) {
                match frame.data() {
                    [STARTED, keys @ ..] => {
                        log::debug!("{NAME}: {target:02X} is awake, key bytes {keys:02X?}");
                        return Ok(());
                    }
                    [NEGATIVE, START_COMMUNICATION, code @ ..] => {
                        return Err(failed(format!(
                            "StartCommunication was refused: {code:02X?}"
                        )));
                    }
                    _ => {}
                }
            }
        }
    }

    fn try_transmit(&mut self, frame: &KLineFrame, out: &Sink<KLineFrame>) -> Result<()> {
        let to = [frame.format() & ADDRESSING, frame.target(), frame.source()];
        if self.awake != Some(to) || clock::since(self.cable.last_byte) > self.timing.p3_max {
            self.awake = None;
            self.wait_quiet(self.timing.idle_before_init, out)?;
            self.parser.clear();
            match self.wake_up {
                WakeUp::Fast => self.fast(to)?,
                WakeUp::Slow => self.slow(frame.target())?,
            }
            self.awake = Some(to);
        }
        self.wait_quiet(self.timing.p3_min, out)?;
        self.cable.write(&encode(frame), self.timing.p4)?;
        if frame.data() == [STOP_COMMUNICATION] {
            self.awake = None;
        }
        Ok(())
    }
}

impl Driver for KwpDriver {
    type Request = KLineFrame;
    type Event = KLineFrame;

    fn transmit(&mut self, frame: &KLineFrame, out: &Sink<KLineFrame>) -> Result<()> {
        let result = self.try_transmit(frame, out);
        match result {
            Ok(()) => out.sent(|| frame.clone()),
            Err(_) => self.awake = None,
        }
        result
    }

    fn listen(&mut self, out: &Sink<KLineFrame>) -> Result<()> {
        self.take(LISTEN, out).map(|_| ())
    }
}

fn checksum(bytes: &[u8]) -> u8 {
    bytes.iter().fold(0, |sum, b| sum.wrapping_add(*b))
}

/// A message as it is on the line. More than 63 bytes need a byte for the length.
fn encode(frame: &KLineFrame) -> Vec<u8> {
    let len = u8::try_from(frame.data().len()).unwrap_or(u8::MAX);
    let mode = frame.format() & ADDRESSING;
    let short = len <= LENGTH;
    let mut bytes = vec![if short { mode | len } else { mode }];
    bytes.extend([frame.target(), frame.source()]);
    if !short {
        bytes.push(len);
    }
    bytes.extend(frame.data());
    bytes.push(checksum(&bytes));
    bytes
}

/// Finds messages in what is received.
struct Parser {
    gap: Duration,
    bytes: Vec<u8>,
    last: Instant,
}

impl Parser {
    fn new(gap: Duration) -> Self {
        Self {
            gap,
            bytes: Vec::new(),
            last: clock::now(),
        }
    }

    fn clear(&mut self) {
        self.bytes.clear();
    }

    fn feed(&mut self, bytes: &[u8], now: Instant) -> Vec<KLineFrame> {
        if bytes.is_empty() {
            return Vec::new();
        }
        if !self.bytes.is_empty() && now.saturating_duration_since(self.last) > self.gap {
            log::debug!("{NAME}: an incomplete message: {:02X?}", self.bytes);
            self.bytes.clear();
        }
        self.last = now;
        let mut frames = Vec::new();
        for byte in bytes {
            self.bytes.push(*byte);
            let Some((start, len)) = self.data() else {
                continue;
            };
            if self.bytes.len() <= start + len {
                continue;
            }
            let bytes = std::mem::take(&mut self.bytes);
            let (content, sum) = bytes.split_at(start + len);
            if len == 0 || sum != [checksum(content)] {
                log::debug!("{NAME}: a message with a wrong checksum: {bytes:02X?}");
                continue;
            }
            let addresses = if bytes[0] & ADDRESSING == 0 {
                [0, 0]
            } else {
                [bytes[1], bytes[2]]
            };
            frames.push(KLineFrame {
                header: [bytes[0], addresses[0], addresses[1]],
                data: content[start..].into(),
            });
        }
        frames
    }

    /// Where the data starts and how long it is, once that is known.
    fn data(&self) -> Option<(usize, usize)> {
        let format = *self.bytes.first()?;
        let header = if format & ADDRESSING == 0 { 1 } else { 3 };
        match format & LENGTH {
            0 => Some((header + 1, usize::from(*self.bytes.get(header)?))),
            len => Some((header, usize::from(len))),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parse(bytes: &[u8]) -> Vec<KLineFrame> {
        Parser::new(Duration::from_secs(1)).feed(bytes, Instant::now())
    }

    #[test]
    fn messages() {
        let start = KLineFrame::physical(0x10, 0xF1, &[0x81]).unwrap();
        let bytes = encode(&start);
        assert_eq!(bytes, [0x81, 0x10, 0xF1, 0x81, 0x03]);
        let [parsed] = &parse(&bytes)[..] else {
            panic!()
        };
        // The format has the length now.
        assert_eq!(parsed.format(), 0x81);
        assert_eq!((parsed.target(), parsed.source()), (0x10, 0xF1));
        assert_eq!(parsed.data(), [0x81]);

        for len in [1, 63, 64, 255] {
            let data = vec![0xA5; len];
            let frame = KLineFrame::functional(0x33, 0xF1, &data).unwrap();
            let bytes = encode(&frame);
            assert_eq!(bytes.len(), len + if len > 63 { 5 } else { 4 });
            let twice = [&bytes[..], &bytes].concat();
            let parsed = parse(&twice);
            assert_eq!(parsed.len(), 2);
            assert!(parsed[1].is_functional());
            assert_eq!(parsed[1].data(), data);
        }
        assert!(KLineFrame::physical(0, 0, &[]).is_err());
        assert!(KLineFrame::physical(0, 0, &[0; 256]).is_err());
    }

    #[test]
    fn messages_without_addresses() {
        assert_eq!(parse(&[0x02, 0x3E, 0x01, 0x41])[0].header, [2, 0, 0]);
        assert_eq!(parse(&[0x00, 0x01, 0x7E, 0x7F])[0].data(), [0x7E]);
    }

    #[test]
    fn noise() {
        assert_eq!(parse(&[0x81, 0x10, 0xF1, 0x81, 0x04]), []);
        assert_eq!(parse(&[0x80, 0x10, 0xF1, 0x00, 0x81]), []);
        // A pause starts over.
        let mut parser = Parser::new(Duration::from_millis(50));
        let now = Instant::now();
        assert_eq!(parser.feed(&[0x85, 0x10], now), []);
        let later = now + Duration::from_millis(60);
        let good = [0x81, 0x10, 0xF1, 0x81, 0x03];
        assert_eq!(parser.feed(&good, later).len(), 1);
    }
}
