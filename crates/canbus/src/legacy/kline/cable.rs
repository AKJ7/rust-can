//! The bytes and levels on a K-Line, through a cable that does nothing but convert voltages.

use std::thread;
use std::time::{Duration, Instant};

use crate::legacy::{Transport, lost};
use crate::wire::is_timeout;
use crate::{Error, ErrorKind, Result};

pub(super) const NAME: &str = "kline_raw";
pub(super) const SYNC: u8 = 0x55;

pub(super) fn failed(what: impl std::fmt::Display) -> Error {
    Error::new(ErrorKind::Operation, format!("{NAME}: {what}"))
}

/// The line, as one thread uses it.
pub(super) struct Cable {
    transport: Box<dyn Transport>,
    /// How long a byte takes.
    byte_time: Duration,
    /// How much later than on the line a byte may be received.
    latency: Duration,
    /// When there last was a byte on the line.
    pub(super) last_byte: Instant,
}

impl Cable {
    pub(super) fn new(transport: Box<dyn Transport>, baud_rate: u32, latency: Duration) -> Self {
        Self {
            transport,
            // With a start and a stop bit.
            byte_time: Duration::from_secs(10) / baud_rate.max(1),
            latency,
            last_byte: Instant::now(),
        }
    }

    /// Reads what there is, and waits for the first byte.
    pub(super) fn read<'a>(&mut self, bytes: &'a mut [u8], timeout: Duration) -> Result<&'a [u8]> {
        match self.transport.read(bytes, timeout) {
            Ok(0) => Err(lost(NAME, std::io::ErrorKind::UnexpectedEof.into())),
            Ok(n) => {
                self.last_byte = Instant::now();
                Ok(&bytes[..n])
            }
            Err(e) if is_timeout(&e) => Ok(&[]),
            Err(e) => Err(lost(NAME, e)),
        }
    }

    /// Reads one byte that has to come now.
    pub(super) fn expect(&mut self, what: &str, timeout: Duration) -> Result<u8> {
        let end = Instant::now() + timeout + self.latency;
        loop {
            let left = end.saturating_duration_since(Instant::now());
            if let [byte] = self.read(&mut [0], left)? {
                return Ok(*byte);
            }
            if left.is_zero() {
                return Err(failed(format!("the other side didn't send {what}")));
            }
        }
    }

    /// Sends bytes with pauses between them. Each comes back, as there is only one wire.
    pub(super) fn write(&mut self, bytes: &[u8], pause: Duration) -> Result<()> {
        for (i, byte) in bytes.iter().enumerate() {
            if i > 0 {
                thread::sleep(self.byte_time + pause);
            }
            self.transport.write(&[*byte]).map_err(|e| lost(NAME, e))?;
        }
        self.last_byte = Instant::now();
        for byte in bytes {
            let echo = self.expect(
                "back what was sent; is the cable on a K-Line?",
                self.byte_time,
            )?;
            if echo != *byte {
                return Err(failed(format!(
                    "{byte:02X} was sent, but {echo:02X} was on the line"
                )));
            }
        }
        Ok(())
    }

    /// Makes the line low (true) or high for some time each. It has to end high.
    pub(super) fn levels(&mut self, levels: &[(bool, Duration)]) -> Result<()> {
        // From the start, so that delays don't add up.
        let mut end = Instant::now();
        for (i, (low, time)) in levels.iter().enumerate() {
            self.transport.set_break(*low).map_err(|e| match e.kind() {
                std::io::ErrorKind::Unsupported => failed("this port can't hold the line low"),
                _ => lost(NAME, e),
            })?;
            end += *time;
            if i + 1 == levels.len() {
                // A low level is received as a byte. What follows this is an answer.
                wait_until(end.checked_sub(*time / 2).unwrap_or(end));
                self.transport.clear().map_err(|e| lost(NAME, e))?;
            }
            wait_until(end);
        }
        self.last_byte = Instant::now();
        Ok(())
    }

    /// Sends a byte at 5 baud.
    pub(super) fn five_baud(&mut self, byte: u8, bit: Duration) -> Result<()> {
        self.levels(&five_baud_levels(byte, bit))
    }
}

/// A low start bit, the data with the lowest bit first, and a high stop bit.
fn five_baud_levels(byte: u8, bit: Duration) -> Vec<(bool, Duration)> {
    let data = (0..8).map(|i| byte >> i & 1 == 0);
    let bits = std::iter::once(true).chain(data).chain([false]);
    let mut levels: Vec<(bool, Duration)> = Vec::new();
    for low in bits {
        match levels.last_mut() {
            // The stop bit is on its own, as an answer can follow it.
            Some((last, time)) if *last == low && low => *time += bit,
            _ => levels.push((low, bit)),
        }
    }
    levels
}

fn wait_until(time: Instant) {
    thread::sleep(time.saturating_duration_since(Instant::now()));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn levels() {
        let bit = Duration::from_millis(200);
        // 0x33: 1 1 0 0 1 1 0 0
        let expected = [
            (true, bit),
            (false, bit),
            (false, bit),
            (true, 2 * bit),
            (false, bit),
            (false, bit),
            (true, 2 * bit),
            (false, bit),
        ];
        assert_eq!(five_baud_levels(0x33, bit), expected);
    }
}
