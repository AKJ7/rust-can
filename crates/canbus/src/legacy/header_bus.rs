//! What J1850 and K-Line have in common for an ELM327: a header of three bytes, then data. The
//! adapter checks and adds the checksum.

use std::marker::PhantomData;
use std::time::Duration;

use super::at::{Elm, LISTEN, Output, hex, hex_bytes, is_failure};
use super::worker::{Driver, Sink};
use crate::{Error, ErrorKind, Result, Timestamp};

/// How long sending may take, with waking up the other side and its responses.
const SEND_TIMEOUT: Duration = Duration::from_secs(10);

pub(super) trait HeaderFrame: Send + Clone + 'static {
    fn from_parts(header: [u8; 3], data: Vec<u8>) -> Self;
    /// What follows a message with these bytes.
    fn checksum(bytes: &[u8]) -> u8;
    fn parts(&self) -> ([u8; 3], &[u8]);
}

pub(super) struct HeaderDriver<F> {
    elm: Elm,
    header: Option<[u8; 3]>,
    _frame: PhantomData<fn() -> F>,
}

impl<F: HeaderFrame> HeaderDriver<F> {
    /// With one of the adapter's protocols.
    pub(super) fn new(mut elm: Elm, protocol: u8) -> Result<Self> {
        for command in ["ATAL".to_owned(), format!("ATSP{protocol}")] {
            elm.set(&command).map_err(|e| {
                Error::new(ErrorKind::Initialization, e.message().to_owned()).with_source(e)
            })?;
        }
        Ok(Self {
            elm,
            header: None,
            _frame: PhantomData,
        })
    }
}

impl<F: HeaderFrame> Driver for HeaderDriver<F> {
    type Request = F;
    type Event = F;

    fn transmit(&mut self, frame: &F, out: &Sink<F>) -> Result<()> {
        self.elm.interrupt(|line| take(&line, out))?;
        let (header, data) = frame.parts();
        if self.header != Some(header) {
            self.elm.set(&format!("ATSH {}", hex(&header)))?;
            self.header = Some(header);
        }
        self.elm.begin(&hex(data))?;
        let (mut answers, mut failure) = (Vec::new(), None);
        self.elm.finish("a message", SEND_TIMEOUT, |line| {
            if is_failure(&line) {
                failure.get_or_insert(line);
            } else {
                answers.push((line, Timestamp::now()));
            }
        })?;
        if let Some(line) = failure {
            return Err(self.elm.operation(match line.as_str() {
                "?" => "the adapter can't send such a message".to_owned(),
                _ => format!("sending failed: {line}"),
            }));
        }
        out.sent(|| frame.clone());
        for (line, time) in answers {
            take_at(&line, time, out);
        }
        Ok(())
    }

    fn listen(&mut self, out: &Sink<F>) -> Result<()> {
        if self.elm.is_idle() {
            self.elm.begin("ATMA")?;
        }
        if let Some(Output::Line(line)) = self.elm.next(LISTEN)? {
            take(&line, out);
        }
        Ok(())
    }

    fn close(&mut self) {
        self.elm.close();
    }
}

fn take<F: HeaderFrame>(line: &str, out: &Sink<F>) {
    take_at(line, Timestamp::now(), out);
}

fn take_at<F: HeaderFrame>(line: &str, time: Timestamp, out: &Sink<F>) {
    match parse(line, F::checksum) {
        Some((header, data)) => out.received(F::from_parts(header, data), time),
        None if line == "BUFFER FULL" => log::warn!("the adapter lost messages: {line}"),
        None => log::debug!("the adapter says: {line}"),
    }
}

/// Parses `48 6B 10 41 00 BE 3E B8 11 FA`. One that was received with errors ends in a word.
///
/// The data sheet says that the checksum is shown along with the header. If the last byte is
/// none, the adapter is taken to have left it out.
fn parse(line: &str, checksum: fn(&[u8]) -> u8) -> Option<([u8; 3], Vec<u8>)> {
    let mut bytes = hex_bytes(line.split_whitespace())?;
    if let Some((last, rest)) = bytes.split_last() {
        if rest.len() > 3 && checksum(rest) == *last {
            bytes.pop();
        }
    }
    let header = *bytes.first_chunk::<3>()?;
    bytes.drain(..3);
    Some((header, bytes))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lines() {
        let sum = |bytes: &[u8]| bytes.iter().fold(0, |sum: u8, b| sum.wrapping_add(*b));
        let expected = Some(([0x48, 0x6B, 0x10], vec![0x41, 0x0C]));
        assert_eq!(parse("48 6B 10 41 0C 10", sum), expected);
        assert_eq!(parse("48 6B 10 41 0C", sum), expected);
        for bad in [
            "48 6B",
            "NO DATA",
            "48 6B 10 41 <DATA ERROR",
            "BUS INIT: OK",
            "486B10",
        ] {
            assert_eq!(parse(bad, sum), None, "{bad}");
        }
    }
}
