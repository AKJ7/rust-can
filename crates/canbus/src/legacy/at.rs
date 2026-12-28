//! The commands of ELM327 adapters, and of the STN chips in OBDLink adapters, which know
//! more.
//!
//! A command is a line that ends in CR. The adapter answers with lines, and then `>` when it
//! is ready for the next. While it listens to the bus, any character makes it stop.
//!
//! From the ELM327's data sheet, and the "OBDLink Family Reference and Programming Manual".

use std::collections::VecDeque;
use std::thread;
use std::time::{Duration, Instant};

use super::{lost, transport};
use crate::serial::Port;
use crate::wire::is_timeout;
use crate::{BusConfig, Error, ErrorKind, Options, Result};

/// The usual ones, most likely first: OBDLink adapters have the first, others the second or
/// third.
const BAUD_RATES: [u32; 3] = [115_200, 38_400, 9_600];
const COMMAND_TIMEOUT: Duration = Duration::from_secs(2);
/// At the prompt it means nothing, whereas CR would repeat the last command.
const INTERRUPT: &[u8] = b" ";
/// How long the adapter is left alone after it was given something to send, so that it gets
/// to do so.
const SENDING: Duration = Duration::from_millis(50);
/// How long a read takes when nothing is received, and so how long a request may wait.
pub(super) const LISTEN: Duration = Duration::from_millis(10);
/// Lines are much shorter. More than this is noise.
const MAX_LINE: usize = 4096;

/// How to reach an ELM327 or OBDLink adapter.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Adapter {
    /// The serial port, or an address as [`legacy`](crate::legacy#channels) says.
    pub address: String,
    /// The speed of the serial port in bit/s. `None` tries the usual ones.
    pub baud_rate: Option<u32>,
    /// How long the adapter may take to answer when it is opened.
    pub timeout: Duration,
}

impl Adapter {
    /// An adapter at an address.
    pub fn new(address: impl Into<String>) -> Self {
        Self {
            address: address.into(),
            baud_rate: None,
            timeout: Duration::from_secs(3),
        }
    }

    /// Reads the options that every bus of these adapters has.
    pub(super) fn from_options(config: &BusConfig, options: &mut Options<'_>) -> Result<Self> {
        let mut this = Self::new(&config.channel);
        for name in ["serial_baudrate", "baudrate"] {
            this.baud_rate = this.baud_rate.or(options.int(name)?);
        }
        if let Some(timeout) = super::seconds(options, "timeout")? {
            this.timeout = timeout;
        }
        Ok(this)
    }
}

#[derive(Debug, PartialEq, Eq)]
pub(super) enum Output {
    Line(String),
    Prompt,
}

/// Splits what the adapter says into lines and prompts.
#[derive(Debug, Default)]
struct Lines {
    line: String,
    ready: VecDeque<Output>,
}

impl Lines {
    fn feed(&mut self, bytes: &[u8]) {
        for &byte in bytes {
            match byte {
                b'\r' | b'\n' | b'>' => {
                    let line = std::mem::take(&mut self.line);
                    let line = line.trim();
                    if !line.is_empty() {
                        self.ready.push_back(Output::Line(line.to_owned()));
                    }
                    if byte == b'>' {
                        self.ready.push_back(Output::Prompt);
                    }
                }
                b' '..=b'~' if self.line.len() < MAX_LINE => self.line.push(byte.into()),
                // Some add zeros.
                _ => {}
            }
        }
    }
}

/// An adapter that was reset and answers.
pub(super) struct Elm {
    interface: &'static str,
    address: String,
    transport: Box<dyn super::Transport>,
    lines: Lines,
    /// Whether it is at the prompt.
    idle: bool,
    /// When it was last given something to send.
    sent: Option<Instant>,
    /// What it says it is.
    pub(super) device: String,
    /// Whether it knows the commands that start with ST.
    pub(super) stn: bool,
}

impl Elm {
    pub(super) fn open(interface: &'static str, adapter: &Adapter) -> Result<Self> {
        let first = adapter.baud_rate.unwrap_or(BAUD_RATES[0]);
        let port = Port::new(&adapter.address, first);
        let (transport, has_speed) = transport::open(&port)?;
        let others: &[u32] = if has_speed && adapter.baud_rate.is_none() {
            &BAUD_RATES[1..]
        } else {
            &[]
        };
        Self::set_up(interface, adapter, transport, others)
    }

    /// Uses a connection that is open. If nothing answers, the other speeds are tried.
    pub(super) fn set_up(
        interface: &'static str,
        adapter: &Adapter,
        transport: Box<dyn super::Transport>,
        other_speeds: &[u32],
    ) -> Result<Self> {
        let mut this = Self {
            interface,
            address: adapter.address.clone(),
            transport,
            lines: Lines::default(),
            idle: true,
            sent: None,
            device: String::new(),
            stn: false,
        };
        let mut speeds = other_speeds.iter();
        while !this.reset(adapter.timeout)? {
            let Some(speed) = speeds.next() else {
                return Err(this.initialization("no ELM327 or OBDLink adapter answers"));
            };
            this.transport
                .set_baud_rate(*speed)
                .map_err(|e| this.initialization(e))?;
        }
        // No echo, no line feeds, but spaces and headers.
        for command in ["ATE0", "ATL0", "ATS1", "ATH1"] {
            this.set(command)?;
        }
        if let Some(device) = this.ask("STI")?.into_iter().next().filter(|l| l != "?") {
            this.stn = true;
            this.device = device;
        }
        Ok(this)
    }

    /// Whether it answers.
    fn reset(&mut self, timeout: Duration) -> Result<bool> {
        let failed = |e| lost(self.interface, e);
        self.transport.write(INTERRUPT).map_err(failed)?;
        thread::sleep(Duration::from_millis(200));
        self.transport.clear().map_err(failed)?;
        self.lines = Lines::default();
        self.idle = true;
        match self.run("ATZ", timeout) {
            Ok(lines) => {
                let version = lines
                    .iter()
                    .find(|l| l.contains("ELM") || l.contains("STN"));
                self.device = version.or(lines.last()).cloned().unwrap_or_default();
                Ok(true)
            }
            Err(e) if e.kind() == ErrorKind::Closed => Err(e),
            Err(_) => Ok(false),
        }
    }

    pub(super) fn initialization(&self, what: impl std::fmt::Display) -> Error {
        let message = format!("{} on {}: {what}", self.interface, self.address);
        Error::new(ErrorKind::Initialization, message)
    }

    pub(super) fn operation(&self, what: impl std::fmt::Display) -> Error {
        let message = format!("{} on {}: {what}", self.interface, self.address);
        Error::new(ErrorKind::Operation, message)
    }

    /// The next thing it says, unless it says nothing for this long.
    pub(super) fn next(&mut self, timeout: Duration) -> Result<Option<Output>> {
        if self.lines.ready.is_empty() {
            let mut bytes = [0; 1024];
            match self.transport.read(&mut bytes, timeout) {
                Ok(0) => {
                    let e = std::io::ErrorKind::UnexpectedEof.into();
                    return Err(lost(self.interface, e));
                }
                Ok(n) => self.lines.feed(&bytes[..n]),
                Err(e) if is_timeout(&e) => {}
                Err(e) => return Err(lost(self.interface, e)),
            }
        }
        let output = self.lines.ready.pop_front();
        if output == Some(Output::Prompt) {
            self.idle = true;
        }
        Ok(output)
    }

    /// Whether it is ready for a command, instead of listening.
    pub(super) fn is_idle(&self) -> bool {
        self.idle
    }

    /// Sends a line, at the prompt.
    pub(super) fn begin(&mut self, line: &str) -> Result<()> {
        self.idle = false;
        self.sent = None;
        self.transport
            .write(format!("{line}\r").as_bytes())
            .map_err(|e| lost(self.interface, e))
    }

    /// The same for one that sends something on the bus.
    pub(super) fn begin_sending(&mut self, line: &str) -> Result<()> {
        self.begin(line)?;
        self.sent = Some(Instant::now());
        Ok(())
    }

    /// Everything until the prompt.
    pub(super) fn finish(
        &mut self,
        what: &str,
        timeout: Duration,
        mut each: impl FnMut(String),
    ) -> Result<()> {
        let end = Instant::now() + timeout;
        while !self.idle {
            let left = end.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return Err(self.operation(format!("no answer to {what}")));
            }
            if let Some(Output::Line(line)) = self.next(left.min(COMMAND_TIMEOUT))? {
                each(line);
            }
        }
        Ok(())
    }

    fn run(&mut self, command: &str, timeout: Duration) -> Result<Vec<String>> {
        self.begin(command)?;
        let mut lines = Vec::new();
        self.finish(command, timeout, |line| {
            // Until it is turned off, there is an echo.
            if line != command {
                lines.push(line);
            }
        })?;
        Ok(lines)
    }

    /// What it answers, which is `?` for commands it doesn't know.
    pub(super) fn ask(&mut self, command: &str) -> Result<Vec<String>> {
        self.run(command, COMMAND_TIMEOUT)
    }

    /// Whether it did that.
    pub(super) fn try_set(&mut self, command: &str) -> Result<bool> {
        Ok(!self.ask(command)?.iter().any(|line| line == "?"))
    }

    pub(super) fn set(&mut self, command: &str) -> Result<()> {
        if self.try_set(command)? {
            Ok(())
        } else {
            Err(self.operation(format!("the adapter doesn't support {command}")))
        }
    }

    /// Makes it stop listening. What it still has to say goes to `each`.
    pub(super) fn interrupt(&mut self, mut each: impl FnMut(String)) -> Result<()> {
        if let Some(sent) = self.sent.take() {
            while !self.idle {
                let left = (sent + SENDING).saturating_duration_since(Instant::now());
                if left.is_zero() {
                    break;
                }
                if let Some(Output::Line(line)) = self.next(left)? {
                    each(line);
                }
            }
        }
        for _ in 0..3 {
            if self.idle {
                return Ok(());
            }
            self.transport
                .write(INTERRUPT)
                .map_err(|e| lost(self.interface, e))?;
            let end = Instant::now() + COMMAND_TIMEOUT / 2;
            while !self.idle && Instant::now() < end {
                let left = end.saturating_duration_since(Instant::now());
                if let Some(Output::Line(line)) = self.next(left)? {
                    each(line);
                }
            }
        }
        if self.idle {
            return Ok(());
        }
        Err(self.operation("the adapter doesn't stop listening"))
    }

    /// Leaves it at the prompt.
    pub(super) fn close(&mut self) {
        // Nobody is left to tell if this fails.
        let _ = self.interrupt(|_| {});
    }
}

/// Whether a line says that sending failed.
pub(super) fn is_failure(line: &str) -> bool {
    const FAILURES: [&str; 9] = [
        "?",
        "CAN ERROR",
        "BUS ERROR",
        "BUS BUSY",
        "FB ERROR",
        "DATA ERROR",
        "UNABLE TO CONNECT",
        "ERR",
        "LV RESET",
    ];
    // Such as "BUS INIT: ...ERROR".
    let init = line.starts_with("BUS INIT") && line.ends_with("ERROR");
    init || FAILURES.iter().any(|f| line.starts_with(f))
}

/// Parses `7E 8A`, but not `7E8`.
pub(super) fn hex_bytes<'a>(tokens: impl Iterator<Item = &'a str>) -> Option<Vec<u8>> {
    tokens
        .map(|token| {
            let digits = token.len() == 2 && token.bytes().all(|b| b.is_ascii_hexdigit());
            digits.then(|| u8::from_str_radix(token, 16).ok())?
        })
        .collect()
}

pub(super) fn hex(bytes: &[u8]) -> String {
    use std::fmt::Write as _;

    bytes.iter().fold(String::new(), |mut text, byte| {
        // Writing to a string can't fail.
        let _ = write!(text, "{byte:02X}");
        text
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lines_and_prompts() {
        let mut lines = Lines::default();
        lines.feed(b"ATZ\r\r\r\0ELM327 v1.5\r\r>7E8 0");
        lines.feed(b"1 02 \r>");
        let line = |text: &str| Output::Line(text.into());
        let expected = [
            line("ATZ"),
            line("ELM327 v1.5"),
            Output::Prompt,
            line("7E8 01 02"),
            Output::Prompt,
        ];
        assert_eq!(lines.ready, expected);
    }

    #[test]
    fn failures() {
        for bad in ["?", "BUS INIT: ...ERROR", "UNABLE TO CONNECT", "ERR94"] {
            assert!(is_failure(bad), "{bad}");
        }
        for good in ["BUS INIT: ...OK", "NO DATA", "STOPPED", "48 6B 10 41 00"] {
            assert!(!is_failure(good), "{good}");
        }
    }
}
