//! python-can's human-readable lines.

use std::fmt::{self, Write as _};
use std::io::{self, Write};

use canbus_core::{Error, ErrorKind, Frame, Listener, Message, Result};

use crate::text::{Encoder, direction, micros, raw_id};

/// Shows a message on one line, as python-can does.
///
/// ```
/// use canbus_core::{DataFrame, Message, Timestamp, id};
///
/// let frame = DataFrame::new(id::standard(0x123)?, &[1, 0xAB])?;
/// let msg = Message::new(frame.into(), Timestamp::ZERO).with_channel("can0");
/// assert_eq!(
///     canbus_io::display(&msg).to_string(),
///     "Timestamp:        0.000000    ID:      123    S Rx                DL:  2    \
///      01 ab                       Channel: can0",
/// );
/// # Ok::<(), canbus_core::FrameError>(())
/// ```
pub fn display(msg: &Message) -> impl fmt::Display + '_ {
    Line(msg)
}

struct Line<'a>(&'a Message);

impl fmt::Display for Line<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let msg = self.0;
        let frame = &msg.frame;
        let micros = micros(msg.timestamp.as_nanos());
        let time = format!("{}.{:06}", micros / 1_000_000, micros % 1_000_000);
        let (id, extended) = match frame {
            Frame::Xl(f) => (f.priority().into(), false),
            // As python-can has them.
            Frame::Error(_) => (0, true),
            _ => raw_id(frame),
        };
        let id = if extended {
            format!("{id:08x}")
        } else {
            format!("{id:03x}")
        };
        let (brs, esi) = match frame {
            Frame::Fd(f) => (f.brs(), f.esi()),
            _ => (false, false),
        };
        let pick = |on: bool, yes: &'static str, no: &'static str| if on { yes } else { no };
        let flags = [
            pick(extended, "X", "S"),
            direction(msg.direction),
            pick(matches!(frame, Frame::Error(_)), "E", " "),
            pick(matches!(frame, Frame::Remote(_)), "R", " "),
            match frame {
                Frame::Fd(_) => "F",
                Frame::Xl(_) => "XL",
                _ => " ",
            },
            pick(brs, "BS", "  "),
            pick(esi, "EI", "  "),
        ]
        .join(" ");
        let len = match frame {
            Frame::Remote(f) => f.dlc().into(),
            _ => frame.len(),
        };
        let data = frame.data();
        let hex: Vec<String> = data.iter().map(|b| format!("{b:02x}")).collect();
        let mut line = format!(
            "Timestamp: {time:>15}    ID: {id:>8}    {flags}    DL: {len:2}    {:<24}",
            hex.join(" ")
        );
        if !data.is_empty() && data.iter().all(u8::is_ascii_alphanumeric) {
            let _ = write!(line, "    '{}'", String::from_utf8_lossy(data));
        }
        if let Some(channel) = &msg.channel {
            let _ = write!(line, "    Channel: {channel}");
        }
        f.write_str(line.trim())
    }
}

pub(crate) struct Writer;

impl Encoder for Writer {
    fn message(
        &mut self,
        out: &mut String,
        msg: &Message,
    ) -> std::result::Result<(), &'static str> {
        out.push_str(&display(msg).to_string());
        out.push('\n');
        Ok(())
    }
}

/// A listener that shows every message at once, on the terminal or elsewhere.
///
/// For a file of such lines, [`create`](crate::create) one that ends in `.txt`.
#[derive(Debug)]
pub struct Printer<W> {
    output: W,
    error: Option<io::Error>,
}

impl Printer<io::Stdout> {
    /// Prints to the standard output.
    pub fn stdout() -> Self {
        Self::new(io::stdout())
    }
}

impl<W: Write + Send> Printer<W> {
    /// Prints to anything that takes bytes.
    pub fn new(output: W) -> Self {
        Self {
            output,
            error: None,
        }
    }
}

impl<W: Write + Send> Listener for Printer<W> {
    fn on_message(&mut self, msg: &Message) {
        // Once it failed, for example as a pipe was closed, it will not recover.
        if self.error.is_none() {
            let line = format!("{}\n", display(msg));
            let result = self.output.write_all(line.as_bytes());
            self.error = result.and_then(|()| self.output.flush()).err();
        }
    }

    fn stop(&mut self) -> Result<()> {
        match self.error.take() {
            Some(e) => {
                let message = format!("printing messages failed: {e}");
                Err(Error::new(ErrorKind::Operation, message).with_source(e))
            }
            None => Ok(()),
        }
    }
}
