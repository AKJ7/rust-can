//! What the adapters are connected through: a serial port, or TCP.

use std::io::{self, Read};
use std::net::{TcpStream, ToSocketAddrs};
use std::time::Duration;

use serialport::{ClearBuffer, FlowControl, SerialPort, StopBits};

use crate::wire::Output;
use crate::{Error, ErrorKind, Result};

const CONNECT_TIMEOUT: Duration = Duration::from_secs(5);
/// How long a read waits, after which the receiving thread looks whether to stop.
///
/// On Windows, a write waits for a read in another thread to end, so reads are short.
const READ_TIMEOUT: Duration = Duration::from_millis(if cfg!(windows) { 1 } else { 50 });
/// For "forever", as serial ports have no such timeout.
const VERY_LONG: Duration = Duration::from_secs(7 * 24 * 3600);

/// How to reach an adapter.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Port {
    /// The serial port, such as `/dev/ttyUSB0` or `COM5`, or `socket://HOST:PORT` for one
    /// that is reached over TCP, as pyserial has it.
    pub address: String,
    /// The speed of the serial port in bit/s, which is not the bitrate of the CAN bus.
    pub baud_rate: u32,
    /// Whether to use hardware flow control.
    pub rtscts: bool,
    /// Whether to send two stop bits.
    pub two_stop_bits: bool,
}

impl Port {
    /// A port without flow control and with one stop bit.
    pub fn new(address: impl Into<String>, baud_rate: u32) -> Self {
        Self {
            address: address.into(),
            baud_rate,
            rtscts: false,
            two_stop_bits: false,
        }
    }

    pub(super) fn open(&self) -> Result<(Box<dyn Read + Send>, Box<dyn Output>)> {
        let failed = |e: &dyn std::fmt::Display| self.failed(e);
        self.check_address()?;
        if let Some((scheme, rest)) = self.address.split_once("://") {
            if scheme != "socket" {
                return Err(Error::new(
                    ErrorKind::Unsupported,
                    format!("{}: only socket://HOST:PORT is supported", self.address),
                ));
            }
            let stream = connect(rest.trim_end_matches('/')).map_err(|e| failed(&e))?;
            let clone = stream.try_clone().map_err(|e| failed(&e))?;
            return Ok((Box::new(stream), Box::new(clone)));
        }
        self.open_serial().map_err(|e| self.serial_failed(&e))
    }

    pub(crate) fn failed(&self, e: &dyn std::fmt::Display) -> Error {
        Error::new(
            ErrorKind::Initialization,
            format!("can't open {}: {e}", self.address),
        )
    }

    pub(crate) fn serial_failed(&self, e: &serialport::Error) -> Error {
        let hint = if e.kind() == serialport::ErrorKind::Io(io::ErrorKind::PermissionDenied)
            && cfg!(target_os = "linux")
        {
            " (on many systems, only members of the group `dialout` or `uucp` may)"
        } else {
            ""
        };
        self.failed(&format!("{e}{hint}"))
    }

    pub(crate) fn check_address(&self) -> Result<()> {
        if self.address.is_empty() {
            return Err(Error::new(
                ErrorKind::InvalidInput,
                "the channel has to be a serial port, such as /dev/ttyUSB0 or COM5",
            ));
        }
        Ok(())
    }

    fn open_serial(&self) -> serialport::Result<(Box<dyn Read + Send>, Box<dyn Output>)> {
        let mut port = self.builder().timeout(READ_TIMEOUT).open()?;
        self.prepare(&mut *port);
        let output = SerialOutput(port.try_clone()?);
        Ok((Box::new(SerialInput(port)), Box::new(output)))
    }

    pub(crate) fn builder(&self) -> serialport::SerialPortBuilder {
        serialport::new(&self.address, self.baud_rate)
            .flow_control(if self.rtscts {
                FlowControl::Hardware
            } else {
                FlowControl::None
            })
            .stop_bits(if self.two_stop_bits {
                StopBits::Two
            } else {
                StopBits::One
            })
    }

    pub(crate) fn prepare(&self, port: &mut dyn SerialPort) {
        // Many USB adapters only send while these say that someone listens. Not everything
        // that looks like a serial port has them.
        let _ = port.write_data_terminal_ready(true);
        if !self.rtscts {
            let _ = port.write_request_to_send(true);
        }
        let _ = port.clear(ClearBuffer::Input);
    }
}

pub(crate) fn connect(address: &str) -> io::Result<TcpStream> {
    let mut last = None;
    for address in address.to_socket_addrs()? {
        match TcpStream::connect_timeout(&address, CONNECT_TIMEOUT) {
            Ok(stream) => {
                stream.set_nodelay(true)?;
                stream.set_read_timeout(Some(READ_TIMEOUT))?;
                return Ok(stream);
            }
            Err(e) => last = Some(e),
        }
    }
    Err(last.unwrap_or_else(|| io::Error::new(io::ErrorKind::NotFound, "no such host")))
}

struct SerialInput(Box<dyn SerialPort>);

impl Read for SerialInput {
    fn read(&mut self, bytes: &mut [u8]) -> io::Result<usize> {
        let result = self.0.read(bytes);
        if cfg!(windows) && !matches!(result, Ok(n) if n > 0) {
            // Lets a waiting write go first.
            std::thread::sleep(Duration::from_millis(1));
        }
        result
    }
}

struct SerialOutput(Box<dyn SerialPort>);

impl io::Write for SerialOutput {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        self.0.write(bytes)
    }

    fn flush(&mut self) -> io::Result<()> {
        // Waiting for the adapter to take everything can last forever, so not longer than
        // this.
        for _ in 0..200 {
            if self.0.bytes_to_write()? == 0 {
                break;
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        Ok(())
    }
}

impl Output for SerialOutput {
    fn set_timeout(&mut self, timeout: Option<Duration>) -> io::Result<()> {
        let timeout = timeout.unwrap_or(VERY_LONG).min(VERY_LONG);
        Ok(self.0.set_timeout(timeout)?)
    }
}
