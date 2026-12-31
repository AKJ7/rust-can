//! What the adapters are connected through. One thread does everything, as they are
//! half-duplex and some of the timing is critical.
#![allow(unsafe_code)]

use std::io::{self, Read as _, Write as _};
use std::net::TcpStream;
use std::time::Duration;

use serialport::{ClearBuffer, SerialPort};

use crate::serial::{Port, transport};
use crate::wire::is_timeout;
use crate::{Error, ErrorKind, Result};

const WRITE_TIMEOUT: Duration = Duration::from_secs(5);

/// A connection to an adapter, for one that is reached in a way that isn't built in.
pub trait Transport: Send {
    /// Reads what there is, and waits up to `timeout` for the first byte. 0 means that the
    /// connection was closed.
    ///
    /// # Errors
    ///
    /// [`io::ErrorKind::TimedOut`] or [`io::ErrorKind::WouldBlock`] if nothing came in time.
    /// All others mean that the connection is broken.
    fn read(&mut self, bytes: &mut [u8], timeout: Duration) -> io::Result<usize>;

    /// Writes all the bytes.
    ///
    /// # Errors
    ///
    /// If the connection is broken.
    fn write(&mut self, bytes: &[u8]) -> io::Result<()>;

    /// Drops what was received but not read yet.
    ///
    /// # Errors
    ///
    /// If the connection is broken.
    fn clear(&mut self) -> io::Result<()> {
        let mut bytes = [0; 256];
        loop {
            match self.read(&mut bytes, Duration::ZERO) {
                Ok(0) => return Err(io::ErrorKind::UnexpectedEof.into()),
                Ok(_) => {}
                Err(e) if is_timeout(&e) => return Ok(()),
                Err(e) => return Err(e),
            }
        }
    }

    /// Changes the speed of a serial port.
    ///
    /// # Errors
    ///
    /// [`io::ErrorKind::Unsupported`] for what has none, which is what this does by default.
    fn set_baud_rate(&mut self, _baud_rate: u32) -> io::Result<()> {
        Err(io::ErrorKind::Unsupported.into())
    }

    /// Holds the line low (a break), or ends that.
    ///
    /// # Errors
    ///
    /// [`io::ErrorKind::Unsupported`] for what can't, which is what this does by default.
    fn set_break(&mut self, _low: bool) -> io::Result<()> {
        Err(io::ErrorKind::Unsupported.into())
    }
}

/// Opens a port. The second value says whether its speed can be changed.
pub(super) fn open(port: &Port) -> Result<(Box<dyn Transport>, bool)> {
    port.check_address()?;
    let address = port.address.as_str();
    match address.split_once("://") {
        None => Ok((Box::new(Serial::open(port)?), true)),
        Some(("socket", rest)) => {
            let stream = transport::connect(rest.trim_end_matches('/'));
            Ok((
                Box::new(Socket(stream.map_err(|e| port.failed(&e))?)),
                false,
            ))
        }
        Some(("bt" | "rfcomm", rest)) => Ok((classic(port, rest)?, false)),
        #[cfg(all(
            feature = "ble",
            any(target_os = "linux", target_os = "macos", windows)
        ))]
        Some(("ble", rest)) => Ok((super::ble::open(port, rest)?, false)),
        #[cfg(not(all(
            feature = "ble",
            any(target_os = "linux", target_os = "macos", windows)
        )))]
        Some(("ble", _)) => Err(Error::new(
            ErrorKind::Unavailable,
            format!("{address}: built without the `ble` feature, which this needs"),
        )),
        Some(_) => Err(Error::new(
            ErrorKind::Unsupported,
            format!("{address}: only serial ports, socket://, bt:// and ble:// are supported"),
        )),
    }
}

/// Connects by classic Bluetooth.
pub(super) fn classic(port: &Port, address: &str) -> Result<Box<dyn Transport>> {
    Ok(Box::new(Socket(bluetooth(port, address)?)))
}

/// Not `TcpStream` itself, whose own `read` and `write` it would get in the way of.
struct Socket(TcpStream);

impl Transport for Socket {
    fn read(&mut self, bytes: &mut [u8], timeout: Duration) -> io::Result<usize> {
        // Zero is not allowed.
        self.0
            .set_read_timeout(Some(timeout.max(Duration::from_millis(1))))?;
        retry(|| self.0.read(bytes))
    }

    fn write(&mut self, bytes: &[u8]) -> io::Result<()> {
        self.0.set_write_timeout(Some(WRITE_TIMEOUT))?;
        self.0.write_all(bytes)
    }
}

fn retry(mut read: impl FnMut() -> io::Result<usize>) -> io::Result<usize> {
    loop {
        match read() {
            Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
            result => return result,
        }
    }
}

struct Serial(Box<dyn SerialPort>);

impl Serial {
    fn open(port: &Port) -> Result<Self> {
        let builder = port.builder().timeout(WRITE_TIMEOUT);
        let mut native = builder.open_native().map_err(|e| port.serial_failed(&e))?;
        #[cfg(target_os = "linux")]
        low_latency(&native);
        port.prepare(&mut native);
        Ok(Self(Box::new(native)))
    }
}

impl Transport for Serial {
    fn read(&mut self, bytes: &mut [u8], timeout: Duration) -> io::Result<usize> {
        self.0.set_timeout(timeout)?;
        retry(|| self.0.read(bytes))
    }

    fn write(&mut self, bytes: &[u8]) -> io::Result<()> {
        self.0.set_timeout(WRITE_TIMEOUT)?;
        self.0.write_all(bytes)
    }

    fn clear(&mut self) -> io::Result<()> {
        Ok(self.0.clear(ClearBuffer::Input)?)
    }

    fn set_baud_rate(&mut self, baud_rate: u32) -> io::Result<()> {
        Ok(self.0.set_baud_rate(baud_rate)?)
    }

    fn set_break(&mut self, low: bool) -> io::Result<()> {
        Ok(if low {
            self.0.set_break()
        } else {
            self.0.clear_break()
        }?)
    }
}

/// Asks the driver to pass on every byte at once. An FTDI chip otherwise keeps them for up to
/// 16 ms, which hides the pauses between messages.
#[cfg(target_os = "linux")]
fn low_latency(port: &serialport::TTYPort) {
    use std::os::fd::AsRawFd as _;

    /// `ASYNC_LOW_LATENCY`.
    const LOW_LATENCY: libc::c_int = 1 << 13;
    /// Where `struct serial_struct` has its flags, after four other numbers of this size.
    const FLAGS: usize = 4;

    /// Larger than `struct serial_struct`, which `libc` doesn't have.
    #[repr(C, align(8))]
    struct Settings([libc::c_int; 64]);

    let mut settings = Settings([0; 64]);
    // SAFETY: the kernel fills in a `serial_struct`, for which there is more than enough room.
    let got = unsafe { libc::ioctl(port.as_raw_fd(), libc::TIOCGSERIAL as _, &raw mut settings) };
    // Not every serial port has these settings.
    if got == 0 && settings.0[FLAGS] & LOW_LATENCY == 0 {
        settings.0[FLAGS] |= LOW_LATENCY;
        // SAFETY: what the kernel gave, with one flag more.
        let set = unsafe {
            libc::ioctl(
                port.as_raw_fd(),
                libc::TIOCSSERIAL as _,
                &raw const settings,
            )
        };
        if set != 0 {
            log::debug!("no low latency: {}", io::Error::last_os_error());
        }
    }
}

/// An address such as `AA:BB:CC:DD:EE:FF`, and the RFCOMM channel after it.
#[cfg_attr(not(target_os = "linux"), allow(dead_code))]
fn parse_bluetooth(text: &str) -> Option<([u8; 6], u8)> {
    let (address, channel) = match text.split_once('/') {
        Some((address, "")) => (address, 1),
        Some((address, channel)) => (address, channel.parse().ok()?),
        None => (text, 1),
    };
    let mut bytes = [0; 6];
    let mut parts = address.split(':');
    for byte in &mut bytes {
        let part = parts.next().filter(|p| p.len() == 2)?;
        *byte = u8::from_str_radix(part, 16).ok()?;
    }
    // RFCOMM has 30.
    (parts.next().is_none() && (1..=30).contains(&channel)).then_some((bytes, channel))
}

#[cfg(not(target_os = "linux"))]
fn bluetooth(port: &Port, _: &str) -> Result<TcpStream> {
    Err(Error::new(
        ErrorKind::Unsupported,
        format!(
            "{}: this needs Linux; pair the adapter and open its serial port",
            port.address
        ),
    ))
}

/// An RFCOMM connection. It reads and writes as TCP does.
#[cfg(target_os = "linux")]
fn bluetooth(port: &Port, address: &str) -> Result<TcpStream> {
    let Some((address, channel)) = parse_bluetooth(address) else {
        return Err(Error::new(
            ErrorKind::InvalidInput,
            format!("{} is not of the form bt://AA:BB:CC:DD:EE:FF", port.address),
        ));
    };
    connect_rfcomm(address, channel).map_err(|e| port.failed(&format!("{e}; is it paired?")))
}

#[cfg(target_os = "linux")]
fn connect_rfcomm(mut address: [u8; 6], channel: u8) -> io::Result<TcpStream> {
    use std::os::fd::{AsRawFd as _, FromRawFd as _, OwnedFd};

    const BTPROTO_RFCOMM: libc::c_int = 3;
    const CONNECT_TIMEOUT: Duration = Duration::from_secs(10);

    /// `struct sockaddr_rc`.
    #[repr(C)]
    struct Address {
        family: libc::sa_family_t,
        /// Lowest byte first.
        device: [u8; 6],
        channel: u8,
    }

    let kind = libc::SOCK_STREAM | libc::SOCK_CLOEXEC;
    // SAFETY: takes no pointers.
    let fd = unsafe { libc::socket(libc::AF_BLUETOOTH, kind, BTPROTO_RFCOMM) };
    if fd < 0 {
        return Err(io::Error::last_os_error());
    }
    // SAFETY: a new descriptor that nothing else owns.
    let stream = TcpStream::from(unsafe { OwnedFd::from_raw_fd(fd) });
    // Also limits how long connecting takes.
    stream.set_write_timeout(Some(CONNECT_TIMEOUT))?;
    address.reverse();
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)] // 31
    let address = Address {
        family: libc::AF_BLUETOOTH as libc::sa_family_t,
        device: address,
        channel,
    };
    #[allow(clippy::cast_possible_truncation)] // 10
    // SAFETY: `address` is a live `sockaddr_rc`, and the length is its size.
    let result = unsafe {
        libc::connect(
            stream.as_raw_fd(),
            (&raw const address).cast(),
            size_of::<Address>() as libc::socklen_t,
        )
    };
    if result < 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(stream)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bluetooth_addresses() {
        let address = [0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x0F];
        assert_eq!(parse_bluetooth("AA:bb:CC:DD:EE:0F"), Some((address, 1)));
        assert_eq!(parse_bluetooth("AA:BB:CC:DD:EE:0F/3"), Some((address, 3)));
        for bad in [
            "",
            "AA:BB:CC:DD:EE",
            "AA:BB:CC:DD:EE:0F:11",
            "AA:BB:CC:DD:EE:G0",
            "AA:BB:CC:DD:EE:0F/31",
            "A:BB:CC:DD:EE:0F",
        ] {
            assert_eq!(parse_bluetooth(bad), None, "{bad}");
        }
    }

    #[test]
    fn unknown_schemes() {
        let err = open(&Port::new("ftp://host", 1)).err().unwrap();
        assert_eq!(err.kind(), ErrorKind::Unsupported);
        #[cfg(not(all(
            feature = "ble",
            any(target_os = "linux", target_os = "macos", windows)
        )))]
        {
            let err = open(&Port::new("ble://OBDII", 1)).err().unwrap();
            assert_eq!(err.kind(), ErrorKind::Unavailable);
        }
        let err = open(&Port::new("", 1)).err().unwrap();
        assert_eq!(err.kind(), ErrorKind::InvalidInput);
    }
}
