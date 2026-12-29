//! Receiving datagrams with a timeout.
#![cfg_attr(windows, allow(unsafe_code))]

use std::io;
use std::net::UdpSocket;
use std::time::Duration;

/// Prepares a socket for [`readable`].
pub(crate) fn set_timeout(socket: &UdpSocket, timeout: Duration) -> io::Result<()> {
    if cfg!(windows) {
        // A read that times out there can take a datagram with it that arrives just then.
        socket.set_nonblocking(true)
    } else {
        socket.set_read_timeout(Some(timeout))
    }
}

/// To be called before every read. After that, the read doesn't wait longer than the timeout.
#[cfg(not(windows))]
#[allow(clippy::unnecessary_wraps)] // as on Windows
pub(crate) fn readable(_: &UdpSocket, _: Duration) -> io::Result<()> {
    Ok(())
}

/// To be called before every read. After that, the read doesn't wait longer than the timeout.
#[cfg(windows)]
pub(crate) fn readable(socket: &UdpSocket, timeout: Duration) -> io::Result<()> {
    use std::os::windows::io::AsRawSocket as _;
    use windows_sys::Win32::Networking::WinSock::{POLLRDNORM, SOCKET_ERROR, WSAPOLLFD, WSAPoll};

    #[allow(clippy::cast_possible_truncation)] // the same number, by another name
    let mut poll = WSAPOLLFD {
        fd: socket.as_raw_socket() as _,
        events: POLLRDNORM,
        revents: 0,
    };
    let millis = i32::try_from(timeout.as_millis()).unwrap_or(i32::MAX);
    // SAFETY: `poll` is one valid `WSAPOLLFD`, and the count says so.
    if unsafe { WSAPoll(&raw mut poll, 1, millis) } == SOCKET_ERROR {
        return Err(io::Error::last_os_error());
    }
    // The read tells whether there is something.
    Ok(())
}
