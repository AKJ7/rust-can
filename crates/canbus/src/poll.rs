//! Waiting for a file descriptor with a timeout.
#![allow(unsafe_code)]

use std::io;
use std::os::fd::{AsRawFd, BorrowedFd};
use std::time::{Duration, Instant};

/// What to wait for.
#[derive(Debug, Clone, Copy)]
pub(crate) enum Interest {
    Readable,
    #[cfg_attr(not(all(feature = "socketcan", target_os = "linux")), allow(dead_code))]
    Writable,
}

/// Waits until the descriptor is ready or has an error to report. `false` means the
/// timeout ran out; `None` waits forever.
pub(crate) fn wait(
    fd: BorrowedFd<'_>,
    interest: Interest,
    timeout: Option<Duration>,
) -> io::Result<bool> {
    // A timeout too long to represent is the same as none.
    let deadline = timeout.and_then(|t| Instant::now().checked_add(t));
    let mut poll_fd = libc::pollfd {
        fd: fd.as_raw_fd(),
        events: match interest {
            Interest::Readable => libc::POLLIN,
            Interest::Writable => libc::POLLOUT,
        },
        revents: 0,
    };
    loop {
        let remaining = deadline.map(|d| d.saturating_duration_since(Instant::now()));
        // Rounded up, so as not to return early. Longer waits than fit take several.
        let millis = remaining.map_or(-1, |r| {
            i32::try_from(r.as_nanos().div_ceil(1_000_000)).unwrap_or(i32::MAX)
        });
        // SAFETY: `poll_fd` is one valid `pollfd`, and the count says so.
        let n = unsafe { libc::poll(&raw mut poll_fd, 1, millis) };
        if n > 0 {
            return Ok(true);
        }
        if n < 0 {
            let error = io::Error::last_os_error();
            if error.kind() != io::ErrorKind::Interrupted {
                return Err(error);
            }
        }
        if deadline.is_some_and(|d| Instant::now() >= d) {
            return Ok(false);
        }
    }
}
