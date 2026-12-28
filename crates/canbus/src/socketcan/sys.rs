//! The system calls the `socketcan` crate has no safe form for: receiving with the
//! message flags, which tell our own frames from others', and reading the MTU.
#![allow(unsafe_code)]

use std::io;
use std::mem::{self, MaybeUninit};
use std::os::fd::{AsRawFd, BorrowedFd};

/// `CANFD_MTU`: the size of `struct canfd_frame`.
pub(super) const FD_MTU: usize = 72;
/// `CAN_MTU`: the size of `struct can_frame`.
pub(super) const CLASSIC_MTU: usize = 16;

/// Room for a `SCM_TIMESTAMPING` control message, aligned as `cmsghdr` needs.
#[repr(C)]
union Control {
    _align: libc::cmsghdr,
    bytes: [u8; 128],
}

/// A received frame, as the kernel gave it.
#[derive(Debug)]
pub(super) struct Received {
    pub(super) bytes: [u8; FD_MTU],
    pub(super) len: usize,
    /// Whether this very socket sent it.
    pub(super) own: bool,
    /// When the kernel got it, in nanoseconds since the Unix epoch.
    pub(super) software: Option<u64>,
    /// When the adapter got it, in nanoseconds of a clock of its own.
    pub(super) hardware: Option<u64>,
}

fn nanos(t: libc::timespec) -> Option<u64> {
    #[allow(clippy::useless_conversion, clippy::unnecessary_fallible_conversions)]
    // The fields are 32 bits wide on some systems.
    let (secs, nanos) = (
        u64::try_from(t.tv_sec).ok()?,
        u64::try_from(t.tv_nsec).ok()?,
    );
    let total = secs.checked_mul(1_000_000_000)?.checked_add(nanos)?;
    // The kernel leaves the timestamps it doesn't have at zero.
    (total != 0).then_some(total)
}

/// Receives one frame, without waiting on a non-blocking socket.
pub(super) fn receive(fd: BorrowedFd<'_>) -> io::Result<Received> {
    let mut bytes = [0u8; FD_MTU];
    let mut control = Control { bytes: [0; 128] };
    let mut iov = libc::iovec {
        iov_base: bytes.as_mut_ptr().cast(),
        iov_len: bytes.len(),
    };
    // SAFETY: a `msghdr` of zeros is valid: no name, no buffers.
    let mut msg: libc::msghdr = unsafe { mem::zeroed() };
    msg.msg_iov = &raw mut iov;
    msg.msg_iovlen = 1;
    msg.msg_control = (&raw mut control).cast();
    #[allow(clippy::useless_conversion, clippy::cast_possible_truncation)]
    {
        msg.msg_controllen = mem::size_of::<Control>() as _; // the type varies by libc
    }
    // SAFETY: `msg` points to live buffers of the lengths it gives.
    let n = unsafe { libc::recvmsg(fd.as_raw_fd(), &raw mut msg, 0) };
    let len = usize::try_from(n).map_err(|_| io::Error::last_os_error())?;

    let (mut software, mut hardware) = (None, None);
    // SAFETY: the kernel filled in `msg`, and its control buffer is still alive.
    let mut header = unsafe { libc::CMSG_FIRSTHDR(&raw const msg) };
    while !header.is_null() {
        // SAFETY: not null, so it points to a header in the control buffer.
        let head = unsafe { header.read() };
        #[allow(clippy::cast_possible_truncation)] // a few dozen bytes
        // SAFETY: only computes a length.
        let wanted = unsafe { libc::CMSG_LEN(mem::size_of::<[libc::timespec; 3]>() as u32) };
        #[allow(clippy::unnecessary_cast)] // the type varies by libc
        if head.cmsg_level == libc::SOL_SOCKET
            && head.cmsg_type == libc::SCM_TIMESTAMPING
            && head.cmsg_len as usize >= wanted as usize
        {
            // SAFETY: the kernel's `struct scm_timestamping` is three `timespec`s, and
            // the length says they are all there. They may be unaligned.
            let times = unsafe {
                libc::CMSG_DATA(header)
                    .cast::<[libc::timespec; 3]>()
                    .read_unaligned()
            };
            software = nanos(times[0]);
            hardware = nanos(times[2]);
        }
        // SAFETY: `header` is from this `msg`.
        header = unsafe { libc::CMSG_NXTHDR(&raw const msg, header) };
    }
    Ok(Received {
        bytes,
        len,
        own: msg.msg_flags & libc::MSG_CONFIRM != 0,
        software,
        hardware,
    })
}

/// The MTU of a network interface.
pub(super) fn mtu(fd: BorrowedFd<'_>, interface: &str) -> io::Result<usize> {
    let mut request = MaybeUninit::<libc::ifreq>::zeroed();
    // SAFETY: an `ifreq` of zeros is valid.
    let request = unsafe { request.assume_init_mut() };
    // One byte is left for the terminating zero.
    if interface.len() >= request.ifr_name.len() {
        return Err(io::ErrorKind::InvalidInput.into());
    }
    for (to, from) in request.ifr_name.iter_mut().zip(interface.bytes()) {
        *to = libc::c_char::from_ne_bytes([from]);
    }
    // SAFETY: SIOCGIFMTU reads the name and writes the MTU of a valid `ifreq`.
    let result = unsafe {
        libc::ioctl(
            fd.as_raw_fd(),
            libc::SIOCGIFMTU as _,
            std::ptr::from_mut(request),
        )
    };
    if result < 0 {
        return Err(io::Error::last_os_error());
    }
    // SAFETY: SIOCGIFMTU succeeded, so this is the field it set.
    let mtu = unsafe { request.ifr_ifru.ifru_mtu };
    usize::try_from(mtu).map_err(|_| io::ErrorKind::InvalidData.into())
}
