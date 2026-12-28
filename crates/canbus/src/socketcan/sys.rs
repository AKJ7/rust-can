//! The system calls the `socketcan` crate has no safe form for: receiving with the
//! message flags, which tell our own frames from others', reading the MTU, CAN XL, and
//! sockets of the broadcast manager.
#![allow(unsafe_code)]

use std::ffi::CString;
use std::io;
use std::mem::{self, MaybeUninit};
use std::os::fd::{AsRawFd, BorrowedFd, FromRawFd, OwnedFd};

/// `CANFD_MTU`: the size of `struct canfd_frame`.
pub(super) const FD_MTU: usize = 72;
/// `CAN_MTU`: the size of `struct can_frame`.
pub(super) const CLASSIC_MTU: usize = 16;
/// `CANXL_MTU`: the size of `struct canxl_frame`.
pub(super) const XL_MTU: usize = 2060;
/// `CANXL_MIN_MTU`: the least that an interface for CAN XL has.
pub(super) const XL_MIN_MTU: usize = 76;

// From `linux/can/raw.h`.
const CAN_RAW_XL_FRAMES: libc::c_int = 7;
const CAN_RAW_XL_VCID_OPTS: libc::c_int = 8;
/// Send the VCID that a frame has, instead of 0.
const VCID_TX_PASS: u8 = 0x02;
/// Receive the VCIDs that a mask chooses, instead of only 0.
const VCID_RX_FILTER: u8 = 0x04;

/// Room for a `SCM_TIMESTAMPING` control message, aligned as `cmsghdr` needs.
#[repr(C)]
union Control {
    _align: libc::cmsghdr,
    bytes: [u8; 128],
}

/// A received frame, as the kernel gave it.
#[derive(Debug)]
pub(super) struct Received {
    pub(super) len: usize,
    /// Whether this very socket sent it.
    pub(super) own: bool,
    /// Whether any socket on this computer sent it.
    pub(super) local: bool,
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

/// Receives one frame, without waiting on a non-blocking socket. A longer one than fits is
/// cut off.
pub(super) fn receive(fd: BorrowedFd<'_>, bytes: &mut [u8]) -> io::Result<Received> {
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
        len,
        own: msg.msg_flags & libc::MSG_CONFIRM != 0,
        local: msg.msg_flags & libc::MSG_DONTROUTE != 0,
        software,
        hardware,
    })
}

fn set_option(fd: BorrowedFd<'_>, name: libc::c_int, value: &[u8]) -> io::Result<()> {
    #[allow(clippy::cast_possible_truncation)] // a few bytes
    // SAFETY: the pointer and length are those of `value`, which the kernel only reads.
    let result = unsafe {
        libc::setsockopt(
            fd.as_raw_fd(),
            libc::SOL_CAN_RAW,
            name,
            value.as_ptr().cast(),
            value.len() as libc::socklen_t,
        )
    };
    if result < 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}

/// Makes a raw socket send and receive CAN XL frames too. Linux 6.2 has them.
pub(super) fn enable_xl(fd: BorrowedFd<'_>) -> io::Result<()> {
    let on: libc::c_int = 1;
    set_option(fd, CAN_RAW_XL_FRAMES, &on.to_ne_bytes())
}

/// Lets XL frames of all virtual networks through, as they are. Linux 6.9 has this.
pub(super) fn pass_vcids(fd: BorrowedFd<'_>) -> io::Result<()> {
    // `struct can_raw_vcid_options`: flags, VCID to send, VCID to receive, and its mask.
    let options = [VCID_TX_PASS | VCID_RX_FILTER, 0, 0, 0];
    set_option(fd, CAN_RAW_XL_VCID_OPTS, &options)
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

/// Opens a socket of the kernel's broadcast manager on a network interface.
pub(super) fn open_bcm(interface: &str) -> io::Result<OwnedFd> {
    let name = CString::new(interface)?;
    // SAFETY: `name` is a C string.
    let index = unsafe { libc::if_nametoindex(name.as_ptr()) };
    if index == 0 {
        return Err(io::Error::last_os_error());
    }
    let kind = libc::SOCK_DGRAM | libc::SOCK_CLOEXEC | libc::SOCK_NONBLOCK;
    // SAFETY: takes no pointers.
    let fd = unsafe { libc::socket(libc::PF_CAN, kind, libc::CAN_BCM) };
    if fd < 0 {
        return Err(io::Error::last_os_error());
    }
    // SAFETY: a new descriptor that nothing else owns.
    let fd = unsafe { OwnedFd::from_raw_fd(fd) };
    // SAFETY: a `sockaddr_can` of zeros is valid.
    let mut address: libc::sockaddr_can = unsafe { mem::zeroed() };
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)] // 29
    {
        address.can_family = libc::AF_CAN as libc::sa_family_t;
    }
    address.can_ifindex = index
        .try_into()
        .map_err(|_| io::Error::from(io::ErrorKind::InvalidData))?;
    #[allow(clippy::cast_possible_truncation)] // a few bytes
    // SAFETY: `address` is a live `sockaddr_can`, and the length is its size.
    let result = unsafe {
        libc::connect(
            fd.as_raw_fd(),
            (&raw const address).cast(),
            mem::size_of::<libc::sockaddr_can>() as libc::socklen_t,
        )
    };
    if result < 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(fd)
}

/// Sends one datagram.
pub(super) fn send(fd: BorrowedFd<'_>, bytes: &[u8]) -> io::Result<()> {
    // SAFETY: the pointer and length are those of `bytes`.
    let n = unsafe { libc::send(fd.as_raw_fd(), bytes.as_ptr().cast(), bytes.len(), 0) };
    if n < 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}
