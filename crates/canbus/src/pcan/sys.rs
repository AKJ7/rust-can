//! The PCAN-Basic API, as its documentation describes it, and safe calls to it.
#![allow(unsafe_code)]

use std::ffi::{CString, c_char, c_void};
use std::path::Path;

use crate::Result;
use crate::ffi::EventWaiter;

pub(super) const OK: u32 = 0;
/// The controller's transmit buffer or the driver's transmit queue is full.
pub(super) const TX_FULL: u32 = 0x0_0001 | 0x0_0080;
/// The controller or the driver's receive queue was read too late.
pub(super) const OVERRUN: u32 = 0x0_0002 | 0x0_0040;
pub(super) const BUS_LIGHT: u32 = 0x0_0004;
pub(super) const BUS_HEAVY: u32 = 0x0_0008;
pub(super) const BUS_OFF: u32 = 0x0_0010;
pub(super) const RX_EMPTY: u32 = 0x0_0020;
pub(super) const NO_DRIVER: u32 = 0x0_0200;
/// Set in every status about an invalid handle, along with one of the bits below it.
pub(super) const ILLEGAL_HANDLE: u32 = 0x0_1C00;
pub(super) const ILLEGAL_HARDWARE: u32 = 0x0_1400;
pub(super) const ILLEGAL_DATA: u32 = 0x2_0000;
pub(super) const BUS_PASSIVE: u32 = 0x4_0000;
/// It worked, but not exactly as asked.
pub(super) const CAUTION: u32 = 0x200_0000;
/// The channel is not initialized, or already was.
pub(super) const INITIALIZE: u32 = 0x400_0000;
/// This version of the library lacks the function.
const ILLEGAL_OPERATION: u32 = 0x800_0000;

pub(super) const DEVICE_ID: u8 = 0x01;
const RECEIVE_EVENT: u8 = 0x03;
pub(super) const BUSOFF_AUTORESET: u8 = 0x07;
pub(super) const LISTEN_ONLY: u8 = 0x08;
pub(super) const API_VERSION: u8 = 0x05;
pub(super) const CHANNEL_CONDITION: u8 = 0x0D;
pub(super) const HARDWARE_NAME: u8 = 0x0E;
pub(super) const FIRMWARE_VERSION: u8 = 0x29;
pub(super) const ALLOW_ERROR_FRAMES: u8 = 0x20;
pub(super) const ALLOW_ECHO_FRAMES: u8 = 0x2C;

pub(super) const MESSAGE_RTR: u8 = 0x01;
pub(super) const MESSAGE_EXTENDED: u8 = 0x02;
pub(super) const MESSAGE_FD: u8 = 0x04;
pub(super) const MESSAGE_BRS: u8 = 0x08;
pub(super) const MESSAGE_ESI: u8 = 0x10;
pub(super) const MESSAGE_ECHO: u8 = 0x20;
pub(super) const MESSAGE_ERROR: u8 = 0x40;
pub(super) const MESSAGE_STATUS: u8 = 0x80;

const ENGLISH: u16 = 0x09;
/// The size the documentation asks for, for texts.
const TEXT_SIZE: u32 = 256;
/// The size of a parameter that is a number.
const U32_SIZE: u32 = u32::BITS / 8;

/// `TPCANMsg` and `TPCANMsgFD`.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub(super) struct Msg<const N: usize> {
    pub(super) id: u32,
    /// `MESSAGE_*`.
    pub(super) kind: u8,
    /// In bytes for `TPCANMsg`, a length code for `TPCANMsgFD`.
    pub(super) len: u8,
    pub(super) data: [u8; N],
}

impl<const N: usize> Msg<N> {
    const EMPTY: Self = Self {
        id: 0,
        kind: 0,
        len: 0,
        data: [0; N],
    };
}

/// `TPCANTimestamp`.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
struct Time {
    millis: u32,
    millis_overflow: u16,
    micros: u16,
}

crate::vendor_library! {
    struct PcanBasic("PEAK's PCAN-Basic") {
        env: "RUST_CAN_PCAN_LIBRARY",
        names: ["PCANBasic.dll", "libpcanbasic.so", "libPCBUSB.dylib"],
        locations: [],
        abi: "system",
        required {
            fn CAN_Initialize(
                channel: u16, btr0btr1: u16, hw_type: u8, io_port: u32, interrupt: u16,
            ) -> u32;
            fn CAN_Uninitialize(channel: u16) -> u32;
            fn CAN_GetStatus(channel: u16) -> u32;
            fn CAN_Read(channel: u16, message: *mut Msg<8>, time: *mut Time) -> u32;
            fn CAN_Write(channel: u16, message: *mut Msg<8>) -> u32;
            fn CAN_GetValue(channel: u16, parameter: u8, buffer: *mut c_void, size: u32) -> u32;
            fn CAN_SetValue(channel: u16, parameter: u8, buffer: *mut c_void, size: u32) -> u32;
            fn CAN_GetErrorText(error: u32, language: u16, buffer: *mut c_char) -> u32;
        }
        optional {
            fn CAN_InitializeFD(channel: u16, bitrate: *mut c_char) -> u32;
            fn CAN_ReadFD(channel: u16, message: *mut Msg<64>, micros: *mut u64) -> u32;
            fn CAN_WriteFD(channel: u16, message: *mut Msg<64>) -> u32;
        }
    }
}

/// The library. It may be called from any thread.
#[derive(Debug, Clone, Copy)]
pub(super) struct Driver(&'static PcanBasic);

impl Driver {
    pub(super) fn load(path: Option<&Path>) -> Result<Self> {
        PcanBasic::load(path).map(Self)
    }

    pub(super) fn path(self) -> &'static Path {
        self.0.library.path()
    }

    pub(super) fn has_fd(self) -> bool {
        self.0.CAN_InitializeFD.is_some()
            && self.0.CAN_ReadFD.is_some()
            && self.0.CAN_WriteFD.is_some()
    }

    pub(super) fn initialize(self, channel: u16, btr0btr1: u16) -> u32 {
        // The hardware type, port and interrupt only matter for ISA cards and parallel
        // port adapters. These are python-can's.
        // SAFETY: every argument is a plain number.
        unsafe { (self.0.CAN_Initialize)(channel, btr0btr1, 0x01, 0x02A0, 11) }
    }

    pub(super) fn initialize_fd(self, channel: u16, bitrate: &str) -> u32 {
        let (Some(initialize), Ok(bitrate)) = (self.0.CAN_InitializeFD, CString::new(bitrate))
        else {
            return ILLEGAL_OPERATION;
        };
        // SAFETY: the bitrate is a C string, which is only read.
        unsafe { initialize(channel, bitrate.as_ptr().cast_mut()) }
    }

    pub(super) fn uninitialize(self, channel: u16) -> u32 {
        // SAFETY: a plain number, checked by the library.
        unsafe { (self.0.CAN_Uninitialize)(channel) }
    }

    pub(super) fn status(self, channel: u16) -> u32 {
        // SAFETY: a plain number, checked by the library.
        unsafe { (self.0.CAN_GetStatus)(channel) }
    }

    /// The status, a message if it is [`OK`], and its time in microseconds.
    pub(super) fn read(self, channel: u16) -> (u32, Msg<8>, u64) {
        let (mut msg, mut time) = (Msg::EMPTY, Time::default());
        // SAFETY: there is room for a message and a time.
        let status = unsafe { (self.0.CAN_Read)(channel, &raw mut msg, &raw mut time) };
        let millis = (u64::from(time.millis_overflow) << 32) + u64::from(time.millis);
        (status, msg, millis * 1000 + u64::from(time.micros))
    }

    /// The same for a channel initialized for CAN FD.
    pub(super) fn read_fd(self, channel: u16) -> (u32, Msg<64>, u64) {
        let (mut msg, mut micros) = (Msg::EMPTY, 0);
        let status = self.0.CAN_ReadFD.map_or(ILLEGAL_OPERATION, |read| {
            // SAFETY: there is room for a message and a time.
            unsafe { read(channel, &raw mut msg, &raw mut micros) }
        });
        (status, msg, micros)
    }

    pub(super) fn write(self, channel: u16, mut msg: Msg<8>) -> u32 {
        // SAFETY: a whole message.
        unsafe { (self.0.CAN_Write)(channel, &raw mut msg) }
    }

    pub(super) fn write_fd(self, channel: u16, mut msg: Msg<64>) -> u32 {
        self.0.CAN_WriteFD.map_or(ILLEGAL_OPERATION, |write| {
            // SAFETY: a whole message.
            unsafe { write(channel, &raw mut msg) }
        })
    }

    /// A parameter that is a number.
    pub(super) fn get(self, channel: u16, parameter: u8) -> std::result::Result<u32, u32> {
        let mut value = 0u32;
        // SAFETY: the buffer has the size that is given.
        let status =
            unsafe { (self.0.CAN_GetValue)(channel, parameter, (&raw mut value).cast(), U32_SIZE) };
        if status == OK { Ok(value) } else { Err(status) }
    }

    /// A parameter that is a text.
    pub(super) fn get_text(self, channel: u16, parameter: u8) -> Option<String> {
        let mut text = [0u8; TEXT_SIZE as usize];
        // SAFETY: the buffer has the size that is given.
        let status =
            unsafe { (self.0.CAN_GetValue)(channel, parameter, (&raw mut text).cast(), TEXT_SIZE) };
        (status == OK).then(|| until_nul(&text))
    }

    pub(super) fn set(self, channel: u16, parameter: u8, mut value: u32) -> u32 {
        // SAFETY: the buffer has the size that is given.
        unsafe { (self.0.CAN_SetValue)(channel, parameter, (&raw mut value).cast(), U32_SIZE) }
    }

    pub(super) fn error_text(self, status: u32) -> Option<String> {
        let mut text = [0u8; TEXT_SIZE as usize];
        // SAFETY: the buffer is as large as the documentation asks for.
        let result = unsafe { (self.0.CAN_GetErrorText)(status, ENGLISH, (&raw mut text).cast()) };
        (result == OK).then(|| until_nul(&text))
    }

    /// The event for received messages of an initialized channel; `None` where PCAN has
    /// none. It stays valid when the channel is uninitialized, but is not signalled again.
    #[cfg(windows)]
    pub(super) fn receive_event(
        self,
        channel: u16,
    ) -> std::result::Result<Option<EventWaiter>, EventError> {
        use std::os::windows::io::AsRawHandle;

        let event = EventWaiter::create().map_err(EventError::System)?;
        let mut handle = event.as_raw_handle();
        // SAFETY: the buffer is an event handle. `forget_event` makes the library forget it
        // before it is closed.
        let status = unsafe {
            (self.0.CAN_SetValue)(
                channel,
                RECEIVE_EVENT,
                (&raw mut handle).cast(),
                usize::BITS / 8,
            )
        };
        if status == OK {
            Ok(Some(event))
        } else {
            Err(EventError::Driver(status))
        }
    }

    #[cfg(all(unix, not(target_vendor = "apple")))]
    pub(super) fn receive_event(
        self,
        channel: u16,
    ) -> std::result::Result<Option<EventWaiter>, EventError> {
        use crate::{Error, ErrorKind};
        use std::os::fd::BorrowedFd;

        let fd = self
            .get(channel, RECEIVE_EVENT)
            .map_err(EventError::Driver)?;
        let duplicate = i32::try_from(fd).ok().filter(|fd| *fd >= 0).map(|fd| {
            // SAFETY: the library keeps it open until the channel is uninitialized, which
            // the caller doesn't do before this returns.
            unsafe { BorrowedFd::borrow_raw(fd) }.try_clone_to_owned()
        });
        match duplicate {
            // A duplicate, as another thread may still wait when the channel is
            // uninitialized.
            Some(Ok(fd)) => Ok(Some(EventWaiter::owned(fd))),
            Some(Err(e)) => Err(EventError::System(
                Error::new(
                    ErrorKind::Initialization,
                    format!("can't use the driver's receive event: {e}"),
                )
                .with_source(e),
            )),
            None => Ok(None),
        }
    }

    /// `MacCAN`'s library doesn't promise to have one. python-can doesn't use it either.
    #[cfg(target_vendor = "apple")]
    #[allow(clippy::unused_self, clippy::unnecessary_wraps)] // as on the other systems
    pub(super) fn receive_event(
        self,
        _channel: u16,
    ) -> std::result::Result<Option<EventWaiter>, EventError> {
        Ok(None)
    }

    /// Makes the library forget the event it was given.
    pub(super) fn forget_event(self, channel: u16) {
        let mut handle: *mut c_void = std::ptr::null_mut();
        // SAFETY: the buffer has the size that is given.
        unsafe {
            (self.0.CAN_SetValue)(
                channel,
                RECEIVE_EVENT,
                (&raw mut handle).cast(),
                usize::BITS / 8,
            )
        };
    }
}

/// Why there is no receive event.
#[derive(Debug)]
#[cfg_attr(target_vendor = "apple", allow(dead_code))]
pub(super) enum EventError {
    Driver(u32),
    System(crate::Error),
}

fn until_nul(text: &[u8]) -> String {
    let end = text.iter().position(|&b| b == 0).unwrap_or(text.len());
    String::from_utf8_lossy(&text[..end]).trim().to_owned()
}

#[cfg(test)]
mod tests {
    use std::mem::offset_of;

    use super::*;

    /// As in python-can's ctypes declarations.
    #[test]
    fn layouts() {
        assert_eq!(size_of::<Msg<8>>(), 16);
        assert_eq!(size_of::<Msg<64>>(), 72);
        assert_eq!(offset_of!(Msg<64>, data), 6);
        assert_eq!(size_of::<Time>(), 8);
        assert_eq!(offset_of!(Time, micros), 6);
    }
}
