//! Kvaser's CANlib, as its documentation describes it, and safe calls to it.
#![allow(unsafe_code)]
// `long` has 32 or 64 bits, so conversions of it do nothing on some systems.
#![allow(clippy::useless_conversion, clippy::unnecessary_cast)]

use std::ffi::{c_char, c_int, c_long, c_uint, c_ulong, c_ushort, c_void};
use std::path::Path;
use std::time::Duration;

use crate::Result;

pub(super) const OK: c_int = 0;
pub(super) const ERR_NO_MESSAGE: c_int = -2;
pub(super) const ERR_NOT_FOUND: c_int = -3;
pub(super) const ERR_INVALID_HANDLE: c_int = -10;
pub(super) const ERR_TX_FULL: c_int = -13;

pub(super) const OPEN_EXCLUSIVE: c_int = 0x0008;
pub(super) const OPEN_ACCEPT_VIRTUAL: c_int = 0x0020;
pub(super) const OPEN_OVERRIDE_EXCLUSIVE: c_int = 0x0040;
pub(super) const OPEN_NO_INIT_ACCESS: c_int = 0x0100;
pub(super) const OPEN_CAN_FD: c_int = 0x0400;
pub(super) const OPEN_CAN_FD_NON_ISO: c_int = 0x0800;

pub(super) const DRIVER_SILENT: c_uint = 1;
pub(super) const DRIVER_NORMAL: c_uint = 4;

pub(super) const MSG_RTR: c_uint = 0x0001;
pub(super) const MSG_STD: c_uint = 0x0002;
pub(super) const MSG_EXT: c_uint = 0x0004;
pub(super) const MSG_ERROR_FRAME: c_uint = 0x0020;
/// Sent by another handle on this computer.
pub(super) const MSG_LOCAL_TXACK: c_uint = 0x1000_0000;
pub(super) const FDMSG_FDF: c_uint = 0x01_0000;
pub(super) const FDMSG_BRS: c_uint = 0x02_0000;
pub(super) const FDMSG_ESI: c_uint = 0x04_0000;
/// Messages before this one were lost, by the adapter or the driver.
pub(super) const MSGERR_OVERRUN: c_uint = 0x0600;
pub(super) const MSGERR_STUFF: c_uint = 0x0800;
pub(super) const MSGERR_FORM: c_uint = 0x1000;
pub(super) const MSGERR_CRC: c_uint = 0x2000;
pub(super) const MSGERR_BIT0: c_uint = 0x4000;
pub(super) const MSGERR_BIT1: c_uint = 0x8000;

pub(super) const STAT_ERROR_PASSIVE: c_ulong = 0x01;
pub(super) const STAT_BUS_OFF: c_ulong = 0x02;
pub(super) const STAT_ERROR_WARNING: c_ulong = 0x04;

const IOCTL_SET_TIMER_SCALE: c_uint = 6;
const IOCTL_FLUSH_TX_BUFFER: c_uint = 11;
pub(super) const IOCTL_SET_LOCAL_TXECHO: c_uint = 32;
pub(super) const IOCTL_SET_LOCAL_TXACK: c_uint = 46;

const CHANNELDATA_CHAN_NO_ON_CARD: c_int = 6;
const CHANNELDATA_CARD_SERIAL_NO: c_int = 7;
const CHANNELDATA_CARD_FIRMWARE_REV: c_int = 9;
const CHANNELDATA_DEVDESCR_ASCII: c_int = 26;

crate::vendor_library! {
    struct CanLib("Kvaser's CANlib") {
        env: "RUST_CAN_KVASER_LIBRARY",
        names: ["canlib32.dll", "libcanlib.so", "libcanlib.so.1"],
        locations: [],
        abi: "system",
        required {
            fn canInitializeLibrary();
            fn canGetErrorText(status: c_int, buffer: *mut c_char, size: c_uint) -> c_int;
            fn canGetNumberOfChannels(count: *mut c_int) -> c_int;
            fn canGetChannelData(
                channel: c_int, item: c_int, buffer: *mut c_void, size: usize,
            ) -> c_int;
            fn canOpenChannel(channel: c_int, flags: c_int) -> c_int;
            fn canClose(handle: c_int) -> c_int;
            fn canBusOn(handle: c_int) -> c_int;
            fn canBusOff(handle: c_int) -> c_int;
            fn canSetBusParams(
                handle: c_int, bitrate: c_long, tseg1: c_uint, tseg2: c_uint, sjw: c_uint,
                samples: c_uint, sync_mode: c_uint,
            ) -> c_int;
            fn canSetBusOutputControl(handle: c_int, mode: c_uint) -> c_int;
            fn canReadStatus(handle: c_int, flags: *mut c_ulong) -> c_int;
            fn canReadWait(
                handle: c_int, id: *mut c_long, data: *mut c_void, len: *mut c_uint,
                flags: *mut c_uint, time: *mut c_ulong, timeout: c_ulong,
            ) -> c_int;
            fn canWrite(
                handle: c_int, id: c_long, data: *mut c_void, len: c_uint, flags: c_uint,
            ) -> c_int;
            fn canWriteSync(handle: c_int, timeout: c_ulong) -> c_int;
            fn canIoCtl(handle: c_int, function: c_uint, buffer: *mut c_void, size: c_uint) -> c_int;
            fn kvReadTimer(handle: c_int, time: *mut c_uint) -> c_int;
        }
        optional {
            fn canSetBusParamsFd(
                handle: c_int, bitrate: c_long, tseg1: c_uint, tseg2: c_uint, sjw: c_uint,
            ) -> c_int;
            fn canGetVersion() -> c_ushort;
        }
    }
}

/// A status that means failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct Status(pub(super) c_int);

type Outcome<T> = std::result::Result<T, Status>;

fn check(status: c_int) -> Outcome<()> {
    if status >= OK {
        Ok(())
    } else {
        Err(Status(status))
    }
}

/// What is known about a channel's adapter.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) struct Adapter {
    pub(super) name: String,
    pub(super) serial: u64,
    /// Which channel of the adapter it is, from 1.
    pub(super) number: u32,
}

/// A bitrate, or one of CANlib's negative constants for one, and the segments of a bit.
/// These are 0 with a constant.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct Params {
    pub(super) bitrate: i32,
    pub(super) tseg1: u32,
    pub(super) tseg2: u32,
    pub(super) sjw: u32,
}

/// The library.
#[derive(Debug, Clone, Copy)]
pub(super) struct Driver(&'static CanLib);

impl Driver {
    pub(super) fn load(path: Option<&Path>) -> Result<Self> {
        let lib = CanLib::load(path).map_err(|e| {
            if cfg!(target_os = "macos") {
                let message = format!(
                    "{}. Kvaser has no CANlib for macOS; use the interface `kvaser_mac`",
                    e.message()
                );
                return crate::Error::new(e.kind(), message);
            }
            e
        })?;
        // SAFETY: takes nothing. Only the first call does anything.
        unsafe { (lib.canInitializeLibrary)() };
        Ok(Self(lib))
    }

    pub(super) fn path(self) -> &'static Path {
        self.0.library.path()
    }

    /// The major and the minor one.
    pub(super) fn version(self) -> Option<[u8; 2]> {
        let get = self.0.canGetVersion?;
        // SAFETY: takes nothing.
        Some(unsafe { get() }.to_be_bytes())
    }

    pub(super) fn has_fd(self) -> bool {
        self.0.canSetBusParamsFd.is_some()
    }

    pub(super) fn error_text(self, status: Status) -> Option<String> {
        let mut text = [0u8; 128];
        #[allow(clippy::cast_possible_truncation)] // 128
        // SAFETY: the buffer has the size that is given.
        let result = unsafe {
            (self.0.canGetErrorText)(status.0, (&raw mut text).cast(), text.len() as c_uint)
        };
        (result >= OK).then(|| until_nul(&text))
    }

    pub(super) fn channel_count(self) -> Outcome<i32> {
        let mut count = 0;
        // SAFETY: there is room for the count.
        check(unsafe { (self.0.canGetNumberOfChannels)(&raw mut count) })?;
        Ok(count)
    }

    pub(super) fn adapter(self, channel: i32) -> Outcome<Adapter> {
        let (mut name, mut serial, mut number) = ([0u8; 80], 0u64, 0u32);
        let get = |item, buffer: *mut c_void, size| {
            // SAFETY: each buffer below has the size that is given with it.
            check(unsafe { (self.0.canGetChannelData)(channel, item, buffer, size) })
        };
        get(CHANNELDATA_DEVDESCR_ASCII, (&raw mut name).cast(), 80)?;
        get(CHANNELDATA_CARD_SERIAL_NO, (&raw mut serial).cast(), 8)?;
        get(CHANNELDATA_CHAN_NO_ON_CARD, (&raw mut number).cast(), 4)?;
        Ok(Adapter {
            name: until_nul(&name),
            serial,
            number: number + 1,
        })
    }

    /// The version of the adapter's firmware.
    pub(super) fn firmware(self, channel: i32) -> Outcome<String> {
        let mut version = 0u64;
        let buffer = (&raw mut version).cast();
        // SAFETY: the buffer has the 8 bytes that are given.
        check(unsafe {
            (self.0.canGetChannelData)(channel, CHANNELDATA_CARD_FIRMWARE_REV, buffer, 8)
        })?;
        // Four words: major, minor, release and build, from the most significant one.
        let word = |number: u32| (version >> (16 * number)) & 0xFFFF;
        Ok(format!("{}.{}.{}.{}", word(3), word(2), word(1), word(0)))
    }

    pub(super) fn open(self, channel: i32, flags: c_int) -> Outcome<Handle> {
        // SAFETY: plain numbers, checked by the library.
        let handle = unsafe { (self.0.canOpenChannel)(channel, flags) };
        check(handle)?;
        Ok(Handle {
            lib: self.0,
            handle,
        })
    }
}

/// A received message, as CANlib returns it.
#[derive(Debug)]
pub(super) struct Received {
    pub(super) id: u32,
    pub(super) data: [u8; 64],
    pub(super) len: usize,
    pub(super) flags: c_uint,
    /// In microseconds, starting again from 0 after 2^32.
    pub(super) time: u32,
}

/// An open handle, which goes off the bus and closes when dropped. It must not be used by
/// two threads at the same time.
#[derive(Debug)]
pub(super) struct Handle {
    lib: &'static CanLib,
    handle: c_int,
}

impl Handle {
    pub(super) fn bus_on(&self) -> Outcome<()> {
        // SAFETY: the handle is open.
        check(unsafe { (self.lib.canBusOn)(self.handle) })
    }

    pub(super) fn bus_off(&self) -> Outcome<()> {
        // SAFETY: the handle is open.
        check(unsafe { (self.lib.canBusOff)(self.handle) })
    }

    pub(super) fn set_params(&self, p: Params, samples: u32) -> Outcome<()> {
        // SAFETY: the handle is open, and the rest are plain numbers.
        check(unsafe {
            (self.lib.canSetBusParams)(
                self.handle,
                p.bitrate.into(),
                p.tseg1,
                p.tseg2,
                p.sjw,
                samples,
                0,
            )
        })
    }

    /// For the data phase. Only if [`Driver::has_fd`].
    pub(super) fn set_params_fd(&self, p: Params) -> Outcome<()> {
        self.lib.canSetBusParamsFd.map_or(Ok(()), |set| {
            // SAFETY: the handle is open, and the rest are plain numbers.
            check(unsafe { set(self.handle, p.bitrate.into(), p.tseg1, p.tseg2, p.sjw) })
        })
    }

    pub(super) fn set_output(&self, mode: c_uint) -> Outcome<()> {
        // SAFETY: the handle is open.
        check(unsafe { (self.lib.canSetBusOutputControl)(self.handle, mode) })
    }

    pub(super) fn status(&self) -> Outcome<c_ulong> {
        let mut flags = 0;
        // SAFETY: the handle is open, and there is room for the flags.
        check(unsafe { (self.lib.canReadStatus)(self.handle, &raw mut flags) })?;
        Ok(flags)
    }

    /// Waits for a message, for whole milliseconds. `None` means the timeout ran out.
    pub(super) fn read(&self, timeout: Duration) -> Outcome<Option<Received>> {
        let (mut id, mut len, mut flags, mut time) = (0, 0, 0, 0);
        let mut data = [0u8; 64];
        // u32::MAX would be forever.
        let millis = u32::try_from(timeout.as_nanos().div_ceil(1_000_000))
            .unwrap_or(u32::MAX)
            .min(u32::MAX - 1);
        // SAFETY: the handle is open, there is room for the longest message, and for the
        // rest.
        let status = unsafe {
            (self.lib.canReadWait)(
                self.handle,
                &raw mut id,
                (&raw mut data).cast(),
                &raw mut len,
                &raw mut flags,
                &raw mut time,
                millis.into(),
            )
        };
        if status == ERR_NO_MESSAGE {
            return Ok(None);
        }
        check(status)?;
        // `long` is larger than what CANlib puts there on some systems.
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let (id, time) = (id as u32, time as u32);
        Ok(Some(Received {
            id,
            data,
            len: len as usize,
            flags,
            time,
        }))
    }

    pub(super) fn write(&self, id: u32, data: &[u8], len: usize, flags: c_uint) -> Outcome<()> {
        // CANlib takes no `const` pointer, and may read `len` bytes of remote frames too.
        let mut buffer = [0u8; 64];
        buffer[..data.len()].copy_from_slice(data);
        #[allow(clippy::cast_possible_wrap)] // 29 bits
        let id = id as i32;
        #[allow(clippy::cast_possible_truncation)] // at most 64
        // SAFETY: the handle is open, and the buffer is as large as the longest message.
        check(unsafe {
            (self.lib.canWrite)(
                self.handle,
                id.into(),
                (&raw mut buffer).cast(),
                len as c_uint,
                flags,
            )
        })
    }

    /// Waits until everything was sent.
    pub(super) fn sync(&self, millis: u32) -> Outcome<()> {
        // SAFETY: the handle is open.
        check(unsafe { (self.lib.canWriteSync)(self.handle, millis.into()) })
    }

    pub(super) fn flush(&self) -> Outcome<()> {
        // SAFETY: the handle is open, and this function has no buffer.
        check(unsafe {
            (self.lib.canIoCtl)(self.handle, IOCTL_FLUSH_TX_BUFFER, std::ptr::null_mut(), 0)
        })
    }

    /// Turns on or off one of the settings that are a byte.
    pub(super) fn set_flag(&self, function: c_uint, on: bool) -> Outcome<()> {
        let mut value = u8::from(on);
        // SAFETY: the handle is open, and the buffer has the size that is given.
        check(unsafe { (self.lib.canIoCtl)(self.handle, function, (&raw mut value).cast(), 1) })
    }

    /// Makes this handle count time in microseconds.
    pub(super) fn count_micros(&self) -> Outcome<()> {
        let mut scale = 1u32;
        // SAFETY: the handle is open, and the buffer has the size that is given.
        check(unsafe {
            (self.lib.canIoCtl)(
                self.handle,
                IOCTL_SET_TIMER_SCALE,
                (&raw mut scale).cast(),
                4,
            )
        })
    }

    /// The adapter's clock, on the scale of the received messages.
    pub(super) fn timer(&self) -> Outcome<u32> {
        let mut time = 0;
        // SAFETY: the handle is open, and there is room for the time.
        check(unsafe { (self.lib.kvReadTimer)(self.handle, &raw mut time) })?;
        Ok(time)
    }
}

impl Drop for Handle {
    fn drop(&mut self) {
        // Nothing can be done about failures.
        let _ = self.bus_off();
        // SAFETY: the handle is open, and not used again.
        unsafe { (self.lib.canClose)(self.handle) };
    }
}

fn until_nul(text: &[u8]) -> String {
    let end = text.iter().position(|&b| b == 0).unwrap_or(text.len());
    String::from_utf8_lossy(&text[..end]).trim().to_owned()
}
