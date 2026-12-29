//! National Instruments' CAN interfaces, through NI-XNET.
//!
//! The library comes with NI-XNET, for Windows and NI's Linux Real-Time.
//!
//! The interface name is `nixnet`, and the channel is the name that the interface has in NI's
//! Measurement & Automation Explorer, `CAN1` by default. These options are read from
//! [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `listen_only` | false | acknowledge nothing; `state` = `passive` is the same |
//! | `can_termination` | false | the interface's own resistor |
//! | `poll_interval` | 0.001 | how many seconds to wait before looking for messages again |
//! | `library` | | the path of the library; else `RUST_CAN_NIXNET_LIBRARY` |
//!
//! - **Bitrates** default to 500 kbit/s, and to the same for data. An exact timing is for a
//!   clock of 40 MHz.
//! - **Errors** on the bus are messages with error frames, without details.
//! - **Setting the state** to active restarts the interface, which empties its queues.
//!
//! Ported from python-can's `nixnet` and the Python package of the same name that it uses.
//! Unlike python-can, remote frames have the length that they ask for.
#![allow(unsafe_code)]

use std::collections::VecDeque;
use std::ffi::{CStr, CString, c_char, c_void};
use std::sync::Mutex;
use std::thread;
use std::time::Duration;

use crate::detect::{self, DetectOptions, Detected};
use crate::vendor::{
    Basics, Driver, DriverBus, Outgoing, RawFrame, Reading, classic_timing, fd_timing, flags, lock,
    messages_lost, poll_interval,
};
use crate::{
    Bus, BusConfig, BusState, Capabilities, Direction, Error, ErrorClass, ErrorFrame, ErrorKind,
    Frame, Message, Options, Result, Timestamp, TimestampSource, Timing,
};

const CLOCK: u32 = 40_000_000;

const FRAMES_IN: u32 = 6;
const FRAMES_OUT: u32 = 9;
const NORMAL: u32 = 0;

/// The numbers of properties have the kind of object and the type of the value in them.
const SESSION: u32 = 0x0010_0000;
const SYSTEM: u32 = 0x0011_0000;
const INTERFACE: u32 = 0x0013_0000;
const BOOL: u32 = 0x0200_0000;
const STRING: u32 = 0x0300_0000;
const LIST: u32 = 0x0600_0000;
const U64: u32 = 0x0900_0000;

const ECHO_TX: u32 = SESSION | BOOL | 0x10;
const ERRORS_TO_STREAM: u32 = SESSION | BOOL | 0x15;
const LISTEN_ONLY: u32 = SESSION | BOOL | 0x22;
const TERMINATION: u32 = SESSION | 0x25;
const BAUD_RATE: u32 = SESSION | 0x16;
const BAUD_RATE_64: u32 = SESSION | U64 | 0x16;
const FD_BAUD_RATE: u32 = SESSION | 0x27;
const FD_BAUD_RATE_64: u32 = SESSION | U64 | 0x27;
const CAN_INTERFACES: u32 = SYSTEM | LIST | 0x04;
const INTERFACE_NAME: u32 = INTERFACE | STRING | 0x02;
const CAN_STATE: u32 = INTERFACE | 0x10;

/// 0xBFF63000. Negative numbers are errors, and positive ones warnings.
const ERROR_BASE: i32 = -1_074_384_896;
const OUTPUT_FULL: i32 = ERROR_BASE + 0x008;
const TIMEOUT: i32 = ERROR_BASE + 0x00A;
const INPUT_LOST: i32 = ERROR_BASE + 0x00B;

const EXTENDED: u32 = 0x2000_0000;
const TYPE_REMOTE: u8 = 1;
const TYPE_ERROR: u8 = 2;
const TYPE_CAN: u8 = 0;
const TYPE_FD: u8 = 0x10;
const TYPE_FD_BRS: u8 = 0x18;
/// The interface sent this frame.
const ECHO: u8 = 0x80;

/// A frame without the first eight bytes of data. More data follows in units of eight.
const HEADER: usize = 16;
/// How many bytes are read at once: at least 51 frames.
const BUFFER: usize = 4096;

/// From 1601, where Windows' time starts, to 1970, in units of 100 ns.
const TO_1970: u64 = 116_444_736_000_000_000;

crate::vendor_library! {
    struct Api("NI-XNET") {
        env: "RUST_CAN_NIXNET_LIBRARY",
        names: ["nixnet.dll", "libnixnet.so"],
        locations: [],
        abi: "C",
        required {
            fn nxCreateSession(
                database: *const c_char, cluster: *const c_char, list: *const c_char,
                interface: *const c_char, mode: u32, session: *mut u32,
            ) -> i32;
            fn nxSetProperty(object: u32, property: u32, size: u32, value: *const c_void) -> i32;
            fn nxGetProperty(object: u32, property: u32, size: u32, value: *mut c_void) -> i32;
            fn nxGetPropertySize(object: u32, property: u32, size: *mut u32) -> i32;
            fn nxStart(session: u32, scope: u32) -> i32;
            fn nxStop(session: u32, scope: u32) -> i32;
            fn nxFlush(session: u32) -> i32;
            fn nxClear(session: u32) -> i32;
            fn nxReadFrame(
                session: u32, buffer: *mut c_void, size: u32, timeout: f64, read: *mut u32,
            ) -> i32;
            fn nxWriteFrame(session: u32, buffer: *const c_void, size: u32, timeout: f64) -> i32;
            fn nxReadState(
                session: u32, state: u32, size: u32, value: *mut c_void, fault: *mut i32,
            ) -> i32;
            fn nxSystemOpen(system: *mut u32) -> i32;
            fn nxSystemClose(system: u32) -> i32;
            fn nxStatusToString(status: i32, size: u32, text: *mut c_char);
        }
    }
}

impl Api {
    fn text(&self, status: i32) -> String {
        let mut text = [0_u8; 2048];
        // SAFETY: there is room for one byte less than it is told, so that it ends with a 0.
        unsafe { (self.nxStatusToString)(status, 2047, text.as_mut_ptr().cast()) };
        let text = CStr::from_bytes_until_nul(&text).unwrap_or_default();
        text.to_string_lossy().trim().to_owned()
    }

    fn checked(&self, kind: ErrorKind, doing: &str, status: i32) -> Result<()> {
        if status < 0 {
            let message = format!("{doing}: {}", self.text(status));
            return Err(Error::new(kind, message).with_code(status.into()));
        }
        if status > 0 {
            log::warn!("nixnet: {doing}: {}", self.text(status));
        }
        Ok(())
    }

    /// The value of a property, which can be a list or a text.
    fn property(&self, object: u32, property: u32) -> Result<Vec<u8>> {
        let doing = "can't read a property";
        let mut size = 0;
        // SAFETY: there is room for the size.
        let status = unsafe { (self.nxGetPropertySize)(object, property, &raw mut size) };
        self.checked(ErrorKind::Operation, doing, status)?;
        let mut value = vec![0_u8; size as usize];
        // SAFETY: there is as much room as it says.
        let status =
            unsafe { (self.nxGetProperty)(object, property, size, value.as_mut_ptr().cast()) };
        self.checked(ErrorKind::Operation, doing, status)?;
        Ok(value)
    }
}

/// A session, which is only for receiving or only for sending.
struct Session {
    api: &'static Api,
    reference: u32,
}

impl Session {
    fn new(api: &'static Api, interface: &CStr, fd: bool, mode: u32) -> Result<Self> {
        // Not files, but names for having none.
        let database = if fd { c":can_fd_brs:" } else { c":memory:" };
        let mut reference = 0;
        // SAFETY: all texts are C strings, and there is room for the reference.
        let status = unsafe {
            (api.nxCreateSession)(
                database.as_ptr(),
                c"".as_ptr(),
                c"".as_ptr(),
                interface.as_ptr(),
                mode,
                &raw mut reference,
            )
        };
        let doing = format!("can't open {}", interface.to_string_lossy());
        api.checked(ErrorKind::Initialization, &doing, status)?;
        Ok(Self { api, reference })
    }

    fn set(&self, name: &str, property: u32, value: &[u8]) -> Result<()> {
        let size = u32::try_from(value.len()).unwrap_or(0);
        // SAFETY: the value is only read, and as large as it says.
        let status = unsafe {
            (self.api.nxSetProperty)(self.reference, property, size, value.as_ptr().cast())
        };
        let doing = format!("can't set the {name}");
        self.api.checked(ErrorKind::Initialization, &doing, status)
    }

    fn start(&self) -> Result<()> {
        // SAFETY: plain numbers.
        let status = unsafe { (self.api.nxStart)(self.reference, NORMAL) };
        self.api
            .checked(ErrorKind::Initialization, "can't start", status)
    }

    /// Empties the queue, and stops.
    fn stop(&self) -> Result<()> {
        let doing = "can't stop";
        // SAFETY: plain numbers.
        let status = unsafe { (self.api.nxFlush)(self.reference) };
        self.api.checked(ErrorKind::Operation, doing, status)?;
        // SAFETY: plain numbers.
        let status = unsafe { (self.api.nxStop)(self.reference, NORMAL) };
        self.api.checked(ErrorKind::Operation, doing, status)
    }
}

impl Drop for Session {
    fn drop(&mut self) {
        if let Err(e) = self.stop() {
            log::debug!("nixnet: {e}");
        }
        // SAFETY: the reference is not used again.
        unsafe { (self.api.nxClear)(self.reference) };
    }
}

struct Nixnet {
    api: &'static Api,
    output: Session,
    input: Session,
    pause: Duration,
    /// Read, but not returned yet.
    read: Mutex<VecDeque<Message>>,
}

/// The numbers for custom bitrates, as NI's manual has them.
fn custom_bitrates(basics: &Basics) -> Result<Option<(u64, Option<u64>)>> {
    const CUSTOM: u64 = 0xA000_0000;
    let nominal = |tq: u64, sjw: u32, tseg1: u32, tseg2: u32| {
        CUSTOM
            + (tq << 32)
            + (u64::from(sjw - 1) << 16)
            + (u64::from(tseg1 - 1) << 8)
            + u64::from(tseg2 - 1)
    };
    Ok(match &basics.timing {
        None => None,
        Some(Timing::Classic(t)) => {
            let t = classic_timing(Some(t), basics.bitrate, CLOCK)?;
            Some((nominal(t.tq(), t.sjw(), t.tseg1(), t.tseg2()), None))
        }
        Some(Timing::Fd(t)) => {
            let data_bitrate = basics.data_bitrate.unwrap_or(basics.bitrate);
            let t = fd_timing(Some(t), basics.bitrate, data_bitrate, &[CLOCK])?;
            let (n, d) = (t.nominal(), t.data());
            let data = CUSTOM
                + (t.data_tq() << 13)
                + (u64::from(d.tseg1 - 1) << 8)
                + (u64::from(d.tseg2 - 1) << 4)
                + u64::from(d.sjw - 1);
            Some((nominal(t.nom_tq(), n.sjw, n.tseg1, n.tseg2), Some(data)))
        }
    })
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    let mut options = Options::new(config);
    let basics = Basics::new(config, &mut options)?;
    let termination = options.bool("can_termination")?.unwrap_or(false);
    let pause = poll_interval(&mut options, Duration::from_millis(1))?;
    options.finish();
    let channel = match config.channel.trim() {
        "" => "CAN1",
        channel => channel,
    };
    let interface = CString::new(channel)
        .map_err(|_| Error::new(ErrorKind::InvalidInput, "the channel contains a zero byte"))?;
    let custom = custom_bitrates(&basics)?;

    let api = Api::load(basics.library.as_deref())?;
    let output = Session::new(api, &interface, basics.fd, FRAMES_OUT)?;
    let input = Session::new(api, &interface, basics.fd, FRAMES_IN)?;
    // They are the interface's, so one session is enough.
    output.set(
        "listen-only mode",
        LISTEN_ONLY,
        &[basics.listen_only.into()],
    )?;
    output.set("echo", ECHO_TX, &[basics.own_messages.into()])?;
    output.set("reporting of errors", ERRORS_TO_STREAM, &[1])?;
    if let Some((nominal, data)) = custom {
        output.set("bit timing", BAUD_RATE_64, &nominal.to_ne_bytes())?;
        if let Some(data) = data {
            output.set("data bit timing", FD_BAUD_RATE_64, &data.to_ne_bytes())?;
        }
    } else {
        output.set("bitrate", BAUD_RATE, &basics.bitrate.to_ne_bytes())?;
        if basics.fd {
            let rate = basics.data_bitrate.unwrap_or(basics.bitrate);
            output.set("data bitrate", FD_BAUD_RATE, &rate.to_ne_bytes())?;
        }
    }
    let on = u32::from(termination).to_ne_bytes();
    output.set("termination", TERMINATION, &on)?;
    output.start()?;
    input.start()?;

    let capabilities = Capabilities::HARDWARE_TIMESTAMPS
        | Capabilities::LISTEN_ONLY
        | Capabilities::OWN_MESSAGES
        | Capabilities::ERROR_FRAMES
        | Capabilities::CONFIGURE;
    let info = basics.info("nixnet", channel, capabilities);
    let driver = Nixnet {
        api,
        output,
        input,
        pause,
        read: Mutex::default(),
    };
    Ok(Box::new(DriverBus::new(info, basics.listen_only, driver)))
}

fn number<const N: usize>(bytes: &[u8], at: usize) -> [u8; N] {
    let mut number = [0; N];
    number.copy_from_slice(&bytes[at..at + N]);
    number
}

/// How many bytes a frame with so much data takes.
fn frame_size(len: usize) -> usize {
    HEADER + len.next_multiple_of(8).max(8)
}

/// Takes the first frame from what was read. `None` if there is no whole one.
fn take_frame<'a>(bytes: &mut &'a [u8]) -> Option<&'a [u8]> {
    let len = usize::from(*bytes.get(HEADER - 1)?);
    // A remote frame has the number of bytes that it asks for, but not the bytes. That makes
    // no difference up to eight.
    let (frame, rest) = bytes.split_at_checked(frame_size(len))?;
    *bytes = rest;
    Some(frame)
}

fn message(bytes: &[u8]) -> Result<Message> {
    let id = u32::from_ne_bytes(number(bytes, 8));
    let kind = bytes[12];
    let frame: Frame = if kind == TYPE_ERROR {
        ErrorFrame::new(ErrorClass::BUS_ERROR).into()
    } else {
        RawFrame {
            id,
            extended: id & EXTENDED != 0,
            remote: kind == TYPE_REMOTE,
            fd: matches!(kind, TYPE_FD | TYPE_FD_BRS),
            brs: kind == TYPE_FD_BRS,
            esi: false,
            len: bytes[15].into(),
            data: &bytes[HEADER..],
        }
        .build()?
    };
    let time = u64::from_ne_bytes(number(bytes, 0));
    let nanos = time.saturating_sub(TO_1970).saturating_mul(100);
    let time = Timestamp::from_nanos(nanos, TimestampSource::Hardware);
    let direction = if bytes[13] & ECHO != 0 {
        Direction::Tx
    } else {
        Direction::Rx
    };
    Ok(Message::new(frame, time).with_direction(direction))
}

impl Driver for Nixnet {
    const TELLS_LOSSES: bool = true;

    fn write(&self, frame: &Outgoing) -> Result<bool> {
        let mut bytes = [0; HEADER + 64];
        let id = frame.id | flags(&[(frame.extended, EXTENDED)]);
        bytes[8..12].copy_from_slice(&id.to_ne_bytes());
        bytes[12] = match (frame.remote, frame.fd, frame.brs) {
            (true, _, _) => TYPE_REMOTE,
            (_, true, true) => TYPE_FD_BRS,
            (_, true, false) => TYPE_FD,
            _ => TYPE_CAN,
        };
        bytes[15] = frame.len;
        bytes[HEADER..].copy_from_slice(&frame.data);
        let size = u32::try_from(frame_size(frame.len.into())).unwrap_or(0);
        // SAFETY: the bytes are only read, and there are as many as it says.
        let status = unsafe {
            (self.api.nxWriteFrame)(self.output.reference, bytes.as_ptr().cast(), size, 0.0)
        };
        if matches!(status, OUTPUT_FULL | TIMEOUT) {
            return Ok(false);
        }
        self.api
            .checked(ErrorKind::Operation, "can't send", status)?;
        Ok(true)
    }

    fn read(&self, wait: Duration) -> Result<Reading> {
        let mut waiting = lock(&self.read);
        if waiting.is_empty() {
            let mut buffer = [0_u8; BUFFER];
            let mut read = 0;
            let size = u32::try_from(BUFFER).unwrap_or(0);
            // With a timeout, it would wait until the buffer is full.
            // SAFETY: there is as much room as it says.
            let status = unsafe {
                (self.api.nxReadFrame)(
                    self.input.reference,
                    buffer.as_mut_ptr().cast(),
                    size,
                    0.0,
                    &raw mut read,
                )
            };
            if status == INPUT_LOST {
                return Ok(Reading::Lost(messages_lost()));
            }
            if status != TIMEOUT {
                self.api
                    .checked(ErrorKind::Operation, "can't receive", status)?;
            }
            let mut bytes = &buffer[..BUFFER.min(read as usize)];
            while let Some(frame) = take_frame(&mut bytes) {
                waiting.push_back(message(frame)?);
            }
        }
        if let Some(message) = waiting.pop_front() {
            return Ok(Reading::Message(message));
        }
        thread::sleep(wait.min(self.pause));
        Ok(Reading::Empty)
    }

    fn state(&self) -> Result<BusState> {
        let (mut state, mut fault) = (0_u32, 0);
        // SAFETY: there is room for both, with the size it says.
        let status = unsafe {
            (self.api.nxReadState)(
                self.input.reference,
                CAN_STATE,
                4,
                (&raw mut state).cast(),
                &raw mut fault,
            )
        };
        self.api
            .checked(ErrorKind::Operation, "can't read the state", status)?;
        Ok(match state & 0xF {
            1 => BusState::Passive,
            2 => BusState::BusOff,
            _ => BusState::Active,
        })
    }

    fn set_state(&self, state: BusState) -> Result<()> {
        if state != BusState::Active {
            let message = "NI-XNET can only make the controller active";
            return Err(Error::new(ErrorKind::Unsupported, message));
        }
        self.output.stop()?;
        self.input.stop()?;
        self.output.start()?;
        self.input.start()
    }
}

/// NI-XNET's list of what there is.
struct System {
    api: &'static Api,
    reference: u32,
}

impl Drop for System {
    fn drop(&mut self) {
        // SAFETY: the reference is not used again.
        unsafe { (self.api.nxSystemClose)(self.reference) };
    }
}

/// The CAN interfaces.
pub(crate) fn detect(_: &DetectOptions) -> Result<Vec<Detected>> {
    let api = Api::load(None)?;
    let mut reference = 0;
    // SAFETY: there is room for the reference.
    let status = unsafe { (api.nxSystemOpen)(&raw mut reference) };
    api.checked(ErrorKind::Operation, "can't look for interfaces", status)?;
    let system = System { api, reference };
    let interfaces = api.property(system.reference, CAN_INTERFACES)?;
    let interfaces = interfaces.chunks_exact(4).map(|bytes| {
        let interface = u32::from_ne_bytes(number(bytes, 0));
        let name = api.property(interface, INTERFACE_NAME)?;
        let name = name.split(|b| *b == 0).next().unwrap_or_default();
        let name = String::from_utf8_lossy(name).into_owned();
        let description = format!("NI-XNET {name}");
        Ok(Detected::new(BusConfig::new("nixnet", name), description))
    });
    interfaces.collect()
}

/// The library.
pub(crate) fn check() -> Result<String> {
    Ok(detect::library(Api::load(None)?.library.path(), ""))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{BitTimingFd, Segments};

    #[test]
    fn numbers() {
        assert_eq!(ERROR_BASE.to_ne_bytes(), 0xBFF6_3000_u32.to_ne_bytes());
        // As in the Python package.
        assert_eq!(BAUD_RATE_64, 0x0910_0016);
        assert_eq!(CAN_INTERFACES, 0x0611_0004);
        assert_eq!(INTERFACE_NAME, 0x0313_0002);
    }

    #[test]
    fn frames() {
        assert_eq!(frame_size(0), 24);
        assert_eq!(frame_size(8), 24);
        assert_eq!(frame_size(12), 32);
        assert_eq!(frame_size(64), 80);
        let mut bytes = &[0; 47][..];
        assert_eq!(take_frame(&mut bytes).unwrap().len(), 24);
        assert!(take_frame(&mut bytes).is_none());
        assert!(take_frame(&mut &[][..]).is_none());
    }

    /// The numbers that python-can calculates.
    #[test]
    fn custom_timing() {
        let nominal = Segments {
            brp: 1,
            tseg1: 63,
            tseg2: 16,
            sjw: 16,
        };
        let data = Segments {
            brp: 1,
            tseg1: 15,
            tseg2: 4,
            sjw: 4,
        };
        let config = BusConfig {
            timing: Some(Timing::Fd(BitTimingFd::new(CLOCK, nominal, data).unwrap())),
            ..BusConfig::new("nixnet", "")
        };
        let basics = Basics::new(&config, &mut Options::new(&config)).unwrap();
        assert_eq!(
            custom_bitrates(&basics).unwrap(),
            Some((0x19_A00F_3E0F, Some(0xA003_2E33)))
        );
    }
}
