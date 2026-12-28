//! Vector's XL Driver Library, as its documentation describes it, and safe calls to it.
#![allow(unsafe_code)]

use std::ffi::{CStr, CString, c_char, c_void};
use std::path::Path;
use std::ptr;
use std::time::Duration;

use crate::ffi::EventWaiter;
use crate::frame::dlc_to_len;
use crate::{Error, ErrorKind, Result};

const SUCCESS: i16 = 0;
const ERR_QUEUE_IS_EMPTY: i16 = 10;
pub(super) const ERR_QUEUE_IS_FULL: i16 = 11;
pub(super) const ERR_INVALID_PORT: i16 = 118;
pub(super) const ERR_HW_NOT_PRESENT: i16 = 129;

pub(super) const BUS_TYPE_CAN: u32 = 1;
#[cfg(feature = "vector_lin")]
pub(super) const BUS_TYPE_LIN: u32 = 2;
/// The interface versions for classic CAN and CAN FD.
const INTERFACE_VERSION: u32 = 3;
const INTERFACE_VERSION_FD: u32 = 4;

pub(super) const CHIPSTAT_BUSOFF: u8 = 1;
pub(super) const CHIPSTAT_ERROR_PASSIVE: u8 = 2;
pub(super) const CHIPSTAT_ERROR_WARNING: u8 = 4;

/// Set in extended identifiers.
const EXT_MSG_ID: u32 = 0x8000_0000;

const TAG_RECEIVE_MSG: u8 = 1;
const TAG_CHIP_STATE: u8 = 4;
const TAG_TRANSMIT_MSG: u8 = 10;
const EVENT_FLAG_OVERRUN: u8 = 1;
const MSG_FLAG_ERROR_FRAME: u16 = 0x01;
const MSG_FLAG_OVERRUN: u16 = 0x02;
const MSG_FLAG_REMOTE_FRAME: u16 = 0x10;
const MSG_FLAG_TX_COMPLETED: u16 = 0x40;
const MSG_FLAG_TX_REQUEST: u16 = 0x80;

const TAG_FD_RX_OK: u16 = 0x0400;
const TAG_FD_RX_ERROR: u16 = 0x0401;
const TAG_FD_TX_ERROR: u16 = 0x0402;
const TAG_FD_TX_OK: u16 = 0x0404;
const TAG_FD_CHIP_STATE: u16 = 0x0409;
const TAG_FD_TX_MSG: u16 = 0x0440;
/// In an event's `flags_chip`: events before it were lost.
const FD_QUEUE_OVERFLOW: u16 = 0x0100;
// The same for sending and receiving.
const FD_FLAG_EDL: u32 = 0x01;
const FD_FLAG_BRS: u32 = 0x02;
const FD_FLAG_ESI: u32 = 0x04;
const FD_FLAG_RTR: u32 = 0x10;
const FD_FLAG_ERROR_FRAME: u32 = 0x0200;

const MAX_CHANNELS: usize = 64;

/// `s_xl_can_msg`.
#[repr(C)]
#[derive(Clone, Copy)]
struct CanMsg {
    id: u32,
    flags: u16,
    dlc: u16,
    reserved1: u64,
    data: [u8; 8],
    reserved2: u64,
}

/// `s_xl_tag_data`, as far as it is needed.
#[repr(C)]
#[derive(Clone, Copy)]
union EventData {
    msg: CanMsg,
    /// The state and the transmit and receive error counters.
    chip_state: [u8; 3],
    /// `s_xl_lin_msg_api`, whose members are packed. See [`LinEvent`].
    #[cfg(feature = "vector_lin")]
    lin: [u8; 13],
}

/// `XLevent`.
#[repr(C)]
#[derive(Clone, Copy)]
struct Event {
    tag: u8,
    channel_index: u8,
    trans_id: u16,
    port_handle: u16,
    flags: u8,
    reserved: u8,
    time: u64,
    data: EventData,
}

/// `s_xl_can_ev_rx_msg`.
#[repr(C)]
#[derive(Clone, Copy)]
struct FdRxMsg {
    id: u32,
    flags: u32,
    crc: u32,
    reserved1: [u8; 12],
    total_bit_count: u16,
    dlc: u8,
    reserved: [u8; 5],
    data: [u8; 64],
}

#[repr(C)]
#[derive(Clone, Copy)]
union FdRxData {
    msg: FdRxMsg,
    /// As in [`EventData`].
    chip_state: [u8; 3],
    error_code: u8,
}

/// `XLcanRxEvent`.
#[repr(C)]
#[derive(Clone, Copy)]
struct FdRxEvent {
    size: u32,
    tag: u16,
    channel_index: u8,
    reserved: u8,
    user_handle: u32,
    flags_chip: u16,
    reserved0: u16,
    reserved1: u64,
    time: u64,
    data: FdRxData,
}

/// `XLcanTxEvent`, which holds nothing but messages.
#[repr(C)]
#[derive(Clone, Copy)]
struct FdTxEvent {
    tag: u16,
    trans_id: u16,
    channel_index: u8,
    reserved: [u8; 3],
    id: u32,
    flags: u32,
    dlc: u8,
    reserved1: [u8; 7],
    data: [u8; 64],
}

/// `XLchipParams`.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub(super) struct ChipParams {
    pub(super) bitrate: u32,
    pub(super) sjw: u8,
    pub(super) tseg1: u8,
    pub(super) tseg2: u8,
    /// How often each bit is sampled: 1 or 3.
    pub(super) samples: u8,
}

/// `XLcanFdConf`.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub(super) struct FdConf {
    pub(super) bitrate: u32,
    pub(super) sjw: u32,
    pub(super) tseg1: u32,
    pub(super) tseg2: u32,
    pub(super) data_bitrate: u32,
    pub(super) data_sjw: u32,
    pub(super) data_tseg1: u32,
    pub(super) data_tseg2: u32,
    pub(super) reserved: u8,
    pub(super) options: u8,
    pub(super) reserved1: [u8; 2],
    pub(super) reserved2: u32,
}

/// `XLlinStatPar`.
#[cfg(feature = "vector_lin")]
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub(super) struct LinParams {
    pub(super) mode: u32,
    pub(super) baudrate: i32,
    pub(super) version: u32,
    pub(super) reserved: u32,
}

/// `XLchannelConfig`. The bus parameters are those of `canFD`; for classic CAN, the
/// nominal bitrate and the mode are in the same places.
#[repr(C, packed)]
#[derive(Clone, Copy)]
struct ChannelConfig {
    name: [u8; 32],
    hw_type: u8,
    hw_index: u8,
    hw_channel: u8,
    transceiver_type: u16,
    transceiver_state: u16,
    config_error: u16,
    channel_index: u8,
    channel_mask: u64,
    channel_capabilities: u32,
    channel_bus_capabilities: u32,
    is_on_bus: u8,
    connected_bus_type: u32,
    bus_type: u32,
    bitrate: u32,
    /// SJW, TSEG1, TSEG2 and the samples, twice: for each bitrate. The second time, the
    /// samples come first and are something else.
    segments: [u8; 8],
    data_bitrate: u32,
    can_op_mode: u8,
    bus_params_rest: [u8; 11],
    do_not_use: u32,
    driver_version: u32,
    interface_version: u32,
    raw_data: [u32; 10],
    serial_number: u32,
    article_number: u32,
    transceiver_name: [u8; 32],
    /// What this backend has no use for.
    rest: [u8; 40],
}

/// `XLdriverConfig`.
#[repr(C)]
#[derive(Clone, Copy)]
struct DriverConfig {
    dll_version: u32,
    channel_count: u32,
    reserved: [u32; 10],
    channels: [ChannelConfig; MAX_CHANNELS],
}

crate::vendor_library! {
    struct XlApi("Vector's XL Driver Library") {
        env: "RUST_CAN_VECTOR_LIBRARY",
        names: ["vxlapi64.dll", "vxlapi.dll"],
        locations: [],
        abi: "system",
        required {
            fn xlOpenDriver() -> i16;
            fn xlCloseDriver() -> i16;
            fn xlGetDriverConfig(config: *mut DriverConfig) -> i16;
            fn xlGetErrorString(status: i16) -> *const c_char;
            fn xlGetApplConfig(
                app: *mut c_char, app_channel: u32, hw_type: *mut u32, hw_index: *mut u32,
                hw_channel: *mut u32, bus_type: u32,
            ) -> i16;
            fn xlGetChannelIndex(hw_type: i32, hw_index: i32, hw_channel: i32) -> i32;
            fn xlOpenPort(
                port: *mut i32, app: *mut c_char, mask: u64, permission: *mut u64,
                queue_size: u32, interface_version: u32, bus_type: u32,
            ) -> i16;
            fn xlClosePort(port: i32) -> i16;
            fn xlSetNotification(port: i32, event: *mut *mut c_void, level: i32) -> i16;
            fn xlActivateChannel(port: i32, mask: u64, bus_type: u32, flags: u32) -> i16;
            fn xlDeactivateChannel(port: i32, mask: u64) -> i16;
            fn xlGetSyncTime(port: i32, time: *mut u64) -> i16;
            fn xlCanSetChannelMode(port: i32, mask: u64, tx: i32, tx_request: i32) -> i16;
            fn xlCanSetChannelOutput(port: i32, mask: u64, mode: i32) -> i16;
            fn xlCanSetChannelBitrate(port: i32, mask: u64, bitrate: u32) -> i16;
            fn xlCanSetChannelParams(port: i32, mask: u64, params: *mut ChipParams) -> i16;
            fn xlCanRequestChipState(port: i32, mask: u64) -> i16;
            fn xlCanFlushTransmitQueue(port: i32, mask: u64) -> i16;
            fn xlReceive(port: i32, count: *mut u32, events: *mut Event) -> i16;
            fn xlCanTransmit(port: i32, mask: u64, count: *mut u32, events: *mut c_void) -> i16;
        }
        optional {
            fn xlGetChannelTime(port: i32, mask: u64, time: *mut u64) -> i16;
            fn xlCanFdSetConfiguration(port: i32, mask: u64, config: *mut FdConf) -> i16;
            fn xlCanReceive(port: i32, event: *mut FdRxEvent) -> i16;
            fn xlCanTransmitEx(
                port: i32, mask: u64, count: u32, sent: *mut u32, events: *mut FdTxEvent,
            ) -> i16;
            #[cfg(feature = "vector_lin")]
            fn xlLinSetChannelParams(port: i32, mask: u64, params: LinParams) -> i16;
            #[cfg(feature = "vector_lin")]
            fn xlLinSetDLC(port: i32, mask: u64, lengths: *const u8) -> i16;
            #[cfg(feature = "vector_lin")]
            fn xlLinSetSlave(
                port: i32, mask: u64, id: u8, data: *const u8, len: u8, checksum: u16,
            ) -> i16;
            #[cfg(feature = "vector_lin")]
            fn xlLinSendRequest(port: i32, mask: u64, id: u8, flags: u32) -> i16;
        }
    }
}

/// A status that means failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct Status(pub(super) i16);

type Outcome<T> = std::result::Result<T, Status>;

/// For functions that only newer versions have, which are checked for before.
const NOT_IMPLEMENTED: Status = Status(117);

fn check(status: i16) -> Outcome<()> {
    if status == SUCCESS {
        Ok(())
    } else {
        Err(Status(status))
    }
}

/// A channel of an adapter, and how its controller is set up.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) struct ChannelInfo {
    pub(super) name: String,
    /// Among all channels.
    pub(super) index: u32,
    /// On its adapter.
    pub(super) hw_channel: u32,
    pub(super) mask: u64,
    pub(super) serial: u32,
    /// 0 if the controller wasn't set up yet.
    pub(super) bitrate: u32,
    pub(super) data_bitrate: u32,
    /// The segments before and after the sample point, for the nominal and data bitrates.
    pub(super) segments: [[u8; 2]; 2],
    /// `None` if the adapter doesn't say.
    pub(super) fd: Option<bool>,
    /// The kinds of bus it can have: bits of `BUS_TYPE_*`.
    pub(super) buses: u32,
}

impl From<&ChannelConfig> for ChannelInfo {
    fn from(c: &ChannelConfig) -> Self {
        const CLASSIC: u8 = 1;
        let is_can = { c.bus_type } == BUS_TYPE_CAN;
        let known = |value| if is_can { value } else { 0 };
        Self {
            name: until_nul(&c.name),
            index: c.channel_index.into(),
            hw_channel: c.hw_channel.into(),
            mask: c.channel_mask,
            serial: c.serial_number,
            bitrate: known(c.bitrate),
            data_bitrate: known(c.data_bitrate),
            segments: [
                [c.segments[1], c.segments[2]],
                [c.segments[6], c.segments[7]],
            ],
            // The other bits are the kinds of CAN FD.
            fd: (is_can && c.can_op_mode != 0).then_some(c.can_op_mode & !CLASSIC != 0),
            buses: c.channel_bus_capabilities,
        }
    }
}

/// The library, opened until this is dropped. It counts how often it was.
#[derive(Debug)]
pub(super) struct Driver(&'static XlApi);

impl Drop for Driver {
    fn drop(&mut self) {
        // SAFETY: closes what `open` opened.
        unsafe { (self.0.xlCloseDriver)() };
    }
}

impl Driver {
    pub(super) fn open(path: Option<&Path>) -> Result<Self> {
        let api = XlApi::load(path)?;
        // SAFETY: takes nothing.
        match check(unsafe { (api.xlOpenDriver)() }) {
            Ok(()) => Ok(Self(api)),
            Err(status) => {
                let what = "can't open the driver";
                Err(error(api, ErrorKind::Initialization, what, status))
            }
        }
    }

    pub(super) fn path(&self) -> &'static Path {
        self.0.library.path()
    }

    pub(super) fn has_fd(&self) -> bool {
        self.0.xlCanFdSetConfiguration.is_some()
            && self.0.xlCanReceive.is_some()
            && self.0.xlCanTransmitEx.is_some()
    }

    pub(super) fn error(&self, kind: ErrorKind, doing: &str, status: Status) -> Error {
        error(self.0, kind, doing, status)
    }

    pub(super) fn channels(&self) -> Outcome<Vec<ChannelInfo>> {
        // SAFETY: only numbers, for which 0 is valid. Boxed, as it has 14 KiB.
        let mut config: Box<DriverConfig> = unsafe { Box::new(std::mem::zeroed()) };
        // SAFETY: there is room for it.
        check(unsafe { (self.0.xlGetDriverConfig)(&raw mut *config) })?;
        let count = (config.channel_count as usize).min(MAX_CHANNELS);
        Ok(config.channels[..count].iter().map(Into::into).collect())
    }

    /// The index of the channel that is assigned to an application in Vector Hardware
    /// Config.
    pub(super) fn application_channel(&self, app: &CString, channel: u32) -> Outcome<u32> {
        let (mut hw_type, mut hw_index, mut hw_channel) = (0u32, 0u32, 0u32);
        // SAFETY: the name is a C string, which is only read, and there is room for the
        // rest.
        check(unsafe {
            (self.0.xlGetApplConfig)(
                app.as_ptr().cast_mut(),
                channel,
                &raw mut hw_type,
                &raw mut hw_index,
                &raw mut hw_channel,
                BUS_TYPE_CAN,
            )
        })?;
        #[allow(clippy::cast_possible_wrap)] // small numbers
        // SAFETY: plain numbers.
        let index = unsafe {
            (self.0.xlGetChannelIndex)(hw_type as i32, hw_index as i32, hw_channel as i32)
        };
        // It returns -1 if the adapter isn't there.
        u32::try_from(index).map_err(|_| Status(ERR_HW_NOT_PRESENT))
    }

    /// Opens a port for one channel. `bus_type` is one of `BUS_TYPE_*`. Also returns whether it may set up the controller, if
    /// that was wanted.
    pub(super) fn open_port(
        self,
        app: &CString,
        mask: u64,
        want_access: bool,
        queue_size: u32,
        bus_type: u32,
        fd: bool,
    ) -> Result<(Port, bool)> {
        let mut handle = -1;
        let mut permission = if want_access { mask } else { 0 };
        let version = if fd {
            INTERFACE_VERSION_FD
        } else {
            INTERFACE_VERSION
        };
        // SAFETY: the name is a C string, which is only read, and there is room for the
        // handle and the permission.
        let status = check(unsafe {
            (self.0.xlOpenPort)(
                &raw mut handle,
                app.as_ptr().cast_mut(),
                mask,
                &raw mut permission,
                queue_size,
                version,
                bus_type,
            )
        });
        if let Err(status) = status {
            let what = "can't open the channel";
            return Err(self.error(ErrorKind::Initialization, what, status));
        }
        let port = Port {
            handle,
            mask,
            bus_type,
            event: None,
            driver: self,
        };
        Ok((port, permission & mask != 0))
    }
}

fn error(api: &XlApi, kind: ErrorKind, doing: &str, status: Status) -> Error {
    // SAFETY: takes a number, and returns a constant C string or null.
    let text = unsafe {
        let text = (api.xlGetErrorString)(status.0);
        if text.is_null() {
            String::new()
        } else {
            CStr::from_ptr(text).to_string_lossy().into_owned()
        }
    };
    let message = if text.is_empty() {
        doing.to_owned()
    } else {
        format!("{doing}: {text}")
    };
    Error::new(kind, message).with_code(status.0.into())
}

/// A message, as either interface version has it.
#[derive(Debug, Clone, Copy)]
#[allow(clippy::struct_excessive_bools)] // they are flags
pub(super) struct CanMessage {
    pub(super) id: u32,
    pub(super) extended: bool,
    /// In bytes.
    pub(super) len: usize,
    pub(super) data: [u8; 64],
    pub(super) remote: bool,
    pub(super) fd: bool,
    pub(super) brs: bool,
    pub(super) esi: bool,
}

/// What a port received.
#[derive(Debug)]
pub(super) enum Received {
    Message {
        message: CanMessage,
        own: bool,
    },
    /// An error on the bus, with Vector's code if it says what kind.
    Error(Option<u8>),
    /// The controller's state (`CHIPSTAT_*`) and error counters.
    ChipState {
        state: u8,
        tx_errors: u8,
        rx_errors: u8,
    },
    /// Something this backend has no use for.
    Other,
}

/// An event from the receive queue.
#[derive(Debug)]
pub(super) struct ReceivedEvent {
    pub(super) what: Received,
    /// In nanoseconds, by the adapter's clock.
    pub(super) time: u64,
    /// Whether events before it were lost.
    pub(super) after_loss: bool,
}

/// An event of a port for LIN.
#[cfg(feature = "vector_lin")]
#[derive(Debug)]
pub(super) struct LinEvent {
    /// One of `XL_LIN_*`, which says what is in the bytes.
    pub(super) tag: u8,
    pub(super) bytes: [u8; 13],
    /// As in [`ReceivedEvent`].
    pub(super) time: u64,
    pub(super) after_loss: bool,
}

/// An open port with one channel, which leaves the bus and closes when dropped. It may be
/// used from any thread.
#[derive(Debug)]
pub(super) struct Port {
    handle: i32,
    mask: u64,
    bus_type: u32,
    /// The library's, which closes it with the port.
    event: Option<EventWaiter>,
    pub(super) driver: Driver,
}

impl Port {
    fn api(&self) -> &'static XlApi {
        self.driver.0
    }

    pub(super) fn set_bitrate(&self, bitrate: u32) -> Outcome<()> {
        // SAFETY: the port is open.
        check(unsafe { (self.api().xlCanSetChannelBitrate)(self.handle, self.mask, bitrate) })
    }

    pub(super) fn set_params(&self, mut params: ChipParams) -> Outcome<()> {
        // SAFETY: the port is open, and the parameters are only read.
        check(unsafe {
            (self.api().xlCanSetChannelParams)(self.handle, self.mask, &raw mut params)
        })
    }

    pub(super) fn set_fd(&self, mut config: FdConf) -> Outcome<()> {
        let set = self.api().xlCanFdSetConfiguration.ok_or(NOT_IMPLEMENTED)?;
        // SAFETY: the port is open, and the configuration is only read.
        check(unsafe { set(self.handle, self.mask, &raw mut config) })
    }

    pub(super) fn set_listen_only(&self, on: bool) -> Outcome<()> {
        const SILENT: i32 = 0;
        const NORMAL: i32 = 1;
        let mode = if on { SILENT } else { NORMAL };
        // SAFETY: the port is open.
        check(unsafe { (self.api().xlCanSetChannelOutput)(self.handle, self.mask, mode) })
    }

    pub(super) fn set_own_messages(&self, on: bool) -> Outcome<()> {
        // SAFETY: the port is open.
        check(unsafe { (self.api().xlCanSetChannelMode)(self.handle, self.mask, on.into(), 0) })
    }

    pub(super) fn activate(&self) -> Outcome<()> {
        // SAFETY: the port is open.
        check(unsafe { (self.api().xlActivateChannel)(self.handle, self.mask, self.bus_type, 0) })
    }

    pub(super) fn deactivate(&self) -> Outcome<()> {
        // SAFETY: the port is open.
        check(unsafe { (self.api().xlDeactivateChannel)(self.handle, self.mask) })
    }

    pub(super) fn request_chip_state(&self) -> Outcome<()> {
        // SAFETY: the port is open.
        check(unsafe { (self.api().xlCanRequestChipState)(self.handle, self.mask) })
    }

    pub(super) fn flush(&self) -> Outcome<()> {
        // SAFETY: the port is open.
        check(unsafe { (self.api().xlCanFlushTransmitQueue)(self.handle, self.mask) })
    }

    /// The clock that events are stamped with, in nanoseconds.
    pub(super) fn time(&self) -> Outcome<u64> {
        let mut time = 0;
        // SAFETY: the port is open, and there is room for the time.
        let result = check(unsafe { (self.api().xlGetSyncTime)(self.handle, &raw mut time) });
        match (result, self.api().xlGetChannelTime) {
            // Some adapters only have the other one.
            (Err(_), Some(get)) => {
                // SAFETY: as above.
                check(unsafe { get(self.handle, self.mask, &raw mut time) })?;
            }
            (result, _) => result?,
        }
        Ok(time)
    }

    /// Makes [`Port::wait`] work.
    pub(super) fn set_notification(&mut self) -> Outcome<()> {
        let mut event: *mut c_void = ptr::null_mut();
        // SAFETY: the port is open, and there is room for the handle.
        check(unsafe { (self.api().xlSetNotification)(self.handle, &raw mut event, 1) })?;
        // The library is only made for Windows. Elsewhere this is a simulated one, with a
        // file descriptor.
        #[cfg(unix)]
        #[allow(clippy::cast_possible_truncation)]
        let event = event as isize as i32;
        // SAFETY: the library closes it with the port, and `drop` drops the waiter before.
        self.event = Some(unsafe { EventWaiter::borrowed(event) });
        Ok(())
    }

    /// Waits until there may be something to receive.
    pub(super) fn wait(&self, timeout: Duration) -> Result<()> {
        if let Some(event) = &self.event {
            event.wait(Some(timeout))?;
        }
        Ok(())
    }

    /// Takes an event from the queue of a port for classic CAN; `None` if it is empty.
    pub(super) fn receive(&self) -> Outcome<Option<ReceivedEvent>> {
        // SAFETY: only numbers, for which 0 is valid.
        let mut event: Event = unsafe { std::mem::zeroed() };
        let mut count = 1;
        // SAFETY: the port is open, and there is room for one event, as `count` says.
        let status = unsafe { (self.api().xlReceive)(self.handle, &raw mut count, &raw mut event) };
        if status == ERR_QUEUE_IS_EMPTY {
            return Ok(None);
        }
        check(status)?;
        Ok(Some(decode(&event)))
    }

    /// The same for a port for LIN.
    #[cfg(feature = "vector_lin")]
    pub(super) fn receive_lin(&self) -> Outcome<Option<LinEvent>> {
        // SAFETY: only numbers, for which 0 is valid.
        let mut event: Event = unsafe { std::mem::zeroed() };
        let mut count = 1;
        // SAFETY: the port is open, and there is room for one event, as `count` says.
        let status = unsafe { (self.api().xlReceive)(self.handle, &raw mut count, &raw mut event) };
        if status == ERR_QUEUE_IS_EMPTY {
            return Ok(None);
        }
        check(status)?;
        Ok(Some(LinEvent {
            tag: event.tag,
            // SAFETY: only numbers, so any bytes are valid.
            bytes: unsafe { event.data.lin },
            time: event.time,
            after_loss: event.flags & EVENT_FLAG_OVERRUN != 0,
        }))
    }

    /// Before going on the bus.
    #[cfg(feature = "vector_lin")]
    pub(super) fn set_lin_params(&self, params: LinParams) -> Outcome<()> {
        let set = self.api().xlLinSetChannelParams.ok_or(NOT_IMPLEMENTED)?;
        // SAFETY: the port is open.
        check(unsafe { set(self.handle, self.mask, params) })
    }

    /// Sets the length of each identifier's response. Before going on the bus.
    #[cfg(feature = "vector_lin")]
    pub(super) fn set_lin_lengths(&self, lengths: &[u8; 64]) -> Outcome<()> {
        let set = self.api().xlLinSetDLC.ok_or(NOT_IMPLEMENTED)?;
        // SAFETY: the port is open, and there is a length for each of the 64 identifiers.
        check(unsafe { set(self.handle, self.mask, lengths.as_ptr()) })
    }

    /// Sets the response that this node gives to an identifier.
    #[cfg(feature = "vector_lin")]
    pub(super) fn set_lin_response(
        &self,
        id: u8,
        data: [u8; 8],
        len: u8,
        checksum: u16,
    ) -> Outcome<()> {
        let set = self.api().xlLinSetSlave.ok_or(NOT_IMPLEMENTED)?;
        // SAFETY: the port is open, and there are 8 bytes, as the function takes.
        check(unsafe { set(self.handle, self.mask, id, data.as_ptr(), len, checksum) })
    }

    #[cfg(feature = "vector_lin")]
    pub(super) fn send_lin_header(&self, id: u8) -> Outcome<()> {
        let send = self.api().xlLinSendRequest.ok_or(NOT_IMPLEMENTED)?;
        // SAFETY: the port is open.
        check(unsafe { send(self.handle, self.mask, id, 0) })
    }

    /// The same for a port for CAN FD.
    pub(super) fn receive_fd(&self) -> Outcome<Option<ReceivedEvent>> {
        let receive = self.api().xlCanReceive.ok_or(NOT_IMPLEMENTED)?;
        // SAFETY: only numbers, for which 0 is valid.
        let mut event: FdRxEvent = unsafe { std::mem::zeroed() };
        // SAFETY: the port is open, and there is room for an event.
        let status = unsafe { receive(self.handle, &raw mut event) };
        if status == ERR_QUEUE_IS_EMPTY {
            return Ok(None);
        }
        check(status)?;
        Ok(Some(decode_fd(&event)))
    }

    /// Sends on a port for classic CAN.
    pub(super) fn transmit(&self, msg: &CanMessage) -> Outcome<()> {
        let mut data = [0; 8];
        data.copy_from_slice(&msg.data[..8]);
        #[allow(clippy::cast_possible_truncation)] // at most 8
        let msg = CanMsg {
            id: msg.id | if msg.extended { EXT_MSG_ID } else { 0 },
            flags: if msg.remote { MSG_FLAG_REMOTE_FRAME } else { 0 },
            dlc: msg.len as u16,
            reserved1: 0,
            data,
            reserved2: 0,
        };
        let mut event = Event {
            tag: TAG_TRANSMIT_MSG,
            channel_index: 0,
            trans_id: 0,
            port_handle: 0,
            flags: 0,
            reserved: 0,
            time: 0,
            data: EventData { msg },
        };
        let mut count = 1;
        // SAFETY: the port is open, and there is one event, as `count` says.
        check(unsafe {
            (self.api().xlCanTransmit)(
                self.handle,
                self.mask,
                &raw mut count,
                (&raw mut event).cast(),
            )
        })?;
        was_sent(count)
    }

    /// Sends on a port for CAN FD. The length code is the caller's to know.
    pub(super) fn transmit_fd(&self, msg: &CanMessage, dlc: u8) -> Outcome<()> {
        let transmit = self.api().xlCanTransmitEx.ok_or(NOT_IMPLEMENTED)?;
        let mut flags = 0;
        for (on, flag) in [
            (msg.fd, FD_FLAG_EDL),
            (msg.brs, FD_FLAG_BRS),
            (msg.remote, FD_FLAG_RTR),
        ] {
            flags |= if on { flag } else { 0 };
        }
        let mut event = FdTxEvent {
            tag: TAG_FD_TX_MSG,
            trans_id: 0xFFFF,
            channel_index: 0,
            reserved: [0; 3],
            id: msg.id | if msg.extended { EXT_MSG_ID } else { 0 },
            flags,
            dlc,
            reserved1: [0; 7],
            data: msg.data,
        };
        let mut sent = 0;
        // SAFETY: the port is open, there is one event, and room for the count.
        check(unsafe { transmit(self.handle, self.mask, 1, &raw mut sent, &raw mut event) })?;
        was_sent(sent)
    }
}

fn was_sent(count: u32) -> Outcome<()> {
    if count == 0 {
        return Err(Status(ERR_QUEUE_IS_FULL));
    }
    Ok(())
}

impl Drop for Port {
    fn drop(&mut self) {
        // Nothing can be done about failures.
        let _ = self.deactivate();
        self.event = None;
        // SAFETY: the port is open, and not used again.
        unsafe { (self.api().xlClosePort)(self.handle) };
    }
}

fn chip_state([state, tx_errors, rx_errors]: [u8; 3]) -> Received {
    Received::ChipState {
        state,
        tx_errors,
        rx_errors,
    }
}

fn decode(event: &Event) -> ReceivedEvent {
    let mut after_loss = event.flags & EVENT_FLAG_OVERRUN != 0;
    let what = match event.tag {
        TAG_RECEIVE_MSG => {
            // SAFETY: only numbers, so any bytes are valid.
            let msg = unsafe { event.data.msg };
            let has = |flag| msg.flags & flag != 0;
            after_loss |= has(MSG_FLAG_OVERRUN);
            if has(MSG_FLAG_ERROR_FRAME) {
                Received::Error(None)
            } else if has(MSG_FLAG_TX_REQUEST) {
                Received::Other
            } else {
                let mut data = [0; 64];
                data[..8].copy_from_slice(&msg.data);
                Received::Message {
                    message: CanMessage {
                        id: msg.id,
                        extended: msg.id & EXT_MSG_ID != 0,
                        len: msg.dlc.into(),
                        data,
                        remote: has(MSG_FLAG_REMOTE_FRAME),
                        fd: false,
                        brs: false,
                        esi: false,
                    },
                    own: has(MSG_FLAG_TX_COMPLETED),
                }
            }
        }
        // SAFETY: as above.
        TAG_CHIP_STATE => chip_state(unsafe { event.data.chip_state }),
        _ => Received::Other,
    };
    ReceivedEvent {
        what,
        time: event.time,
        after_loss,
    }
}

fn decode_fd(event: &FdRxEvent) -> ReceivedEvent {
    let what = match event.tag {
        TAG_FD_RX_OK | TAG_FD_TX_OK => {
            // SAFETY: only numbers, so any bytes are valid.
            let msg = unsafe { event.data.msg };
            let has = |flag| msg.flags & flag != 0;
            if has(FD_FLAG_ERROR_FRAME) {
                Received::Error(None)
            } else {
                Received::Message {
                    message: CanMessage {
                        id: msg.id,
                        extended: msg.id & EXT_MSG_ID != 0,
                        len: dlc_to_len(msg.dlc).unwrap_or(msg.data.len()),
                        data: msg.data,
                        remote: has(FD_FLAG_RTR),
                        fd: has(FD_FLAG_EDL),
                        brs: has(FD_FLAG_BRS),
                        esi: has(FD_FLAG_ESI),
                    },
                    own: event.tag == TAG_FD_TX_OK,
                }
            }
        }
        TAG_FD_RX_ERROR | TAG_FD_TX_ERROR => {
            // SAFETY: as above.
            Received::Error(Some(unsafe { event.data.error_code }))
        }
        // SAFETY: as above.
        TAG_FD_CHIP_STATE => chip_state(unsafe { event.data.chip_state }),
        _ => Received::Other,
    };
    ReceivedEvent {
        what,
        time: event.time,
        after_loss: event.flags_chip & FD_QUEUE_OVERFLOW != 0,
    }
}

fn until_nul(text: &[u8]) -> String {
    let end = text.iter().position(|&b| b == 0).unwrap_or(text.len());
    String::from_utf8_lossy(&text[..end]).trim().to_owned()
}

#[cfg(test)]
mod tests {
    use std::mem::offset_of;

    use super::*;

    /// As in python-can's ctypes declarations, on Windows.
    #[test]
    fn layouts() {
        assert_eq!(size_of::<Event>(), 48);
        assert_eq!(offset_of!(Event, data), 16);
        assert_eq!(offset_of!(CanMsg, data), 16);
        assert_eq!(size_of::<FdRxEvent>(), 128);
        assert_eq!(offset_of!(FdRxEvent, flags_chip), 12);
        assert_eq!(offset_of!(FdRxEvent, time), 24);
        assert_eq!(offset_of!(FdRxEvent, data), 32);
        assert_eq!(offset_of!(FdRxMsg, dlc), 26);
        assert_eq!(offset_of!(FdRxMsg, data), 32);
        assert_eq!(size_of::<FdTxEvent>(), 88);
        assert_eq!(offset_of!(FdTxEvent, dlc), 16);
        assert_eq!(offset_of!(FdTxEvent, data), 24);
        assert_eq!(size_of::<ChipParams>(), 8);
        assert_eq!(size_of::<FdConf>(), 40);
        assert_eq!(offset_of!(FdConf, options), 33);
        assert_eq!(size_of::<ChannelConfig>(), 227);
        assert_eq!(offset_of!(ChannelConfig, channel_mask), 42);
        assert_eq!(offset_of!(ChannelConfig, bus_type), 63);
        assert_eq!(offset_of!(ChannelConfig, data_bitrate), 79);
        assert_eq!(offset_of!(ChannelConfig, can_op_mode), 83);
        assert_eq!(offset_of!(ChannelConfig, serial_number), 147);
        assert_eq!(size_of::<DriverConfig>(), 14576);
    }
}
