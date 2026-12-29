//! The SAE J2534-1 (04.04) API, and safe calls to it.
#![allow(unsafe_code)]

use std::ffi::{CStr, c_char, c_void};
use std::path::Path;
use std::ptr;

use crate::Result;

pub(super) const PROTOCOL_CAN: u32 = 5;
/// In connect flags, and those of messages.
pub(super) const CAN_29BIT_ID: u32 = 0x100;
pub(super) const CAN_ID_BOTH: u32 = 0x800;

pub(super) const RX_TX_MSG_TYPE: u32 = 0x01;
pub(super) const RX_START_OF_MESSAGE: u32 = 0x02;
pub(super) const RX_TX_INDICATION: u32 = 0x08;

const PASS_FILTER: u32 = 1;
const SET_CONFIG: u32 = 0x02;
pub(super) const CLEAR_RX_BUFFER: u32 = 0x08;
pub(super) const LOOPBACK: u32 = 0x03;

pub(super) const OK: i32 = 0x00;
pub(super) const ERR_INVALID_FLAGS: i32 = 0x06;
pub(super) const ERR_DEVICE_NOT_CONNECTED: i32 = 0x08;
pub(super) const ERR_TIMEOUT: i32 = 0x09;
pub(super) const ERR_BUFFER_EMPTY: i32 = 0x10;
pub(super) const ERR_BUFFER_FULL: i32 = 0x11;
pub(super) const ERR_BUFFER_OVERFLOW: i32 = 0x12;

const MAX_DATA: usize = 4128;
/// The size the standard gives for texts.
const TEXT: usize = 80;

/// `PASSTHRU_MSG`. Its `unsigned long`s are those of Windows, with 32 bits.
#[repr(C)]
#[derive(Clone)]
struct PassThruMsg {
    protocol: u32,
    rx_status: u32,
    tx_flags: u32,
    timestamp: u32,
    data_size: u32,
    extra_data_index: u32,
    data: [u8; MAX_DATA],
}

impl PassThruMsg {
    /// For data that is longer than fits, only what does.
    fn new(protocol: u32, tx_flags: u32, data: &[u8]) -> Box<Self> {
        let len = data.len().min(MAX_DATA);
        let mut msg = Box::new(Self {
            protocol,
            rx_status: 0,
            tx_flags,
            timestamp: 0,
            #[allow(clippy::cast_possible_truncation)] // at most 4128
            data_size: len as u32,
            extra_data_index: 0,
            data: [0; MAX_DATA],
        });
        msg.data[..len].copy_from_slice(&data[..len]);
        msg
    }
}

/// `SCONFIG`.
#[repr(C)]
struct Parameter {
    parameter: u32,
    value: u32,
}

/// `SCONFIG_LIST`.
#[repr(C)]
struct Parameters {
    count: u32,
    list: *mut Parameter,
}

crate::vendor_library! {
    struct Functions("the J2534 driver") {
        env: "RUST_CAN_J2534_LIBRARY",
        names: [],
        locations: [],
        abi: "system",
        required {
            fn PassThruOpen(name: *const c_void, device: *mut u32) -> i32;
            fn PassThruClose(device: u32) -> i32;
            fn PassThruConnect(
                device: u32, protocol: u32, flags: u32, bitrate: u32, channel: *mut u32,
            ) -> i32;
            fn PassThruDisconnect(channel: u32) -> i32;
            fn PassThruReadMsgs(
                channel: u32, messages: *mut PassThruMsg, count: *mut u32, timeout: u32,
            ) -> i32;
            fn PassThruWriteMsgs(
                channel: u32, messages: *mut PassThruMsg, count: *mut u32, timeout: u32,
            ) -> i32;
            fn PassThruStartMsgFilter(
                channel: u32, kind: u32, mask: *mut PassThruMsg, pattern: *mut PassThruMsg,
                flow_control: *mut PassThruMsg, filter: *mut u32,
            ) -> i32;
            fn PassThruIoctl(channel: u32, id: u32, input: *mut c_void, output: *mut c_void) -> i32;
            fn PassThruReadVersion(
                device: u32, firmware: *mut c_char, dll: *mut c_char, api: *mut c_char,
            ) -> i32;
            fn PassThruGetLastError(text: *mut c_char) -> i32;
        }
    }
}

/// A received message: for CAN, the data starts with the identifier in 4 bytes.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(in crate::passthru) struct RawMessage {
    pub(super) protocol: u32,
    pub(super) rx_status: u32,
    /// In microseconds.
    pub(super) timestamp: u32,
    pub(super) data: Vec<u8>,
}

/// A driver loaded in this process. Its functions return J2534's status with their values.
/// They are called by one thread at a time.
pub(in crate::passthru) struct PassThru {
    functions: &'static Functions,
    buffer: Vec<PassThruMsg>,
}

fn text(buffer: &[u8; TEXT]) -> String {
    let text = CStr::from_bytes_until_nul(buffer).map_or(&buffer[..], CStr::to_bytes);
    // Latin-1, whose characters have the same numbers in Unicode.
    let text: String = text.iter().map(|&b| char::from(b)).collect();
    text.trim().to_owned()
}

impl PassThru {
    pub(in crate::passthru) fn load(path: &Path) -> Result<Self> {
        Ok(Self {
            functions: Functions::load(Some(path))?,
            buffer: Vec::new(),
        })
    }

    pub(super) fn open(&mut self) -> (i32, u32) {
        let mut device = 0;
        // SAFETY: null is for the only device, and there is room for its number.
        let status = unsafe { (self.functions.PassThruOpen)(ptr::null(), &raw mut device) };
        (status, device)
    }

    pub(super) fn connect(
        &mut self,
        device: u32,
        protocol: u32,
        flags: u32,
        bitrate: u32,
    ) -> (i32, u32) {
        let mut channel = 0;
        // SAFETY: plain numbers, and there is room for the channel's.
        let status = unsafe {
            (self.functions.PassThruConnect)(device, protocol, flags, bitrate, &raw mut channel)
        };
        (status, channel)
    }

    /// A filter that passes every message with these flags.
    pub(super) fn start_pass_filter(&mut self, channel: u32, protocol: u32, tx_flags: u32) -> i32 {
        let mut mask = PassThruMsg::new(protocol, tx_flags, &[0; 4]);
        let mut pattern = mask.clone();
        let mut filter = 0;
        // SAFETY: both messages are complete, pass filters have no third, and there is room
        // for the filter's number.
        unsafe {
            (self.functions.PassThruStartMsgFilter)(
                channel,
                PASS_FILTER,
                &raw mut *mask,
                &raw mut *pattern,
                ptr::null_mut(),
                &raw mut filter,
            )
        }
    }

    pub(super) fn set_config(&mut self, channel: u32, parameter: u32, value: u32) -> i32 {
        let mut parameter = Parameter { parameter, value };
        let mut list = Parameters {
            count: 1,
            list: &raw mut parameter,
        };
        // SAFETY: this call takes a list, which has one entry as it says.
        unsafe {
            (self.functions.PassThruIoctl)(
                channel,
                SET_CONFIG,
                (&raw mut list).cast(),
                ptr::null_mut(),
            )
        }
    }

    /// One of those that take and return nothing. Others fail with "invalid IOCTL".
    pub(super) fn ioctl(&mut self, channel: u32, id: u32) -> i32 {
        const ERR_INVALID_IOCTL_ID: i32 = 0x0F;
        // CLEAR_TX_BUFFER to CLEAR_FUNCT_MSG_LOOKUP_TABLE. A bridge may be asked for others.
        if !(0x07..=0x0B).contains(&id) {
            return ERR_INVALID_IOCTL_ID;
        }
        // SAFETY: these have neither input nor output.
        unsafe { (self.functions.PassThruIoctl)(channel, id, ptr::null_mut(), ptr::null_mut()) }
    }

    /// The versions of the firmware, the driver and the API.
    pub(super) fn read_version(&mut self, device: u32) -> (i32, [String; 3]) {
        let mut texts = [[0u8; TEXT]; 3];
        let [firmware, dll, api] = &mut texts;
        // SAFETY: each has the size that the standard gives.
        let status = unsafe {
            (self.functions.PassThruReadVersion)(
                device,
                (&raw mut *firmware).cast(),
                (&raw mut *dll).cast(),
                (&raw mut *api).cast(),
            )
        };
        (status, texts.each_ref().map(text))
    }

    pub(super) fn last_error(&mut self) -> String {
        let mut buffer = [0u8; TEXT];
        // SAFETY: it has the size that the standard gives.
        unsafe { (self.functions.PassThruGetLastError)((&raw mut buffer).cast()) };
        text(&buffer)
    }

    pub(super) fn read(
        &mut self,
        channel: u32,
        count: u32,
        timeout: u32,
    ) -> (i32, Vec<RawMessage>) {
        // A bridge may be asked for any number.
        let count = count.min(1024);
        if self.buffer.len() < count as usize {
            let empty = PassThruMsg::new(0, 0, &[]);
            self.buffer.resize(count as usize, *empty);
        }
        let mut read = count;
        // SAFETY: there is room for as many messages as `read` says.
        let status = unsafe {
            (self.functions.PassThruReadMsgs)(
                channel,
                self.buffer.as_mut_ptr(),
                &raw mut read,
                timeout,
            )
        };
        let messages = self.buffer[..read.min(count) as usize].iter();
        let messages = messages.map(|msg| RawMessage {
            protocol: msg.protocol,
            rx_status: msg.rx_status,
            timestamp: msg.timestamp,
            data: msg.data[..(msg.data_size as usize).min(MAX_DATA)].to_vec(),
        });
        (status, messages.collect())
    }

    pub(super) fn write(
        &mut self,
        channel: u32,
        protocol: u32,
        tx_flags: u32,
        data: &[u8],
        timeout: u32,
    ) -> i32 {
        let mut msg = PassThruMsg::new(protocol, tx_flags, data);
        let mut count = 1;
        // SAFETY: there is one message, as `count` says.
        unsafe {
            (self.functions.PassThruWriteMsgs)(channel, &raw mut *msg, &raw mut count, timeout)
        }
    }

    pub(super) fn disconnect(&mut self, channel: u32) -> i32 {
        // SAFETY: a plain number.
        unsafe { (self.functions.PassThruDisconnect)(channel) }
    }

    pub(super) fn close(&mut self, device: u32) -> i32 {
        // SAFETY: a plain number.
        unsafe { (self.functions.PassThruClose)(device) }
    }
}

impl std::fmt::Debug for PassThru {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_tuple("PassThru")
            .field(&self.functions.library.path())
            .finish()
    }
}

#[cfg(test)]
mod tests {
    use std::mem::offset_of;

    use super::*;

    /// As the standard has them, on 32-bit Windows.
    #[test]
    fn layouts() {
        assert_eq!(size_of::<PassThruMsg>(), 4152);
        assert_eq!(offset_of!(PassThruMsg, timestamp), 12);
        assert_eq!(offset_of!(PassThruMsg, data_size), 16);
        assert_eq!(offset_of!(PassThruMsg, data), 24);
        assert_eq!(size_of::<Parameter>(), 8);
        assert_eq!(offset_of!(Parameters, list), size_of::<usize>());
    }
}
