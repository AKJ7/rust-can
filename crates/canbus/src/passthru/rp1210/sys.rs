//! The TMC RP1210 API, and safe calls to it.
#![allow(unsafe_code)]

use std::ffi::{CStr, CString, c_char};
use std::path::Path;

use crate::Result;

pub(super) const CMD_SET_ALL_FILTERS_TO_PASS: i16 = 3;

pub(super) const ERR_DLL_NOT_INITIALIZED: i16 = 128;
pub(super) const ERR_INVALID_CLIENT_ID: i16 = 129;
pub(super) const ERR_TX_QUEUE_FULL: i16 = 137;
pub(super) const ERR_RX_QUEUE_FULL: i16 = 139;
pub(super) const ERR_CLIENT_DISCONNECTED: i16 = 148;

/// Larger numbers of clients are errors.
pub(super) const MAX_CLIENT: i16 = 127;

/// The sizes of the driver's queues, in bytes.
const QUEUE_SIZE: i32 = 8192;
/// More than any CAN message has.
const LONGEST: usize = 256;

crate::vendor_library! {
    struct Functions("the RP1210 driver") {
        env: "RUST_CAN_RP1210_LIBRARY",
        names: [],
        locations: [],
        abi: "system",
        required {
            fn RP1210_ClientConnect(
                window: isize, device: i16, protocol: *const c_char, tx_size: i32, rx_size: i32,
                packetize: i16,
            ) -> i16;
            fn RP1210_ClientDisconnect(client: i16) -> i16;
            fn RP1210_SendMessage(
                client: i16, message: *mut c_char, size: i16, notify: i16, block: i16,
            ) -> i16;
            fn RP1210_ReadMessage(client: i16, message: *mut c_char, size: i16, block: i16) -> i16;
            fn RP1210_SendCommand(command: i16, client: i16, data: *mut c_char, size: i16) -> i16;
            fn RP1210_GetErrorMsg(code: i16, text: *mut c_char) -> i16;
        }
    }
}

/// A driver loaded in this process. Its functions return RP1210's codes. They are called by
/// one thread at a time.
pub(in crate::passthru) struct Api(&'static Functions);

/// The size of a message that was checked to be short, or as much as fits.
fn size(data: &[u8]) -> i16 {
    i16::try_from(data.len()).unwrap_or(i16::MAX)
}

impl Api {
    pub(in crate::passthru) fn load(path: &Path) -> Result<Self> {
        Functions::load(Some(path)).map(Self)
    }

    /// The number of the new client, or an error.
    pub(super) fn connect(&mut self, device: i16, protocol: &str) -> i16 {
        let Ok(protocol) = CString::new(protocol) else {
            return -ERR_INVALID_CLIENT_ID;
        };
        // SAFETY: there is no window, and the protocol is a C string.
        unsafe {
            (self.0.RP1210_ClientConnect)(0, device, protocol.as_ptr(), QUEUE_SIZE, QUEUE_SIZE, 0)
        }
    }

    pub(super) fn disconnect(&mut self, client: i16) -> i16 {
        // SAFETY: a plain number.
        unsafe { (self.0.RP1210_ClientDisconnect)(client) }
    }

    pub(super) fn send(&mut self, client: i16, message: &[u8]) -> i16 {
        // The driver takes no `const` pointer.
        let mut message = message.to_vec();
        // SAFETY: the message has the size that is given.
        unsafe {
            (self.0.RP1210_SendMessage)(client, message.as_mut_ptr().cast(), size(&message), 0, 0)
        }
    }

    /// The next message, which is empty if there is none, or an error's code. Doesn't wait.
    pub(super) fn read(&mut self, client: i16) -> std::result::Result<Vec<u8>, i16> {
        let mut buffer = [0u8; LONGEST];
        // SAFETY: the buffer has the size that is given.
        let result = unsafe {
            (self.0.RP1210_ReadMessage)(client, (&raw mut buffer).cast(), size(&buffer), 0)
        };
        match usize::try_from(result) {
            Ok(len) => Ok(buffer[..len.min(LONGEST)].to_vec()),
            Err(_) => Err(result.saturating_neg()),
        }
    }

    pub(super) fn command(&mut self, command: i16, client: i16, data: &[u8]) -> i16 {
        let mut data = data.to_vec();
        // SAFETY: the data has the size that is given.
        unsafe {
            (self.0.RP1210_SendCommand)(command, client, data.as_mut_ptr().cast(), size(&data))
        }
    }

    /// The driver's text for an error; empty if it has none.
    pub(super) fn error(&mut self, code: i16) -> String {
        // The standard asks for 80.
        let mut buffer = [0u8; LONGEST];
        // SAFETY: there is more than enough room.
        let result = unsafe { (self.0.RP1210_GetErrorMsg)(code, (&raw mut buffer).cast()) };
        let text = CStr::from_bytes_until_nul(&buffer).map_or(&[][..], CStr::to_bytes);
        if result != 0 {
            return String::new();
        }
        // Latin-1, whose characters have the same numbers in Unicode.
        let text: String = text.iter().map(|&b| char::from(b)).collect();
        text.trim().to_owned()
    }
}

impl std::fmt::Debug for Api {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_tuple("Api").field(&self.0.library.path()).finish()
    }
}
