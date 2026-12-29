//! Records what a program and PEAK's PCAN-Basic library say to each other. [`replay`]
//! repeats it on `sim-pcan`.
//!
//! To record two adapters on one cable:
//!
//! ```sh
//! cargo build -p trace-pcan
//! export TRACE_PCAN_LIBRARY=libpcanbasic.so   # the real one
//! export TRACE_FILE=$PWD/tests/trace-pcan/traces/NAME.jsonl
//! export RUST_CAN_PCAN_LIBRARY=$PWD/target/debug/libtrace_pcan.so
//! CANBUS_TEST_RIG="pcan:PCAN_USBBUS1@500k pcan:PCAN_USBBUS2@500k" \
//!     cargo test -p rust-can --features pcan --test rig every_adapter
//! ```
//!
//! `cargo test -p trace-pcan` repeats every file in `traces`, and the one that `TRACE_REPLAY`
//! names. A file has all that was sent, and nothing about the adapters except their channels.
#![allow(unsafe_code)]

use std::ffi::{c_char, c_void};

use trace_core::{Call, Rules};

const GET_VALUE: &str = "CAN_GetValue";
const READ: &str = "CAN_Read";
const READ_FD: &str = "CAN_ReadFD";

const RULES: Rules = Rules {
    ok: 0,
    // PCAN_ERROR_QRCVEMPTY
    not_yet: 0x20,
    skip,
    compare,
};

/// What depends on the computer and the adapters, and not on the library.
fn skip(call: &Call) -> bool {
    match call.name.as_str() {
        // A channel has another state on a bus where others are.
        "CAN_GetStatus" => true,
        GET_VALUE | "CAN_SetValue" => {
            // The device ID, the event, the version, the condition and the adapter's name.
            matches!(call.arguments[1].number(), 0x01 | 0x03 | 0x05 | 0x0D | 0x0E)
        }
        _ => false,
    }
}

/// Of a message, what it says. Of a time, nothing.
fn compare(call: &Call, argument: usize, bytes: &[u8]) -> Vec<u8> {
    // The bytes after a message's data are left as they were. So is what fills up the struct.
    const DATA: usize = 6;
    match (call.name.as_str(), argument) {
        (READ | READ_FD, 1) => {
            let len = usize::from(bytes[DATA - 1]);
            let len = match len {
                9..=12 if call.name == READ_FD => 8 + (len - 8) * 4,
                13..=15 if call.name == READ_FD => (len - 11) * 16,
                _ => len,
            };
            // A remote frame has a length but no data.
            let len = if bytes[4] & 1 == 0 { len } else { 0 };
            bytes[..(DATA + len).min(bytes.len())].to_vec()
        }
        (GET_VALUE, _) => bytes.to_vec(),
        _ => Vec::new(),
    }
}

/// `TPCANMsg`
const MESSAGE: usize = 16;
/// `TPCANMsgFD`
const MESSAGE_FD: usize = 72;
/// What the documentation asks for, for texts
const TEXT: usize = 256;

trace_core::interposer! {
    /// The environment variable with the path of PEAK's library.
    library: "TRACE_PCAN_LIBRARY",
    rules: RULES,
    fn CAN_Initialize(
        channel: u16 = number,
        btr0btr1: u16 = number,
        hw_type: u8 = number,
        io_port: u32 = number,
        interrupt: u16 = number,
    ) -> u32;
    fn CAN_InitializeFD(channel: u16 = number, bitrate: *const c_char = text) -> u32;
    fn CAN_Uninitialize(channel: u16 = number) -> u32;
    fn CAN_GetStatus(channel: u16 = number) -> u32;
    fn CAN_Read(
        channel: u16 = number,
        message: *mut c_void = output(MESSAGE),
        time: *mut c_void = output(8),
    ) -> u32;
    fn CAN_ReadFD(
        channel: u16 = number,
        message: *mut c_void = output(MESSAGE_FD),
        time: *mut u64 = output(8),
    ) -> u32;
    fn CAN_Write(channel: u16 = number, message: *const c_void = input(MESSAGE)) -> u32;
    fn CAN_WriteFD(channel: u16 = number, message: *const c_void = input(MESSAGE_FD)) -> u32;
    fn CAN_GetValue(
        channel: u16 = number,
        parameter: u8 = number,
        buffer: *mut c_void = output(size as usize),
        size: u32 = number,
    ) -> u32;
    fn CAN_SetValue(
        channel: u16 = number,
        parameter: u8 = number,
        buffer: *const c_void = input(size as usize),
        size: u32 = number,
    ) -> u32;
    fn CAN_GetErrorText(
        error: u32 = number,
        language: u16 = number,
        buffer: *mut c_char = output(TEXT),
    ) -> u32;
}
