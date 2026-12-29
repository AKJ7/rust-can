//! A simulated VCI for classic CAN, `vcinpl.dll`. Most of it is in [`vci`], which `sim-ixxat2`
//! also has.
#![allow(unsafe_code)]
// Called from C, which has no use for Rust's safety documentation.
#![allow(clippy::missing_safety_doc)]

#[path = "../../sim-ixxat/src/vci.rs"]
pub mod vci;

const FD: bool = false;

/// Sets the sizes of a channel's queues.
#[unsafe(no_mangle)]
pub extern "system" fn canChannelInitialize(
    channel: usize,
    rx_size: u16,
    rx_threshold: u16,
    tx_size: u16,
    tx_threshold: u16,
) -> u32 {
    vci::initialize_channel(channel, rx_size, rx_threshold, tx_size, tx_threshold)
}

/// Sets the mode and the bitrate of a controller.
#[unsafe(no_mangle)]
pub extern "system" fn canControlInitialize(control: usize, mode: u8, btr0: u8, btr1: u8) -> u32 {
    let bitrate = u16::from_be_bytes([btr0, btr1]);
    vci::initialize_control(control, mode, &[("btr", bitrate.into())])
}
