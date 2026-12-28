//! A simulated VCI for CAN FD, `vcinpl2.dll`. Most of it is in [`vci`], which `sim-ixxat` also
//! has.
#![allow(unsafe_code)]
// Called from C, which has no use for Rust's safety documentation.
#![allow(clippy::missing_safety_doc)]

#[path = "../../sim-ixxat/src/vci.rs"]
pub mod vci;

const FD: bool = true;

/// Sets the sizes of a channel's queues, and what its filter lets through: 2 is everything.
#[unsafe(no_mangle)]
pub extern "system" fn canChannelInitialize(
    channel: usize,
    rx_size: u16,
    rx_threshold: u16,
    tx_size: u16,
    tx_threshold: u16,
    filter_size: u32,
    filter_mode: u8,
) -> u32 {
    if (filter_size, filter_mode) != (0, 2) {
        return vci::INVALID;
    }
    vci::initialize_channel(channel, rx_size, rx_threshold, tx_size, tx_threshold)
}

/// The fields of a bit timing.
unsafe fn timing(at: *const u8) -> [i64; 6] {
    // SAFETY: the caller passes 16 bytes.
    let bytes = unsafe { at.cast::<[u8; 16]>().read() };
    let short = |at: usize| u16::from_ne_bytes([bytes[at], bytes[at + 1]]).into();
    let long = |at: usize| u32::from_ne_bytes(bytes[at..at + 4].try_into().unwrap()).into();
    [long(0), long(4), short(8), short(10), short(12), short(14)]
}

/// Sets the modes, the filters and the bitrates of a controller.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn canControlInitialize(
    control: usize,
    mode: u8,
    extended_mode: u8,
    standard_filter: u8,
    extended_filter: u8,
    standard_ids: u32,
    extended_ids: u32,
    nominal: *const u8,
    data: *const u8,
) -> u32 {
    let filters = (standard_filter, extended_filter, standard_ids, extended_ids);
    // SAFETY: the caller passes both timings.
    let [nominal, data] = unsafe { [timing(nominal), timing(data)] };
    if filters != (2, 2, 0, 0) || nominal[0] != 0 || data[0] != 0 {
        return vci::INVALID;
    }
    let settings = [
        ("extended_mode", extended_mode.into()),
        ("bitrate", nominal[1]),
        ("tseg1", nominal[2]),
        ("tseg2", nominal[3]),
        ("sjw", nominal[4]),
        ("ssp", nominal[5]),
        ("data_bitrate", data[1]),
        ("data_tseg1", data[2]),
        ("data_tseg2", data[3]),
        ("data_sjw", data[4]),
        ("data_ssp", data[5]),
    ];
    vci::initialize_control(control, mode, &settings)
}
