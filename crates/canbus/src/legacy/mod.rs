//! ELM327 adapters, and vehicle buses from before CAN: SAE J1850 VPW, K-Line and SAE J1708.
//!
//! | Interface and feature | Module | What |
//! | --- | --- | --- |
//! | `elm327` | [`elm327`] | CAN through ELM327 and OBDLink adapters |
//! | `elm327_vpw` | [`j1850`] | J1850 VPW (GM Class 2) through the same |
//! | `elm327_kline` | [`kline`] | K-Line (ISO 9141-2, ISO 14230) through the same |
//! | `kline_raw` | [`kline`] | K-Line through a plain cable: ISO 14230 and VW's KW1281 |
//! | `j1708` | [`j1708`] | J1708, of older trucks, through an RS-485 adapter |
//!
//! None of these was tried on hardware: only on simulated adapters.
//!
//! # Not CAN
//!
//! Each kind of bus has a trait with messages as they are: [`J1850Bus`](j1850::J1850Bus),
//! [`KLineLink`](kline::KLineLink) and [`J1708Bus`](j1708::J1708Bus). For programs that only
//! know CAN, [`AsCan`] presents them as a [`Bus`](crate::Bus) in the convention of
//! `CANExplorer`, and [`open`](crate::open) does so.
//!
//! The speeds of these buses are fixed, so a bitrate in a [`BusConfig`] only matters for
//! `elm327` and `j1708`.
//!
//! What the messages mean, such as KWP2000's services, is up to other crates.
//!
//! # Channels
//!
//! - a serial port: `/dev/ttyUSB0`, `COM5`, or the one of a paired Bluetooth adapter
//! - `socket://192.168.0.10:35000`: an adapter on Wi-Fi
//! - `bt://AA:BB:CC:DD:EE:FF`: an adapter with classic Bluetooth, which has to be paired. Its
//!   RFCOMM channel can follow after a `/`; it is 1 otherwise. Linux only.
//!
//! - `ble://OBDLink CX` or `ble://AA:BB:CC:DD:EE:FF`: an adapter with Bluetooth Low Energy,
//!   by its name or address. macOS doesn't tell addresses, but has an identifier of its own
//!   for each device, which detecting shows. This needs the feature `ble`.
//!
//! An adapter that is reached in another way can be used as a [`Transport`].
//!
//! # Bluetooth Low Energy
//!
//! The adapter doesn't have to be paired, but nothing else may be connected to it, such as an
//! app on a phone. It is found within 20 s if it is on. The services that most adapters have
//! are known. For others, the first is taken that can be written and notifies. If that is the
//! wrong one, the channel can name the characteristics, by short or full UUIDs:
//! `ble://OBDII?notify=FFF1&write=FFF2`.
//!
//! Detecting listens for 5 s, and reports those that have such a service or a name like that
//! of an adapter. All are reported for `elm327`, but the other backends open them too.
//!
//! On Linux, this uses `BlueZ`, and building it needs the development files of libdbus, or a
//! C compiler with the feature `ble_vendored`. `BlueZ` may insist on classic Bluetooth for
//! adapters that have both. That is then used, as with `bt://`.
//!
//! On macOS, the system asks for the permission to use Bluetooth, for a program in a terminal on
//! behalf of the terminal. It ends an app whose `Info.plist` doesn't say why it needs that, in
//! `NSBluetoothAlwaysUsageDescription`.

// Not every bus needs all that they share.
#![cfg_attr(
    not(all(
        feature = "elm327",
        feature = "elm327_kline",
        feature = "elm327_vpw",
        feature = "j1708",
        feature = "kline_raw"
    )),
    allow(dead_code, unused_imports)
)]

mod as_can;
#[cfg(any(feature = "elm327", feature = "elm327_kline", feature = "elm327_vpw"))]
mod at;
#[cfg(all(
    feature = "ble",
    any(target_os = "linux", target_os = "macos", windows)
))]
mod ble;
#[cfg(feature = "elm327")]
pub mod elm327;
#[cfg(any(feature = "elm327_kline", feature = "elm327_vpw"))]
mod header_bus;
#[cfg(feature = "j1708")]
pub mod j1708;
#[cfg(feature = "elm327_vpw")]
pub mod j1850;
#[cfg(any(feature = "elm327_kline", feature = "kline_raw"))]
pub mod kline;
mod transport;
mod worker;

pub use as_can::AsCan;
pub use transport::Transport;

use std::time::Duration;

use crate::{BusConfig, Error, ErrorKind, Options, Result, Value};

/// What an open bus that isn't CAN is.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct LinkInfo {
    /// The backend, such as `kline_raw`.
    pub interface: &'static str,
    /// What it was opened on.
    pub channel: String,
    /// The adapter, if it says what it is.
    pub device: Option<String>,
    /// The speed of the bus, in bit/s.
    pub baud_rate: u32,
}

/// An error for a bus that was asked for CAN FD or for something else that it can't do.
fn check_plain(interface: &str, config: &BusConfig) -> Result<()> {
    if config.is_fd() || config.timing.is_some() {
        return Err(Error::new(
            ErrorKind::Unsupported,
            format!("{interface}: there is no CAN FD and no bit timing here"),
        ));
    }
    Ok(())
}

/// An option that is a number of seconds.
fn seconds(options: &mut Options<'_>, name: &'static str) -> Result<Option<Duration>> {
    let Some(value) = options.get(name) else {
        return Ok(None);
    };
    let duration = match value {
        Value::Float(seconds) => Duration::try_from_secs_f64(*seconds).ok(),
        _ => value
            .as_int()
            .and_then(|n| u64::try_from(n).ok())
            .map(Duration::from_secs),
    };
    let invalid = || {
        Error::new(
            ErrorKind::InvalidInput,
            format!("`{name}` has to be a number of seconds"),
        )
    };
    duration.ok_or_else(invalid).map(Some)
}

/// An error of a connection that no longer works.
fn lost(interface: &str, e: std::io::Error) -> Error {
    let message = format!("{interface}: lost the connection to the adapter: {e}");
    Error::new(ErrorKind::Closed, message).with_source(e)
}
