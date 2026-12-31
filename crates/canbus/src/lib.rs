//! Controller Area Network for Rust: one API over every CAN adapter, in the spirit
//! of [python-can](https://python-can.readthedocs.io).
//!
//! It has the frame types, bit timing, the [`Bus`] trait and opening buses by name
//! ([`open`], [`open_default`]). The backends are the virtual bus, Linux's `SocketCAN`,
//! socketcand, the adapters of PEAK, Kvaser, Vector and a dozen other vendors, adapters that
//! look like a serial port, USB adapters with an open protocol, ELM327 adapters and buses
//! from before CAN, and buses over the network. Most have only been tested against simulated
//! adapters so far; the README has the status of each. Other crates can add theirs with
//! [`register`], and [`detect`](detect::detect) finds out which channels there are.
//!
//! ```
//! use canbus::{DataFrame, FdFrame, Frame, id};
//!
//! let frame: Frame = DataFrame::new(id::standard(0x123)?, &[0xDE, 0xAD])?.into();
//! assert_eq!(frame.dlc(), Some(2));
//!
//! let fd = FdFrame::new(id::extended(0x1234_5678)?, &[0; 21])?.with_brs(true);
//! assert_eq!(fd.len(), 24); // padded to the next valid CAN FD length
//! # Ok::<(), canbus::FrameError>(())
//! ```
//!
//! # Beyond single messages
//!
//! - [`Notifier`] receives from buses and passes every message to several [`Listener`]s.
//! - [`Periodic`] sends frames at a fixed period.
//! - The crate `rust-can-io` reads and writes log files. Its writers are listeners.
//! - The crate `rust-can-isotp` has ISO-TP, for messages longer than a frame.
//! - The crate `rust-can-j1939` has SAE J1939, the protocol of trucks.
//! - The crate `rust-can-canopen` has CANopen, the protocol of machines and drives.
//! - The crate `rust-can-uds` has UDS, to diagnose and flash control units.
//! - The crate `rust-can-db` has signal databases, such as DBC and ARXML files.
//!
//! # Features
//!
//! - `virtual` (default): the `virtual_bus` module, a bus inside this process.
//! - `socketcan` (default): the `socketcan` module. Does nothing except on Linux.
//! - `socketcand`: the `socketcand` module, a client for socketcand servers.
//! - `pcan`, `kvaser`, `kvaser_mac`, `vector`, `tosun`, `zlg`, `toomoss`, `ixxat`, `etas`,
//!   `nixnet`, `nican`, `neovi`, `systec`, `iscan`, `neousys`, `usb2can`: the modules
//!   of the same names, for those vendors' adapters. Their libraries are loaded when a bus
//!   opens, not needed to build.
//! - `j2534`, `rp1210`: the `passthru` module, for vehicle diagnostic adapters with one of
//!   those standard drivers.
//! - `plin`, `kvaser_lin`, `vector_lin`, `tosun_lin`: LIN adapters, for the `lin` module.
//!   `lin` alone has the module without them, for adapters of Linux's `sllin` driver.
//! - `slcan`, `serial`, `robotell`, `seeedstudio`, `usbcan_analyzer`, `gvret`: the
//!   `serial` module, for adapters that look like a serial port.
//! - `elm327`, `elm327_vpw`, `elm327_kline`, `kline_raw`, `j1708`: the `legacy` module, for
//!   ELM327 adapters and for vehicle buses from before CAN: J1850 VPW, K-Line and J1708.
//!   `ble` adds Bluetooth Low Energy to the ELM327 ones. On Linux, building it needs the
//!   development files of libdbus, or a C compiler with `ble_vendored`.
//! - `gs_usb`, `cantact`, `canalystii`, `panda`: the `usb` module, for USB adapters with an
//!   open protocol. (`usb` alone does nothing.)
//! - `udp_multicast`, `canexplorer_remote`, `panda_udp`: the modules `udp_multicast`,
//!   `remote` and `panda_udp`, for buses over the network. `tls` adds `wss://` to `remote`.
//! - `tokio`: `open_async` and `Threaded`, which make every backend an [`AsyncBus`].
//! - `futures`: `AsyncBusExt`, with `Stream` and `Sink` adapters.
//! - `ffi`: the `ffi` module and `vendor_library!`, for writing backends that load a
//!   vendor's library.
//! - `conformance`: the `canbus::conformance` module, the test suite that every
//!   backend runs.

#![cfg_attr(docsrs, feature(doc_cfg))]

pub use canbus_core::*;

#[allow(dead_code)] // only for some backends
mod clock;
pub mod config;
pub mod detect;
#[cfg(all(feature = "etas", any(unix, windows)))]
pub mod etas;
#[cfg(all(feature = "ffi", any(unix, windows)))]
pub mod ffi;
#[cfg(all(feature = "iscan", any(unix, windows)))]
pub mod iscan;
#[cfg(all(feature = "ixxat", any(unix, windows)))]
pub mod ixxat;
#[cfg(all(feature = "kvaser", any(unix, windows)))]
pub mod kvaser;
#[cfg(all(feature = "kvaser_mac", any(unix, windows)))]
pub mod kvaser_mac;
#[cfg(all(
    any(
        feature = "elm327",
        feature = "elm327_kline",
        feature = "elm327_vpw",
        feature = "j1708",
        feature = "kline_raw"
    ),
    any(unix, windows)
))]
pub mod legacy;
#[cfg(all(any(feature = "tosun", feature = "tosun_lin"), any(unix, windows)))]
mod libtscan;
#[cfg(all(feature = "lin", any(unix, windows)))]
pub mod lin;
#[cfg(all(feature = "neousys", any(unix, windows)))]
pub mod neousys;
#[cfg(all(feature = "neovi", any(unix, windows)))]
pub mod neovi;
#[cfg(all(feature = "nican", any(unix, windows)))]
pub mod nican;
#[cfg(all(feature = "nixnet", any(unix, windows)))]
pub mod nixnet;
mod notifier;
#[cfg(feature = "panda_udp")]
pub mod panda_udp;
#[cfg(all(any(feature = "j2534", feature = "rp1210"), any(unix, windows)))]
pub mod passthru;
#[cfg(all(feature = "pcan", any(unix, windows)))]
pub mod pcan;
mod periodic;
#[cfg(any(
    all(feature = "ffi", unix),
    all(feature = "socketcan", target_os = "linux")
))]
mod poll;
mod registry;
#[cfg(feature = "canexplorer_remote")]
pub mod remote;
#[cfg(all(
    any(
        feature = "elm327",
        feature = "elm327_kline",
        feature = "elm327_vpw",
        feature = "gvret",
        feature = "j1708",
        feature = "kline_raw",
        feature = "robotell",
        feature = "seeedstudio",
        feature = "serial",
        feature = "slcan",
        feature = "usbcan_analyzer"
    ),
    any(unix, windows)
))]
pub mod serial;
#[cfg(all(feature = "socketcan", target_os = "linux"))]
pub mod socketcan;
#[cfg(feature = "socketcand")]
pub mod socketcand;
#[cfg(feature = "futures")]
mod stream;
#[cfg(all(feature = "systec", any(unix, windows)))]
pub mod systec;
#[cfg(feature = "tokio")]
mod threaded;
#[cfg(all(feature = "toomoss", any(unix, windows)))]
pub mod toomoss;
#[cfg(all(feature = "tosun", any(unix, windows)))]
pub mod tosun;
#[cfg(any(feature = "udp_multicast", feature = "panda_udp"))]
mod udp;
#[cfg(feature = "udp_multicast")]
pub mod udp_multicast;
#[cfg(all(
    feature = "usb",
    any(target_os = "linux", target_os = "macos", windows)
))]
pub mod usb;
#[cfg(all(feature = "usb2can", any(unix, windows)))]
pub mod usb2can;
#[cfg(all(feature = "vector", any(unix, windows)))]
pub mod vector;
#[allow(dead_code)] // no backend needs all of it
#[cfg(all(any(feature = "ffi", feature = "lin"), any(unix, windows)))]
mod vendor;
#[cfg(feature = "virtual")]
pub mod virtual_bus;
#[allow(dead_code)] // no backend needs all of it
mod wire;
#[cfg(all(feature = "zlg", any(unix, windows)))]
pub mod zlg;

pub use config::{BusConfig, ConfigLoader, FdConfig, Options, Timing, Value};
#[cfg(feature = "tokio")]
pub use notifier::{AsyncNotifier, RunningAsyncNotifier};
pub use notifier::{BufferedReader, Notifier, Redirect, RunningNotifier};
pub use periodic::{Periodic, PeriodicStats, PeriodicTask};
pub use registry::{interfaces, open, open_context, open_default, register};
#[cfg(feature = "futures")]
pub use stream::{AsyncBusExt, BoxSink};
#[cfg(feature = "tokio")]
pub use threaded::{Threaded, open_async};

#[cfg(feature = "conformance")]
pub mod conformance;
