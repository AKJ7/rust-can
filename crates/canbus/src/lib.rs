//! Controller Area Network for Rust: one API over every CAN adapter, in the spirit
//! of [python-can](https://python-can.readthedocs.io).
//!
//! This crate is at an early stage: it has the frame types, bit timing, the [`Bus`]
//! trait and opening buses by name ([`open`], [`open_default`]). The backends so far are
//! the virtual bus, Linux's `SocketCAN` and socketcand. Other crates can add theirs with
//! [`register`].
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
//! # Features
//!
//! - `virtual` (default): the `virtual_bus` module, a bus inside this process.
//! - `socketcan` (default): the `socketcan` module. Does nothing except on Linux.
//! - `socketcand`: the `socketcand` module, a client for socketcand servers.
//! - `tokio`: `open_async` and `Threaded`, which make every backend an [`AsyncBus`].
//! - `futures`: `AsyncBusExt`, with `Stream` and `Sink` adapters.
//! - `ffi`: the `ffi` module and `vendor_library!`, for writing backends that load a
//!   vendor's library.
//! - `conformance`: the `canbus::conformance` module, the test suite that every
//!   backend runs.

pub use canbus_core::*;

pub mod config;
#[cfg(any(
    feature = "socketcand",
    all(feature = "socketcan", target_os = "linux")
))]
mod error_class;
#[cfg(all(feature = "ffi", any(unix, windows)))]
pub mod ffi;
#[cfg(any(
    all(feature = "ffi", unix),
    all(feature = "socketcan", target_os = "linux")
))]
mod poll;
mod registry;
#[cfg(all(feature = "socketcan", target_os = "linux"))]
pub mod socketcan;
#[cfg(feature = "socketcand")]
pub mod socketcand;
#[cfg(feature = "futures")]
mod stream;
#[cfg(feature = "tokio")]
mod threaded;
#[cfg(feature = "virtual")]
pub mod virtual_bus;

pub use config::{BusConfig, ConfigLoader, FdConfig, Options, Timing, Value};
pub use registry::{interfaces, open, open_context, open_default, register};
#[cfg(feature = "futures")]
pub use stream::{AsyncBusExt, BoxSink};
#[cfg(feature = "tokio")]
pub use threaded::{Threaded, open_async};

#[cfg(feature = "conformance")]
pub mod conformance;
