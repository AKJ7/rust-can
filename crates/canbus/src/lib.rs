//! Controller Area Network for Rust: one API over every CAN adapter, in the spirit
//! of [python-can](https://python-can.readthedocs.io).
//!
//! This crate is at an early stage: it has the frame types, bit timing, the [`Bus`]
//! trait and opening buses by name ([`open`], [`open_default`]), but the virtual bus is
//! the only backend yet. Other crates can add theirs with [`register`].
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
//! - `tokio`: `open_async` and `Threaded`, which make every backend an [`AsyncBus`].
//! - `futures`: `AsyncBusExt`, with `Stream` and `Sink` adapters.
//! - `conformance`: the `canbus::conformance` module, the test suite that every
//!   backend runs.

pub use canbus_core::*;

pub mod config;
mod registry;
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
