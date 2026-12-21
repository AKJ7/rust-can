//! Controller Area Network for Rust: one API over every CAN adapter, in the spirit
//! of [python-can](https://python-can.readthedocs.io).
//!
//! This crate is at an early stage: it has the frame types, bit timing and the
//! [`Bus`] trait that backends implement, but no backends yet. See the roadmap in
//! the repository's `docs/roadmap/`.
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
//! - `conformance`: the `canbus::conformance` module, the test suite that every
//!   backend runs.

pub use canbus_core::*;

#[cfg(feature = "conformance")]
pub mod conformance;
