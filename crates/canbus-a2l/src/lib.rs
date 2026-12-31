//! A2L files (ASAM MCD-2 MC) for [rust-can](https://docs.rs/rust-can): what is where in the
//! memory of a control unit, and what it means. And CDFX files, with values for it.
//!
//! - [`A2l`] is what a file says. It finds [`Measurement`]s and [`Characteristic`]s by name.
//! - [`Conversion`] computes what a stored value means, and back.
//! - [`A2l::read_from`] and [`A2l::write_to`] do it all for a [`Memory`]: a control unit by XCP or
//!   CCP, with the feature `xcp`, or an [`Image`].
//! - [`Cdfx`] has the values of characteristics.
//!
//! ```no_run
//! use canbus_a2l::{A2l, Image, Values};
//!
//! let a2l = A2l::open("engine.a2l")?;
//! for problem in a2l.problems() {
//!     eprintln!("{problem}");
//! }
//! let mut memory = Image::new([(0x8000_0000, std::fs::read("engine.bin")?)]);
//! let map = a2l.read_from(&mut memory, "FuelMap")?;
//! println!("{:?} at {:?}", map.values, map.axes);
//! a2l.write_to(&mut memory, "IdleTarget", &Values::new([850.0]))?;
//! # Ok::<(), canbus_a2l::A2lError>(())
//! ```
//!
//! # What isn't read
//!
//! These are in [`A2l::problems`], and the rest of the file can be used: characteristics with
//! more than two axes, layouts with pointers, offsets or values between the points of an axis,
//! axes that are rescaled or stored as differences, and the structures of version 1.7
//! (`INSTANCE`). Groups, functions and variants are left out silently.
//!
//! The standard isn't free. What the parts of a file mean is taken from two open implementations,
//! pya2l and `CANExplorer`, and tested against them.

#![cfg_attr(docsrs, feature(doc_cfg))]
#![forbid(unsafe_code)]

mod access;
mod cdfx;
mod conversion;
mod error;
mod formula;
mod interface;
mod layout;
mod model;
mod tree;
mod value;
#[cfg(feature = "xcp")]
mod xcp;

pub use access::{Image, Memory, MemoryResult, Values};
pub use cdfx::{Cdfx, Entry};
pub use conversion::{Conversion, ConversionKind};
pub use error::{A2lError, Problem, Result};
pub use formula::Formula;
pub use interface::{CcpSettings, Event, XcpOnCan, XcpOnIp, XcpSettings};
pub use model::{A2l, Axis, AxisKind, Characteristic, Kind, Measurement};
pub use value::{DataType, Value};
