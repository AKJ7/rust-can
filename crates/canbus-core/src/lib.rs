//! The core of [rust-can](https://docs.rs/rust-can): frames, identifiers, bit timing,
//! errors and the [`Bus`] trait, without any backend.
//!
//! Most programs use the `rust-can` crate, which re-exports all of this. Depend on
//! `rust-can-core` directly to write a backend in its own crate, or to share frame
//! types with firmware: without the default `std` feature it is `no_std` (it needs
//! `alloc`).
//!
//! # Overview
//!
//! - [`Frame`] is what goes on the wire: a [`DataFrame`], [`RemoteFrame`],
//!   [`FdFrame`], [`XlFrame`] or [`ErrorFrame`]. Constructors check their input, so
//!   invalid frames can't be built.
//! - [`Message`] is a frame plus what was observed about it: [`Timestamp`],
//!   [`Channel`] and [`Direction`].
//! - [`FrameBatch`] has many messages as columns, for programs that count, plot or store them.
//! - [`Bus`] sends and receives on one adapter channel; [`Filter`] selects what it
//!   receives. [`AsyncBus`] is its async counterpart.
//! - [`Listener`] consumes messages, for example to log them.
//! - [`decoder`] says what frames of others mean. The protocol crates have the decoders.
//! - [`lin`] has the same for LIN: [`LinFrame`](lin::LinFrame) and
//!   [`LinBus`](lin::LinBus).
//! - [`BitTiming`] and [`BitTimingFd`] describe bus timing, ported from python-can.

#![cfg_attr(docsrs, feature(doc_cfg))]
#![no_std]
#![forbid(unsafe_code)]

extern crate alloc;
#[cfg(feature = "std")]
extern crate std;

pub mod async_bus;
pub mod batch;
pub mod bit_timing;
pub mod bus;
pub mod decoder;
pub mod error;
pub mod error_frame;
pub mod filter;
pub mod frame;
pub mod id;
pub mod lin;
mod linux_error;
pub mod listener;
pub mod message;

pub use async_bus::{AsyncBus, BoxFuture, DynAsyncBus};
pub use batch::FrameBatch;
pub use bit_timing::{BitTiming, BitTimingError, BitTimingFd, BitrateSegments, Samples, Segments};
pub use bus::{Bus, BusExt, BusInfo, BusState, BusStats, Capabilities, CyclicTask, Messages};
pub use decoder::{Decoder, Decoders};
pub use error::{Error, ErrorKind, Result};
pub use error_frame::{ControllerState, ErrorClass, ErrorFrame, ProtocolViolation};
#[cfg(feature = "std")]
pub use filter::SoftwareFilters;
pub use filter::{Filter, matches_any};
pub use frame::{DataFrame, FdFrame, Frame, FrameError, Protocol, RemoteFrame, XlFrame};
pub use id::{ExtendedId, Id, IdExt, StandardId};
pub use listener::{Listener, Source};
pub use message::{Channel, Direction, Message, Timestamp, TimestampSource};
