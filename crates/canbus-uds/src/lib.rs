//! UDS (ISO 14229) for [rust-can](https://docs.rs/rust-can): diagnosing and flashing control
//! units.
//!
//! - [`Client`] asks a control unit, blocking, with a method for each service.
//! - [`Endpoint`] has connections to several control units on one bus, and asks all at once.
//! - [`Flash`] programs a control unit with an [`Image`] from an Intel HEX or S-record file.
//! - [`Server`] is a simulated control unit, for tests.
//! - [`Request`] and [`Response`] are the messages, and [`Exchange`] is the protocol alone,
//!   without a transport, a clock or threads, for async programs and firmware.
//!
//! [`Client`] has an example.
//!
//! # What only the manufacturer knows
//!
//! Which identifiers and routines there are, how a key follows from a seed, and what the data
//! means. This crate has none of it, but takes functions where it is needed.
//!
//! The standard isn't free. The layouts here are those of `udsoncan`, Scapy and other free
//! sources. Where they say nothing, data is passed on as it is.
//!
//! # Features
//!
//! - `std` (default): all but the messages, [`Exchange`], [`Image`] and [`Server`]. Without it,
//!   the crate is `no_std` and needs `alloc`.

#![cfg_attr(docsrs, feature(doc_cfg))]
#![no_std]
#![forbid(unsafe_code)]

extern crate alloc;
#[cfg(feature = "std")]
extern crate std;

mod auth;
#[cfg(feature = "std")]
mod client;
mod codec;
mod dtc;
#[cfg(feature = "std")]
mod endpoint;
mod error;
mod event;
mod exchange;
mod file;
#[cfg(feature = "std")]
mod flash;
mod image;
mod memory;
mod message;
mod secured;
mod server;
mod service;
#[cfg(feature = "std")]
mod transport;

pub use auth::{Algorithm, AuthenticationRequest, AuthenticationResponse, Proof};
#[cfg(feature = "std")]
pub use client::Client;
pub use dtc::{Dtc, DtcCode, DtcQuery, DtcReport, Snapshot, StatusMask, extended_data, snapshots};
#[cfg(feature = "std")]
pub use endpoint::{Answer, Connection, Endpoint, FUNCTIONAL, FUNCTIONAL_EXTENDED};
pub use error::{Result, UdsError};
pub use event::{Comparison, Event, EventRequest, EventResponse, WINDOW_INFINITE};
pub use exchange::{Exchange, Step, Timing};
pub use file::{FileRequest, FileResponse, FileUpload};
#[cfg(feature = "std")]
pub use flash::{Flash, FlashProgress, FlashStep};
pub use image::{Image, Segment};
pub use memory::MemoryArea;
pub use message::{
    DataPart, DataRecords, Definition, LinkControl, Request, Response, Scaling, SessionTiming,
    scaling,
};
#[cfg(feature = "std")]
pub use secured::Secured;
pub use secured::{Protect, Protection, SecuredMessage};
#[cfg(feature = "std")]
pub use server::RunningServer;
pub use server::{DataItem, Server};
pub use service::{
    CommunicationControl, CommunicationType, IoControl, Nrc, PeriodicRate, Reset, RoutineControl,
    Service, Session,
};
#[cfg(feature = "std")]
pub use transport::Transport;
