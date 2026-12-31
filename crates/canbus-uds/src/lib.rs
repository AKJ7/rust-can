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
//! - `obd`: OBD-II (SAE J1979), which every car answers, in the module `obd`.
//! - `lin`: the transport protocol of LIN, and the configuration of its nodes.
//! - `kwp`, `tp20`, `kw1281`, `gmlan`: the modules of the same names, for control units from
//!   before UDS.
//! - `decode`: `UdsDecoder`, and a decoder in each of these modules, for traffic between
//!   others.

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
#[cfg(feature = "decode")]
mod decode;
mod dtc;
#[cfg(feature = "std")]
mod endpoint;
mod error;
mod event;
mod exchange;
mod file;
#[cfg(feature = "std")]
mod flash;
#[cfg(feature = "gmlan")]
pub mod gmlan;
mod image;
#[cfg(feature = "kw1281")]
pub mod kw1281;
#[cfg(feature = "kwp")]
pub mod kwp;
#[cfg(feature = "lin")]
pub mod lin;
#[cfg(any(feature = "kw1281", feature = "kwp"))]
mod measured;
mod memory;
mod message;
mod numbers;
#[cfg(feature = "obd")]
pub mod obd;
#[cfg(any(feature = "gmlan", feature = "kwp", feature = "obd"))]
mod sae;
mod secured;
mod server;
mod service;
#[cfg(feature = "std")]
mod tester;
#[cfg(feature = "tp20")]
pub mod tp20;
#[cfg(feature = "std")]
mod transport;

pub use auth::{Algorithm, AuthenticationRequest, AuthenticationResponse, Proof};
#[cfg(feature = "std")]
pub use client::Client;
#[cfg(feature = "decode")]
pub use decode::UdsDecoder;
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
