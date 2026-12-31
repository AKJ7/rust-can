//! DoIP (ISO 13400-2) for [rust-can](https://docs.rs/rust-can): diagnosing vehicles over
//! Ethernet. It carries the UDS messages of [rust-can-uds](https://docs.rs/rust-can-uds).
//!
//! - [`discover`] finds the vehicles on the network, and [`Discovery`] has options for it.
//! - [`Connection`] is a tester's connection to a gateway. Each [`Target`] of it is a
//!   [`Transport`](canbus_uds::Transport) for a [`Client`](canbus_uds::Client).
//! - [`Gateway`] is the other end, with simulated control units or real ones on a CAN bus.
//! - [`Message`] and [`Assembler`] are the protocol alone, without a network.
//!
//! ```no_run
//! use canbus_doip::{Config, Connection, discover};
//! use canbus_uds::Client;
//!
//! for vehicle in discover()? {
//!     println!("{} at {}", vehicle.announcement.vin(), vehicle.host);
//!     let config = Config::default().with_version(vehicle.version);
//!     let connection = Connection::open(vehicle.host, config)?;
//!     let gateway = Client::new(connection.target(connection.entity())?);
//!     println!("{:02X?}", gateway.read_data(0xF190)?);
//! }
//! # Ok::<(), canbus_core::Error>(())
//! ```
//!
//! # Versions
//!
//! All versions have the same messages, and are read alike. [`Config::version`] says which one
//! is sent, and [`Vehicle::version`] which one a vehicle speaks. If a gateway refuses the
//! version, opening fails with [`NackCode::INCORRECT_PATTERN`].
//!
//! # Features
//!
//! - `tls`: encrypted connections, with [rustls](https://docs.rs/rustls). It needs a C compiler.

#![cfg_attr(docsrs, feature(doc_cfg))]
#![forbid(unsafe_code)]

mod codes;
mod connection;
mod discover;
mod error;
mod gateway;
mod link;
mod message;

pub use codes::{
    ActivationCode, ActivationType, DiagnosticNackCode, NackCode, NodeType, PowerMode, Version,
};
pub use connection::{Config, Connection, Target};
pub use discover::{Discovery, Vehicle, discover, entity_status, listen, power_mode};
pub use error::{DoipError, Result};
pub use gateway::{Gateway, RunningGateway};
pub use message::{Announcement, Assembler, EntityStatus, Identification, Message};
#[cfg(feature = "tls")]
pub use rustls;

/// Where gateways listen, by TCP and UDP.
pub const PORT: u16 = 13400;
/// Where they listen for TLS.
pub const TLS_PORT: u16 = 3496;
