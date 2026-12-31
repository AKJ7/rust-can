//! SAE J1939 for [rust-can](https://docs.rs/rust-can), the protocol of trucks, buses, and
//! agricultural and construction machines.
//!
//! - [`J1939`] is a node on a [`Bus`](canbus_core::Bus): it claims an address, and sends and
//!   receives messages of up to 1785 bytes. A thread answers the other nodes.
//! - [`Node`] is the protocol alone, without a bus, a clock or threads, for async programs
//!   and firmware.
//! - [`J1939Id`] and [`Pgn`] take identifiers apart, for example those in a log file.
//! - [`J1939Decoder`] reads what others send, for tools that show or record traffic.
//!
//! ```
//! # #[cfg(feature = "std")] {
//! use std::time::Duration;
//! use canbus::BusConfig;
//! use canbus_j1939::{Config, J1939, J1939Message, Name, Pgn};
//!
//! let open = |name, address| {
//!     let bus = canbus::open(BusConfig::virtual_("j1939-example"))?;
//!     let config = Config::default().with_address(address);
//!     J1939::open(bus, Name::from_raw(name), config)
//! };
//! let engine = open(1, 0x00)?;
//! let display = open(2, 0x28)?;
//!
//! let pgn = Pgn::new(0xEF00)?; // proprietary, to one node
//! engine.send(&J1939Message::new(pgn, [7; 100]).with_destination(0x28))?;
//! let msg = display.recv(Some(Duration::from_secs(1)))?.unwrap();
//! assert_eq!((msg.source, msg.pgn, msg.data.len()), (0x00, pgn, 100));
//! # }
//! # Ok::<(), canbus::Error>(())
//! ```
//!
//! Not included: the extended transport protocol for more than 1785 bytes, J1939 on CAN FD
//! (J1939-22), and what the parameters in a message mean.
//!
//! # Features
//!
//! - `std` (default): [`J1939`]. Without it, the crate is `no_std` and needs `alloc`.
//! - `decode`: [`J1939Decoder`].

#![cfg_attr(docsrs, feature(doc_cfg))]
#![no_std]
#![forbid(unsafe_code)]

extern crate alloc;
#[cfg(feature = "std")]
extern crate std;

mod config;
#[cfg(feature = "decode")]
mod decode;
mod error;
mod id;
mod message;
mod name;
mod node;
#[cfg(feature = "std")]
mod socket;
mod transport;

pub use config::Config;
#[cfg(feature = "decode")]
pub use decode::J1939Decoder;
pub use error::{AbortReason, J1939Error};
pub use id::{GLOBAL_ADDRESS, J1939Id, NULL_ADDRESS, Pgn};
pub use message::J1939Message;
pub use name::{Name, NameFields};
pub use node::{Event, Node, SendId};
#[cfg(feature = "std")]
pub use socket::{J1939, Stats};
