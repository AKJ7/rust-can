//! ISO-TP (ISO 15765-2) for [rust-can](https://docs.rs/rust-can): messages longer than a
//! CAN frame, as UDS and OBD-II use them.
//!
//! - [`IsoTp`] sends and receives messages on a [`Bus`](canbus_core::Bus), blocking.
//! - [`Link`] is the protocol alone, without a bus, a clock or threads, for async programs
//!   and firmware.
//! - [`Address`] says which frames belong to a connection, and [`Config`] has the
//!   protocol's parameters.
//! - [`IsoTpDecoder`] reads what others send, for tools that show or record traffic.
//!
//! ```
//! # #[cfg(feature = "std")] {
//! use std::time::Duration;
//! use canbus::{BusConfig, id};
//! use canbus_isotp::{Address, Config, IsoTp};
//!
//! let (request, response) = (id::standard(0x7E0)?, id::standard(0x7E8)?);
//! let open = || canbus::open(BusConfig::virtual_("isotp-example"));
//! let mut tester = IsoTp::new(open()?, Address::normal(request, response), Config::default())?;
//! let mut ecu = IsoTp::new(open()?, Address::normal(response, request), Config::default())?;
//!
//! let ecu = std::thread::spawn(move || {
//!     let request = ecu.recv(None)?.unwrap();
//!     assert_eq!(request, [0x22, 0xF1, 0x90]);
//!     ecu.send(b"\x62\xF1\x90WVWZZZ1JZXW000001")
//! });
//! tester.send(&[0x22, 0xF1, 0x90])?;
//! let answer = tester.recv(Some(Duration::from_secs(1)))?.unwrap();
//! assert_eq!(&answer[3..], b"WVWZZZ1JZXW000001");
//! ecu.join().unwrap()?;
//! # }
//! # Ok::<(), canbus::Error>(())
//! ```
//!
//! # Features
//!
//! - `std` (default): [`IsoTp`]. Without it, the crate is `no_std` and needs `alloc`.
//! - `decode`: [`IsoTpDecoder`].

#![cfg_attr(docsrs, feature(doc_cfg))]
#![no_std]
#![forbid(unsafe_code)]

extern crate alloc;
#[cfg(feature = "std")]
extern crate std;

mod address;
mod config;
#[cfg(feature = "decode")]
mod decode;
mod error;
mod link;
mod pdu;
#[cfg(feature = "std")]
mod socket;

pub use address::Address;
pub use config::{Config, Format};
#[cfg(feature = "decode")]
pub use decode::IsoTpDecoder;
pub use error::IsoTpError;
pub use link::{Event, Link};
#[cfg(feature = "std")]
pub use socket::IsoTp;
