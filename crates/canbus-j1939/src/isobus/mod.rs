//! ISOBUS (ISO 11783), the network of tractors and implements: an implement on a virtual
//! terminal, and on a task controller.
//!
//! - [`VtClient`] shows an object pool on the display in the tractor, changes what it shows, and
//!   hears of keys and inputs.
//! - [`TcClient`] tells the task controller what the implement consists of, with a [`Ddop`], and
//!   exchanges process data with it.
//! - [`Implement`] runs both on a [`J1939`](crate::J1939) node, with a thread. An implement is a
//!   working set with one member.
//!
//! The clients are the protocol alone, like [`Node`](crate::Node): their user passes in messages
//! and the time, and sends what they return.
//!
//! ```no_run
//! # #[cfg(feature = "std")] {
//! use std::time::Duration;
//! use canbus_j1939::isobus::{Implement, ImplementEvent, VtClient, VtEvent};
//! use canbus_j1939::{Config, J1939, Name};
//!
//! # let (bus, name): (Box<dyn canbus_core::Bus>, Name) = todo!();
//! let node = J1939::open(bus, name, Config::default().with_address(0x80))?;
//! let pool = std::fs::read("seeder.iop").unwrap(); // from a program to design them
//! let implement = Implement::start(node, Some(VtClient::new(pool)), None)?;
//! while let Some(event) = implement.recv(Some(Duration::from_secs(10)))? {
//!     match event {
//!         ImplementEvent::Vt(VtEvent::Connected { version }) => {
//!             println!("shown on a terminal with version {version}");
//!             implement.with_vt(|vt| vt.change_numeric_value(21000, 42));
//!         }
//!         ImplementEvent::Vt(VtEvent::SoftKey(key)) => println!("{key:?}"),
//!         other => println!("{other:?}"),
//!     }
//! }
//! # }
//! # Ok::<(), canbus_core::Error>(())
//! ```
//!
//! ISO sells the standard. This follows the free implementation
//! [AgIsoStack++](https://github.com/Open-Agriculture/AgIsoStack-plus-plus) (MIT). Nothing was
//! tried on a tractor.
//!
//! Not included: working sets with several members, scaling a pool to the display, auxiliary
//! controls, stored pools with long labels, triggers by distance, the other side (a terminal or
//! task controller), and the file server.

mod ddop;
#[cfg(feature = "std")]
mod implement;
mod tc;
mod vt;

pub use ddop::{
    Ddop, DdopError, Device, DeviceElement, ElementType, ProcessData, Property, Trigger, Unit,
};
#[cfg(feature = "std")]
pub use implement::{Implement, ImplementEvent};
pub use tc::{Capabilities, TcClient, TcError, TcEvent};
pub use vt::{Activation, Key, VtClient, VtError, VtEvent};

use core::time::Duration;

use crate::{J1939Message, Pgn};

/// Says that a node is the master of a working set, and how many members that has.
const WORKING_SET_MASTER: Pgn = Pgn::known(0xFE0D);

/// Fills up to 8 bytes.
fn filled(bytes: &[u8]) -> alloc::vec::Vec<u8> {
    let mut data = bytes.to_vec();
    data.resize(data.len().max(8), 0xFF);
    data
}

fn working_set_master() -> J1939Message {
    J1939Message::new(WORKING_SET_MASTER, filled(&[1]))
}

/// Whether a message is a negative acknowledgment for this parameter group.
fn is_refusal(message: &J1939Message, pgn: Pgn) -> bool {
    let [1, .., a, b, c] = message.data[..] else {
        return false;
    };
    message.pgn == Pgn::ACKNOWLEDGMENT && Pgn::from_bytes([a, b, c]) == Some(pgn)
}

fn earliest(times: impl IntoIterator<Item = Option<Duration>>) -> Option<Duration> {
    times.into_iter().flatten().min()
}

fn word(data: &[u8], at: usize) -> Option<u16> {
    Some(u16::from_le_bytes(*data.get(at..)?.first_chunk()?))
}

fn long(data: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes(*data.get(at..)?.first_chunk()?))
}
