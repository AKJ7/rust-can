//! CANopen for [rust-can](https://docs.rs/rust-can): devices and masters, as in CiA 301, with
//! LSS (CiA 305) and EDS and DCF files (CiA 306).
//!
//! - [`Network`] is a bus with a thread that answers the other nodes. It is a master, and
//!   can have devices: [`RemoteNode`] is one elsewhere on the bus, [`LocalNode`] one that
//!   this program implements.
//! - [`Master`] and [`Node`] are the two sides of the protocol alone, without a bus, a
//!   clock or threads, for async programs and firmware.
//! - [`ObjectDictionary`] has a device's objects. [`Eds`] reads and writes them as files.
//! - [`CanOpenDecoder`] reads what others send, for tools that show or record traffic.
//!
//! ```
//! # #[cfg(feature = "std")] {
//! use std::time::Duration;
//! use canbus::BusConfig;
//! use canbus_canopen::{
//!     Access, DataType, Identity, Network, Node, NodeId, ObjectDictionary,
//! };
//!
//! let open = || canbus::open(BusConfig::virtual_("canopen-example"));
//! let id = NodeId::new(5)?;
//!
//! // A device, …
//! let mut objects = ObjectDictionary::device(0, Identity::default());
//! objects.add_variable(0x2000, "Speed", DataType::Unsigned16, Access::ReadWrite, &1500_u16);
//! let devices = Network::open(open()?)?;
//! let device = devices.add_device(Node::new(Some(id), objects, Default::default())?);
//!
//! // … and a master.
//! let network = Network::open(open()?)?;
//! let node = network.node(id);
//! assert_eq!(node.read::<u16>(0x2000, 0)?, 1500);
//! node.write(0x2000, 0, &1600_u16)?;
//! assert_eq!(device.with(|node, _| node.get::<u16>(0x2000, 0)), Some(1600));
//! # }
//! # Ok::<(), canbus::Error>(())
//! ```
//!
//! Not included: CANopen FD (CiA 1301), safety-relevant objects (CiA 304), a master's
//! automatic start-up of its network and redundant masters (CiA 302), device profiles, and
//! XML device descriptions (CiA 311).
//!
//! # Features
//!
//! - `std` (default): [`Network`]. Without it, the crate is `no_std` and needs `alloc`.
//! - `decode`: [`CanOpenDecoder`].

#![cfg_attr(docsrs, feature(doc_cfg))]
#![no_std]
#![forbid(unsafe_code)]

extern crate alloc;
#[cfg(feature = "std")]
extern crate std;

mod data;
#[cfg(feature = "decode")]
mod decode;
mod dictionary;
mod eds;
mod emergency;
mod error;
mod id;
mod lss;
mod master;
#[cfg(feature = "std")]
mod network;
mod nmt;
mod node;
mod objects;
mod pdo;
mod sdo;
mod time;

pub use data::{Data, DataType};
#[cfg(feature = "decode")]
pub use decode::CanOpenDecoder;
pub use dictionary::{Access, Entry, Identity, Object, ObjectDictionary, ObjectKind};
pub use eds::{Commissioning, DeviceInfo, Eds, EdsError};
pub use emergency::{Emergency, error_code};
pub use error::{AbortCode, CanOpenError};
pub use id::NodeId;
pub use lss::{LssAddress, LssReply, LssRequest, lss_bitrate};
pub use master::{Master, MasterConfig, MasterEvent, RequestId};
#[cfg(feature = "std")]
pub use network::{LocalNode, Network, RemoteNode};
pub use nmt::{NmtCommand, NmtState};
pub use node::{Node, NodeConfig, NodeEvent};
pub use objects::{ObjectHandler, SavedParameters};
pub use pdo::{DynData, Mapping, PdoConfig, PdoKind};
pub use sdo::{SdoChannel, SdoMode};
pub use time::TimeOfDay;
