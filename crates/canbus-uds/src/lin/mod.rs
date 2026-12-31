//! Diagnosing nodes on a LIN bus: the transport protocol of ISO 17987-2, and what configures
//! nodes.
//!
//! [`LinTp`] carries messages in the frames with the identifiers `3C` and `3D`. It is a
//! [`Transport`](crate::Transport), so that a [`Client`](crate::Client) works on LIN nodes, and
//! has the requests that assign node addresses and frame identifiers.
//!
//! A slave can only answer when the master asks for it. If the master runs a schedule,
//! give this the bus that `ScheduleTask::between` returns, so that the diagnostic frames go
//! between the slots:
//!
//! ```no_run
//! use std::sync::Arc;
//! use canbus::BusConfig;
//! use canbus::lin::{self, LinBus, Schedule};
//! use canbus_uds::Client;
//! use canbus_uds::lin::LinTp;
//!
//! # fn schedule() -> Schedule { todo!() }
//! let bus: Arc<dyn LinBus> = lin::open(&BusConfig::new("plin", "1@master"))?.into();
//! let task = schedule().run(&bus)?;
//!
//! let mut node = LinTp::master(task.between(), 0x20)?;
//! println!("{:?}", node.read_product_id()?);
//! let node = Client::new(node);
//! let data = node.read_data(0xF190)?;
//! # Ok::<(), canbus::Error>(())
//! ```
//!
//! The standard isn't free. The layouts are those of the free specification LIN 2.1, as
//! `ldfparser` and `CANExplorer` have them. Nothing was tried on a real node.

mod configuration;
mod segments;
mod socket;

pub use configuration::{FrameIdChange, ProductId};
pub use socket::LinTp;

/// The address of all nodes, for requests that none of them answers.
pub const FUNCTIONAL_NAD: u8 = 0x7E;
/// The address that every node listens to. If there are several, their answers collide.
pub const BROADCAST_NAD: u8 = 0x7F;
