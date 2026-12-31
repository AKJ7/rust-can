//! XCP and CCP for [rust-can](https://docs.rs/rust-can): reading and changing the memory of
//! control units while they run, measuring at their own pace, and programming them.
//!
//! - [`Xcp`] is the master, over [`Can`], [`Udp`] or [`Tcp`].
//! - [`Daq`] is a running measurement. It gives samples, or a [`Table`] with a column for each
//!   signal. It can also stimulate.
//! - [`Slave`] is a simulated control unit for tests.
//! - [`ccp`] has the same for CCP 2.1, the protocol before XCP.
//!
//! ```no_run
//! use canbus_core::{Bus, id};
//! use canbus_xcp::{Can, CanConfig, DaqConfig, Signal, Xcp};
//! use std::time::Duration;
//!
//! # fn run(bus: Box<dyn Bus>) -> Result<(), Box<dyn std::error::Error>> {
//! let ids = CanConfig::new(id::standard(0x7E0)?, id::standard(0x7E1)?);
//! let mut ecu = Xcp::connect(Can::new(bus, ids)?)?;
//! ecu.set_key(|_, seed| Some(seed.iter().map(|byte| !byte).collect()));
//!
//! ecu.write(0x2000, &1500_u16.to_le_bytes())?;
//! let speed = Signal::new("speed", 0x1000, 2).at(1);
//! let mut daq = ecu.measure(&[speed], &DaqConfig::default())?;
//! for table in daq.record(Duration::from_secs(10))? {
//!     println!("{} values of {}", table.times.len(), table.columns[0].name);
//! }
//! println!("{:?}", daq.lost());
//! # Ok(())
//! # }
//! ```
//!
//! What the addresses mean is in the control unit's A2L file, which
//! [rust-can-a2l](https://docs.rs/rust-can-a2l) reads.
//!
//! # Where this comes from
//!
//! The standards aren't free. The layouts are those of open implementations: pyXCP, `XCPlite`,
//! `OpenBLT` and `CANExplorer`. Tested against pyXCP and `CANExplorer`, but not on a real control unit.
//!
//! Lists that a slave has predefined aren't used for measuring, and neither are resume mode,
//! single bits in lists, the time synchronisation and packed samples of XCP 1.3 and later, and
//! XCP on `FlexRay`, USB and serial lines.

#![cfg_attr(docsrs, feature(doc_cfg))]
#![forbid(unsafe_code)]

pub mod ccp;
mod codes;
mod daq;
mod error;
mod measure;
mod program;
mod slave;
mod transport;
mod xcp;

pub use codes::{ChecksumType, Command, ErrorCode, EventCode, Resources};
pub use daq::{Column, Sample, Signal, Table};
pub use error::{Result, XcpError};
pub use measure::{Daq, DaqConfig, DaqInfo, EventInfo, Lost};
pub use program::{ProgramConfig, Sector};
pub use slave::{RunningSlave, Slave, StaticList};
pub use transport::{Can, CanConfig, PORT, Tcp, Transport, Udp};
pub use xcp::{Checksum, Config, Event, PageUser, SlaveInfo, Xcp};
