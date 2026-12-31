//! Signal databases for [`rust-can`](https://docs.rs/rust-can): what the bits of each
//! message mean, from DBC, ARXML, KCD, SYM and DBF files, and LDF
//! files for LIN.
//!
//! ```no_run
//! use canbus_core::{Frame, FrameBatch};
//! use canbus_db::Database;
//!
//! # fn example(frame: Frame, batch: FrameBatch) -> Result<(), canbus_db::DbError> {
//! let db = Database::open("powertrain.dbc")?;
//! println!("{}", db.decode(&frame)?); // EngineData: EngineSpeed=1500 rpm, Gear=First
//!
//! let speed = db.signal("EngineData.EngineSpeed")?;
//! let column = speed.decode_batch(&batch); // a value for each row
//!
//! let frame = db.encode("EngineData", &[("EngineSpeed", 1500.0)])?;
//! # Ok(())
//! # }
//! ```
//!
//! - **[`Database`]** finds the message of a frame by its identifier, or by its parameter
//!   group for J1939, and decodes and encodes it. Signals can be multiplexed on several
//!   levels, and AUTOSAR's container frames have further messages in them.
//! - **[`SignalRef`]** takes one signal out of whole batches of frames.
//! - **[`LoadOptions`]** is for files with mistakes, or in another encoding.
//! - **[`Contents`]** is what a file says as plain data, to edit it. [`Database::to_dbc`]
//!   writes it as a DBC file.
//! - **[`Ldf`]** is all that a LIN description file says, to use, change and write it. With the
//!   feature `lin`, a master can run its schedules.
//! - **`Restbus`**, with the feature `restbus`, sends the messages of nodes that aren't there.
#![cfg_attr(docsrs, feature(doc_cfg))]
#![forbid(unsafe_code)]

mod arxml;
mod attributes;
mod codec;
mod database;
mod dbc;
mod dbf;
mod error;
mod format;
mod kcd;
mod layout;
mod ldf;
mod message;
mod number;
#[cfg(feature = "restbus")]
mod restbus;
mod signal;
mod sym;
mod xml;

pub use attributes::{
    AttributeDefinition, AttributeOwner, AttributeType, AttributeValue, Attributes,
};
pub use database::{BusDef, Contents, Database, Node, Samples, SignalRef};
pub use dbc::DbcText;
pub use error::{DbError, Problem, Result};
pub use format::{Format, LoadOptions};
pub use ldf::{
    Encoding, EncodingValue, EventTriggeredFrame, Initial, Ldf, LdfCommand, LdfConfiguration,
    LdfFrame, LdfMaster, LdfSchedule, LdfSignal, LdfValue, NodeAttributes, PhysicalRange,
    Representation, SignalGroup, SporadicFrame,
};
pub use message::{
    Contained, Container, Decoded, DecodedSignal, EncodeOptions, MessageDef, MessageRef,
};
#[cfg(feature = "restbus")]
pub use restbus::{Restbus, RestbusTask};
pub use signal::{ByteOrder, Choices, Input, Multiplexer, Raw, Signal, ValueType};
