//! Schedules of LDF files that a master can run.

use canbus::lin::{LinFrame, LinId, Schedule};

use super::{Ldf, LdfCommand, NodeAttributes};
use crate::error::{DbError, Result};
use crate::signal::Input;

const NO_VALUES: [(&str, Input); 0] = [];

impl Ldf {
    /// A schedule of the file, for the master.
    ///
    /// The master's frames have the initial values until `ScheduleTask::update` gets others,
    /// which [`Ldf::encode`] makes. Sporadic frames are only sent then. A frame that several
    /// slaves share is asked for, but its other schedule doesn't run by itself after a
    /// collision. A slot for a diagnostic request (`MasterReq`) is silent, as such requests go
    /// between the slots: see `canbus_uds::lin`.
    ///
    /// ```no_run
    /// use std::sync::Arc;
    /// use canbus::BusConfig;
    /// use canbus::lin::{self, LinBus};
    /// use canbus_db::Ldf;
    ///
    /// let ldf = Ldf::open("door.ldf")?;
    /// let bus: Arc<dyn LinBus> = lin::open(&BusConfig::new("plin", "1@master"))?.into();
    /// let task = ldf.schedule("Normal")?.run(&bus)?;
    /// task.update(&ldf.encode("WindowControl", &[("Direction", "up")])?)?;
    /// # Ok::<(), canbus::Error>(())
    /// ```
    ///
    /// # Errors
    ///
    /// - [`DbError::UnknownSchedule`] if there is none with this name.
    /// - [`DbError::Unsupported`] if the file doesn't have what a slot needs, and for
    ///   `UnassignFrameId`, of which no free source says what it sends.
    /// - Those of [`Ldf::encode`].
    pub fn schedule(&self, name: &str) -> Result<Schedule> {
        let table = self.schedules.iter().find(|table| table.name == name);
        let table = table.ok_or_else(|| DbError::UnknownSchedule(name.to_owned()))?;
        let mut schedule = Schedule::new();
        for (command, delay) in &table.slots {
            let delay = *delay;
            schedule = match command {
                LdfCommand::MasterRequest => schedule.sporadic([], delay),
                LdfCommand::SlaveResponse => schedule.header(LinId::SLAVE_RESPONSE, Some(8), delay),
                LdfCommand::Frame(name) => self.slot(schedule, name, delay)?,
                command => {
                    let request = self.request(command)?;
                    let frame = LinFrame::new(LinId::MASTER_REQUEST, &request)?;
                    schedule.publish(frame, delay)
                }
            };
        }
        Ok(schedule)
    }

    fn slot(&self, schedule: Schedule, name: &str, delay: std::time::Duration) -> Result<Schedule> {
        if let Some(frame) = self.frame(name) {
            return Ok(if frame.publisher == self.master.name {
                schedule.publish(self.encode(name, &NO_VALUES)?, delay)
            } else {
                schedule.header(frame.id, Some(frame.len()), delay)
            });
        }
        if let Some(sporadic) = self.sporadic_frames.iter().find(|f| f.name == name) {
            let frames = sporadic.frames.iter();
            let frames = frames.map(|name| self.encode(name, &NO_VALUES));
            let frames = frames.collect::<Result<Vec<_>>>()?;
            return Ok(schedule.sporadic(frames, delay));
        }
        let mut events = self.event_triggered_frames.iter();
        if let Some(event) = events.find(|f| f.name == name) {
            let first = event.frames.iter().find_map(|name| self.frame(name));
            return Ok(schedule.header(event.id, first.map(super::LdfFrame::len), delay));
        }
        Err(DbError::UnknownMessage(name.to_owned()))
    }

    /// The data of a request that configures a node. The layouts are those of LIN 2.1.
    fn request(&self, command: &LdfCommand) -> Result<[u8; 8]> {
        let missing = |node: &str, what: &str| {
            DbError::Unsupported(format!("the file has no {what} for the node `{node}`"))
        };
        let attributes = |name: &str| self.node(name).ok_or_else(|| missing(name, "attributes"));
        let nad = |node: &NodeAttributes| {
            let nad = node.configured_nad;
            nad.ok_or_else(|| missing(&node.name, "address"))
        };
        Ok(match command {
            LdfCommand::AssignNad(name) => {
                let node = attributes(name)?;
                let new = nad(node)?;
                let product = node.product_id;
                let (supplier, function, _) = product.ok_or_else(|| missing(name, "product"))?;
                let ([s0, s1], [f0, f1]) = (supplier.to_le_bytes(), function.to_le_bytes());
                let old = node.initial_nad.unwrap_or(new);
                [old, 6, 0xB0, s0, s1, f0, f1, new]
            }
            LdfCommand::ConditionalChangeNad([old, id, byte, mask, invert, new]) => {
                [*old, 6, 0xB3, *id, *byte, *mask, *invert, *new]
            }
            LdfCommand::DataDump(name, data) => {
                let mut request = [nad(attributes(name)?)?, 6, 0xB4, 0, 0, 0, 0, 0];
                request[3..].copy_from_slice(data);
                request
            }
            LdfCommand::SaveConfiguration(name) => {
                let nad = nad(attributes(name)?)?;
                [nad, 1, 0xB6, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]
            }
            LdfCommand::AssignFrameIdRange(name, first, ids) => {
                let node = attributes(name)?;
                // 0xFF leaves a frame as it is.
                let mut request = [nad(node)?, 6, 0xB7, *first, 0xFF, 0xFF, 0xFF, 0xFF];
                if let Some(ids) = ids {
                    request[4..].copy_from_slice(ids);
                } else {
                    let frames = node.configurable_frames.iter().skip((*first).into());
                    for (id, (frame, _)) in request[4..].iter_mut().zip(frames) {
                        *id = self.any_id(frame)?.protected();
                    }
                }
                request
            }
            LdfCommand::AssignFrameId(name, frame) => {
                let node = attributes(name)?;
                let product = node.product_id;
                let (supplier, ..) = product.ok_or_else(|| missing(name, "product"))?;
                let mut frames = node.configurable_frames.iter();
                let message = frames.find(|(f, _)| f == frame).and_then(|(_, id)| *id);
                let message = message.ok_or_else(|| missing(name, "message identifier"))?;
                let ([s0, s1], [m0, m1]) = (supplier.to_le_bytes(), message.to_le_bytes());
                let id = self.any_id(frame)?.protected();
                [nad(node)?, 6, 0xB1, s0, s1, m0, m1, id]
            }
            LdfCommand::FreeFormat(bytes) => *bytes,
            other => {
                return Err(DbError::Unsupported(format!(
                    "it isn't known what `{other}` sends"
                )));
            }
        })
    }

    /// The identifier of an unconditional frame or one that slaves share.
    fn any_id(&self, name: &str) -> Result<LinId> {
        let mut events = self.event_triggered_frames.iter();
        let id = self.frame(name).map(|frame| frame.id);
        let id = id.or_else(|| events.find(|f| f.name == name).map(|event| event.id));
        id.ok_or_else(|| DbError::UnknownMessage(name.to_owned()))
    }
}
