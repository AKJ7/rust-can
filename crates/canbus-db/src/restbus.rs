//! [`Restbus`]: sends the messages of nodes that aren't there.

use std::collections::BTreeMap;
use std::fmt;
use std::sync::{Arc, Mutex, PoisonError};

use canbus::{Bus, Error, ErrorKind, Frame, Periodic, PeriodicStats, PeriodicTask};

use crate::database::Database;
use crate::error::DbError;
use crate::message::EncodeOptions;
use crate::signal::Input;

type Modifier = Arc<Mutex<dyn FnMut(&str, &mut Frame) + Send>>;

/// Sends all messages of some nodes at the cycle times in the file, so that the others on
/// the bus don't miss them.
///
/// ```no_run
/// use std::sync::Arc;
/// use canbus::{Bus, BusConfig};
/// use canbus_db::{Database, Restbus};
///
/// # fn main() -> canbus::Result<()> {
/// let db = Database::open("powertrain.dbc")?;
/// let bus: Arc<dyn Bus> = BusConfig::new("socketcan", "can0").open()?.into();
/// let engine = Restbus::new(&db, &["Engine"]).start(&bus)?;
/// engine.set("EngineData", &[("EngineSpeed", 1500.0)])?;
/// // …
/// engine.stop()?;
/// # Ok(())
/// # }
/// ```
///
/// Signals have their initial values from the file, or else 0, until they are set.
#[must_use = "nothing is sent before `start`"]
pub struct Restbus {
    db: Database,
    nodes: Vec<String>,
    modifier: Option<Modifier>,
}

impl fmt::Debug for Restbus {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Restbus")
            .field("nodes", &self.nodes)
            .field("modifier", &self.modifier.is_some())
            .finish_non_exhaustive()
    }
}

impl Restbus {
    /// Prepares to send the messages of these nodes.
    pub fn new<N: AsRef<str>>(db: &Database, nodes: &[N]) -> Self {
        Self {
            db: db.clone(),
            nodes: nodes.iter().map(|n| n.as_ref().to_owned()).collect(),
            modifier: None,
        }
    }

    /// Calls a function with the name of each message and its frame before it is sent, to
    /// put in counters and checksums. [`RestbusTask::set`] starts a frame anew, so the
    /// function has to remember what it counts. The adapter can't send by itself then.
    pub fn modifier(mut self, modifier: impl FnMut(&str, &mut Frame) + Send + 'static) -> Self {
        self.modifier = Some(Arc::new(Mutex::new(modifier)));
        self
    }

    /// Starts sending.
    ///
    /// # Errors
    ///
    /// - [`ErrorKind::InvalidInput`] if the file doesn't have one of the nodes, or a message
    ///   isn't one that can be sent on this bus.
    /// - Those of [`Periodic::spawn`].
    pub fn start(self, bus: &Arc<dyn Bus>) -> canbus::Result<RestbusTask> {
        let contents = self.db.contents();
        for name in &self.nodes {
            let is_node = contents.nodes.iter().any(|node| node.name == *name);
            if !is_node && !contents.messages.iter().any(|m| m.senders.contains(name)) {
                let text = format!("the database has no node `{name}`");
                return Err(Error::new(ErrorKind::InvalidInput, text));
            }
        }
        let mut messages = BTreeMap::new();
        let mut without_cycle = Vec::new();
        for (index, message) in self.db.messages().enumerate() {
            if !message.senders.iter().any(|node| self.nodes.contains(node)) {
                continue;
            }
            let Some(period) = message.cycle_time.filter(|_| message.container.is_none()) else {
                without_cycle.push(message.name.clone());
                continue;
            };
            let frame = message.frame(&message.encode::<&str, f64>(&[])?)?;
            let mut periodic = Periodic::start(bus, &[frame], period);
            if let Some(modifier) = &self.modifier {
                let (modifier, name) = (Arc::clone(modifier), message.name.clone());
                periodic = periodic.modifier(move |frame| {
                    let mut modifier = modifier.lock().unwrap_or_else(PoisonError::into_inner);
                    modifier(&name, frame);
                });
            }
            let sent = Sent {
                index,
                values: Mutex::new(BTreeMap::new()),
                task: periodic.spawn()?,
            };
            messages.insert(message.name.clone(), sent);
        }
        Ok(RestbusTask {
            db: self.db,
            messages,
            without_cycle,
        })
    }
}

struct Sent {
    /// Which message of the database it is.
    index: usize,
    /// Those that were set.
    values: Mutex<BTreeMap<String, Input>>,
    task: PeriodicTask,
}

/// A started [`Restbus`]. Dropping it stops it.
#[must_use = "dropping it stops sending"]
pub struct RestbusTask {
    db: Database,
    messages: BTreeMap<String, Sent>,
    without_cycle: Vec<String>,
}

impl fmt::Debug for RestbusTask {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("RestbusTask")
            .field("messages", &self.messages.keys())
            .finish_non_exhaustive()
    }
}

impl RestbusTask {
    /// The names of the messages that are sent.
    pub fn messages(&self) -> impl Iterator<Item = &str> {
        self.messages.keys().map(String::as_str)
    }

    /// The messages of the nodes that are not sent, as the file has no cycle time for them, or
    /// they are containers.
    pub fn not_sent(&self) -> &[String] {
        &self.without_cycle
    }

    /// Sets signals of a message from its next frame on. The others keep their values. Those
    /// that aren't there with the present value of a multiplexer are kept for when they are.
    ///
    /// # Errors
    ///
    /// - [`DbError::UnknownMessage`] if the message isn't one of those that are sent.
    /// - Those of [`Database::encode`], as an [`Error`]. The values stay as they were then.
    /// - Those of [`PeriodicTask::update`].
    pub fn set<N: AsRef<str>, V: Into<Input> + Clone>(
        &self,
        message: &str,
        values: &[(N, V)],
    ) -> canbus::Result<()> {
        let sent = self.messages.get(message);
        let sent = sent.ok_or_else(|| DbError::UnknownMessage(message.to_owned()))?;
        let Some(message) = self.db.messages().nth(sent.index) else {
            return Err(DbError::UnknownMessage(message.to_owned()).into());
        };
        let mut known = sent.values.lock().unwrap_or_else(PoisonError::into_inner);
        let mut all = known.clone();
        for (name, value) in values {
            all.insert(name.as_ref().to_owned(), value.clone().into());
        }
        let list: Vec<(&String, Input)> = all.iter().map(|(n, v)| (n, v.clone())).collect();
        let options = EncodeOptions::new().with_ignore_inactive(true);
        let frame = message.frame(&message.encode_with(&list, options)?)?;
        sent.task.update(&[frame])?;
        *known = all;
        Ok(())
    }

    /// How sending a message has gone so far. `None` if it isn't sent, or the adapter does
    /// it, which doesn't tell.
    pub fn stats(&self, message: &str) -> Option<PeriodicStats> {
        self.messages.get(message)?.task.stats()
    }

    /// Stops sending.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Operation`] if the driver fails. All others are stopped even so.
    pub fn stop(self) -> canbus::Result<()> {
        let results = self.messages.into_values().map(|sent| sent.task.stop());
        results.fold(Ok(()), canbus::Result::and)
    }
}
