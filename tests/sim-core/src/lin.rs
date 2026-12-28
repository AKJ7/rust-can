//! The same for LIN: a [`LinNode`] per open channel, on a cable where masters send headers
//! and any node may answer.

use std::collections::{BTreeMap, VecDeque};
use std::sync::{Arc, Mutex, Weak};
use std::time::SystemTime;

use canbus_core::lin::{LinEvent, LinFrame, LinId};

use crate::{Event, lock};

/// Something a node saw.
#[derive(Debug, Clone)]
pub struct LinReceived {
    /// What it was.
    pub event: LinEvent,
    /// When.
    pub time: SystemTime,
    /// Whether this node sent the response.
    pub own: bool,
}

#[derive(Debug, Default)]
struct State {
    queue: VecDeque<LinReceived>,
    responses: BTreeMap<LinId, LinFrame>,
    offline: bool,
    overrun: bool,
}

#[derive(Debug)]
struct Node {
    state: Mutex<State>,
    arrived: Event,
    queue_size: usize,
}

impl Node {
    fn push(&self, received: LinReceived) {
        let mut state = lock(&self.state);
        if state.offline {
            return;
        }
        if state.queue.len() >= self.queue_size {
            state.overrun = true;
            return;
        }
        state.queue.push_back(received);
        self.arrived.set();
    }
}

type Cables = BTreeMap<String, Vec<Weak<Node>>>;
static CABLES: Mutex<Cables> = Mutex::new(BTreeMap::new());

/// One node on a LIN cable.
#[derive(Debug)]
pub struct LinNode {
    cable: String,
    node: Arc<Node>,
}

impl LinNode {
    /// Connects a node to a cable.
    ///
    /// # Errors
    ///
    /// If the system can't create the receive event.
    pub fn open(cable: &str, queue_size: usize) -> std::io::Result<Self> {
        let node = Arc::new(Node {
            state: Mutex::default(),
            arrived: Event::new()?,
            queue_size,
        });
        let mut cables = lock(&CABLES);
        let nodes = cables.entry(cable.to_owned()).or_default();
        nodes.retain(|n| n.strong_count() > 0);
        nodes.push(Arc::downgrade(&node));
        Ok(Self {
            cable: cable.to_owned(),
            node,
        })
    }

    /// Sends a header with a response of its own.
    pub fn publish(&self, frame: LinFrame) {
        self.exchange(frame.id(), Some(frame));
    }

    /// Sends a header. The first node that has a response for it answers.
    pub fn header(&self, id: LinId) {
        self.exchange(id, None);
    }

    fn exchange(&self, id: LinId, own: Option<LinFrame>) {
        // Held throughout, so that every node sees the same order.
        let cables = lock(&CABLES);
        let nodes = cables.get(&self.cable).into_iter().flatten();
        let nodes: Vec<_> = nodes.filter_map(Weak::upgrade).collect();
        let answer = match own {
            Some(frame) => Some((frame, Arc::clone(&self.node))),
            None => nodes.iter().find_map(|n| {
                let state = lock(&n.state);
                let frame = state.responses.get(&id).filter(|_| !state.offline)?;
                Some((*frame, Arc::clone(n)))
            }),
        };
        let time = SystemTime::now();
        for node in nodes {
            node.push(LinReceived {
                event: answer
                    .as_ref()
                    .map_or(LinEvent::NoResponse(id), |(frame, _)| (*frame).into()),
                time,
                own: answer.as_ref().is_some_and(|(_, n)| Arc::ptr_eq(n, &node)),
            });
        }
    }

    /// Sets the response that this node gives.
    pub fn set_response(&self, frame: LinFrame) {
        lock(&self.node.state).responses.insert(frame.id(), frame);
    }

    /// The next thing it saw. The event is signalled as long as there is one.
    pub fn read(&self) -> Option<LinReceived> {
        let mut state = lock(&self.node.state);
        let received = state.queue.pop_front();
        if state.queue.is_empty() {
            self.node.arrived.reset();
        }
        received
    }

    /// Lets this node alone see something.
    pub fn inject(&self, event: LinEvent) {
        self.node.push(LinReceived {
            event,
            time: SystemTime::now(),
            own: false,
        });
    }

    /// Goes on or off the bus. Nodes start on it.
    pub fn set_online(&self, online: bool) {
        lock(&self.node.state).offline = !online;
    }

    /// Whether events were lost since the last call because the queue was full.
    pub fn take_overrun(&self) -> bool {
        std::mem::take(&mut lock(&self.node.state).overrun)
    }

    /// The receive event, for as long as the node is open.
    pub fn event(&self) -> &Event {
        &self.node.arrived
    }
}
