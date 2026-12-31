//! `virtual`: a LIN bus inside this process.
//!
//! Every node on the same channel name hears all that happens. A frame takes no time. If several
//! slaves answer a header with different data, all nodes receive a checksum error.

use std::collections::{BTreeMap, VecDeque};
use std::sync::{Arc, Condvar, Mutex, PoisonError, Weak};
use std::time::Duration;

use super::{
    Driver, LinBus, LinChannel, LinError, LinErrorKind, LinEvent, LinFrame, LinId, LinInfo,
    LinMessage, Settings, message,
};
use crate::vendor::{Reading, lock};
use crate::{Result, Timestamp};

/// As many received messages are kept, like on a virtual CAN bus.
const RX_QUEUE_SIZE: usize = 65_536;

/// The open channels, by name.
static CHANNELS: Mutex<BTreeMap<String, Weak<Medium>>> = Mutex::new(BTreeMap::new());

/// The registry's entry point.
#[allow(clippy::unnecessary_wraps)] // as every backend's
pub(super) fn open(settings: &Settings) -> Result<Box<dyn LinBus>> {
    let medium = {
        let mut channels = lock(&CHANNELS);
        channels.retain(|_, medium| medium.strong_count() > 0);
        let name = &settings.info.channel;
        let open = channels.get(name).and_then(Weak::upgrade);
        open.unwrap_or_else(|| {
            let medium = Arc::<Medium>::default();
            channels.insert(name.clone(), Arc::downgrade(&medium));
            medium
        })
    };
    let endpoint = Arc::new(Endpoint {
        info: settings.info.clone(),
        queue: Mutex::default(),
        ready: Condvar::new(),
        responses: Mutex::default(),
    });
    lock(&medium.endpoints).push(Arc::downgrade(&endpoint));
    let node = VirtualNode { medium, endpoint };
    Ok(Box::new(LinChannel::new(settings, node)))
}

#[derive(Debug, Default)]
struct Medium {
    endpoints: Mutex<Vec<Weak<Endpoint>>>,
}

#[derive(Debug)]
struct Endpoint {
    info: LinInfo,
    queue: Mutex<VecDeque<LinMessage>>,
    ready: Condvar,
    responses: Mutex<BTreeMap<LinId, Responses>>,
}

/// What a slave answers to one identifier.
#[derive(Debug, Default)]
struct Responses {
    once: VecDeque<LinFrame>,
    always: Option<LinFrame>,
}

impl Endpoint {
    fn answer(&self, id: LinId) -> Option<LinFrame> {
        let mut responses = lock(&self.responses);
        let entry = responses.get_mut(&id)?;
        entry.once.pop_front().or(entry.always)
    }

    fn push(&self, event: LinEvent, time: Timestamp, own: bool) {
        let mut queue = lock(&self.queue);
        if queue.len() >= RX_QUEUE_SIZE {
            queue.pop_front();
        }
        queue.push_back(message(&self.info, event, time, own));
        drop(queue);
        self.ready.notify_all();
    }
}

#[derive(Debug)]
struct VirtualNode {
    medium: Arc<Medium>,
    endpoint: Arc<Endpoint>,
}

impl VirtualNode {
    /// Has a header answered. The nodes stay locked, so that all receive the same order.
    fn header(&self, id: LinId, master: Option<LinFrame>) {
        let mut nodes = lock(&self.medium.endpoints);
        nodes.retain(|node| node.strong_count() > 0);
        let nodes: Vec<_> = nodes.iter().filter_map(Weak::upgrade).collect();
        let answers = nodes.iter().map(|node| {
            if Arc::ptr_eq(node, &self.endpoint) {
                master
            } else {
                node.answer(id)
            }
        });
        let answers: Vec<_> = answers.collect();
        let mut frames = answers.iter().flatten();
        let event = match frames.next() {
            None => LinEvent::NoResponse(id),
            Some(first) if frames.all(|frame| frame == first) => (*first).into(),
            Some(_) => LinError::new(LinErrorKind::Checksum).with_id(id).into(),
        };
        let time = Timestamp::now();
        for (node, answer) in nodes.iter().zip(&answers) {
            let own = answer.is_some() && matches!(event, LinEvent::Frame(_));
            node.push(event, time, own);
        }
    }
}

impl Driver for VirtualNode {
    const CHECKSUM_PER_FRAME: bool = true;

    fn publish(&self, frame: &LinFrame) -> Result<()> {
        self.header(frame.id(), Some(*frame));
        Ok(())
    }

    fn send_header(&self, id: LinId, _: Option<u8>) -> Result<()> {
        self.header(id, None);
        Ok(())
    }

    fn set_response(&self, frame: &LinFrame) -> Result<()> {
        let mut responses = lock(&self.endpoint.responses);
        responses.entry(frame.id()).or_default().always = Some(*frame);
        Ok(())
    }

    fn respond_once(&self, id: LinId, frames: &[LinFrame]) -> Result<()> {
        let mut responses = lock(&self.endpoint.responses);
        responses.entry(id).or_default().once = frames.iter().copied().collect();
        Ok(())
    }

    fn read(&self, wait: Duration) -> Result<Reading<LinMessage>> {
        let queue = lock(&self.endpoint.queue);
        let mut queue = self
            .endpoint
            .ready
            .wait_timeout_while(queue, wait, |queue| queue.is_empty())
            .unwrap_or_else(PoisonError::into_inner)
            .0;
        Ok(queue.pop_front().map_or(Reading::Empty, Reading::Message))
    }
}
