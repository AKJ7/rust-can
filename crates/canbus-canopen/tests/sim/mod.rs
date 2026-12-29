//! A master and devices on a bus with its own time.

#![allow(dead_code)] // not every test uses everything

use std::time::Duration;

use canbus_canopen::{
    Access, DataType, Entry, Identity, Mapping, Master, MasterConfig, MasterEvent, Node,
    NodeConfig, NodeEvent, NodeId, ObjectDictionary, RequestId,
};
use canbus_core::{Frame, IdExt as _};

pub const IDENTITY: Identity = Identity {
    vendor: 0x1234,
    product: 0xDEAD_BEEF,
    revision: 0x0001_0002,
    serial: 0x8000_0001,
};

pub fn ms(millis: u64) -> Duration {
    Duration::from_millis(millis)
}

pub fn id(raw: u8) -> NodeId {
    NodeId::new(raw).unwrap()
}

/// A device with some objects and two PDOs in each direction, of which the first have the
/// objects 2000 and 2001.
pub fn dictionary() -> ObjectDictionary {
    let mut objects = ObjectDictionary::device(0x0002_0192, IDENTITY);
    let variable = |name, data_type, value: u32| {
        let mut entry = Entry::new(name, data_type, Access::ReadWrite, &value).mappable();
        entry.value.truncate(data_type.size().unwrap());
        entry
    };
    objects.add_entry(0x2000, variable("Speed", DataType::Unsigned16, 1500));
    objects.add_entry(0x2001, variable("Mode", DataType::Unsigned8, 1));
    let limited = Entry::new("Limited", DataType::Integer16, Access::ReadWrite, &0_i16);
    objects.add_entry(0x2002, limited.with_limits(&-10_i16, &10));
    let access = Access::ReadWrite;
    objects.add_variable(
        0x2003,
        "Name",
        DataType::VisibleString,
        access,
        &String::new(),
    );
    objects.add_variable(
        0x2004,
        "Program",
        DataType::Domain,
        access,
        &Vec::<u8>::new(),
    );
    let read_only = Access::ReadOnly;
    objects.add_variable(0x2005, "Fixed", DataType::Unsigned32, read_only, &7_u32);
    objects.add_variable(
        0x2006,
        "Key",
        DataType::Unsigned32,
        Access::WriteOnly,
        &0_u32,
    );
    for number in 1..=2 {
        objects.add_receive_pdo(number);
        objects.add_transmit_pdo(number);
    }
    let mapping = [Mapping::new(0x2000, 0, 16), Mapping::new(0x2001, 0, 8)];
    objects.map_pdo(0x1400, &mapping);
    objects.map_pdo(0x1800, &mapping);
    objects
}

pub struct Sim {
    pub now: Duration,
    pub master: Master,
    pub nodes: Vec<Node>,
    /// Every frame, with its time.
    pub log: Vec<(Duration, Frame)>,
    pub events: Vec<MasterEvent>,
    pub node_events: Vec<Vec<NodeEvent>>,
    /// Whether a frame gets lost.
    pub lose: Box<dyn FnMut(&Frame) -> bool>,
}

impl Sim {
    pub fn new(nodes: impl IntoIterator<Item = Node>) -> Self {
        let nodes: Vec<_> = nodes.into_iter().collect();
        Self {
            now: ms(1000),
            master: Master::new(MasterConfig::default()),
            log: Vec::new(),
            events: Vec::new(),
            node_events: nodes.iter().map(|_| Vec::new()).collect(),
            nodes,
            lose: Box::new(|_| false),
        }
    }

    /// One node, which has started.
    pub fn with_node(raw: u8, objects: ObjectDictionary) -> Self {
        let node = Node::new(Some(id(raw)), objects, NodeConfig::default()).unwrap();
        let mut sim = Self::new([node]);
        sim.run(Duration::ZERO);
        sim.clear();
        sim
    }

    pub fn clear(&mut self) {
        self.log.clear();
        self.events.clear();
        self.node_events.iter_mut().for_each(Vec::clear);
    }

    /// Sends everything that is due.
    fn exchange(&mut self) {
        for round in 0.. {
            assert!(round < 1_000_000, "sends forever");
            let sender = self.nodes.len();
            let frame = self.master.poll_transmit(self.now).map(|f| (sender, f));
            let frame = frame.or_else(|| {
                let mut nodes = self.nodes.iter_mut().enumerate();
                nodes.find_map(|(n, node)| Some((n, node.poll_transmit(self.now)?)))
            });
            while let Some(event) = self.master.poll_event() {
                self.events.push(event);
            }
            for (node, events) in self.nodes.iter_mut().zip(&mut self.node_events) {
                events.extend(std::iter::from_fn(|| node.poll_event()));
            }
            let Some((sender, frame)) = frame else {
                return;
            };
            self.log.push((self.now, frame.clone()));
            if !(self.lose)(&frame) {
                self.deliver(sender, &frame);
            }
        }
    }

    fn deliver(&mut self, sender: usize, frame: &Frame) {
        if sender != self.nodes.len() {
            self.master.on_frame(frame, self.now);
        }
        for (n, node) in self.nodes.iter_mut().enumerate() {
            if n != sender {
                node.on_frame(frame, self.now);
            }
        }
    }

    /// A frame from somebody else.
    pub fn inject(&mut self, frame: impl Into<Frame>) {
        self.deliver(usize::MAX, &frame.into());
        self.exchange();
    }

    /// Lets this much time pass.
    pub fn run(&mut self, time: Duration) {
        let end = self.now + time;
        self.run_until(end, |_| false);
        self.now = end;
        self.exchange();
    }

    fn run_until(&mut self, end: Duration, done: impl Fn(&Self) -> bool) {
        let mut stuck = 0;
        loop {
            self.exchange();
            if done(self) {
                return;
            }
            let nodes = self.nodes.iter().filter_map(Node::next_wakeup);
            let Some(next) = nodes.chain(self.master.next_wakeup()).min() else {
                return;
            };
            if next > end {
                return;
            }
            stuck = if next > self.now { 0 } else { stuck + 1 };
            assert!(stuck < 5, "wakes up without anything to do");
            self.now = self.now.max(next);
            self.master.on_timeout(self.now);
            for node in &mut self.nodes {
                node.on_timeout(self.now);
            }
        }
    }

    /// Waits until a request is done.
    pub fn finish(&mut self, request: RequestId) -> MasterEvent {
        let is_done = move |e: &MasterEvent| matches!(e, MasterEvent::SdoDone(id, _) | MasterEvent::LssDone(id, _) if *id == request);
        self.run_until(self.now + ms(60_000), |sim| sim.events.iter().any(is_done));
        let index = self.events.iter().position(is_done).expect("no result");
        self.events.remove(index)
    }

    /// The data of the frames with an identifier.
    pub fn sent(&self, raw: u32) -> Vec<Vec<u8>> {
        let frames = self.log.iter().filter_map(|(_, frame)| match frame {
            Frame::Data(f) if f.id().as_raw() == raw => Some(f.data().to_vec()),
            _ => None,
        });
        frames.collect()
    }

    /// When they were sent, in milliseconds after `start`.
    pub fn times(&self, raw: u32, start: Duration) -> Vec<u128> {
        let frames = self.log.iter().filter_map(|(time, frame)| match frame {
            Frame::Data(f) if f.id().as_raw() == raw => {
                Some(time.saturating_sub(start).as_millis())
            }
            _ => None,
        });
        frames.collect()
    }
}
