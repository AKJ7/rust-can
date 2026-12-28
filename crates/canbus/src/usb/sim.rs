//! What the simulated adapters of the tests share: a cable, and data on its way to the
//! computer.

use std::collections::VecDeque;
use std::io;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Condvar, Mutex, Weak};
use std::time::{Duration, Instant};

use super::device::{Device, Found};
use crate::Frame;
use crate::wire::{lock, wait_until};

/// A simulated adapter, as the cable sees it.
pub(super) trait Node: Send + Sync {
    /// Something else on the cable that this channel is connected to sent a frame.
    fn receive(&self, channel: u8, frame: &Frame);
}

/// Connects channels of adapters.
#[derive(Default)]
pub(super) struct Cable(Mutex<Vec<(Weak<dyn Node>, u8)>>);

impl Cable {
    pub(super) fn connect(&self, node: Weak<dyn Node>, channel: u8) {
        lock(&self.0).push((node, channel));
    }

    /// Passes a frame on to every channel but the one it is from.
    pub(super) fn send(&self, from: &dyn Node, channel: u8, frame: &Frame) {
        let from = (std::ptr::from_ref(from).cast::<()>(), channel);
        for (node, channel) in &*lock(&self.0) {
            if (node.as_ptr().cast::<()>(), *channel) == from {
                continue;
            }
            if let Some(node) = node.upgrade() {
                node.receive(*channel, frame);
            }
        }
    }
}

/// Transfers that wait to be read.
#[derive(Default)]
pub(super) struct Pipe {
    transfers: Mutex<(VecDeque<Vec<u8>>, bool)>,
    ready: Condvar,
}

impl Pipe {
    pub(super) fn push(&self, bytes: Vec<u8>) {
        lock(&self.transfers).0.push_back(bytes);
        self.ready.notify_one();
    }

    /// From now on, there are only errors.
    pub(super) fn unplug(&self) {
        lock(&self.transfers).1 = true;
        self.ready.notify_all();
    }

    pub(super) fn is_unplugged(&self) -> bool {
        lock(&self.transfers).1
    }

    pub(super) fn read(&self, size: usize, timeout: Duration) -> io::Result<Vec<u8>> {
        let deadline = Instant::now() + timeout;
        let mut transfers = lock(&self.transfers);
        loop {
            if transfers.1 {
                return Err(io::ErrorKind::NotConnected.into());
            }
            if let Some(bytes) = transfers.0.pop_front() {
                assert!(bytes.len() <= size, "the transfer doesn't fit");
                return Ok(bytes);
            }
            let in_time;
            (transfers, in_time) = wait_until(&self.ready, transfers, Some(deadline));
            if !in_time {
                return Err(io::ErrorKind::TimedOut.into());
            }
        }
    }
}

/// A device to open that no other test has.
pub(super) fn found(device: Arc<dyn Device>) -> Found {
    static NEXT: AtomicU32 = AtomicU32::new(0);
    let number = NEXT.fetch_add(1, Ordering::Relaxed);
    Found::simulated(format!("simulated/{number}"), device)
}
