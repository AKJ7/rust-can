//! [`Config`]: a node's settings.

use alloc::collections::BTreeSet;
use core::ops::RangeInclusive;
use core::time::Duration;

use canbus_core::{Error, ErrorKind, Result};

use crate::Pgn;

/// The highest address that a node can have.
pub(crate) const MAX_ADDRESS: u8 = 253;

/// The settings of a node.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Config {
    /// The address to claim, 0–253. With `None`, the default, the node only listens to
    /// messages for everyone.
    pub address: Option<u8>,
    /// Where to look for a free address if another node has that one: 128–247 by default.
    /// Only used if the [`Name`](crate::Name) says that the node is arbitrary address
    /// capable.
    pub other_addresses: RangeInclusive<u8>,
    /// How long to wait between the frames of a long message to every node: 50 ms by
    /// default, and at most 200 ms.
    pub broadcast_interval: Duration,
    /// How many frames of a long message to receive before the sender has to wait for
    /// permission to go on: 16 by default, and at least 1. If one is lost, it is asked for
    /// at the end of these.
    pub packets_per_block: u8,
    /// The longest message to receive, if it is one of more than 1785 bytes: 117 MB by default,
    /// which is the most there can be. Memory only grows with what arrives.
    pub max_len: usize,
    /// Whether to send as in J1939-22, for networks with CAN FD: messages of up to 60 bytes in
    /// one frame, and longer ones with its own transport protocol. Off by default. Such messages
    /// are always received.
    pub fd: bool,
    /// Whether CAN FD frames change to the higher bitrate.
    pub brs: bool,
    /// The parameter groups that go as fast packets, as in NMEA 2000: up to 223 bytes in several
    /// frames, without waiting. None by default. A frame doesn't say whether it is one, so both
    /// sides must know. The feature `nmea2000` has a list.
    pub fast_packets: BTreeSet<Pgn>,
    /// How long to wait for the bus to accept a frame: 1 s by default. [`Node`](crate::Node)
    /// has no bus and doesn't use it.
    pub send_timeout: Duration,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            address: None,
            other_addresses: 128..=247,
            broadcast_interval: Duration::from_millis(50),
            packets_per_block: 16,
            max_len: 7 * 0xFF_FFFF,
            fd: false,
            brs: false,
            fast_packets: BTreeSet::new(),
            send_timeout: Duration::from_secs(1),
        }
    }
}

impl Config {
    /// With [`Config::address`].
    #[must_use]
    pub fn with_address(mut self, address: impl Into<Option<u8>>) -> Self {
        self.address = address.into();
        self
    }

    /// With [`Config::other_addresses`].
    #[must_use]
    pub fn with_other_addresses(mut self, other_addresses: RangeInclusive<u8>) -> Self {
        self.other_addresses = other_addresses;
        self
    }

    /// With [`Config::broadcast_interval`].
    #[must_use]
    pub fn with_broadcast_interval(mut self, broadcast_interval: Duration) -> Self {
        self.broadcast_interval = broadcast_interval;
        self
    }

    /// With [`Config::packets_per_block`].
    #[must_use]
    pub fn with_packets_per_block(mut self, packets_per_block: u8) -> Self {
        self.packets_per_block = packets_per_block;
        self
    }

    /// With [`Config::max_len`].
    #[must_use]
    pub fn with_max_len(mut self, max_len: usize) -> Self {
        self.max_len = max_len;
        self
    }

    /// With [`Config::fd`], and [`Config::brs`] as given. The bus has to be open for CAN FD.
    #[must_use]
    pub fn with_fd(mut self, brs: bool) -> Self {
        self.fd = true;
        self.brs = brs;
        self
    }

    /// With more [`Config::fast_packets`].
    #[must_use]
    pub fn with_fast_packets(mut self, fast_packets: impl IntoIterator<Item = Pgn>) -> Self {
        self.fast_packets.extend(fast_packets);
        self
    }

    /// With [`Config::send_timeout`].
    #[must_use]
    pub fn with_send_timeout(mut self, send_timeout: Duration) -> Self {
        self.send_timeout = send_timeout;
        self
    }

    pub(crate) fn check(&self) -> Result<()> {
        let invalid = |why| Err(Error::new(ErrorKind::InvalidInput, why));
        if self.address.is_some_and(|a| a > MAX_ADDRESS)
            || *self.other_addresses.end() > MAX_ADDRESS
        {
            return invalid("an address must be at most 253");
        }
        if self.broadcast_interval > Duration::from_millis(200) {
            return invalid("the broadcast interval must be at most 200 ms");
        }
        if self.packets_per_block == 0 {
            return invalid("a block must have at least one packet");
        }
        Ok(())
    }
}
