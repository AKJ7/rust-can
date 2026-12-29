//! [`Config`]: the protocol's parameters.

use core::time::Duration;

use canbus_core::{Error, ErrorKind, Protocol, Result, frame};

/// Which frames to send.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum Format {
    /// Classic CAN frames of up to 8 bytes. CAN FD frames are ignored.
    #[default]
    Classic,
    /// CAN FD frames. Classic frames are received too.
    Fd {
        /// The longest frame to send (`TX_DL`): 8, 12, 16, 20, 24, 32, 48 or 64 bytes.
        max_len: usize,
        /// Whether to send the data with the data bitrate.
        brs: bool,
    },
}

/// The parameters of a connection. The default suits most control units.
///
/// ```
/// use canbus_isotp::{Config, Format};
///
/// let config = Config::default().with_format(Format::Fd { max_len: 64, brs: true });
/// ```
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Config {
    /// Which frames to send: classic by default.
    pub format: Format,
    /// Fills frames to 8 bytes with this, `0xCC` by default. Many control units ignore
    /// shorter frames. With `None`, frames are as short as they can be. Longer CAN FD
    /// frames have to be filled to a valid length in any case, with `0xCC` then.
    pub padding: Option<u8>,
    /// How many frames the other side may send before it has to wait for permission to go
    /// on (`BS`). 0, the default, is all of them.
    pub block_size: u8,
    /// How long the other side has to wait between frames (`STmin`), up to 127 ms. 0 by
    /// default. The protocol has steps of 100 µs up to 900 µs and of 1 ms from there;
    /// others are rounded up.
    pub separation_time: Duration,
    /// The longest message to receive. Longer ones are refused, which the sender is told.
    /// 4095 bytes by default, which was the limit before the 2016 edition of the standard.
    pub max_receive_len: usize,
    /// How long to wait for the bus to accept a frame (`N_As`, `N_Ar`): 1 s by default.
    /// [`Link`](crate::Link) has no bus and doesn't use it.
    pub send_timeout: Duration,
    /// How long to wait for the other side's permission to go on (`N_Bs`): 1 s by default.
    pub flow_control_timeout: Duration,
    /// How long to wait for the next frame of a message (`N_Cr`): 1 s by default.
    pub consecutive_frame_timeout: Duration,
    /// How many times in a row the other side may ask to wait longer (`N_WFTmax`): 10 by
    /// default.
    pub max_waits: u32,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            format: Format::Classic,
            padding: Some(0xCC),
            block_size: 0,
            separation_time: Duration::ZERO,
            max_receive_len: 4095,
            send_timeout: Duration::from_secs(1),
            flow_control_timeout: Duration::from_secs(1),
            consecutive_frame_timeout: Duration::from_secs(1),
            max_waits: 10,
        }
    }
}

impl Config {
    /// With [`Config::format`].
    #[must_use]
    pub fn with_format(mut self, format: Format) -> Self {
        self.format = format;
        self
    }

    /// With [`Config::padding`].
    #[must_use]
    pub fn with_padding(mut self, padding: impl Into<Option<u8>>) -> Self {
        self.padding = padding.into();
        self
    }

    /// With [`Config::block_size`].
    #[must_use]
    pub fn with_block_size(mut self, block_size: u8) -> Self {
        self.block_size = block_size;
        self
    }

    /// With [`Config::separation_time`].
    #[must_use]
    pub fn with_separation_time(mut self, separation_time: Duration) -> Self {
        self.separation_time = separation_time;
        self
    }

    /// With [`Config::max_receive_len`].
    #[must_use]
    pub fn with_max_receive_len(mut self, max_receive_len: usize) -> Self {
        self.max_receive_len = max_receive_len;
        self
    }

    /// With [`Config::send_timeout`].
    #[must_use]
    pub fn with_send_timeout(mut self, send_timeout: Duration) -> Self {
        self.send_timeout = send_timeout;
        self
    }

    /// With [`Config::flow_control_timeout`].
    #[must_use]
    pub fn with_flow_control_timeout(mut self, flow_control_timeout: Duration) -> Self {
        self.flow_control_timeout = flow_control_timeout;
        self
    }

    /// With [`Config::consecutive_frame_timeout`].
    #[must_use]
    pub fn with_consecutive_frame_timeout(mut self, consecutive_frame_timeout: Duration) -> Self {
        self.consecutive_frame_timeout = consecutive_frame_timeout;
        self
    }

    /// With [`Config::max_waits`].
    #[must_use]
    pub fn with_max_waits(mut self, max_waits: u32) -> Self {
        self.max_waits = max_waits;
        self
    }

    /// The longest frame to send.
    pub(crate) fn tx_dl(&self) -> usize {
        match self.format {
            Format::Classic => 8,
            Format::Fd { max_len, .. } => max_len,
        }
    }

    /// The protocol a bus needs for this.
    pub(crate) fn protocol(&self) -> Protocol {
        match self.format {
            Format::Classic => Protocol::Classic,
            Format::Fd { .. } => Protocol::Fd,
        }
    }

    pub(crate) fn check(&self) -> Result<()> {
        let invalid = |why| Err(Error::new(ErrorKind::InvalidInput, why));
        if self.tx_dl() < 8 || frame::len_to_dlc(self.tx_dl()).is_none() {
            return invalid("the longest frame must have 8, 12, 16, 20, 24, 32, 48 or 64 bytes");
        }
        if self.separation_time > Duration::from_millis(127) {
            return invalid("the separation time must be at most 127 ms");
        }
        Ok(())
    }
}
