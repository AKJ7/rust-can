//! Describing which bus to open: [`BusConfig`], and loading one from files and the
//! environment as python-can does.

use std::collections::BTreeMap;
use std::str::FromStr;

mod ini;
mod loader;
mod value;

pub use loader::ConfigLoader;
pub use value::{Options, Value};

use crate::{BitTiming, BitTimingFd, Bus, Error, ErrorKind, Result};

/// CAN FD settings. Having any at all asks for a CAN FD bus.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub struct FdConfig {
    /// The data phase bitrate, in bit/s. Some backends don't need it, because the
    /// bitrate is set outside the program.
    pub data_bitrate: Option<u32>,
}

impl FdConfig {
    /// Settings with this data phase bitrate, in bit/s, or `None`.
    pub fn new(data_bitrate: impl Into<Option<u32>>) -> Self {
        Self {
            data_bitrate: data_bitrate.into(),
        }
    }
}

/// An exact bit timing, for when a bitrate alone is not enough.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Timing {
    /// For a classic bus.
    Classic(BitTiming),
    /// For a CAN FD bus.
    Fd(BitTimingFd),
}

/// Which bus to open, and how.
///
/// ```
/// use canbus::{BusConfig, FdConfig};
///
/// let config = BusConfig::new("virtual", "demo")
///     .with_bitrate(500_000)
///     .with_fd(FdConfig::new(2_000_000));
/// // The same, as a command line would give it:
/// assert_eq!("virtual:demo@500k/2M".parse::<BusConfig>()?, config);
/// # Ok::<(), canbus::Error>(())
/// ```
///
/// # Text form
///
/// `interface[:channel][@bitrate[/data_bitrate]]`. Bitrates are in bit/s, or have a
/// `k` or `M` suffix. A data bitrate asks for CAN FD. The channel may contain `:` but
/// not `@`; build a `BusConfig` directly for a channel that does.
#[derive(Debug, Clone, PartialEq, Default)]
#[non_exhaustive]
pub struct BusConfig {
    /// The backend, by python-can's interface name: `virtual`, `socketcan`, `pcan`, …
    pub interface: String,
    /// The channel, in whatever form the backend names them. Empty for the backend's
    /// default.
    pub channel: String,
    /// The (nominal) bitrate, in bit/s.
    pub bitrate: Option<u32>,
    /// Asks for a CAN FD bus.
    pub fd: Option<FdConfig>,
    /// An exact bit timing. It wins over the bitrates.
    pub timing: Option<Timing>,
    /// Whether to receive the frames this bus sends, with
    /// [`Direction::Tx`](crate::Direction::Tx).
    pub receive_own_messages: bool,
    /// Backend-specific options, by python-can's names. Backends read them with
    /// [`Options`].
    pub extra: BTreeMap<String, Value>,
}

impl BusConfig {
    /// A configuration with only an interface and a channel.
    pub fn new(interface: impl Into<String>, channel: impl Into<String>) -> Self {
        Self {
            interface: interface.into(),
            channel: channel.into(),
            ..Self::default()
        }
    }

    /// A virtual bus on the given channel. (`virtual` is a reserved word.)
    pub fn virtual_(channel: impl Into<String>) -> Self {
        Self::new("virtual", channel)
    }

    /// With [`BusConfig::channel`].
    #[must_use]
    pub fn with_channel(mut self, channel: impl Into<String>) -> Self {
        self.channel = channel.into();
        self
    }

    /// With [`BusConfig::bitrate`].
    #[must_use]
    pub fn with_bitrate(mut self, bitrate: impl Into<Option<u32>>) -> Self {
        self.bitrate = bitrate.into();
        self
    }

    /// With [`BusConfig::fd`].
    #[must_use]
    pub fn with_fd(mut self, fd: impl Into<Option<FdConfig>>) -> Self {
        self.fd = fd.into();
        self
    }

    /// With [`BusConfig::timing`].
    #[must_use]
    pub fn with_timing(mut self, timing: impl Into<Option<Timing>>) -> Self {
        self.timing = timing.into();
        self
    }

    /// With [`BusConfig::receive_own_messages`].
    #[must_use]
    pub fn with_receive_own_messages(mut self, receive_own_messages: bool) -> Self {
        self.receive_own_messages = receive_own_messages;
        self
    }

    /// With a backend-specific option.
    #[must_use]
    pub fn with_extra(mut self, key: impl Into<String>, value: impl Into<Value>) -> Self {
        self.extra.insert(key.into(), value.into());
        self
    }

    /// The nominal bitrate, from [`BusConfig::timing`] or [`BusConfig::bitrate`].
    pub fn nominal_bitrate(&self) -> Option<u32> {
        match &self.timing {
            Some(Timing::Classic(t)) => Some(t.bitrate()),
            Some(Timing::Fd(t)) => Some(t.nom_bitrate()),
            None => self.bitrate,
        }
    }

    /// The data phase bitrate, from [`BusConfig::timing`] or [`BusConfig::fd`].
    pub fn data_bitrate(&self) -> Option<u32> {
        match &self.timing {
            Some(Timing::Fd(t)) => Some(t.data_bitrate()),
            _ => self.fd.and_then(|fd| fd.data_bitrate),
        }
    }

    /// Whether a CAN FD bus is asked for, by [`BusConfig::fd`] or an FD
    /// [`BusConfig::timing`].
    pub fn is_fd(&self) -> bool {
        self.fd.is_some() || matches!(self.timing, Some(Timing::Fd(_)))
    }

    /// Opens the bus. The same as [`open`](crate::open).
    ///
    /// # Errors
    ///
    /// See [`open`](crate::open).
    pub fn open(&self) -> Result<Box<dyn Bus>> {
        crate::registry::open_config(self)
    }
}

/// Parses a bitrate: digits, with an optional fraction and `k` or `M` suffix.
fn parse_bitrate(text: &str) -> Option<u32> {
    let (number, scale) = match text.strip_suffix(['k', 'K']) {
        Some(n) => (n, 1e3),
        None => match text.strip_suffix('M') {
            Some(n) => (n, 1e6),
            None => (text, 1.0),
        },
    };
    if !number.chars().all(|c| c.is_ascii_digit() || c == '.') {
        return None;
    }
    let rate = (number.parse::<f64>().ok()? * scale).round();
    if !(1.0..=f64::from(u32::MAX)).contains(&rate) {
        return None;
    }
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)] // checked above
    Some(rate as u32)
}

impl FromStr for BusConfig {
    type Err = Error;

    fn from_str(s: &str) -> Result<Self> {
        let invalid = |what: String| {
            Error::new(
                ErrorKind::InvalidInput,
                format!("`{s}`: {what} (expected interface:channel@bitrate)"),
            )
        };
        let bitrate = |text: &str| {
            parse_bitrate(text).ok_or_else(|| invalid(format!("`{text}` is not a bitrate")))
        };

        let (name, rates) = match s.rsplit_once('@') {
            Some((name, rates)) => (name, Some(rates)),
            None => (s, None),
        };
        let (interface, channel) = name.split_once(':').unwrap_or((name, ""));
        if interface.is_empty() {
            return Err(invalid("no interface".into()));
        }
        let mut config = Self::new(interface, channel);
        if let Some(rates) = rates {
            let (nominal, data) = match rates.split_once('/') {
                Some((nominal, data)) => (nominal, Some(data)),
                None => (rates, None),
            };
            config.bitrate = Some(bitrate(nominal)?);
            if let Some(data) = data {
                config.fd = Some(FdConfig {
                    data_bitrate: Some(bitrate(data)?),
                });
            }
        }
        Ok(config)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn text_form() {
        let c: BusConfig = "pcan:PCAN_USBBUS1@500k".parse().unwrap();
        assert_eq!((&*c.interface, &*c.channel), ("pcan", "PCAN_USBBUS1"));
        assert_eq!((c.bitrate, c.fd), (Some(500_000), None));

        let c: BusConfig = "slcan:socket://host:3000@83.333k".parse().unwrap();
        assert_eq!(c.channel, "socket://host:3000");
        assert_eq!(c.bitrate, Some(83_333));

        assert_eq!(
            "virtual".parse::<BusConfig>().unwrap(),
            BusConfig::virtual_("")
        );

        for bad in [
            "",
            ":can0",
            "pcan:x@",
            "pcan:x@fast",
            "pcan:x@0",
            "pcan:x@-5",
            "pcan:x@inf",
            "pcan:x@5G",
            "pcan:x@5000M",
            "pcan:x@500k/",
            "pcan:x@.",
        ] {
            let err = bad.parse::<BusConfig>().unwrap_err();
            assert_eq!(err.kind(), ErrorKind::InvalidInput, "{bad}");
        }
    }
}
