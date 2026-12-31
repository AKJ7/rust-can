//! The options that say which bus to open, which are python-can's.

use std::sync::Arc;
use std::time::Duration;

use canbus::{Bus, BusConfig, ConfigLoader, Filter, Result, Value};
use clap::Args;

/// Which bus to use, and how.
#[derive(Debug, Clone, Default, Args)]
#[command(next_help_heading = "Bus")]
pub(crate) struct BusArgs {
    /// The kind of adapter, such as socketcan or pcan. Without it, the configuration files
    /// say so
    #[arg(short, long)]
    interface: Option<String>,

    /// The channel, such as can0. It depends on the interface
    #[arg(short, long)]
    channel: Option<String>,

    /// The bitrate, such as 500000 or 500k
    #[arg(short, long)]
    bitrate: Option<String>,

    /// Use CAN FD
    #[arg(long)]
    fd: bool,

    /// The bitrate of CAN FD data, such as 2M. Implies --fd
    #[arg(long, alias = "data_bitrate", value_name = "BITRATE")]
    data_bitrate: Option<String>,

    /// Bit timing by python-can's names, such as `f_clock=8000000 brp=1 tseg1=5 …`
    #[arg(long, num_args = 1.., value_name = "NAME=VALUE", value_parser = pair)]
    timing: Vec<(String, String)>,

    /// Only receive identifiers that match a mask, both in hex: 100:7FF. Several can be
    /// given
    #[arg(long, num_args = 1.., value_name = "ID:MASK", value_parser = filter)]
    filter: Vec<Filter>,

    /// Also receive what this program sends
    #[arg(long, alias = "receive_own_messages")]
    receive_own_messages: bool,

    /// The application in Vector Hardware Config whose channels to use
    #[arg(long, alias = "app_name", value_name = "NAME")]
    app_name: Option<String>,

    /// The section of the configuration files to read
    #[arg(long, value_name = "SECTION")]
    config: Option<String>,

    /// Other options of the interface, by python-can's names, such as `serial=1234`
    #[arg(short = 'o', long, alias = "bus_kwargs", num_args = 1.., value_name = "NAME=VALUE", value_parser = pair)]
    bus_kwargs: Vec<(String, String)>,
}

/// Options that take several values, as python-can's do, also take what was meant to follow.
const SEPARATE: &str = " (if this is not meant for this option, put `--` before it)";

pub(crate) fn pair(text: &str) -> std::result::Result<(String, String), String> {
    match text.split_once('=') {
        Some((name, value)) if !name.is_empty() => Ok((name.replace('-', "_"), value.to_owned())),
        _ => Err(format!("it has to be NAME=VALUE{SEPARATE}")),
    }
}

pub(crate) fn filter(text: &str) -> std::result::Result<Filter, String> {
    let hex = |text: &str| {
        let digits = text.trim_start_matches("0x");
        u32::from_str_radix(digits, 16).map_err(|_| format!("`{text}` is not a hex number"))
    };
    if text.contains('~') {
        return Err("filters that exclude identifiers are not supported".into());
    }
    let (id, mask) = text
        .split_once(':')
        .ok_or_else(|| format!("it has to be ID:MASK{SEPARATE}"))?;
    Ok(Filter::any(hex(id)?, hex(mask)?))
}

impl BusArgs {
    pub(crate) fn config(&self) -> Result<BusConfig> {
        let mut loader = ConfigLoader::new();
        if let Some(section) = &self.config {
            loader = loader.context(section);
        }
        let texts = [
            ("interface", &self.interface),
            ("channel", &self.channel),
            ("bitrate", &self.bitrate),
            ("data_bitrate", &self.data_bitrate),
            ("app_name", &self.app_name),
        ];
        for (key, value) in texts {
            if let Some(value) = value {
                loader = loader.set(key, value.as_str());
            }
        }
        if self.fd || self.data_bitrate.is_some() {
            loader = loader.set("fd", true);
        }
        if self.receive_own_messages {
            loader = loader.set("receive_own_messages", true);
        }
        for (name, value) in &self.timing {
            loader = loader.set(name, Value::from_text(&value.replace('_', "")));
        }
        for (name, value) in &self.bus_kwargs {
            loader = loader.set(name, Value::from_text(value));
        }
        loader.load()
    }

    pub(crate) fn open(&self) -> Result<Arc<dyn Bus>> {
        self.open_own().map(Into::into)
    }

    pub(crate) fn open_own(&self) -> Result<Box<dyn Bus>> {
        let bus = self.config()?.open().map_err(crate::detect::hint)?;
        if !self.filter.is_empty() {
            bus.set_filters(&self.filter)?;
            // Those that came before the filter was set.
            while bus.recv(Some(Duration::ZERO))?.is_some() {}
        }
        let info = bus.info();
        log::info!("opened {} {}", info.interface, info.channel);
        Ok(bus)
    }
}
