//! Measuring and calibrating by name, with XCP and CCP.

use canbus_xcp::{CanConfig, Signal, Table, Transport, Xcp, ccp};

use crate::access::{Memory, MemoryResult};
use crate::error::{A2lError, Result};
use crate::interface::{CcpSettings, XcpOnCan};
use crate::model::{A2l, Measurement};
use crate::value::Value;

impl<T: Transport> Memory for Xcp<T> {
    fn read(&mut self, address: u32, extension: u8, len: usize) -> MemoryResult<Vec<u8>> {
        Ok(self.read_at(address, extension, len)?)
    }

    fn write(&mut self, address: u32, extension: u8, data: &[u8]) -> MemoryResult<()> {
        Ok(self.write_at(address, extension, data)?)
    }

    fn granularity(&self) -> usize {
        self.info().granularity
    }

    fn big_endian(&self) -> bool {
        self.info().big_endian
    }
}

impl<T: Transport> Memory for ccp::Ccp<T> {
    fn read(&mut self, address: u32, extension: u8, len: usize) -> MemoryResult<Vec<u8>> {
        Ok(self.read_at(address, extension, len)?)
    }

    fn write(&mut self, address: u32, extension: u8, data: &[u8]) -> MemoryResult<()> {
        Ok(self.write_at(address, extension, data)?)
    }
}

impl XcpOnCan {
    /// The same for [`canbus_xcp::Can`]. CAN FD frames change to the higher bitrate if the file
    /// has one.
    pub fn config(&self) -> CanConfig {
        let mut config = CanConfig::new(self.master, self.slave);
        if self.fd {
            config = config.with_fd(self.data_bitrate.is_some());
        }
        for (_, id) in &self.lists {
            if *id != self.slave && !config.daq.contains(id) {
                config = config.with_daq(*id);
            }
        }
        config
    }
}

impl CcpSettings {
    /// The same for [`canbus_xcp::Can`] and [`ccp::Ccp`].
    ///
    /// # Errors
    ///
    /// [`A2lError::Unknown`] if the file doesn't have the identifiers.
    pub fn config(&self) -> Result<(CanConfig, ccp::Config)> {
        let ids = self.master.zip(self.slave);
        let (master, slave) = ids.ok_or_else(|| A2lError::Unknown("TP_BLOB".to_owned()))?;
        let mut config = ccp::Config::new(self.station);
        config.big_endian = self.big_endian.unwrap_or(false);
        Ok((CanConfig::new(master, slave), config))
    }

    /// The list for an event, for [`ccp::Ccp::measure_with`]: the one that the file has for it,
    /// or else the first that is for any event, or else 0.
    pub fn list_for(&self, event: u16) -> u8 {
        let find = |wanted| {
            let mut lists = self.lists.iter();
            lists.find(|(_, raster)| *raster == wanted).map(|(n, _)| *n)
        };
        find(Some(event)).or_else(|| find(None)).unwrap_or(0)
    }
}

impl Measurement {
    /// To measure it with [`Xcp::measure`], at its usual event if the file has one, and else at
    /// event 0.
    ///
    /// # Errors
    ///
    /// [`A2lError::Unsupported`] if it isn't in the memory.
    pub fn signal(&self) -> Result<Signal> {
        let address = self
            .address
            .ok_or_else(|| A2lError::Unsupported(format!("{} isn't in the memory", self.name)))?;
        let event = self.events.first().copied().unwrap_or(0);
        let signal = Signal::new(&self.name, address, self.size());
        Ok(signal.with_extension(self.extension).at(event))
    }
}

impl A2l {
    /// How to reach the control unit by XCP on CAN. It is the first way, if there are several.
    ///
    /// # Errors
    ///
    /// [`A2lError::Unknown`] if the file doesn't say.
    pub fn xcp_on_can(&self) -> Result<CanConfig> {
        let can = self.xcp().and_then(|xcp| xcp.can.first());
        can.map(XcpOnCan::config)
            .ok_or_else(|| A2lError::Unknown("XCP_ON_CAN".to_owned()))
    }

    /// To measure these with [`Xcp::measure`], all at the same event. Those of
    /// [`Measurement::signal`] have their usual one.
    ///
    /// # Errors
    ///
    /// [`A2lError::Unknown`], and those of [`Measurement::signal`].
    pub fn signals(&self, names: &[&str], event: u16) -> Result<Vec<Signal>> {
        let signals = names.iter().map(|name| self.measurement(name)?.signal());
        signals
            .map(|signal| signal.map(|signal| signal.at(event)))
            .collect()
    }

    /// The values of a measurement in what [`canbus_xcp::Daq::record`] gave. `big_endian` is that
    /// of the slave, which is used if the file doesn't say.
    ///
    /// # Errors
    ///
    /// [`A2lError::Unknown`] if it wasn't measured, and [`A2lError::Value`].
    pub fn column(&self, tables: &[Table], name: &str, big_endian: bool) -> Result<Vec<Value>> {
        let mut columns = tables.iter().flat_map(|table| &table.columns);
        let column = columns.find(|column| column.name == name);
        let column = column.ok_or_else(|| A2lError::Unknown(name.to_owned()))?;
        let big_endian = self.big_endian().unwrap_or(big_endian);
        self.measurement(name)?.values(&column.bytes, big_endian)
    }
}
