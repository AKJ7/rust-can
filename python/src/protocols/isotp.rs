//! ISO-TP.

use std::sync::{Mutex, PoisonError};

use canbus::{Bus as _, Id, IdExt as _, Protocol, id};
use canbus_isotp::{Config, Format};
use pyo3::exceptions::{PyTypeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyDict};

use super::{protocol_error, seconds, wait};
use crate::bus::Bus;
use crate::shared::SharedBus;

/// An identifier. Without `extended`, those above 0x7FF are extended.
pub(super) fn to_id(raw: u32, extended: Option<bool>) -> PyResult<Id> {
    let result = if extended.unwrap_or(raw > 0x7FF) {
        id::extended(raw)
    } else {
        id::standard(u16::try_from(raw).unwrap_or(u16::MAX))
    };
    result.map_err(|e| PyValueError::new_err(e.to_string()))
}

/// The identifiers of a connection, and what else its frames start with.
///
/// Identifiers above 0x7FF are extended, unless `extended_id` says otherwise.
#[pyclass(frozen)]
pub(crate) struct Address(pub(super) canbus_isotp::Address);

#[pymethods]
impl Address {
    /// Only identifiers: `tx` to send with, and `rx` to receive.
    #[staticmethod]
    #[pyo3(signature = (tx, rx, extended_id=None))]
    fn normal(tx: u32, rx: u32, extended_id: Option<bool>) -> PyResult<Self> {
        let (tx, rx) = (to_id(tx, extended_id)?, to_id(rx, extended_id)?);
        Ok(Self(canbus_isotp::Address::normal(tx, rx)))
    }

    /// Extended identifiers with the addresses of both nodes: `18DA<target><source>`.
    #[staticmethod]
    fn normal_fixed(source: u8, target: u8) -> Self {
        Self(canbus_isotp::Address::normal_fixed(source, target))
    }

    /// The first byte of each frame is the address of the node that gets it.
    #[staticmethod]
    #[pyo3(signature = (tx, rx, source, target, extended_id=None))]
    fn extended(
        tx: u32,
        rx: u32,
        source: u8,
        target: u8,
        extended_id: Option<bool>,
    ) -> PyResult<Self> {
        let (tx, rx) = (to_id(tx, extended_id)?, to_id(rx, extended_id)?);
        Ok(Self(canbus_isotp::Address::extended(
            tx, rx, source, target,
        )))
    }

    /// The first byte of each frame is an address extension.
    #[staticmethod]
    #[pyo3(signature = (tx, rx, extension, extended_id=None))]
    fn mixed(tx: u32, rx: u32, extension: u8, extended_id: Option<bool>) -> PyResult<Self> {
        let (tx, rx) = (to_id(tx, extended_id)?, to_id(rx, extended_id)?);
        Ok(Self(canbus_isotp::Address::mixed(tx, rx, extension)))
    }

    /// Extended identifiers with the addresses of both nodes, `18CE<target><source>`, and an
    /// address extension in the first byte.
    #[staticmethod]
    fn mixed_fixed(source: u8, target: u8, extension: u8) -> Self {
        Self(canbus_isotp::Address::mixed_fixed(
            source, target, extension,
        ))
    }

    /// The identifier to send with.
    #[getter]
    fn tx(&self) -> u32 {
        self.0.tx().as_raw()
    }

    /// The identifier to receive.
    #[getter]
    fn rx(&self) -> u32 {
        self.0.rx().as_raw()
    }

    fn __repr__(&self) -> String {
        format!("Address(tx={:#x}, rx={:#x})", self.tx(), self.rx())
    }
}

/// The settings of a connection from Python's keyword arguments, which are the same wherever
/// one is opened.
pub(super) fn to_config(bus: &SharedBus, options: Option<&Bound<'_, PyDict>>) -> PyResult<Config> {
    let mut config = Config::default();
    let (mut fd, mut max_len, mut brs) = (false, 64, true);
    for (key, value) in options.into_iter().flatten() {
        let key: String = key.extract()?;
        // As if it had been left out. For the padding, it means that there is none.
        if value.is_none() && key != "padding" {
            continue;
        }
        match key.as_str() {
            "fd" => fd = value.extract()?,
            "frame_length" => max_len = value.extract()?,
            "brs" => brs = value.extract()?,
            "padding" => config = config.with_padding(value.extract::<Option<u8>>()?),
            "block_size" => config = config.with_block_size(value.extract()?),
            "separation_time" => {
                config = config.with_separation_time(seconds(value.extract()?)?);
            }
            "max_receive_length" => config = config.with_max_receive_len(value.extract()?),
            _ => {
                return Err(PyTypeError::new_err(format!("there is no option `{key}`")));
            }
        }
    }
    if fd {
        if bus.info().protocol == Protocol::Classic {
            return Err(PyValueError::new_err("the bus was not opened with CAN FD"));
        }
        config = config.with_format(Format::Fd { max_len, brs });
    }
    Ok(config)
}

/// The connection of a bus with an address.
pub(super) fn connect(
    bus: SharedBus,
    address: &Address,
    config: Config,
) -> canbus::Result<canbus_isotp::IsoTp> {
    canbus_isotp::IsoTp::new(Box::new(bus), address.0, config)
}

/// A connection to one node, with messages of up to 4 GB.
///
/// It receives from the bus, so nothing else should: open another bus for that. It also sets
/// the filters of the bus.
#[pyclass(frozen)]
pub(crate) struct IsoTp {
    link: Mutex<canbus_isotp::IsoTp>,
    /// Python closes it once nothing refers to it.
    _bus: Py<PyAny>,
}

#[pymethods]
impl IsoTp {
    /// Options: `fd` for CAN FD, with `frame_length` (64) and `brs` (true); `padding`, a byte,
    /// or `None` for none; `block_size` and `separation_time` (seconds) to ask the other node for;
    /// and `max_receive_length`.
    #[new]
    #[pyo3(signature = (bus, address, **options))]
    fn new(
        py: Python<'_>,
        bus: &Bound<'_, PyAny>,
        address: &Bound<'_, Address>,
        options: Option<&Bound<'_, PyDict>>,
    ) -> PyResult<Self> {
        let python_bus = bus.clone().unbind();
        let bus = Bus::of(bus)?;
        let config = to_config(&bus, options)?;
        let address = address.get();
        let link = py
            .detach(|| connect(bus, address, config))
            .map_err(|e| protocol_error(py, e))?;
        Ok(Self {
            link: Mutex::new(link),
            _bus: python_bus,
        })
    }

    /// Sends a message, and waits until the other node has it.
    #[allow(clippy::needless_pass_by_value)] // which pyo3 needs
    fn send(&self, py: Python<'_>, data: Vec<u8>) -> PyResult<()> {
        py.detach(|| {
            let mut link = self.link.lock().unwrap_or_else(PoisonError::into_inner);
            link.send(&data)
        })
        .map_err(|e| protocol_error(py, e))
    }

    /// The next message, or `None` if there is none for `timeout` seconds. Without one, this
    /// waits forever.
    #[pyo3(signature = (timeout=None))]
    fn recv<'py>(
        &self,
        py: Python<'py>,
        timeout: Option<f64>,
    ) -> PyResult<Option<Bound<'py, PyBytes>>> {
        let message = wait(py, timeout, |slice| {
            let mut link = self.link.lock().unwrap_or_else(PoisonError::into_inner);
            link.recv(Some(slice))
        })?;
        Ok(message.map(|message| PyBytes::new(py, &message)))
    }
}
