//! SAE J1939.

use canbus_j1939::{Config, Name, NameFields, Pgn};
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyDict};

use super::{protocol_error, seconds, wait};
use crate::bus::Bus;
use crate::drop_detached;

/// A message, of up to 1785 bytes.
#[pyclass(frozen, get_all)]
pub(crate) struct J1939Message {
    /// What it is about.
    pgn: u32,
    /// 0 is the most important, 7 the least.
    priority: u8,
    /// The address of the node that sent it.
    source: u8,
    /// The address that it is for. `None` is every node.
    destination: Option<u8>,
    data: Py<PyBytes>,
}

#[pymethods]
impl J1939Message {
    fn __repr__(&self, py: Python<'_>) -> PyResult<String> {
        let destination = self
            .destination
            .map_or("None".to_owned(), |address| address.to_string());
        Ok(format!(
            "J1939Message(pgn={:#x}, priority={}, source={}, destination={destination}, data={})",
            self.pgn,
            self.priority,
            self.source,
            self.data.bind(py).repr()?
        ))
    }
}

/// A node on a J1939 network: it claims an address, and sends and receives messages of up to
/// 1785 bytes. A thread of its own keeps the times, without the GIL.
///
/// It receives from the bus, so nothing else should: open another bus for that.
#[pyclass(frozen)]
pub(crate) struct J1939 {
    /// Only `None` while it is dropped.
    node: Option<canbus_j1939::J1939>,
    /// Python closes it once nothing refers to it.
    _bus: Py<PyAny>,
}

impl J1939 {
    fn call<T: Send>(
        &self,
        py: Python<'_>,
        call: impl FnOnce(&canbus_j1939::J1939) -> canbus::Result<T> + Send,
    ) -> PyResult<T> {
        let node = self.node.as_ref();
        py.detach(|| node.map(call))
            .unwrap_or_else(|| Err(super::no_python()))
            .map_err(|e| protocol_error(py, e))
    }
}

fn to_pgn(py: Python<'_>, raw: u32) -> PyResult<Pgn> {
    Pgn::new(raw).map_err(|e| protocol_error(py, e.into()))
}

#[pymethods]
impl J1939 {
    /// Waits until the node has its address. Without one, it only listens to messages for
    /// every node.
    ///
    /// `name` is its NAME, as from `j1939.name`. `broadcast_interval` is the time between the
    /// frames of a long message to every node, in seconds.
    #[new]
    #[pyo3(signature = (bus, name, address=None, *, broadcast_interval=None,
                        packets_per_block=None))]
    fn new(
        py: Python<'_>,
        bus: &Bound<'_, PyAny>,
        name: u64,
        address: Option<u8>,
        broadcast_interval: Option<f64>,
        packets_per_block: Option<u8>,
    ) -> PyResult<Self> {
        let python_bus = bus.clone().unbind();
        let bus = Bus::of(bus)?;
        let mut config = Config::default().with_address(address);
        if let Some(interval) = broadcast_interval {
            config = config.with_broadcast_interval(seconds(interval)?);
        }
        if let Some(packets) = packets_per_block {
            config = config.with_packets_per_block(packets);
        }
        let open = || {
            let bus: std::sync::Arc<dyn canbus::Bus> = std::sync::Arc::new(bus);
            canbus_j1939::J1939::open(bus, Name::from_raw(name), config)
        };
        let node = py.detach(open).map_err(|e| protocol_error(py, e))?;
        Ok(Self {
            node: Some(node),
            _bus: python_bus,
        })
    }

    /// The node's address. `None` if it has none, or lost it.
    #[getter]
    fn address(&self, py: Python<'_>) -> PyResult<Option<u8>> {
        self.call(py, |node| Ok(node.address()))
    }

    /// Claims an address, such as after another node took the one before.
    fn claim(&self, py: Python<'_>, address: u8) -> PyResult<()> {
        self.call(py, |node| node.claim(address))
    }

    /// The addresses and NAMEs of the other nodes that were heard of.
    fn others(&self, py: Python<'_>) -> PyResult<Vec<(u8, u64)>> {
        self.call(py, |node| {
            let others = node.others().into_iter();
            Ok(others
                .map(|(address, name)| (address, name.as_raw()))
                .collect())
        })
    }

    /// How many received messages were dropped as nobody took them, and how many were not
    /// received to their end.
    fn stats(&self, py: Python<'_>) -> PyResult<(u64, u64)> {
        self.call(py, |node| {
            let stats = node.stats();
            Ok((stats.dropped, stats.incomplete))
        })
    }

    /// Sends a message, to every node if there is no `destination`. A longer one to a single
    /// node has arrived there when this returns.
    #[pyo3(signature = (pgn, data, destination=None, priority=6))]
    fn send(
        &self,
        py: Python<'_>,
        pgn: u32,
        data: Vec<u8>,
        destination: Option<u8>,
        priority: u8,
    ) -> PyResult<()> {
        let mut message = canbus_j1939::J1939Message::new(to_pgn(py, pgn)?, data);
        if let Some(address) = destination {
            message = message.with_destination(address);
        }
        let message = message.with_priority(priority);
        self.call(py, |node| node.send(&message))
    }

    /// Asks a node, or every node, for a message.
    #[pyo3(signature = (pgn, destination=None))]
    fn request(&self, py: Python<'_>, pgn: u32, destination: Option<u8>) -> PyResult<()> {
        let pgn = to_pgn(py, pgn)?;
        self.call(py, |node| node.request(pgn, destination))
    }

    /// The next message for this node or every node, or `None` if there is none for `timeout`
    /// seconds. Without one, this waits forever.
    #[pyo3(signature = (timeout=None))]
    fn recv(&self, py: Python<'_>, timeout: Option<f64>) -> PyResult<Option<J1939Message>> {
        let node = self.node.as_ref();
        let message = wait(py, timeout, |slice| match node {
            Some(node) => node.recv(Some(slice)),
            None => Ok(None),
        })?;
        Ok(message.map(|message| J1939Message {
            pgn: message.pgn.as_raw(),
            priority: message.priority,
            source: message.source,
            destination: message.destination,
            data: PyBytes::new(py, &message.data).unbind(),
        }))
    }
}

impl Drop for J1939 {
    fn drop(&mut self) {
        if let Some(node) = self.node.take() {
            drop_detached(node);
        }
    }
}

/// The NAME of a node from its fields. All are 0 or false if left out.
#[pyfunction]
#[pyo3(signature = (*, identity_number=0, manufacturer_code=0, ecu_instance=0,
                    function_instance=0, function=0, vehicle_system=0,
                    vehicle_system_instance=0, industry_group=0,
                    arbitrary_address_capable=false))]
#[allow(clippy::too_many_arguments)] // they have names in Python
pub(crate) fn j1939_name(
    py: Python<'_>,
    identity_number: u32,
    manufacturer_code: u16,
    ecu_instance: u8,
    function_instance: u8,
    function: u8,
    vehicle_system: u8,
    vehicle_system_instance: u8,
    industry_group: u8,
    arbitrary_address_capable: bool,
) -> PyResult<u64> {
    let name = Name::new(NameFields {
        arbitrary_address_capable,
        industry_group,
        vehicle_system_instance,
        vehicle_system,
        function,
        function_instance,
        ecu_instance,
        manufacturer_code,
        identity_number,
    });
    name.map(Name::as_raw)
        .map_err(|e| protocol_error(py, e.into()))
}

/// The fields of a NAME.
#[pyfunction]
pub(crate) fn j1939_name_fields(py: Python<'_>, name: u64) -> PyResult<Bound<'_, PyDict>> {
    let fields = Name::from_raw(name).fields();
    let dict = PyDict::new(py);
    dict.set_item("identity_number", fields.identity_number)?;
    dict.set_item("manufacturer_code", fields.manufacturer_code)?;
    dict.set_item("ecu_instance", fields.ecu_instance)?;
    dict.set_item("function_instance", fields.function_instance)?;
    dict.set_item("function", fields.function)?;
    dict.set_item("vehicle_system", fields.vehicle_system)?;
    dict.set_item("vehicle_system_instance", fields.vehicle_system_instance)?;
    dict.set_item("industry_group", fields.industry_group)?;
    dict.set_item(
        "arbitrary_address_capable",
        fields.arbitrary_address_capable,
    )?;
    Ok(dict)
}
