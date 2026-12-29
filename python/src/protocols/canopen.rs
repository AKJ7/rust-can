//! `CANopen`.

use std::sync::Arc;

use canbus::IdExt as _;
use canbus_canopen::{
    Access, Eds, Identity, LssAddress, LssReply, LssRequest, Mapping, MasterConfig, MasterEvent,
    NmtCommand, NmtState, Node, NodeConfig, NodeEvent, NodeId, PdoConfig, PdoKind, SdoMode,
    TimeOfDay,
};
use pyo3::IntoPyObjectExt as _;
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyTuple};

use super::isotp::to_id;
use super::{no_python, protocol_error, seconds, wait};
use crate::bus::Bus;
use crate::drop_detached;

/// A PDO's identifier, whether that is extended, whether the PDO is used, its transmission
/// type, inhibit time, event timer, SYNC start value, and the objects in it, each with its
/// index, sub-index and length in bits.
type PythonPdo = (
    u32,
    bool,
    bool,
    u8,
    Option<u16>,
    Option<u16>,
    Option<u8>,
    Vec<(u16, u8, u8)>,
);

/// An object: its index, sub-index, name, data type, whether it can be written, and its value.
type PythonObject = (u16, u8, String, u16, bool, Py<PyBytes>);

fn to_node(py: Python<'_>, id: u8) -> PyResult<NodeId> {
    NodeId::new(id).map_err(|e| protocol_error(py, e.into()))
}

fn to_command(raw: u8) -> PyResult<NmtCommand> {
    NmtCommand::from_raw(raw).ok_or_else(|| PyValueError::new_err("there is no such command"))
}

fn to_kind(transmit: bool) -> PdoKind {
    if transmit {
        PdoKind::Transmit
    } else {
        PdoKind::Receive
    }
}

fn to_mode(block: bool) -> SdoMode {
    if block {
        SdoMode::Block
    } else {
        SdoMode::Normal
    }
}

fn to_eds(data: &[u8]) -> PyResult<Eds> {
    Eds::from_bytes(data).map_err(|e| PyValueError::new_err(e.to_string()))
}

/// The objects in an EDS or DCF.
#[pyfunction]
pub(crate) fn canopen_objects(py: Python<'_>, eds: &[u8]) -> PyResult<Vec<PythonObject>> {
    let eds = to_eds(eds)?;
    let mut found = Vec::new();
    for (index, object) in eds.objects.objects() {
        for (&subindex, entry) in &object.entries {
            let value = PyBytes::new(py, &entry.value).unbind();
            let kind = entry.data_type.index();
            let writable = !matches!(entry.access, Access::ReadOnly | Access::Const);
            found.push((index, subindex, entry.name.clone(), kind, writable, value));
        }
    }
    Ok(found)
}

/// Something that happened on the network or a device: what, to which node, and its value.
#[pyclass(frozen, get_all)]
pub(crate) struct CanOpenEvent {
    kind: &'static str,
    node: Option<u8>,
    value: Py<PyAny>,
}

#[pymethods]
impl CanOpenEvent {
    fn __repr__(&self, py: Python<'_>) -> PyResult<String> {
        let node = self.node.map_or("None".to_owned(), |node| node.to_string());
        let value = self.value.bind(py).repr()?;
        Ok(format!(
            "CanOpenEvent(kind='{}', node={node}, value={value})",
            self.kind
        ))
    }
}

impl CanOpenEvent {
    fn new<'py>(
        py: Python<'py>,
        kind: &'static str,
        node: Option<NodeId>,
        value: impl IntoPyObject<'py>,
    ) -> PyResult<Self> {
        Ok(Self {
            kind,
            node: node.map(NodeId::as_raw),
            value: value.into_py_any(py)?,
        })
    }

    fn of_master(py: Python<'_>, event: MasterEvent) -> PyResult<Option<Self>> {
        let nothing = || py.None();
        let event = match event {
            MasterEvent::BootUp(node) => Self::new(py, "boot_up", Some(node), nothing()),
            MasterEvent::StateChanged(node, state) => {
                Self::new(py, "state", Some(node), state.as_raw())
            }
            MasterEvent::Lost(node) => Self::new(py, "lost", Some(node), nothing()),
            MasterEvent::Emergency(node, emergency) => {
                let data = PyBytes::new(py, &emergency.data);
                let value = (emergency.code, emergency.register, data);
                Self::new(py, "emergency", Some(node), value)
            }
            MasterEvent::Pdo { id, data } => {
                let value = (id.as_raw(), PyBytes::new(py, &data));
                Self::new(py, "pdo", None, value)
            }
            MasterEvent::Sync(counter) => Self::new(py, "sync", None, counter),
            MasterEvent::Time(time) => Self::new(py, "time", None, to_unix(time)),
            _ => return Ok(None),
        };
        event.map(Some)
    }

    fn of_node(py: Python<'_>, event: &NodeEvent) -> PyResult<Option<Self>> {
        let nothing = || py.None();
        let event = match *event {
            NodeEvent::StateChanged(state) => Self::new(py, "state", None, state.as_raw()),
            NodeEvent::Reset { application } => Self::new(py, "reset", None, application),
            NodeEvent::Written { index, subindex } => {
                Self::new(py, "written", None, (index, subindex))
            }
            NodeEvent::PdoReceived(number) => Self::new(py, "pdo", None, number),
            NodeEvent::PdoTimeout(number) => Self::new(py, "pdo_timeout", None, number),
            NodeEvent::Sync(counter) => Self::new(py, "sync", None, counter),
            NodeEvent::Time(time) => Self::new(py, "time", None, to_unix(time)),
            NodeEvent::HeartbeatLost(node) => {
                Self::new(py, "heartbeat_lost", Some(node), nothing())
            }
            NodeEvent::HeartbeatBack(node) => {
                Self::new(py, "heartbeat_back", Some(node), nothing())
            }
            NodeEvent::GuardingLost => Self::new(py, "guarding_lost", None, nothing()),
            NodeEvent::Save => Self::new(py, "save", None, nothing()),
            NodeEvent::LssStore(node) => Self::new(py, "lss_store", None, node.map(NodeId::as_raw)),
            NodeEvent::LssBitrate(bitrate) => Self::new(py, "lss_bitrate", None, bitrate),
            _ => return Ok(None),
        };
        event.map(Some)
    }
}

fn to_unix(time: TimeOfDay) -> f64 {
    time.to_unix().as_secs_f64()
}

/// The controlling side of a network.
#[pyclass(frozen)]
pub(crate) struct Network {
    /// Only `None` while it is dropped.
    network: Option<canbus_canopen::Network>,
    /// Python closes it once nothing refers to it.
    _bus: Py<PyAny>,
}

impl Network {
    fn get(&self, py: Python<'_>) -> PyResult<&canbus_canopen::Network> {
        let network = self.network.as_ref();
        network.ok_or_else(|| protocol_error(py, no_python()))
    }
}

#[pymethods]
impl Network {
    #[new]
    fn new(py: Python<'_>, bus: &Bound<'_, PyAny>, sdo_timeout: Option<f64>) -> PyResult<Self> {
        let python_bus = bus.clone().unbind();
        let bus: Arc<dyn canbus::Bus> = Arc::new(Bus::of(bus)?);
        let mut config = MasterConfig::default();
        if let Some(timeout) = sdo_timeout {
            config = config.with_sdo_timeout(seconds(timeout)?);
        }
        let network = py
            .detach(|| canbus_canopen::Network::open_with(bus, config))
            .map_err(|e| protocol_error(py, e))?;
        Ok(Self {
            network: Some(network),
            _bus: python_bus,
        })
    }

    fn node(&self, py: Python<'_>, id: u8) -> PyResult<RemoteNode> {
        let node = self.get(py)?.node(to_node(py, id)?);
        Ok(RemoteNode { node })
    }

    /// Simulates a device with the objects of an EDS or DCF.
    fn add_device(
        &self,
        py: Python<'_>,
        eds: &[u8],
        node_id: Option<u8>,
        start_operational: bool,
    ) -> PyResult<LocalNode> {
        let network = self.get(py)?;
        let id = node_id.map(|id| to_node(py, id)).transpose()?;
        let config = NodeConfig::default().with_start_operational(start_operational);
        let node = Node::new(id, to_eds(eds)?.objects, config)
            .map_err(|e| protocol_error(py, e.into()))?;
        let node = py.detach(|| network.add_device(node));
        Ok(LocalNode { node: Some(node) })
    }

    fn command_all(&self, py: Python<'_>, command: u8) -> PyResult<()> {
        let (network, command) = (self.get(py)?, to_command(command)?);
        py.detach(|| network.command_all(command));
        Ok(())
    }

    fn scan(&self, py: Python<'_>) -> PyResult<Vec<u8>> {
        let network = self.get(py)?;
        let found = py
            .detach(|| network.scan())
            .map_err(|e| protocol_error(py, e))?;
        Ok(found.into_iter().map(NodeId::as_raw).collect())
    }

    fn sync(&self, py: Python<'_>, period: Option<f64>, overflow: Option<u8>) -> PyResult<()> {
        let network = self.get(py)?;
        let period = period.map(seconds).transpose()?;
        py.detach(|| network.sync(period, overflow))
            .map_err(|e| protocol_error(py, e))
    }

    fn send_sync(&self, py: Python<'_>) -> PyResult<()> {
        let network = self.get(py)?;
        py.detach(|| network.with(|master, _| master.send_sync()));
        Ok(())
    }

    fn send_time(&self, py: Python<'_>) -> PyResult<()> {
        let network = self.get(py)?;
        py.detach(|| network.send_time());
        Ok(())
    }

    fn send_pdo(&self, py: Python<'_>, id: u32, extended: bool, data: &[u8]) -> PyResult<()> {
        if data.len() > 8 {
            return Err(PyValueError::new_err("a PDO has at most 8 bytes"));
        }
        let (network, id) = (self.get(py)?, to_id(id, Some(extended))?);
        py.detach(|| network.with(|master, _| master.send_pdo(id, data)));
        Ok(())
    }

    fn request_pdo(&self, py: Python<'_>, id: u32, extended: bool, length: u8) -> PyResult<()> {
        let (network, id) = (self.get(py)?, to_id(id, Some(extended))?);
        py.detach(|| network.with(|master, _| master.request_pdo(id, length)));
        Ok(())
    }

    /// An LSS request by its name. Returns whether there was an answer, an identity, or a
    /// node-ID.
    #[allow(clippy::needless_pass_by_value)] // which pyo3 needs
    fn lss<'py>(
        &self,
        py: Python<'py>,
        request: &str,
        values: Vec<u32>,
    ) -> PyResult<Bound<'py, PyAny>> {
        let network = self.get(py)?;
        let request = match (request, &*values) {
            ("switch_all", &[configure]) => LssRequest::SwitchAll {
                configure: configure != 0,
            },
            ("switch", &[vendor, product, revision, serial]) => LssRequest::Switch(Identity {
                vendor,
                product,
                revision,
                serial,
            }),
            ("fast_scan", []) => LssRequest::FastScan,
            ("set_node_id", []) => LssRequest::SetNodeId(None),
            ("set_node_id", &[id]) => {
                let id = u8::try_from(id).unwrap_or(u8::MAX);
                LssRequest::SetNodeId(Some(to_node(py, id)?))
            }
            ("set_bitrate", &[bitrate]) => LssRequest::SetBitrate(bitrate),
            ("activate_bitrate", &[ms]) => {
                LssRequest::ActivateBitrate(std::time::Duration::from_millis(ms.into()))
            }
            ("store", []) => LssRequest::Store,
            ("identity", []) => LssRequest::InquireIdentity,
            ("node_id", []) => LssRequest::InquireNodeId,
            ("identify", &[vendor, product, low, high, first, last]) => {
                LssRequest::Identify(LssAddress {
                    vendor,
                    product,
                    revisions: (low, high),
                    serials: (first, last),
                })
            }
            ("identify_unconfigured", []) => LssRequest::IdentifyUnconfigured,
            _ => return Err(PyValueError::new_err("there is no such LSS request")),
        };
        let reply = py
            .detach(|| network.lss(request))
            .map_err(|e| protocol_error(py, e))?;
        match reply {
            LssReply::Nothing => false.into_bound_py_any(py),
            LssReply::Identity(id) => {
                (id.vendor, id.product, id.revision, id.serial).into_bound_py_any(py)
            }
            LssReply::NodeId(id) => id.map(NodeId::as_raw).into_bound_py_any(py),
            _ => true.into_bound_py_any(py),
        }
    }

    fn recv_event(&self, py: Python<'_>, timeout: Option<f64>) -> PyResult<Option<CanOpenEvent>> {
        let network = self.get(py)?;
        let event = wait(py, timeout, |slice| network.recv_event(Some(slice)))?;
        event.map_or(Ok(None), |event| CanOpenEvent::of_master(py, event))
    }
}

impl Drop for Network {
    fn drop(&mut self) {
        if let Some(network) = self.network.take() {
            drop_detached(network);
        }
    }
}

/// Another node.
#[pyclass(frozen)]
pub(crate) struct RemoteNode {
    node: canbus_canopen::RemoteNode,
}

impl RemoteNode {
    fn call<T: Send>(
        &self,
        py: Python<'_>,
        call: impl FnOnce(&canbus_canopen::RemoteNode) -> canbus::Result<T> + Send,
    ) -> PyResult<T> {
        py.detach(|| call(&self.node))
            .map_err(|e| protocol_error(py, e))
    }
}

#[pymethods]
impl RemoteNode {
    #[getter]
    fn id(&self) -> u8 {
        self.node.id().as_raw()
    }

    fn read<'py>(
        &self,
        py: Python<'py>,
        index: u16,
        subindex: u8,
        block: bool,
    ) -> PyResult<Bound<'py, PyBytes>> {
        let data = self.call(py, |node| node.read_data(index, subindex, to_mode(block)))?;
        Ok(PyBytes::new(py, &data))
    }

    fn write(
        &self,
        py: Python<'_>,
        index: u16,
        subindex: u8,
        data: Vec<u8>,
        block: bool,
    ) -> PyResult<()> {
        self.call(py, move |node| {
            node.write_data(index, subindex, &data, to_mode(block))
        })
    }

    fn command(&self, py: Python<'_>, command: u8) -> PyResult<()> {
        let command = to_command(command)?;
        self.call(py, |node| {
            node.command(command);
            Ok(())
        })
    }

    fn state(&self, py: Python<'_>) -> PyResult<Option<u8>> {
        self.call(py, |node| Ok(node.state().map(NmtState::as_raw)))
    }

    fn wait_for(&self, py: Python<'_>, state: u8, timeout: Option<f64>) -> PyResult<bool> {
        let state = NmtState::from_raw(state);
        let state = state.ok_or_else(|| PyValueError::new_err("there is no such state"))?;
        let node = &self.node;
        let found = wait(py, timeout, |slice| {
            Ok(node.wait_for(state, slice)?.then_some(()))
        })?;
        Ok(found.is_some())
    }

    fn watch(&self, py: Python<'_>, timeout: Option<f64>) -> PyResult<()> {
        let timeout = timeout.map(seconds).transpose()?;
        self.call(py, |node| {
            node.watch(timeout);
            Ok(())
        })
    }

    fn guard(&self, py: Python<'_>, period: Option<f64>, factor: u8) -> PyResult<()> {
        let period = period.map(seconds).transpose()?;
        self.call(py, |node| {
            node.guard(period, factor);
            Ok(())
        })
    }

    fn pdo(&self, py: Python<'_>, transmit: bool, number: u16) -> PyResult<PythonPdo> {
        let config = self.call(py, |node| node.pdo_config(to_kind(transmit), number))?;
        let mapping = config.mapping.iter();
        let mapping = mapping.map(|mapped| (mapped.index, mapped.subindex, mapped.bits));
        Ok((
            config.id.as_raw(),
            matches!(config.id, canbus::Id::Extended(_)),
            config.enabled,
            config.transmission_type,
            config.inhibit_time,
            config.event_timer,
            config.sync_start,
            mapping.collect(),
        ))
    }

    fn configure_pdo(
        &self,
        py: Python<'_>,
        transmit: bool,
        number: u16,
        pdo: PythonPdo,
    ) -> PyResult<()> {
        let (id, extended, enabled, kind, inhibit_time, event_timer, sync_start, mapping) = pdo;
        let mapping = mapping.into_iter();
        let mapping: Vec<_> = mapping
            .map(|(index, subindex, bits)| Mapping::new(index, subindex, bits))
            .collect();
        let mut config = PdoConfig::new(to_id(id, Some(extended))?, mapping);
        config.enabled = enabled;
        config.transmission_type = kind;
        config.inhibit_time = inhibit_time;
        config.event_timer = event_timer;
        config.sync_start = sync_start;
        self.call(py, |node| {
            node.configure_pdo(to_kind(transmit), number, &config)
        })
    }

    /// Writes all objects of an EDS or DCF.
    fn configure(&self, py: Python<'_>, eds: &[u8]) -> PyResult<()> {
        let eds = to_eds(eds)?;
        self.call(py, |node| node.configure(&eds.objects))
    }

    fn store_parameters(&self, py: Python<'_>, group: Option<u8>) -> PyResult<()> {
        self.call(py, |node| node.store_parameters(group))
    }

    fn restore_parameters(&self, py: Python<'_>, group: Option<u8>) -> PyResult<()> {
        self.call(py, |node| node.restore_parameters(group))
    }
}

/// A simulated device.
#[pyclass(frozen)]
pub(crate) struct LocalNode {
    /// Only `None` while it is dropped.
    node: Option<canbus_canopen::LocalNode>,
}

impl LocalNode {
    fn with<T: Send>(
        &self,
        py: Python<'_>,
        call: impl FnOnce(&mut Node) -> T + Send,
    ) -> PyResult<T> {
        let node = self.node.as_ref();
        py.detach(|| node.map(|node| node.with(|node, _| call(node))))
            .ok_or_else(|| protocol_error(py, no_python()))
    }
}

#[pymethods]
impl LocalNode {
    /// Its node-ID, or `None` if it has none yet.
    fn id(&self, py: Python<'_>) -> PyResult<Option<u8>> {
        self.with(py, |node| node.id().map(NodeId::as_raw))
    }

    fn state(&self, py: Python<'_>) -> PyResult<u8> {
        self.with(py, |node| node.state().as_raw())
    }

    fn get<'py>(
        &self,
        py: Python<'py>,
        index: u16,
        subindex: u8,
    ) -> PyResult<Option<Bound<'py, PyTuple>>> {
        let found = self.with(py, |node| {
            let kind = node.objects().get(index, subindex)?.data_type.index();
            Some((kind, node.get::<Vec<u8>>(index, subindex)?))
        })?;
        let to_tuple =
            |(kind, data): (u16, Vec<u8>)| (kind, PyBytes::new(py, &data)).into_pyobject(py);
        found.map(to_tuple).transpose()
    }

    fn set(&self, py: Python<'_>, index: u16, subindex: u8, data: Vec<u8>) -> PyResult<()> {
        self.with(py, move |node| node.set(index, subindex, &data))?
            .map_err(|e| protocol_error(py, e.into()))
    }

    fn command(&self, py: Python<'_>, command: u8) -> PyResult<()> {
        let command = to_command(command)?;
        self.with(py, |node| node.command(command))
    }

    fn trigger_pdo(&self, py: Python<'_>, number: u16) -> PyResult<()> {
        self.with(py, |node| node.trigger_pdo(number))?
            .map_err(|e| protocol_error(py, e.into()))
    }

    fn raise_error(&self, py: Python<'_>, code: u16, register: u8, data: [u8; 5]) -> PyResult<()> {
        self.with(py, |node| node.raise_error(code, register, data))
    }

    fn clear_error(&self, py: Python<'_>, code: u16) -> PyResult<()> {
        self.with(py, |node| node.clear_error(code))
    }

    fn errors(&self, py: Python<'_>) -> PyResult<Vec<u16>> {
        self.with(py, |node| node.errors().collect())
    }

    fn recv_event(&self, py: Python<'_>, timeout: Option<f64>) -> PyResult<Option<CanOpenEvent>> {
        let node = self.node.as_ref();
        let event = wait(py, timeout, |slice| match node {
            Some(node) => node.recv_event(Some(slice)),
            None => Ok(None),
        })?;
        event.map_or(Ok(None), |event| CanOpenEvent::of_node(py, &event))
    }
}

impl Drop for LocalNode {
    fn drop(&mut self) {
        if let Some(node) = self.node.take() {
            drop_detached(node);
        }
    }
}
