//! UDS.

use std::collections::BTreeMap;
use std::sync::{Arc, Mutex, PoisonError};
use std::time::Duration;

use canbus::IdExt as _;
use canbus_uds::{
    Client, CommunicationControl, CommunicationType, DataItem, Dtc, DtcCode, Endpoint, Flash,
    Image, IoControl, MemoryArea, Nrc, Request, Reset, RoutineControl, RunningServer, Server,
    Session, StatusMask, Timing, Transport, UdsError,
};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyDict};

use super::isotp::{Address, connect, to_config, to_id};
use super::{no_python, protocol_error, python_failed, seconds, wait};
use crate::bus::Bus;
use crate::drop_detached;
use crate::shared::{SLICE, SharedBus};

/// The segments of an image, each with its address, and where the program starts.
type PythonImage = (Vec<(u64, Vec<u8>)>, Option<u64>);

/// The exception that a function for the progress raised, until the transfer notices.
#[derive(Clone, Default)]
struct Failure(Arc<Mutex<Option<PyErr>>>);

impl Failure {
    fn take(&self) -> Option<PyErr> {
        self.0.lock().unwrap_or_else(PoisonError::into_inner).take()
    }

    fn check(&self) -> canbus_uds::Result<()> {
        self.take()
            .map_or(Ok(()), |error| Err(python_failed(error).into()))
    }

    /// Calls a function for the progress. If it raises something, the transfer ends.
    fn call(&self, function: Option<&Py<PyAny>>, args: impl for<'py> pyo3::call::PyCallArgs<'py>) {
        let Some(function) = function else {
            return;
        };
        let result = Python::try_attach(|py| function.call1(py, args).map(drop));
        if let Some(Err(error)) = result {
            *self.0.lock().unwrap_or_else(PoisonError::into_inner) = Some(error);
        }
    }
}

/// A transport that waits in slices, and ends with Ctrl-C.
struct Interruptible {
    transport: Box<dyn Transport + Send>,
    failure: Failure,
}

impl Transport for Interruptible {
    fn send(&mut self, message: &[u8]) -> canbus_uds::Result<()> {
        self.failure.check()?;
        self.transport.send(message)
    }

    fn recv(&mut self, timeout: Option<Duration>) -> canbus_uds::Result<Option<Vec<u8>>> {
        let start = std::time::Instant::now();
        loop {
            let left = timeout.map(|timeout| timeout.saturating_sub(start.elapsed()));
            let slice = left.map_or(SLICE, |left| left.min(SLICE));
            if let Some(message) = self.transport.recv(Some(slice))? {
                return Ok(Some(message));
            }
            if left.is_some_and(|left| left <= SLICE) {
                return Ok(None);
            }
            // In other threads than Python's main one, this does nothing.
            #[allow(clippy::redundant_closure_for_method_calls)] // of one lifetime only
            let signals = Python::try_attach(|py| py.check_signals());
            if let Some(Err(error)) = signals {
                return Err(python_failed(error).into());
            }
        }
    }
}

fn uds_error(py: Python<'_>, error: UdsError) -> PyErr {
    protocol_error(py, error.into())
}

fn to_timing(timeout: Option<f64>, pending_timeout: Option<f64>) -> PyResult<Timing> {
    let mut timing = Timing::default();
    if let Some(timeout) = timeout {
        timing = timing.with_p2(seconds(timeout)?);
    }
    if let Some(timeout) = pending_timeout {
        timing = timing.with_p2_extended(seconds(timeout)?);
    }
    Ok(timing)
}

/// Several connections on one bus.
#[pyclass(frozen)]
pub(crate) struct UdsEndpoint {
    /// Only `None` while it is dropped.
    endpoint: Option<Endpoint>,
    bus: SharedBus,
    /// Python closes it once nothing refers to it.
    python_bus: Py<PyAny>,
}

#[pymethods]
impl UdsEndpoint {
    #[new]
    fn new(py: Python<'_>, bus: &Bound<'_, PyAny>) -> PyResult<Self> {
        let python_bus = bus.clone().unbind();
        let bus = Bus::of(bus)?;
        let shared: Arc<dyn canbus::Bus> = Arc::new(bus.clone());
        let endpoint = py
            .detach(|| Endpoint::new(shared))
            .map_err(|e| uds_error(py, e))?;
        Ok(Self {
            endpoint: Some(endpoint),
            bus,
            python_bus,
        })
    }

    fn connect(
        &self,
        py: Python<'_>,
        address: &Bound<'_, Address>,
        timeout: Option<f64>,
        pending_timeout: Option<f64>,
        options: &Bound<'_, PyDict>,
    ) -> PyResult<UdsClient> {
        let timing = to_timing(timeout, pending_timeout)?;
        let config = to_config(&self.bus, Some(options))?;
        let connection = self
            .get(py)?
            .connect(address.get().0, config)
            .map_err(|e| uds_error(py, e))?;
        let bus = self.python_bus.clone_ref(py);
        Ok(UdsClient::over(Box::new(connection), timing, bus))
    }

    /// Sends a request to all control units, and returns the identifier and the answer of each
    /// that has a connection here. A refusal is an answer too.
    fn request_all(
        &self,
        py: Python<'_>,
        id: u32,
        extended: bool,
        request: &[u8],
        timeout: Option<f64>,
    ) -> PyResult<Vec<(u32, Py<PyBytes>)>> {
        let endpoint = self.get(py)?;
        let to = to_id(id, Some(extended))?;
        let timing = to_timing(timeout, None)?;
        let (request, silent) = Request::decode(request).map_err(|e| uds_error(py, e))?;
        let answers = py
            .detach(|| {
                if silent {
                    endpoint.request_all_without_response(to, &request, timing)
                } else {
                    endpoint.request_all(to, &request, timing)
                }
            })
            .map_err(|e| uds_error(py, e))?;
        let mut found = Vec::new();
        for answer in answers {
            let data = match answer.response {
                Ok(response) => response.encode().map_err(|e| uds_error(py, e))?,
                Err(UdsError::Negative { service, code }) => vec![0x7F, service.0, code.0],
                Err(e) => return Err(uds_error(py, e)),
            };
            found.push((
                answer.address.rx().as_raw(),
                PyBytes::new(py, &data).unbind(),
            ));
        }
        Ok(found)
    }
}

impl UdsEndpoint {
    fn get(&self, py: Python<'_>) -> PyResult<&Endpoint> {
        let endpoint = self.endpoint.as_ref();
        endpoint.ok_or_else(|| protocol_error(py, no_python()))
    }
}

impl Drop for UdsEndpoint {
    fn drop(&mut self) {
        if let Some(endpoint) = self.endpoint.take() {
            drop_detached(endpoint);
        }
    }
}

/// Asks one control unit.
#[pyclass(frozen)]
pub(crate) struct UdsClient {
    /// Only `None` while it is dropped.
    client: Option<Client<Interruptible>>,
    failure: Failure,
    /// Python closes it once nothing refers to it.
    _bus: Py<PyAny>,
}

impl UdsClient {
    fn over(transport: Box<dyn Transport + Send>, timing: Timing, bus: Py<PyAny>) -> Self {
        let failure = Failure::default();
        let transport = Interruptible {
            transport,
            failure: failure.clone(),
        };
        Self {
            client: Some(Client::new(transport).with_timing(timing)),
            failure,
            _bus: bus,
        }
    }

    fn call<T: Send>(
        &self,
        py: Python<'_>,
        call: impl FnOnce(&Client<Interruptible>) -> canbus_uds::Result<T> + Send,
    ) -> PyResult<T> {
        let client = self.client.as_ref();
        let result = py
            .detach(|| client.map(call))
            .ok_or_else(|| protocol_error(py, no_python()))?;
        // It may have come after the last message.
        match self.failure.take() {
            Some(error) => Err(error),
            None => result.map_err(|e| uds_error(py, e)),
        }
    }

    fn bytes<'py>(
        &self,
        py: Python<'py>,
        call: impl FnOnce(&Client<Interruptible>) -> canbus_uds::Result<Vec<u8>> + Send,
    ) -> PyResult<Bound<'py, PyBytes>> {
        Ok(PyBytes::new(py, &self.call(py, call)?))
    }
}

/// The key that a Python function makes of a seed.
fn make_key(
    function: &Py<PyAny>,
    args: impl for<'py> pyo3::call::PyCallArgs<'py>,
) -> canbus_uds::Result<Vec<u8>> {
    let key = Python::try_attach(|py| function.call1(py, args)?.extract::<Vec<u8>>(py));
    key.ok_or_else(no_python)?
        .map_err(|e| python_failed(e).into())
}

/// An address, a size, and how many bytes each has in the message.
type Area = (u64, u64, u8, u8);

fn to_area((address, size, address_length, size_length): Area) -> MemoryArea {
    MemoryArea::new(address, size).with_lengths(address_length, size_length)
}

#[pymethods]
impl UdsClient {
    #[new]
    fn new(
        py: Python<'_>,
        bus: &Bound<'_, PyAny>,
        address: &Bound<'_, Address>,
        timeout: Option<f64>,
        pending_timeout: Option<f64>,
        options: &Bound<'_, PyDict>,
    ) -> PyResult<Self> {
        let timing = to_timing(timeout, pending_timeout)?;
        let python_bus = bus.clone().unbind();
        let bus = Bus::of(bus)?;
        let config = to_config(&bus, Some(options))?;
        let address = address.get();
        let link = py
            .detach(|| connect(bus, address, config))
            .map_err(|e| protocol_error(py, e))?;
        Ok(Self::over(Box::new(link), timing, python_bus))
    }

    /// Sends a request as it is, and returns the answer. `None` if it asked for none.
    fn request<'py>(&self, py: Python<'py>, data: &[u8]) -> PyResult<Option<Bound<'py, PyBytes>>> {
        let answer = self.call(py, |client| client.request_raw(data))?;
        Ok(answer.map(|answer| PyBytes::new(py, &answer)))
    }

    /// The next message that no request was about.
    fn listen<'py>(
        &self,
        py: Python<'py>,
        timeout: Option<f64>,
    ) -> PyResult<Option<Bound<'py, PyBytes>>> {
        let client = self.client.as_ref();
        let response = wait(py, timeout, |slice| match client {
            Some(client) => Ok(client.listen(slice)?),
            None => Ok(None),
        })?;
        let data = response.map(|response| response.encode()).transpose();
        let data = data.map_err(|e| uds_error(py, e))?;
        Ok(data.map(|data| PyBytes::new(py, &data)))
    }

    fn session(&self, py: Python<'_>, session: u8) -> PyResult<Option<(f64, f64)>> {
        let timing = self.call(py, |client| client.session(Session(session)))?;
        Ok(timing.map(|t| (t.p2.as_secs_f64(), t.p2_extended.as_secs_f64())))
    }

    fn reset(&self, py: Python<'_>, kind: u8) -> PyResult<()> {
        self.call(py, |client| client.reset(Reset(kind)))
    }

    fn tester_present(&self, py: Python<'_>) -> PyResult<()> {
        self.call(py, Client::tester_present)
    }

    /// Keeps the session by itself, or stops that with `None`.
    fn keep_alive(&self, py: Python<'_>, interval: Option<f64>) -> PyResult<()> {
        let interval = interval.map(seconds).transpose()?;
        self.call(py, |client| {
            if let Some(interval) = interval {
                return client.keep_alive(interval);
            }
            client.stop_keep_alive();
            Ok(())
        })
    }

    fn read_data<'py>(&self, py: Python<'py>, id: u16) -> PyResult<Bound<'py, PyBytes>> {
        self.bytes(py, |client| client.read_data(id))
    }

    fn write_data(&self, py: Python<'_>, id: u16, data: Vec<u8>) -> PyResult<()> {
        self.call(py, |client| client.write_data(id, data))
    }

    /// The code, status and name of each fault.
    fn read_dtcs(&self, py: Python<'_>, status: u8) -> PyResult<Vec<(u32, Option<u8>, String)>> {
        let mask = StatusMask::from_bits_retain(status);
        let dtcs = self.call(py, |client| client.read_dtcs(mask))?.into_iter();
        Ok(dtcs
            .map(|dtc| {
                let status = dtc.status.map(|status| status.bits());
                (dtc.code.as_raw(), status, dtc.code.to_string())
            })
            .collect())
    }

    fn clear_dtcs(&self, py: Python<'_>, group: u32) -> PyResult<()> {
        self.call(py, |client| client.clear_dtcs(DtcCode::new(group)?))
    }

    fn control_dtc_setting(&self, py: Python<'_>, on: bool) -> PyResult<()> {
        self.call(py, |client| client.control_dtc_setting(on))
    }

    /// Unlocks a level, with a function that makes the key of the seed.
    fn security_access(&self, py: Python<'_>, level: u8, key: Py<PyAny>) -> PyResult<()> {
        self.call(py, move |client| {
            client.security_access(level, |seed| make_key(&key, (seed,)))
        })
    }

    fn control_communication(&self, py: Python<'_>, control: u8, kind: u8) -> PyResult<()> {
        let (control, kind) = (CommunicationControl(control), CommunicationType(kind));
        self.call(py, |client| client.control_communication(control, kind))
    }

    fn control_io<'py>(
        &self,
        py: Python<'py>,
        id: u16,
        control: u8,
        data: Vec<u8>,
    ) -> PyResult<Bound<'py, PyBytes>> {
        self.bytes(py, |client| client.control_io(id, IoControl(control), data))
    }

    fn control_routine<'py>(
        &self,
        py: Python<'py>,
        control: u8,
        id: u16,
        data: Vec<u8>,
    ) -> PyResult<Bound<'py, PyBytes>> {
        let control = RoutineControl(control);
        self.bytes(py, |client| client.control_routine(control, id, data))
    }

    fn read_memory<'py>(&self, py: Python<'py>, area: Area) -> PyResult<Bound<'py, PyBytes>> {
        self.bytes(py, |client| client.read_memory(to_area(area)))
    }

    fn write_memory(&self, py: Python<'_>, area: Area, data: Vec<u8>) -> PyResult<()> {
        self.call(py, |client| client.write_memory(to_area(area), data))
    }

    fn download(
        &self,
        py: Python<'_>,
        area: Area,
        format: u8,
        data: Vec<u8>,
        progress: Option<Py<PyAny>>,
    ) -> PyResult<()> {
        self.call(py, move |client| {
            let progress = |done: u64| self.failure.call(progress.as_ref(), (done,));
            client.download(to_area(area), format, &data, progress)
        })
    }

    fn upload<'py>(
        &self,
        py: Python<'py>,
        area: Area,
        format: u8,
        progress: Option<Py<PyAny>>,
    ) -> PyResult<Bound<'py, PyBytes>> {
        self.bytes(py, move |client| {
            let progress = |done: u64| self.failure.call(progress.as_ref(), (done,));
            client.upload(to_area(area), format, progress)
        })
    }

    fn write_file(
        &self,
        py: Python<'_>,
        path: &str,
        data: Vec<u8>,
        replace: bool,
        progress: Option<Py<PyAny>>,
    ) -> PyResult<()> {
        self.call(py, move |client| {
            let progress = |done: u64| self.failure.call(progress.as_ref(), (done,));
            client.write_file(path, &data, replace, progress)
        })
    }

    fn read_file<'py>(
        &self,
        py: Python<'py>,
        path: &str,
        progress: Option<Py<PyAny>>,
    ) -> PyResult<Bound<'py, PyBytes>> {
        self.bytes(py, move |client| {
            let progress = |done: u64| self.failure.call(progress.as_ref(), (done,));
            client.read_file(path, progress)
        })
    }

    fn read_directory<'py>(&self, py: Python<'py>, path: &str) -> PyResult<Bound<'py, PyBytes>> {
        self.bytes(py, |client| client.read_directory(path))
    }

    fn delete_file(&self, py: Python<'_>, path: &str) -> PyResult<()> {
        self.call(py, |client| client.delete_file(path))
    }

    /// Writes an image, with everything that belongs to it. Returns what the check said.
    #[allow(clippy::too_many_arguments)] // Python's side has a dataclass
    fn flash<'py>(
        &self,
        py: Python<'py>,
        segments: Vec<(u64, Vec<u8>)>,
        session: Option<u8>,
        security: Option<(u8, Py<PyAny>)>,
        erase: Option<u16>,
        check: Option<u16>,
        reset: Option<u8>,
        format: u8,
        lengths: (u8, u8),
        retries: u32,
        progress: Option<Py<PyAny>>,
    ) -> PyResult<Bound<'py, PyBytes>> {
        let image = Image::new(segments).map_err(|e| uds_error(py, e))?;
        let mut flash = Flash::new()
            .with_session(session.map(Session))
            .with_erase(erase)
            .with_check(check)
            .with_reset(reset.map(Reset))
            .with_format(format)
            .with_lengths(lengths.0, lengths.1)
            .with_transfer_retries(retries);
        if let Some((level, key)) = security {
            flash = flash.with_security(level, move |seed| make_key(&key, (seed,)));
        }
        self.bytes(py, move |client| {
            flash.run(client, &image, |now| {
                let args = (now.to_string(), now.done, now.total);
                self.failure.call(progress.as_ref(), args);
            })
        })
    }
}

impl Drop for UdsClient {
    fn drop(&mut self) {
        if let Some(client) = self.client.take() {
            drop_detached(client);
        }
    }
}

/// Reads Intel HEX or S-records, and fills gaps of up to `max_gap` bytes with `fill`.
#[pyfunction]
pub(crate) fn uds_image(
    py: Python<'_>,
    text: &str,
    max_gap: u64,
    fill: u8,
) -> PyResult<PythonImage> {
    let image = Image::parse(text).map_err(|e| uds_error(py, e))?;
    let start = image.start();
    let image = image.fill_gaps(max_gap, fill);
    let segments = image.segments().iter();
    let segments = segments.map(|segment| (segment.address, segment.data.clone()));
    Ok((segments.collect(), start))
}

/// The names of a service and of a negative response code.
#[pyfunction]
pub(crate) fn uds_names(service: u8, code: u8) -> (String, String) {
    (
        canbus_uds::Service(service).to_string(),
        Nrc(code).to_string(),
    )
}

/// A simulated control unit. Its thread answers without the GIL, except in the functions.
#[pyclass(frozen)]
pub(crate) struct UdsServer {
    server: Mutex<Option<RunningServer>>,
    /// Python closes it once nothing refers to it.
    _bus: Py<PyAny>,
}

/// What a routine in Python answers. It refuses by raising `NegativeResponse`; everything
/// else that it raises is reported, and refused with `conditionsNotCorrect`.
fn run_routine(function: &Py<PyAny>, control: u8, data: &[u8]) -> Result<Vec<u8>, Nrc> {
    let result = Python::try_attach(|py| {
        let result = function.call1(py, (control, data)).and_then(|answer| {
            if answer.is_none(py) {
                return Ok(Vec::new());
            }
            answer.extract::<Vec<u8>>(py)
        });
        result.map_err(|error| {
            let refused = py
                .import("rust_can.uds")
                .and_then(|module| module.getattr("NegativeResponse"))
                .is_ok_and(|class| error.is_instance(py, &class));
            let code = error.value(py).getattr("code").and_then(|c| c.extract());
            if let (true, Ok(code)) = (refused, code) {
                return Nrc(code);
            }
            error.write_unraisable(py, Some(function.bind(py)));
            Nrc::CONDITIONS_NOT_CORRECT
        })
    });
    result.unwrap_or(Err(Nrc::CONDITIONS_NOT_CORRECT))
}

#[pymethods]
impl UdsServer {
    /// `data` has whether each can be written. With `functional`, an identifier, it also
    /// answers requests to all control units.
    #[new]
    #[allow(clippy::too_many_arguments)] // Python's side has names and defaults for them
    fn new(
        py: Python<'_>,
        bus: &Bound<'_, PyAny>,
        address: &Bound<'_, Address>,
        functional: Option<(u32, bool)>,
        data: BTreeMap<u16, (Vec<u8>, bool)>,
        dtcs: BTreeMap<u32, u8>,
        memory: BTreeMap<u64, Vec<u8>>,
        files: BTreeMap<String, Vec<u8>>,
        routines: BTreeMap<u16, Py<PyAny>>,
        security: Option<(Vec<u8>, Py<PyAny>)>,
        options: &Bound<'_, PyDict>,
    ) -> PyResult<Self> {
        let python_bus = bus.clone().unbind();
        let bus = Bus::of(bus)?;
        let config = to_config(&bus, Some(options))?;
        let mut server = Server::new();
        for (id, (value, writable)) in data {
            let item = DataItem::new(value);
            server = server.with_data(id, if writable { item.writable() } else { item });
        }
        for (code, status) in dtcs {
            let code = DtcCode::new(code).map_err(|e| uds_error(py, e))?;
            let status = StatusMask::from_bits_retain(status);
            server = server.with_dtc(Dtc::new(code).with_status(status));
        }
        for (address, data) in memory {
            server = server.with_memory(address, data);
        }
        for (path, data) in files {
            server = server.with_file(path, data);
        }
        for (id, function) in routines {
            server = server.with_routine(id, move |control, data| {
                run_routine(&function, control.0, data)
            });
        }
        if let Some((seed, key)) = security {
            if seed.is_empty() {
                return Err(PyValueError::new_err("the seed must not be empty"));
            }
            server = server.with_security(seed, move |level, seed| {
                make_key(&key, (level, seed)).unwrap_or_else(|error| {
                    log::error!("no key for level {level}: {error}");
                    Vec::new()
                })
            });
        }
        let address = address.get().0;
        let to_all = functional
            .map(|(id, extended)| to_id(id, Some(extended)))
            .transpose()?
            .map(|id| canbus_isotp::Address::normal(address.tx(), id));
        let shared: Arc<dyn canbus::Bus> = Arc::new(bus);
        let running = py
            .detach(|| {
                let endpoint = Endpoint::new(shared)?;
                let physical = endpoint.connect(address, config.clone())?;
                match to_all {
                    Some(to_all) => {
                        let functional = endpoint.connect(to_all, config)?;
                        server.start_with_functional(physical, functional)
                    }
                    None => server.start(physical),
                }
            })
            .map_err(|e| uds_error(py, e))?;
        Ok(Self {
            server: Mutex::new(Some(running)),
            _bus: python_bus,
        })
    }

    fn data<'py>(&self, py: Python<'py>, id: u16) -> PyResult<Option<Bound<'py, PyBytes>>> {
        let data = self.with(py, |server| server.data(id).map(<[u8]>::to_vec))?;
        Ok(data.map(|data| PyBytes::new(py, &data)))
    }

    fn set_data(&self, py: Python<'_>, id: u16, data: Vec<u8>) -> PyResult<()> {
        self.with(py, |server| server.set_data(id, data))
    }

    fn set_dtc(&self, py: Python<'_>, code: u32, status: u8) -> PyResult<()> {
        let code = DtcCode::new(code).map_err(|e| uds_error(py, e))?;
        let status = StatusMask::from_bits_retain(status);
        self.with(py, |server| server.set_dtc(code, status))
    }

    fn memory<'py>(&self, py: Python<'py>, address: u64) -> PyResult<Option<Bound<'py, PyBytes>>> {
        let data = self.with(py, |server| server.memory(address).map(<[u8]>::to_vec))?;
        Ok(data.map(|data| PyBytes::new(py, &data)))
    }

    fn file<'py>(&self, py: Python<'py>, path: &str) -> PyResult<Option<Bound<'py, PyBytes>>> {
        let data = self.with(py, |server| server.file(path).map(<[u8]>::to_vec))?;
        Ok(data.map(|data| PyBytes::new(py, &data)))
    }

    /// The session, and the unlocked level.
    fn state(&self, py: Python<'_>) -> PyResult<(u8, Option<u8>)> {
        self.with(py, |server| (server.session().0, server.unlocked()))
    }

    /// Ends the control unit. Doing it again does nothing.
    fn stop(&self, py: Python<'_>) {
        py.detach(|| {
            let running = self.lock().take();
            drop(running);
        });
    }
}

impl UdsServer {
    fn lock(&self) -> std::sync::MutexGuard<'_, Option<RunningServer>> {
        self.server.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn with<T: Send>(
        &self,
        py: Python<'_>,
        call: impl FnOnce(&mut Server) -> T + Send,
    ) -> PyResult<T> {
        py.detach(|| {
            self.lock()
                .as_ref()
                .map(|running| call(&mut running.lock()))
        })
        .ok_or_else(|| {
            let stopped = "the control unit was stopped";
            protocol_error(py, canbus::Error::new(canbus::ErrorKind::Closed, stopped))
        })
    }
}

impl Drop for UdsServer {
    fn drop(&mut self) {
        if let Some(server) = self.lock().take() {
            drop_detached(server);
        }
    }
}
