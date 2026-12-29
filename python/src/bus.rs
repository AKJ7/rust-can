//! An open bus, and finding the channels there are.

use std::sync::Arc;
use std::time::{Duration, Instant};

use canbus::detect::{DetectOptions, Outcome};
use canbus::{
    Bus as _, BusConfig, BusState, Channel, ConfigLoader, FdConfig, Filter, FrameBatch, Protocol,
    Timing, Value,
};
use pyo3::exceptions::PyTypeError;
use pyo3::prelude::*;
use pyo3::types::{PyBool, PyDict, PyFloat, PyInt, PyString};

use crate::batch::to_columns;
use crate::bit_timing::{classic_values, fd_values, to_timing};
use crate::drop_detached;
use crate::error::bus_error;
use crate::message::{Flavour, PythonMessage, to_python};
use crate::periodic::PeriodicTask;
use crate::shared::{SLICE, SharedBus};

/// An open bus.
#[pyclass(frozen)]
pub(crate) struct Bus {
    shared: Arc<SharedBus>,
    /// What messages have as their channel if the backend doesn't tell.
    channel: Py<PyAny>,
    flavour: Flavour,
}

impl Bus {
    /// Calls the backend without the GIL.
    fn call<T: Send>(
        &self,
        py: Python<'_>,
        call: impl FnOnce(&SharedBus) -> canbus::Result<T> + Send,
    ) -> PyResult<T> {
        py.detach(|| call(&self.shared))
            .map_err(|e| bus_error(py, self.flavour, &e))
    }

    /// Waits for something from the bus, in slices, so that Ctrl-C ends it. `take` returns
    /// `None` if there was nothing in time.
    fn wait<T: Send>(
        &self,
        py: Python<'_>,
        timeout: Option<f64>,
        mut take: impl FnMut(&SharedBus, Duration) -> canbus::Result<Option<T>> + Send,
    ) -> PyResult<Option<T>> {
        let end = to_duration(timeout).and_then(|timeout| Instant::now().checked_add(timeout));
        loop {
            let left = end.map(|end| end.saturating_duration_since(Instant::now()));
            let slice = left.map_or(SLICE, |left| left.min(SLICE));
            let found = self.call(py, |bus| take(bus, slice))?;
            if found.is_some() || left.is_some_and(|left| left <= SLICE) {
                return Ok(found);
            }
            py.check_signals()?;
        }
    }

    /// Whether this is the channel that the bus was opened on. Python then gets it as it was
    /// given, such as a number, instead of its name.
    fn is_own(&self, channel: &Channel) -> bool {
        matches!(channel, Channel::Name(name) if **name == *self.shared.info().channel)
    }

    /// The native bus in a bus of Python, for a protocol.
    pub(crate) fn of(bus: &Bound<'_, PyAny>) -> PyResult<SharedBus> {
        let native = bus.getattr("_bus").ok();
        let native = native.as_ref().and_then(|bus| bus.cast::<Self>().ok());
        let native = native.ok_or_else(|| {
            PyTypeError::new_err("the protocols only work with the buses of rust_can itself")
        })?;
        Ok(SharedBus::clone(&native.get().shared))
    }
}

#[pymethods]
impl Bus {
    /// Opens a bus. With `python_can`, its messages and exceptions are those of python-can.
    #[new]
    #[pyo3(signature = (interface, channel, *, channel_object, bitrate, fd, data_bitrate, timing,
                        receive_own_messages, extra, python_can))]
    // They have names in Python, which pyo3 passes by value.
    #[allow(clippy::too_many_arguments, clippy::needless_pass_by_value)]
    fn new(
        py: Python<'_>,
        interface: &str,
        channel: &str,
        channel_object: Py<PyAny>,
        bitrate: Option<u32>,
        fd: bool,
        data_bitrate: Option<u32>,
        timing: Option<Vec<u32>>,
        receive_own_messages: bool,
        extra: &Bound<'_, PyDict>,
        python_can: bool,
    ) -> PyResult<Self> {
        let flavour = Flavour::new(python_can);
        let mut config = BusConfig::new(interface, channel);
        config.bitrate = bitrate;
        config.fd = fd.then(|| FdConfig::new(data_bitrate));
        config.timing = timing.as_deref().map(to_timing).transpose()?;
        config.receive_own_messages = receive_own_messages;
        for (key, value) in extra {
            let key: String = key.extract()?;
            let value = to_value(&key, &value)?;
            config.extra.insert(key, value);
        }
        let bus = py
            .detach(|| config.open())
            .map_err(|e| bus_error(py, flavour, &e))?;
        Ok(Self {
            shared: Arc::new(SharedBus::new(bus)),
            channel: channel_object,
            flavour,
        })
    }

    /// The next message, or `None` after `timeout` seconds. Without one, it waits forever.
    fn recv<'py>(
        &self,
        py: Python<'py>,
        timeout: Option<f64>,
    ) -> PyResult<Option<Bound<'py, PyAny>>> {
        let start = Instant::now();
        let mut left = timeout;
        loop {
            let Some(mut msg) = self.wait(py, left, |bus, slice| bus.recv(Some(slice)))? else {
                return Ok(None);
            };
            msg.channel = msg.channel.filter(|channel| !self.is_own(channel));
            // python-can has no CAN XL frames, so they are passed over.
            let channel = self.channel.bind(py);
            if let Some(msg) = to_python(py, self.flavour, &msg, channel, 0, true)? {
                return Ok(Some(msg));
            }
            left = timeout.map(|timeout| timeout - start.elapsed().as_secs_f64());
        }
    }

    /// The columns of up to `max` messages, or `None` if there was none for `timeout` seconds.
    fn recv_batch<'py>(
        &self,
        py: Python<'py>,
        timeout: Option<f64>,
        max: usize,
    ) -> PyResult<Option<Bound<'py, PyDict>>> {
        let batch = self.wait(py, timeout, |bus, slice| {
            let mut messages = Vec::new();
            match bus.recv_batch(&mut messages, max, Some(slice)) {
                // What came before the error. If it lasts, the next call has it too.
                Err(e) if messages.is_empty() => return Err(e),
                Err(e) => log::warn!("receiving ended early: {e}"),
                Ok(_) => {}
            }
            let mut batch = FrameBatch::with_capacity(messages.len());
            for msg in &messages {
                batch.push(msg);
            }
            Ok((!batch.is_empty()).then_some(batch))
        })?;
        let own = |channel: Option<&Channel>| {
            channel
                .is_none_or(|channel| self.is_own(channel))
                .then(|| self.channel.bind(py).clone())
        };
        batch
            .map(|batch| to_columns(py, batch, 0.0, own))
            .transpose()
    }

    /// Sends a message.
    #[allow(clippy::needless_pass_by_value)] // which pyo3 needs
    fn send(&self, py: Python<'_>, msg: PythonMessage<'_>, timeout: Option<f64>) -> PyResult<()> {
        let frame = msg.frame()?;
        let timeout = to_duration(timeout);
        self.call(py, |bus| bus.send(&frame, timeout))
    }

    /// Sends one of the messages every `period` seconds, for `duration` seconds or until it is
    /// stopped. `modifier` gets each message before it is sent and can change it.
    #[allow(clippy::needless_pass_by_value)] // which pyo3 needs
    fn send_periodic(
        &self,
        py: Python<'_>,
        messages: Vec<PythonMessage<'_>>,
        period: f64,
        duration: Option<f64>,
        modifier: Option<Py<PyAny>>,
    ) -> PyResult<PeriodicTask> {
        PeriodicTask::start(
            py,
            self.flavour,
            &self.shared,
            &messages,
            period,
            duration,
            modifier,
        )
    }

    /// How many messages were dropped before they were received, and how often the adapter
    /// lost some. `None` for what isn't known.
    fn stats(&self, py: Python<'_>) -> PyResult<(Option<u64>, Option<u64>)> {
        let stats = self.call(py, canbus::Bus::stats)?;
        Ok((stats.rx_dropped, stats.rx_overruns))
    }

    /// Sets the filters: each is an identifier, a mask, and whether it is only for extended
    /// identifiers, or only for others.
    fn set_filters(&self, py: Python<'_>, filters: Vec<(u32, u32, Option<bool>)>) -> PyResult<()> {
        let filters: Vec<Filter> = filters
            .into_iter()
            .map(|(id, mask, extended)| match extended {
                Some(true) => Filter::extended(id, mask),
                Some(false) => Filter::standard(id, mask),
                None => Filter::any(id, mask),
            })
            .collect();
        self.call(py, |bus| bus.set_filters(&filters))
    }

    /// One of python-can's three states, by name.
    fn state(&self, py: Python<'_>) -> PyResult<&'static str> {
        Ok(match self.call(py, canbus::Bus::state)? {
            BusState::Passive | BusState::ListenOnly => "PASSIVE",
            BusState::BusOff => "ERROR",
            _ => "ACTIVE",
        })
    }

    /// Turns listen-only mode on or off.
    fn set_listen_only(&self, py: Python<'_>, on: bool) -> PyResult<()> {
        let state = if on {
            BusState::ListenOnly
        } else {
            BusState::Active
        };
        self.call(py, |bus| bus.set_state(state))
    }

    fn flush_tx(&self, py: Python<'_>) -> PyResult<()> {
        self.call(py, canbus::Bus::flush_tx)
    }

    /// Closes the bus, once other threads are done with it. Doing it again does nothing.
    fn close(&self, py: Python<'_>) -> PyResult<()> {
        self.call(py, SharedBus::close)
    }

    /// The newest protocol the bus can carry: `CAN_20`, `CAN_FD` or `CAN_XL`.
    #[getter]
    fn protocol(&self) -> &'static str {
        match self.shared.info().protocol {
            Protocol::Fd => "CAN_FD",
            Protocol::Xl => "CAN_XL",
            _ => "CAN_20",
        }
    }

    /// Which adapter it is, if the driver tells.
    #[getter]
    fn device(&self) -> Option<&str> {
        self.shared.info().device.as_deref()
    }

    /// The version of the adapter's firmware, if the driver tells.
    #[getter]
    fn firmware(&self) -> Option<&str> {
        self.shared.info().firmware.as_deref()
    }

    /// The driver and its version, if it tells.
    #[getter]
    fn driver(&self) -> Option<&str> {
        self.shared.info().driver.as_deref()
    }
}

impl Drop for Bus {
    fn drop(&mut self) {
        let bus = Arc::clone(&self.shared);
        // As before, only without waiting for anything that still uses it.
        drop_detached(bus);
    }
}

/// `None` stands for no limit, also for one that is too long to matter.
pub(crate) fn to_duration(seconds: Option<f64>) -> Option<Duration> {
    Duration::try_from_secs_f64(seconds?.max(0.0)).ok()
}

fn to_value(key: &str, value: &Bound<'_, PyAny>) -> PyResult<Value> {
    // A bool is an int too, so it comes first.
    if value.is_instance_of::<PyBool>() {
        Ok(Value::Bool(value.extract()?))
    } else if value.is_instance_of::<PyInt>() {
        Ok(Value::Int(value.extract()?))
    } else if value.is_instance_of::<PyFloat>() {
        Ok(Value::Float(value.extract()?))
    } else if value.is_instance_of::<PyString>() {
        Ok(Value::String(value.extract()?))
    } else {
        Err(PyTypeError::new_err(format!(
            "the option `{key}` must be a bool, a number or text, not {}",
            value.get_type().name()?
        )))
    }
}

fn from_value<'py>(py: Python<'py>, value: &Value) -> PyResult<Bound<'py, PyAny>> {
    Ok(match value {
        Value::Bool(v) => PyBool::new(py, *v).to_owned().into_any(),
        Value::Int(v) => v.into_pyobject(py)?.into_any(),
        Value::Float(v) => v.into_pyobject(py)?.into_any(),
        Value::String(v) => PyString::new(py, v).into_any(),
    })
}

/// The interfaces this was built with. Which these are depends on the system.
#[pyfunction]
pub(crate) fn interfaces() -> Vec<String> {
    canbus::interfaces()
}

/// A configuration as python-can's options.
fn to_options<'py>(py: Python<'py>, config: &BusConfig) -> PyResult<Bound<'py, PyDict>> {
    let dict = PyDict::new(py);
    for (key, value) in &config.extra {
        dict.set_item(key, from_value(py, value)?)?;
    }
    dict.set_item("interface", &config.interface)?;
    dict.set_item("channel", &config.channel)?;
    if let Some(bitrate) = config.bitrate {
        dict.set_item("bitrate", bitrate)?;
    }
    if config.is_fd() {
        dict.set_item("fd", true)?;
        if let Some(bitrate) = config.data_bitrate() {
            dict.set_item("data_bitrate", bitrate)?;
        }
    }
    if config.receive_own_messages {
        dict.set_item("receive_own_messages", true)?;
    }
    Ok(dict)
}

/// The channels of these interfaces, or of all, as options that open them. `timeout` is in
/// seconds.
#[pyfunction]
pub(crate) fn detect(
    py: Python<'_>,
    interfaces: Option<Vec<String>>,
    timeout: f64,
) -> PyResult<Vec<Bound<'_, PyDict>>> {
    let mut options = DetectOptions::default();
    if let Some(interfaces) = interfaces {
        options = options.with_interfaces(interfaces);
    }
    if let Some(timeout) = to_duration(Some(timeout)) {
        options = options.with_timeout(timeout);
    }
    let report = py.detach(|| canbus::detect::detect(&options));
    let mut result = Vec::new();
    for backend in &report.backends {
        if let Outcome::Failed(why) = &backend.outcome {
            log::warn!("{}: looking for channels failed: {why}", backend.interface);
        }
        for found in backend.outcome.channels() {
            result.push(to_options(py, &found.config)?);
        }
    }
    Ok(result)
}

/// The options that python-can's configuration files and environment variables have, with
/// `given` over them. A bit timing is the list of its values, as `timing`.
#[pyfunction]
pub(crate) fn configuration<'py>(
    py: Python<'py>,
    context: Option<String>,
    given: &Bound<'_, PyDict>,
) -> PyResult<Bound<'py, PyDict>> {
    let mut loader = ConfigLoader::new();
    if let Some(context) = context {
        loader = loader.context(context);
    }
    for (key, value) in given {
        let key: String = key.extract()?;
        let value = to_value(&key, &value)?;
        loader = loader.set(key, value);
    }
    let config = loader.load().map_err(|e| bus_error(py, Flavour::Own, &e))?;
    let options = to_options(py, &config)?;
    let timing = config.timing.map(|timing| match timing {
        Timing::Classic(timing) => classic_values(&timing),
        Timing::Fd(timing) => fd_values(&timing),
    });
    if let Some(timing) = timing {
        options.set_item("timing", timing)?;
    }
    Ok(options)
}
