//! An open bus, and finding the channels there are.

use std::sync::{Arc, Mutex, PoisonError};
use std::thread;
use std::time::{Duration, Instant};

use canbus::detect::{DetectOptions, Outcome};
use canbus::{
    BitTiming, BitTimingError, BitTimingFd, BusConfig, BusState, Channel, Error, ErrorKind,
    FdConfig, Filter, Protocol, Samples, Segments, Timing, Value,
};
use pyo3::exceptions::{PyTypeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyBool, PyDict, PyFloat, PyInt, PyString};

use crate::drop_detached;
use crate::error::bus_error;
use crate::message::{PythonMessage, to_python};

/// How long to wait at a time, before looking whether Ctrl-C was pressed or the bus was
/// closed.
const SLICE: Duration = Duration::from_millis(100);

type SharedBus = Arc<Box<dyn canbus::Bus>>;

/// An open bus.
#[pyclass(frozen)]
pub(crate) struct Bus {
    /// `None` once it is closed.
    open: Mutex<Option<SharedBus>>,
    /// What messages have as their channel if the backend doesn't tell.
    channel: Py<PyAny>,
    info: canbus::BusInfo,
}

impl Bus {
    fn bus(&self, py: Python<'_>) -> PyResult<SharedBus> {
        let bus = self.open.lock().unwrap_or_else(PoisonError::into_inner);
        let closed = || bus_error(py, &Error::new(ErrorKind::Closed, "the bus is closed"));
        bus.clone().ok_or_else(closed)
    }

    /// Calls the backend without the GIL.
    fn call<T: Send>(
        &self,
        py: Python<'_>,
        call: impl FnOnce(&dyn canbus::Bus) -> canbus::Result<T> + Send,
    ) -> PyResult<T> {
        let bus = self.bus(py)?;
        // The bus may have been closed meanwhile, so it is dropped in there too.
        py.detach(move || call(&**bus))
            .map_err(|e| bus_error(py, &e))
    }
}

#[pymethods]
impl Bus {
    #[new]
    #[pyo3(signature = (interface, channel, *, channel_object, bitrate, fd, data_bitrate, timing,
                        receive_own_messages, extra))]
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
    ) -> PyResult<Self> {
        let mut config = BusConfig::new(interface, channel);
        config.bitrate = bitrate;
        config.fd = fd.then_some(FdConfig { data_bitrate });
        config.timing = timing.as_deref().map(to_timing).transpose()?;
        config.receive_own_messages = receive_own_messages;
        for (key, value) in extra {
            let key: String = key.extract()?;
            let value = to_value(&key, &value)?;
            config.extra.insert(key, value);
        }
        let bus = py.detach(|| config.open()).map_err(|e| bus_error(py, &e))?;
        Ok(Self {
            info: bus.info().clone(),
            open: Mutex::new(Some(Arc::new(bus))),
            channel: channel_object,
        })
    }

    /// The next message, or `None` after `timeout` seconds. Without one, it waits forever.
    fn recv<'py>(
        &self,
        py: Python<'py>,
        timeout: Option<f64>,
    ) -> PyResult<Option<Bound<'py, PyAny>>> {
        let end = to_duration(timeout).and_then(|timeout| Instant::now().checked_add(timeout));
        loop {
            let left = end.map(|end| end.saturating_duration_since(Instant::now()));
            let slice = left.map_or(SLICE, |left| left.min(SLICE));
            if let Some(mut msg) = self.call(py, |bus| bus.recv(Some(slice)))? {
                // As it was given, such as a number, instead of its name.
                let own = |c: &Channel| matches!(c, Channel::Name(n) if **n == *self.info.channel);
                msg.channel = msg.channel.filter(|channel| !own(channel));
                // CAN XL frames are passed over.
                if let Some(msg) = to_python(py, &msg, self.channel.bind(py), 0, true)? {
                    return Ok(Some(msg));
                }
            } else if left.is_some_and(|left| left <= SLICE) {
                return Ok(None);
            }
            py.check_signals()?;
        }
    }

    /// Sends a message.
    #[allow(clippy::needless_pass_by_value)] // which pyo3 needs
    fn send(&self, py: Python<'_>, msg: PythonMessage<'_>, timeout: Option<f64>) -> PyResult<()> {
        let frame = msg.frame()?;
        let timeout = to_duration(timeout);
        self.call(py, |bus| bus.send(&frame, timeout))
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
        Ok(match self.call(py, |bus| bus.state())? {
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
        self.call(py, |bus| bus.flush_tx())
    }

    /// Closes the bus, once other threads are done with it. Doing it again does nothing.
    fn close(&self, py: Python<'_>) -> PyResult<()> {
        let bus = self
            .open
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .take();
        let Some(mut bus) = bus else {
            return Ok(());
        };
        let close = move || {
            // Threads that receive notice within a slice. One that sends may take longer, and
            // then closes the bus itself.
            let end = Instant::now() + 5 * SLICE;
            loop {
                match Arc::try_unwrap(bus) {
                    Ok(bus) => return bus.close(),
                    Err(_) if Instant::now() >= end => return Ok(()),
                    Err(shared) => bus = shared,
                }
                thread::sleep(Duration::from_millis(1));
            }
        };
        py.detach(close).map_err(|e| bus_error(py, &e))
    }

    /// The newest protocol the bus can carry: `CAN_20`, `CAN_FD` or `CAN_XL`.
    #[getter]
    fn protocol(&self) -> &'static str {
        match self.info.protocol {
            Protocol::Fd => "CAN_FD",
            Protocol::Xl => "CAN_XL",
            _ => "CAN_20",
        }
    }

    /// Which adapter it is, if the driver tells.
    #[getter]
    fn device(&self) -> Option<&str> {
        self.info.device.as_deref()
    }
}

impl Drop for Bus {
    fn drop(&mut self) {
        let bus = self
            .open
            .get_mut()
            .unwrap_or_else(PoisonError::into_inner)
            .take();
        if bus.is_some() {
            drop_detached(bus);
        }
    }
}

/// `None` stands for no limit, also for one that is too long to matter.
fn to_duration(seconds: Option<f64>) -> Option<Duration> {
    Duration::try_from_secs_f64(seconds?.max(0.0)).ok()
}

/// The clock and segments of a `can.BitTiming`, with the number of samples, or of a
/// `can.BitTimingFd`.
fn to_timing(values: &[u32]) -> PyResult<Timing> {
    let segments = |brp, tseg1, tseg2, sjw| Segments {
        brp,
        tseg1,
        tseg2,
        sjw,
    };
    let invalid = |e: BitTimingError| PyValueError::new_err(e.to_string());
    match *values {
        [clock, brp, tseg1, tseg2, sjw, samples] => {
            let timing =
                BitTiming::new(clock, segments(brp, tseg1, tseg2, sjw)).map_err(invalid)?;
            let samples = if samples == 3 {
                Samples::Three
            } else {
                Samples::One
            };
            Ok(Timing::Classic(timing.with_samples(samples)))
        }
        [
            clock,
            brp,
            tseg1,
            tseg2,
            sjw,
            data_brp,
            data_tseg1,
            data_tseg2,
            data_sjw,
        ] => {
            let nominal = segments(brp, tseg1, tseg2, sjw);
            let data = segments(data_brp, data_tseg1, data_tseg2, data_sjw);
            let timing = BitTimingFd::new(clock, nominal, data).map_err(invalid)?;
            Ok(Timing::Fd(timing))
        }
        _ => Err(PyValueError::new_err("a bit timing has 6 or 9 values")),
    }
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

/// The channels of one interface, as options that open them. `timeout` is in seconds.
#[pyfunction]
pub(crate) fn detect<'py>(
    py: Python<'py>,
    interface: &str,
    timeout: f64,
) -> PyResult<Vec<Bound<'py, PyDict>>> {
    let mut options = DetectOptions::default().with_interfaces([interface]);
    if let Some(timeout) = to_duration(Some(timeout)) {
        options = options.with_timeout(timeout);
    }
    let report = py.detach(|| canbus::detect::detect(&options));
    let mut result = Vec::new();
    for backend in &report.backends {
        if let Outcome::Failed(why) = &backend.outcome {
            log::warn!("{interface}: looking for channels failed: {why}");
        }
        for found in backend.outcome.channels() {
            let config = &found.config;
            let dict = PyDict::new(py);
            for (key, value) in &config.extra {
                dict.set_item(key, from_value(py, value)?)?;
            }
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
            result.push(dict);
        }
    }
    Ok(result)
}
