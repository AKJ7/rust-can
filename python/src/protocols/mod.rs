//! The protocols as Python classes. They answer in time without the GIL.

pub(crate) mod canopen;
pub(crate) mod isotp;
pub(crate) mod j1939;
pub(crate) mod uds;

use std::error::Error as _;
use std::time::{Duration, Instant};

use canbus::{Error, ErrorKind};
use canbus_canopen::CanOpenError;
use canbus_uds::UdsError;
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;

use crate::bus::to_duration;
use crate::error::bus_error;
use crate::message::Flavour;
use crate::shared::SLICE;

/// The exception for an error of a protocol, in `rust_can`'s own classes.
#[allow(clippy::needless_pass_by_value)] // as `map_err` needs
fn protocol_error(py: Python<'_>, error: Error) -> PyErr {
    let made = |module: &str, class: &str, args: (String, u32, u32, u32)| {
        let exception = py
            .import(module)
            .and_then(|module| module.getattr(class))
            .and_then(|class| class.call1(args));
        match exception {
            Ok(exception) => PyErr::from_value(exception),
            Err(e) => e,
        }
    };
    let Some(source) = error.source() else {
        return bus_error(py, Flavour::Own, &error);
    };
    // From a function in Python, or Ctrl-C.
    if let Some(exception) = source.downcast_ref::<PyErr>() {
        return exception.clone_ref(py);
    }
    if let Some(CanOpenError::Aborted {
        index,
        subindex,
        code,
    }) = source.downcast_ref()
    {
        let args = (
            error.to_string(),
            code.0,
            (*index).into(),
            (*subindex).into(),
        );
        return made("rust_can.canopen", "SdoAbort", args);
    }
    if let Some(UdsError::Negative { service, code }) = source.downcast_ref() {
        let args = (
            error.message().to_owned(),
            code.0.into(),
            service.0.into(),
            0,
        );
        return made("rust_can.uds", "NegativeResponse", args);
    }
    bus_error(py, Flavour::Own, &error)
}

/// Waits without the GIL for something that `take` returns, in slices, so that Ctrl-C ends it.
fn wait<T: Send>(
    py: Python<'_>,
    timeout: Option<f64>,
    mut take: impl FnMut(Duration) -> canbus::Result<Option<T>> + Send,
) -> PyResult<Option<T>> {
    let end = to_duration(timeout).and_then(|timeout| Instant::now().checked_add(timeout));
    loop {
        let left = end.map(|end| end.saturating_duration_since(Instant::now()));
        let slice = left.map_or(SLICE, |left| left.min(SLICE));
        let found = py
            .detach(|| take(slice))
            .map_err(|e| protocol_error(py, e))?;
        if found.is_some() || left.is_some_and(|left| left <= SLICE) {
            return Ok(found);
        }
        py.check_signals()?;
    }
}

/// An exception of a Python function as one of our errors, from which it comes out again.
fn python_failed(error: PyErr) -> Error {
    Error::new(
        ErrorKind::Operation,
        format!("a Python function failed: {error}"),
    )
    .with_source(error)
}

/// The error if Python is shutting down.
fn no_python() -> Error {
    Error::new(ErrorKind::Closed, "Python is shutting down")
}

/// Seconds that have to be a duration.
fn seconds(value: f64) -> PyResult<Duration> {
    Duration::try_from_secs_f64(value)
        .map_err(|_| PyValueError::new_err("a time can't be negative, nor that long"))
}
