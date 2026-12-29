//! Errors as Python's exceptions.

use std::error::Error as _;
use std::io;

use canbus::{Error, ErrorKind};
use pyo3::exceptions::{PyNotImplementedError, PyOSError, PyValueError};
use pyo3::prelude::*;

use crate::message::Flavour;

/// The exception for an error of a bus.
pub(crate) fn bus_error(py: Python<'_>, flavour: Flavour, error: &Error) -> PyErr {
    let class = match error.kind() {
        ErrorKind::Unavailable => "CanInterfaceNotImplementedError",
        ErrorKind::Initialization => "CanInitializationError",
        ErrorKind::Timeout => "CanTimeoutError",
        ErrorKind::InvalidInput => return PyValueError::new_err(error.message().to_owned()),
        ErrorKind::Unsupported => {
            return PyNotImplementedError::new_err(error.message().to_owned());
        }
        _ => "CanOperationError",
    };
    let exception = py
        .import(flavour.exceptions())
        .and_then(|module| module.getattr(class))
        .and_then(|class| class.call1((error.message(), error.code())));
    match exception {
        Ok(exception) => PyErr::from_value(exception),
        Err(e) => e,
    }
}

/// The exception for an error of a file: what Python itself raises, if it is one of the
/// operating system or of a Python file.
pub(crate) fn file_error(py: Python<'_>, error: &Error) -> PyErr {
    let source = error.source().and_then(|e| e.downcast_ref::<io::Error>());
    if let Some(source) = source {
        if let Some(exception) = source.get_ref().and_then(|e| e.downcast_ref::<PyErr>()) {
            return exception.clone_ref(py);
        }
        // With the number, Python picks the class, such as FileNotFoundError.
        return match source.raw_os_error() {
            Some(code) => PyOSError::new_err((code, error.message().to_owned())),
            None => PyOSError::new_err(error.message().to_owned()),
        };
    }
    match error.kind() {
        ErrorKind::Unsupported => PyNotImplementedError::new_err(error.message().to_owned()),
        ErrorKind::Operation => PyOSError::new_err(error.message().to_owned()),
        _ => PyValueError::new_err(error.message().to_owned()),
    }
}
