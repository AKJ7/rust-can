//! The native part of the Python package `rust_can`. Its Python part has the classes that
//! python-can expects.

mod bus;
mod error;
mod log_file;
mod message;

use pyo3::prelude::*;

#[pymodule]
mod _native {
    #[pymodule_export]
    use super::bus::{Bus, detect, interfaces};
    #[pymodule_export]
    use super::log_file::{Reader, Writer};
    use pyo3::prelude::*;

    #[pymodule_init]
    #[allow(clippy::unnecessary_wraps)] // which pyo3 needs
    fn init(_module: &Bound<'_, PyModule>) -> PyResult<()> {
        // Warnings of the backends go to Python's `logging`. It is there already if this
        // module was loaded before.
        let _ = pyo3_log::try_init();
        Ok(())
    }
}

/// Drops something without the GIL, as its threads may be waiting for that to log
/// something or to read a Python file.
fn drop_detached<T: Send>(value: T) {
    let mut value = Some(value);
    if Python::try_attach(|py| py.detach(|| drop(value.take()))).is_none() {
        // Python is shutting down.
        drop(value);
    }
}
