//! The native part of the Python package `rust_can`. Its Python part has the classes that
//! python-can expects.

mod batch;
mod bit_timing;
mod bus;
mod error;
mod log_file;
mod message;
mod periodic;
mod protocols;
mod shared;

use pyo3::prelude::*;

#[pymodule]
mod _native {
    #[pymodule_export]
    use super::bit_timing::{
        timing_btr, timing_from_bitrate, timing_from_registers, timing_from_sample_point,
        timing_tolerance, timing_validate, timing_with_clock,
    };
    #[pymodule_export]
    use super::bus::{Bus, configuration, detect, interfaces};
    #[pymodule_export]
    use super::log_file::{Reader, Writer};
    #[pymodule_export]
    use super::periodic::PeriodicTask;
    #[pymodule_export]
    use super::protocols::canopen::{
        CanOpenEvent, LocalNode, Network, RemoteNode, canopen_objects,
    };
    #[pymodule_export]
    use super::protocols::isotp::{Address, IsoTp};
    #[pymodule_export]
    use super::protocols::j1939::{J1939, J1939Message, j1939_name, j1939_name_fields};
    #[pymodule_export]
    use super::protocols::uds::{UdsClient, UdsEndpoint, UdsServer, uds_image, uds_names};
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
