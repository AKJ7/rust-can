//! Sending periodically: by the adapter if it can, or by a thread that doesn't need the GIL.

use std::sync::{Arc, Mutex, PoisonError};

use canbus::{Error, ErrorKind, Frame, Message, Periodic, Timestamp};
use pyo3::prelude::*;

use crate::bus::to_duration;
use crate::drop_detached;
use crate::error::bus_error;
use crate::message::{Flavour, PythonMessage, to_python};
use crate::shared::SharedBus;

/// Frames that are being sent, one after the other, one in each period.
#[pyclass(frozen)]
pub(crate) struct PeriodicTask {
    /// `None` once it was stopped.
    task: Mutex<Option<canbus::PeriodicTask>>,
    flavour: Flavour,
}

impl PeriodicTask {
    pub(crate) fn start(
        py: Python<'_>,
        flavour: Flavour,
        bus: &SharedBus,
        messages: &[PythonMessage<'_>],
        period: f64,
        duration: Option<f64>,
        modifier: Option<Py<PyAny>>,
    ) -> PyResult<Self> {
        let frames = to_frames(messages)?;
        let period = to_duration(Some(period)).unwrap_or_default();
        let duration = to_duration(duration);
        let spawn = || {
            // The bus itself, so that the task ends when it is closed.
            let bus: Arc<dyn canbus::Bus> = bus.get()?;
            let mut periodic = Periodic::start(&bus, &frames, period);
            if let Some(duration) = duration {
                periodic = periodic.duration(duration);
            }
            if let Some(modifier) = modifier {
                periodic = periodic.modifier(move |frame| modify(flavour, &modifier, frame));
            }
            periodic.spawn()
        };
        let task = py.detach(spawn).map_err(|e| bus_error(py, flavour, &e))?;
        Ok(Self {
            task: Mutex::new(Some(task)),
            flavour,
        })
    }

    /// Does something with the task without the GIL, which its thread may be waiting for.
    fn with<T: Send>(
        &self,
        py: Python<'_>,
        call: impl FnOnce(&canbus::PeriodicTask) -> T + Send,
    ) -> Option<T> {
        py.detach(|| {
            let task = self.task.lock().unwrap_or_else(PoisonError::into_inner);
            task.as_ref().map(call)
        })
    }
}

fn to_frames(messages: &[PythonMessage<'_>]) -> PyResult<Vec<Frame>> {
    messages.iter().map(PythonMessage::frame).collect()
}

/// Lets a Python function change the message before it is sent. After an exception, which is
/// logged, the frame is sent as it was.
fn modify(flavour: Flavour, modifier: &Py<PyAny>, frame: &mut Frame) {
    let call = |py: Python<'_>| -> PyResult<()> {
        let msg = Message::new(frame.clone(), Timestamp::ZERO);
        let none = py.None().into_bound(py);
        if let Some(msg) = to_python(py, flavour, &msg, &none, 0, true)? {
            modifier.call1(py, (&msg,))?;
            *frame = msg.extract::<PythonMessage<'_>>()?.frame()?;
        }
        Ok(())
    };
    // Not if Python is shutting down.
    if let Some(Err(e)) = Python::try_attach(call) {
        log::error!("the function that modifies a periodic message failed: {e}");
    }
}

#[pymethods]
impl PeriodicTask {
    /// Goes on with other contents, or fails if they don't fit the present ones.
    #[allow(clippy::needless_pass_by_value)] // which pyo3 needs
    fn update(&self, py: Python<'_>, messages: Vec<PythonMessage<'_>>) -> PyResult<()> {
        let frames = to_frames(&messages)?;
        self.with(py, |task| task.update(&frames))
            .unwrap_or_else(|| Err(Error::new(ErrorKind::Closed, "the task was stopped")))
            .map_err(|e| bus_error(py, self.flavour, &e))
    }

    /// Stops sending. Doing it again does nothing.
    fn stop(&self, py: Python<'_>) -> PyResult<()> {
        py.detach(|| {
            let task = self
                .task
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .take();
            task.map_or(Ok(()), canbus::PeriodicTask::stop)
        })
        .map_err(|e| bus_error(py, self.flavour, &e))
    }

    fn is_running(&self, py: Python<'_>) -> bool {
        self.with(py, canbus::PeriodicTask::is_running)
            .unwrap_or(false)
    }

    /// How many were sent and how many could not be, and how many seconds the latest one was
    /// late. `None` if the adapter sends, or if it was stopped.
    fn stats(&self, py: Python<'_>) -> Option<(u64, u64, f64)> {
        let stats = self.with(py, canbus::PeriodicTask::stats)??;
        Some((stats.sent, stats.failed, stats.max_lateness.as_secs_f64()))
    }
}

impl Drop for PeriodicTask {
    fn drop(&mut self) {
        let task = self.task.get_mut().unwrap_or_else(PoisonError::into_inner);
        if let Some(task) = task.take() {
            drop_detached(task);
        }
    }
}
