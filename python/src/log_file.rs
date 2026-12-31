//! Reading and writing log files.

use std::io::{self, Read, Write};
use std::path::PathBuf;
use std::sync::{Mutex, PoisonError};

use canbus::{Channel, Error, FrameBatch, Message, Timestamp, TimestampSource};
use canbus_io::{Format, LogReader, LogWriter, WriteOptions};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyDict, PyString};

use crate::batch::to_columns;
use crate::drop_detached;
use crate::error::file_error;
use crate::message::{Flavour, PythonMessage, to_channel, to_python};

/// Messages of a file on disk are read this many at a time, to take the GIL less often. More
/// don't make it faster.
const BATCH: usize = 512;

fn to_format(name: &str) -> PyResult<Format> {
    match name {
        "asc" => Ok(Format::Asc),
        "blf" => Ok(Format::Blf),
        "csv" => Ok(Format::Csv),
        "mf4" => Ok(Format::Mf4),
        "log" => Ok(Format::Candump),
        "pcap" => Ok(Format::Pcap),
        "pcapng" => Ok(Format::PcapNg),
        "sqlite" => Ok(Format::Sqlite),
        "trc" => Ok(Format::Trc),
        _ => Err(PyValueError::new_err(format!("unknown format `{name}`"))),
    }
}

/// A Python file, binary or of text.
struct PythonFile {
    file: Py<PyAny>,
    text: bool,
    /// What was read but didn't fit.
    rest: Vec<u8>,
}

impl PythonFile {
    fn new(file: Py<PyAny>, text: bool) -> Self {
        Self {
            file,
            text,
            rest: Vec::new(),
        }
    }

    fn with<T>(&self, call: impl FnOnce(&Bound<'_, PyAny>) -> PyResult<T>) -> io::Result<T> {
        Python::try_attach(|py| call(self.file.bind(py)).map_err(io::Error::from))
            .unwrap_or_else(|| Err(io::Error::other("Python is shutting down")))
    }
}

impl Read for PythonFile {
    fn read(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        if self.rest.is_empty() {
            let wanted = buffer.len();
            self.rest = self.with(|file| {
                let read = file.call_method1("read", (wanted,))?;
                if let Ok(text) = read.cast::<PyString>() {
                    // Such text can't be valid UTF-8, but the formats are ASCII.
                    return Ok(text.to_string_lossy().into_owned().into_bytes());
                }
                read.extract::<Vec<u8>>()
            })?;
        }
        let n = self.rest.len().min(buffer.len());
        buffer[..n].copy_from_slice(&self.rest[..n]);
        self.rest.drain(..n);
        Ok(n)
    }
}

impl Write for PythonFile {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        self.with(|file| {
            if self.text {
                let text = String::from_utf8_lossy(bytes);
                file.call_method1("write", (text,))?;
            } else {
                file.call_method1("write", (PyBytes::new(file.py(), bytes),))?;
            }
            Ok(())
        })?;
        Ok(bytes.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        self.with(|file| file.call_method0("flush").map(drop))
    }
}

struct Reading {
    /// `None` once it is closed.
    reader: Option<LogReader>,
    /// An error that came after messages which are returned first.
    error: Option<Error>,
}

/// Reads a log file.
#[pyclass(frozen)]
pub(crate) struct Reader {
    state: Mutex<Reading>,
    batch: usize,
    /// Whether times are since the start of the recording.
    relative: bool,
    /// Whether errors in the file are those of Linux.
    linux_errors: bool,
    flavour: Flavour,
}

#[pymethods]
impl Reader {
    /// Reads a file by its path, or a Python file. With `python_can`, its messages are those
    /// of python-can.
    #[new]
    fn new(
        py: Python<'_>,
        path: Option<PathBuf>,
        file: Py<PyAny>,
        format: &str,
        relative: bool,
        python_can: bool,
    ) -> PyResult<Self> {
        let format = to_format(format)?;
        // Messages from a pipe shouldn't wait for others.
        let batch = match &path {
            Some(path) if path.is_file() => BATCH,
            _ => 1,
        };
        let open = move || match path {
            Some(path) => LogReader::open_as(path, format),
            None => LogReader::new(format, PythonFile::new(file, false)),
        };
        let reader = py.detach(open).map_err(|e| file_error(py, &e))?;
        Ok(Self {
            state: Mutex::new(Reading {
                reader: Some(reader),
                error: None,
            }),
            batch,
            relative,
            linux_errors: matches!(format, Format::Candump | Format::Pcap | Format::PcapNg),
            flavour: Flavour::new(python_can),
        })
    }

    /// Some of the next messages. An empty list means that there are no more.
    fn read<'py>(&self, py: Python<'py>) -> PyResult<Vec<Bound<'py, PyAny>>> {
        loop {
            let messages = py
                .detach(|| self.next_messages())
                .map_err(|e| file_error(py, &e))?;
            if messages.is_empty() {
                return Ok(Vec::new());
            }
            let none = py.None().into_bound(py);
            let mut result = Vec::with_capacity(messages.len());
            for (msg, start) in &messages {
                result.extend(to_python(
                    py,
                    self.flavour,
                    msg,
                    &none,
                    *start,
                    self.linux_errors,
                )?);
            }
            // All of them may be CAN XL frames.
            if !result.is_empty() {
                return Ok(result);
            }
            py.check_signals()?;
        }
    }

    /// The columns of up to `max` of the next messages. `None` if there are no more.
    fn read_batch<'py>(&self, py: Python<'py>, max: usize) -> PyResult<Option<Bound<'py, PyDict>>> {
        let (batch, start) = py
            .detach(|| self.next_batch(max))
            .map_err(|e| file_error(py, &e))?;
        if batch.is_empty() {
            return Ok(None);
        }
        to_columns(py, batch, start, |_| None).map(Some)
    }

    /// How many lines or objects were skipped so far because they are malformed.
    fn skipped(&self, py: Python<'_>) -> u64 {
        // Not while waiting for another thread that reads and may want the GIL.
        py.detach(|| {
            let state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            state.reader.as_ref().map_or(0, LogReader::skipped_lines)
        })
    }

    fn close(&self, py: Python<'_>) {
        py.detach(|| {
            let mut state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            state.reader = None;
            state.error = None;
        });
    }
}

impl Reader {
    /// The next messages, each with the time that its own counts from.
    fn next_messages(&self) -> canbus::Result<Vec<(Message, u64)>> {
        let mut state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
        if let Some(e) = state.error.take() {
            state.reader = None;
            return Err(e);
        }
        let mut messages = Vec::with_capacity(self.batch);
        let Some(reader) = &mut state.reader else {
            return Ok(messages);
        };
        while messages.len() < self.batch {
            match reader.next() {
                Some(Ok(msg)) => {
                    let start = reader.start().filter(|_| self.relative);
                    messages.push((msg, start.map_or(0, |start| start.as_nanos())));
                }
                Some(Err(e)) if messages.is_empty() => return Err(e),
                Some(Err(e)) => {
                    state.error = Some(e);
                    break;
                }
                None => break,
            }
        }
        Ok(messages)
    }
}

impl Reader {
    /// The next messages as a batch, and the time in seconds that theirs count from.
    fn next_batch(&self, max: usize) -> canbus::Result<(FrameBatch, f64)> {
        let mut state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
        let mut batch = FrameBatch::new();
        if let Some(e) = state.error.take() {
            state.reader = None;
            return Err(e);
        }
        let Some(reader) = &mut state.reader else {
            return Ok((batch, 0.0));
        };
        let result = reader.read_batch(&mut batch, max);
        let start = reader.start().filter(|_| self.relative);
        if let Err(e) = result {
            if batch.is_empty() {
                return Err(e);
            }
            state.error = Some(e);
        }
        Ok((batch, start.map_or(0.0, |start| start.as_secs_f64())))
    }
}

impl Drop for Reader {
    fn drop(&mut self) {
        let state = self.state.get_mut().unwrap_or_else(PoisonError::into_inner);
        if let Some(reader) = state.reader.take() {
            drop_detached(reader);
        }
    }
}

/// Writes a log file.
#[pyclass(frozen)]
pub(crate) struct Writer {
    /// `None` once it is finished.
    writer: Mutex<Option<LogWriter>>,
    /// For messages that have none.
    channel: Option<Channel>,
}

#[pymethods]
impl Writer {
    /// Writes a file by its path, or a Python file. `level` is how much to compress. With
    /// `append`, a file that exists is continued; a Python file must be ready for that.
    #[new]
    #[allow(clippy::too_many_arguments)] // they have names in Python
    fn new(
        py: Python<'_>,
        path: Option<PathBuf>,
        file: Py<PyAny>,
        text: bool,
        format: &str,
        channel: &Bound<'_, PyAny>,
        level: Option<u32>,
        append: bool,
    ) -> PyResult<Self> {
        let format = to_format(format)?;
        let channel = to_channel(channel)?;
        let mut options = WriteOptions::new();
        if let Some(level) = level {
            options = options.compression(level);
        }
        let create = move || match path {
            Some(path) if append => LogWriter::append_as(path, format, options),
            Some(path) => LogWriter::create_as(path, format, options),
            None => LogWriter::new(format, PythonFile::new(file, text), options),
        };
        let writer = py.detach(create).map_err(|e| file_error(py, &e))?;
        Ok(Self {
            writer: Mutex::new(Some(writer)),
            channel,
        })
    }

    /// Writes a message.
    #[allow(clippy::needless_pass_by_value)] // which pyo3 needs
    fn write(&self, py: Python<'_>, msg: PythonMessage<'_>) -> PyResult<()> {
        let msg = msg.message(self.channel.as_ref())?;
        self.with(py, |writer| writer.write(&msg))
    }

    /// Writes text that is no message, at this time.
    fn write_event(&self, py: Python<'_>, text: &str, time: f64) -> PyResult<()> {
        let time = Timestamp::from_secs_f64(time, TimestampSource::Unknown);
        self.with(py, |writer| writer.write_event(text, time))
    }

    /// About how large the file is so far, in bytes.
    fn size(&self, py: Python<'_>) -> Option<u64> {
        py.detach(|| {
            let writer = self.writer.lock().unwrap_or_else(PoisonError::into_inner);
            writer.as_ref().map(LogWriter::size)
        })
    }

    /// Completes the file. Doing it again does nothing.
    fn finish(&self, py: Python<'_>) -> PyResult<()> {
        py.detach(|| {
            let mut writer = self.writer.lock().unwrap_or_else(PoisonError::into_inner);
            writer.take().map_or(Ok(()), LogWriter::finish)
        })
        .map_err(|e| file_error(py, &e))
    }
}

impl Writer {
    fn with(
        &self,
        py: Python<'_>,
        call: impl FnOnce(&mut LogWriter) -> canbus::Result<()> + Send,
    ) -> PyResult<()> {
        let result = py.detach(|| {
            let mut writer = self.writer.lock().unwrap_or_else(PoisonError::into_inner);
            writer.as_mut().map(call)
        });
        match result {
            Some(result) => result.map_err(|e| file_error(py, &e)),
            None => Err(PyValueError::new_err("the file is closed")),
        }
    }
}

impl Drop for Writer {
    fn drop(&mut self) {
        let writer = self
            .writer
            .get_mut()
            .unwrap_or_else(PoisonError::into_inner);
        if let Some(writer) = writer.take() {
            drop_detached(writer);
        }
    }
}
