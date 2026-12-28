//! python-can's `Message` to and from ours.

use canbus::{
    Channel, DataFrame, Direction, ErrorClass, ErrorFrame, FdFrame, Frame, FrameError, IdExt as _,
    Message, RemoteFrame, Timestamp, TimestampSource, id,
};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::sync::PyOnceLock;
use pyo3::types::{PyByteArray, PyInt, PyString, PyType};

static MESSAGE: PyOnceLock<Py<PyType>> = PyOnceLock::new();

/// A `can.Message`, or `None` for CAN XL frames, which python-can doesn't know.
///
/// `channel` is for messages that have none. Times are from `start` on, in nanoseconds.
/// Unless `linux_errors` is set, errors without details have none in Python either, instead
/// of those that Linux gives them.
pub(crate) fn to_python<'py>(
    py: Python<'py>,
    msg: &Message,
    channel: &Bound<'py, PyAny>,
    start: u64,
    linux_errors: bool,
) -> PyResult<Option<Bound<'py, PyAny>>> {
    let (mut id, mut extended) = match msg.frame.id() {
        Some(id) => (id.as_raw(), id.is_extended()),
        None => (0, false),
    };
    let (mut remote, mut error, mut fd, mut brs, mut esi) = (false, false, false, false, false);
    let mut dlc = msg.frame.len();
    let details;
    let mut data = msg.frame.data();
    match &msg.frame {
        Frame::Data(_) => {}
        Frame::Remote(frame) => {
            remote = true;
            dlc = usize::from(frame.dlc());
        }
        Frame::Fd(frame) => (fd, brs, esi) = (true, frame.brs(), frame.esi()),
        Frame::Error(frame) if !linux_errors && is_bare(frame) => (extended, error) = (true, true),
        Frame::Error(frame) => {
            error = true;
            // As SocketCAN has them, which is also what python-can's messages hold there.
            (id, details) = frame.to_linux();
            data = &details;
            dlc = details.len();
        }
        _ => return Ok(None),
    }
    let nanos = msg.timestamp.as_nanos().saturating_sub(start);
    let timestamp = Timestamp::from_nanos(nanos, msg.timestamp.source()).as_secs_f64();
    let channel = match &msg.channel {
        Some(Channel::Index(index)) => index.into_pyobject(py)?.into_any(),
        Some(Channel::Name(name)) => PyString::new(py, name).into_any(),
        None => channel.clone(),
    };
    // Without names, as it is faster. The order is part of python-can's interface.
    let class = MESSAGE.import(py, "can", "Message")?;
    class
        .call1((
            timestamp,
            id,
            extended,
            remote,
            error,
            channel,
            dlc,
            PyByteArray::new(py, data),
            fd,
            msg.direction == Direction::Rx,
            brs,
            esi,
        ))
        .map(Some)
}

/// Whether an error frame only says that there was an error.
fn is_bare(error: &ErrorFrame) -> bool {
    let none = ErrorFrame::default();
    *error == none || *error == ErrorFrame::new(ErrorClass::BUS_ERROR)
}

/// What a `can.Message` holds.
#[allow(clippy::struct_excessive_bools)] // they are python-can's
#[derive(FromPyObject)]
pub(crate) struct PythonMessage<'py> {
    timestamp: f64,
    arbitration_id: u32,
    is_extended_id: bool,
    is_remote_frame: bool,
    is_error_frame: bool,
    channel: Bound<'py, PyAny>,
    dlc: usize,
    data: Bound<'py, PyAny>,
    is_fd: bool,
    is_rx: bool,
    bitrate_switch: bool,
    error_state_indicator: bool,
}

impl PythonMessage<'_> {
    /// Its frame.
    ///
    /// # Errors
    ///
    /// `ValueError` for one that doesn't exist, such as with a DLC that is not the length of
    /// its data.
    pub(crate) fn frame(&self) -> PyResult<Frame> {
        let bytes: Vec<u8> = match self.data.cast::<PyByteArray>() {
            Ok(data) => data.to_vec(),
            Err(_) => self.data.extract()?,
        };
        if self.is_error_frame {
            if bytes.len() > 8 {
                return Err(PyValueError::new_err("error frames have at most 8 bytes"));
            }
            let mut details = [0; 8];
            details[..bytes.len()].copy_from_slice(&bytes);
            let class = self.arbitration_id & 0x1FFF_FFFF;
            return Ok(ErrorFrame::from_linux(class, details).into());
        }
        let invalid = |e: FrameError| PyValueError::new_err(e.to_string());
        let id = if self.is_extended_id {
            id::extended(self.arbitration_id)
        } else {
            let too_large = FrameError::InvalidId {
                raw: self.arbitration_id,
                extended: false,
            };
            u16::try_from(self.arbitration_id)
                .map_err(|_| too_large)
                .and_then(id::standard)
        }
        .map_err(invalid)?;
        if self.is_remote_frame {
            if self.is_fd {
                return Err(PyValueError::new_err("CAN FD has no remote frames"));
            }
            let dlc = u8::try_from(self.dlc).unwrap_or(u8::MAX);
            return Ok(RemoteFrame::new(id, dlc).map_err(invalid)?.into());
        }
        if self.dlc != bytes.len() {
            return Err(PyValueError::new_err(format!(
                "the DLC is {}, but there are {} bytes of data",
                self.dlc,
                bytes.len()
            )));
        }
        if self.is_fd {
            let frame = FdFrame::new(id, &bytes).map_err(invalid)?;
            let frame = frame
                .with_brs(self.bitrate_switch)
                .with_esi(self.error_state_indicator);
            return Ok(frame.into());
        }
        Ok(DataFrame::new(id, &bytes).map_err(invalid)?.into())
    }

    /// The whole message, on this channel if it has none.
    pub(crate) fn message(&self, channel: Option<&Channel>) -> PyResult<Message> {
        let time = Timestamp::from_secs_f64(self.timestamp, TimestampSource::Unknown);
        let direction = if self.is_rx {
            Direction::Rx
        } else {
            Direction::Tx
        };
        let mut msg = Message::new(self.frame()?, time).with_direction(direction);
        msg.channel = to_channel(&self.channel)?.or_else(|| channel.cloned());
        Ok(msg)
    }
}

/// A channel as python-can names them: a number, or anything else by its text.
pub(crate) fn to_channel(channel: &Bound<'_, PyAny>) -> PyResult<Option<Channel>> {
    if channel.is_none() {
        return Ok(None);
    }
    if channel.is_instance_of::<PyInt>() {
        if let Ok(index) = channel.extract::<u32>() {
            return Ok(Some(index.into()));
        }
    }
    Ok(Some(channel.str()?.to_string().into()))
}
