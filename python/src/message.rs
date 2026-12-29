//! Messages of Python to and from ours: `rust_can.Message`, and python-can's `can.Message`.

use canbus::{
    Channel, DataFrame, Direction, ErrorClass, ErrorFrame, FdFrame, Frame, FrameError, IdExt as _,
    Message, RemoteFrame, Timestamp, TimestampSource, XlFrame, id,
};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::sync::PyOnceLock;
use pyo3::types::{PyByteArray, PyDict, PyInt, PyString, PyType};

/// Whose messages and exceptions Python gets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Flavour {
    /// Those of `rust_can`.
    Own,
    /// Those of python-can, for the plugin.
    PythonCan,
}

impl Flavour {
    pub(crate) fn new(python_can: bool) -> Self {
        if python_can {
            Self::PythonCan
        } else {
            Self::Own
        }
    }

    /// The class of its messages.
    fn message(self, py: Python<'_>) -> PyResult<&Bound<'_, PyType>> {
        static OWN: PyOnceLock<Py<PyType>> = PyOnceLock::new();
        static PYTHON_CAN: PyOnceLock<Py<PyType>> = PyOnceLock::new();
        match self {
            Self::Own => OWN.import(py, "rust_can.message", "Message"),
            Self::PythonCan => PYTHON_CAN.import(py, "can", "Message"),
        }
    }

    /// The module with its exceptions.
    pub(crate) fn exceptions(self) -> &'static str {
        match self {
            Self::Own => "rust_can.exceptions",
            Self::PythonCan => "can.exceptions",
        }
    }
}

/// SDU type, VCID, acceptance field, SEC and RRS: the `xl` of a `rust_can.Message`.
type Xl = (u8, u8, u32, bool, bool);

/// A message of this flavour, or `None` for CAN XL frames, which python-can doesn't know.
///
/// `channel` is for messages that have none. Times are from `start` on, in nanoseconds.
/// Unless `linux_errors` is set, errors without details have none in Python either, instead
/// of those that Linux gives them.
pub(crate) fn to_python<'py>(
    py: Python<'py>,
    flavour: Flavour,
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
    let mut xl: Option<Xl> = None;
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
        Frame::Xl(frame) if flavour == Flavour::Own => {
            id = frame.priority().into();
            xl = Some((
                frame.sdt(),
                frame.vcid(),
                frame.af(),
                frame.sec(),
                frame.rrs(),
            ));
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
    let class = flavour.message(py)?;
    let is_rx = msg.direction == Direction::Rx;
    let data = PyByteArray::new(py, data);
    let values = (
        timestamp, id, extended, remote, error, channel, dlc, data, fd, is_rx, brs, esi,
    );
    let result = match xl {
        None => class.call1(values),
        Some(xl) => {
            let kwargs = PyDict::new(py);
            kwargs.set_item("xl", xl)?;
            class.call(values, Some(&kwargs))
        }
    };
    result.map(Some)
}

/// Whether an error frame only says that there was an error.
fn is_bare(error: &ErrorFrame) -> bool {
    let none = ErrorFrame::default();
    *error == none || *error == ErrorFrame::new(ErrorClass::BUS_ERROR)
}

/// What a message holds.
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
    /// python-can's have none.
    #[pyo3(default)]
    xl: Option<Xl>,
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
        if let Some((sdt, vcid, af, sec, rrs)) = self.xl {
            let priority = u16::try_from(self.arbitration_id).unwrap_or(u16::MAX);
            let frame = XlFrame::new(priority, &bytes).map_err(invalid)?;
            let frame = frame.with_sdt(sdt).with_vcid(vcid).with_af(af);
            return Ok(frame.with_sec(sec).with_rrs(rrs).into());
        }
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
