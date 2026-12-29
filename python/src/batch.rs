//! Many messages at once, as the bytes of columns, which `rust_can.FrameBatch` makes numpy
//! arrays of.

use canbus::{Channel, FrameBatch};
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyDict};

/// The numbers of a column one after the other, in the byte order of this computer.
fn column<'py, T: Copy, const N: usize>(
    py: Python<'py>,
    values: &[T],
    to_bytes: impl Fn(T) -> [u8; N],
) -> PyResult<Bound<'py, PyBytes>> {
    PyBytes::new_with(py, values.len() * N, |bytes| {
        for (to, value) in bytes.chunks_exact_mut(N).zip(values) {
            to.copy_from_slice(&to_bytes(*value));
        }
        Ok(())
    })
}

fn channel_object<'py>(py: Python<'py>, channel: &Channel) -> PyResult<Bound<'py, PyAny>> {
    Ok(match channel {
        Channel::Index(index) => index.into_pyobject(py)?.into_any(),
        Channel::Name(name) => name.as_ref().into_pyobject(py)?.into_any(),
    })
}

/// The columns by their names. Times are from `start` on, in seconds. `channel` gives what
/// a channel is in Python if it is not its number or name.
pub(crate) fn to_columns<'py>(
    py: Python<'py>,
    batch: FrameBatch,
    start: f64,
    channel: impl Fn(Option<&Channel>) -> Option<Bound<'py, PyAny>>,
) -> PyResult<Bound<'py, PyDict>> {
    let channel = |given: Option<&Channel>| match (channel(given), given) {
        (Some(object), _) => Ok(object),
        (None, Some(given)) => channel_object(py, given),
        (None, None) => Ok(py.None().into_bound(py)),
    };
    let columns = batch.into_columns();
    let dict = PyDict::new(py);
    let times = column(py, &columns.timestamps, |t| (t - start).to_ne_bytes())?;
    dict.set_item("timestamp", times)?;
    dict.set_item("id", column(py, &columns.ids, u32::to_ne_bytes)?)?;
    dict.set_item("flags", PyBytes::new(py, &columns.flags))?;
    dict.set_item("dlc", PyBytes::new(py, &columns.dlcs))?;
    dict.set_item("length", column(py, &columns.lengths, u16::to_ne_bytes)?)?;
    dict.set_item("width", columns.width)?;
    dict.set_item("data", PyBytes::new(py, &columns.data))?;
    if let Some(xl) = &columns.xl {
        // SDU type, flags and acceptance field, without gaps.
        let bytes = column(py, xl, |xl| {
            let [a, b, c, d] = xl.af.to_ne_bytes();
            [xl.sdt, xl.flags, a, b, c, d]
        })?;
        dict.set_item("xl", bytes)?;
    }
    match &columns.channels {
        None => dict.set_item("channel", channel(columns.channel.as_ref())?)?,
        Some(channels) => {
            let channels: PyResult<Vec<_>> = channels.iter().map(|c| channel(c.as_ref())).collect();
            dict.set_item("channels", channels?)?;
        }
    }
    Ok(dict)
}
