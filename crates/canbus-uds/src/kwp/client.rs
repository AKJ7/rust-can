//! [`KwpClient`]: a tester that asks one control unit.

use alloc::format;
use alloc::vec::Vec;
use core::time::Duration;

use super::{DtcGroup, KwpDtc, MeasuredValue, RULES, Service, decode_block_len, decode_dtcs};
use crate::error::{Result, UdsError};
use crate::exchange::Timing;
use crate::tester::{Present, Tester};
use crate::transport::Transport;

const PRESENT: Present = Present {
    request: &[Service::TESTER_PRESENT.0],
    answered: true,
};

/// Asks a control unit in KWP2000, blocking. It works like [`Client`](crate::Client), but a
/// refusal is an [`UdsError::Kwp`].
///
/// Methods return what follows the service and identifier in an answer.
///
/// ```no_run
/// use canbus_uds::kwp::KwpClient;
/// use canbus_uds::tp20::Tp20;
///
/// // The engine of a VW, over TP 2.0
/// let engine = KwpClient::new(Tp20::connect(canbus::open("socketcan:can0".parse()?)?, 0x01)?);
/// engine.start_session(0x89)?;
/// for value in engine.measured_values(1)? {
///     println!("{value}");
/// }
/// # Ok::<(), canbus::Error>(())
/// ```
#[derive(Debug)]
pub struct KwpClient<T: Transport> {
    tester: Tester<T>,
}

impl<T: Transport> KwpClient<T> {
    /// Uses a transport for one control unit.
    pub fn new(transport: T) -> Self {
        Self {
            tester: Tester::new(transport, RULES, PRESENT),
        }
    }

    /// With other times to wait.
    #[must_use]
    pub fn with_timing(self, timing: Timing) -> Self {
        self.tester.lock().timing = timing;
        self
    }

    /// Sends an encoded request and returns the answer as it is. `None` means that no answer
    /// was asked for, and that there was no refusal.
    ///
    /// # Errors
    ///
    /// - [`UdsError::Kwp`] if the control unit refuses.
    /// - [`UdsError::Timeout`] if it doesn't answer.
    /// - [`UdsError::Transport`] if sending or receiving fails.
    pub fn request_raw(&self, request: &[u8]) -> Result<Option<Vec<u8>>> {
        self.tester.lock().exchange(request)
    }

    /// Asks for a service, and returns what follows the first byte of the answer.
    ///
    /// # Errors
    ///
    /// Those of [`KwpClient::request_raw`].
    pub fn request(&self, service: Service, data: &[u8]) -> Result<Vec<u8>> {
        let answer = self.request_raw(&[&[service.0], data].concat())?;
        let mut answer = answer.ok_or(UdsError::Timeout)?;
        answer.remove(0);
        Ok(answer)
    }

    /// The same, without the identifier that the answer repeats.
    fn about(&self, service: Service, id: &[u8], data: &[u8]) -> Result<Vec<u8>> {
        let answer = self.request(service, &[id, data].concat())?;
        // One that is there is the right one. Not all control units send it.
        Ok(answer.get(id.len()..).unwrap_or_default().to_vec())
    }

    // Sessions

    /// Starts a session, such as `81` for the default one, or `89` in the VW group.
    ///
    /// # Errors
    ///
    /// Those of [`KwpClient::request_raw`].
    pub fn start_session(&self, session: u8) -> Result<Vec<u8>> {
        self.about(Service::START_SESSION, &[session], &[])
    }

    /// Goes back to the default session.
    ///
    /// # Errors
    ///
    /// Those of [`KwpClient::request_raw`].
    pub fn stop_session(&self) -> Result<()> {
        self.request(Service::STOP_SESSION, &[]).map(drop)
    }

    /// Restarts the control unit. `01` is as if the power had been off.
    ///
    /// # Errors
    ///
    /// Those of [`KwpClient::request_raw`].
    pub fn reset(&self, mode: u8) -> Result<()> {
        self.request(Service::ECU_RESET, &[mode]).map(drop)
    }

    /// Tells the control unit that somebody is here, once.
    ///
    /// # Errors
    ///
    /// Those of [`KwpClient::request_raw`].
    pub fn tester_present(&self) -> Result<()> {
        self.request(Service::TESTER_PRESENT, &[]).map(drop)
    }

    /// Sends `TesterPresent` from a thread whenever nothing else was sent for this long, so
    /// that the control unit stays in the session. 2 s is usual. Whatever it answers is
    /// ignored.
    ///
    /// # Errors
    ///
    /// - [`UdsError::Invalid`] if the interval is zero.
    /// - [`UdsError::Transport`] if there can be no thread.
    pub fn keep_alive(&self, interval: Duration) -> Result<()>
    where
        T: Send + 'static,
    {
        self.tester.keep_alive(interval)
    }

    /// Ends [`KwpClient::keep_alive`].
    pub fn stop_keep_alive(&self) {
        self.tester.stop_keep_alive();
    }

    // Data

    /// Reads what the control unit says about itself. `option` selects what, such as `90` for
    /// the vehicle's number, or `9B` for the part number in the VW group.
    ///
    /// # Errors
    ///
    /// Those of [`KwpClient::request_raw`].
    pub fn read_identification(&self, option: u8) -> Result<Vec<u8>> {
        self.about(Service::READ_IDENTIFICATION, &[option], &[])
    }

    /// Reads data with an identifier of one byte.
    ///
    /// # Errors
    ///
    /// Those of [`KwpClient::request_raw`].
    pub fn read_local(&self, id: u8) -> Result<Vec<u8>> {
        self.about(Service::READ_LOCAL, &[id], &[])
    }

    /// Writes data with an identifier of one byte.
    ///
    /// # Errors
    ///
    /// Those of [`KwpClient::request_raw`].
    pub fn write_local(&self, id: u8, data: &[u8]) -> Result<()> {
        self.about(Service::WRITE_LOCAL, &[id], data).map(drop)
    }

    /// Reads a group of measured values from a control unit of the VW group.
    ///
    /// # Errors
    ///
    /// Those of [`KwpClient::request_raw`].
    pub fn measured_values(&self, group: u8) -> Result<Vec<MeasuredValue>> {
        Ok(MeasuredValue::all(&self.read_local(group)?))
    }

    /// Reads data with an identifier of two bytes.
    ///
    /// # Errors
    ///
    /// Those of [`KwpClient::request_raw`].
    pub fn read_common(&self, id: u16) -> Result<Vec<u8>> {
        self.about(Service::READ_COMMON, &id.to_be_bytes(), &[])
    }

    /// Writes data with an identifier of two bytes.
    ///
    /// # Errors
    ///
    /// Those of [`KwpClient::request_raw`].
    pub fn write_common(&self, id: u16, data: &[u8]) -> Result<()> {
        self.about(Service::WRITE_COMMON, &id.to_be_bytes(), data)
            .map(drop)
    }

    /// Reads memory.
    ///
    /// # Errors
    ///
    /// Those of [`KwpClient::request_raw`], [`UdsError::Invalid`] if the address has more than
    /// three bytes, and [`UdsError::Malformed`] if the answer has another length.
    pub fn read_memory(&self, address: u32, len: u8) -> Result<Vec<u8>> {
        let request = [&three(address)?[..], &[len]].concat();
        let data = self.request(Service::READ_MEMORY, &request)?;
        if data.len() != usize::from(len) {
            return Err(UdsError::malformed(format!(
                "{} bytes of memory came instead of {len}",
                data.len()
            )));
        }
        Ok(data)
    }

    /// Writes memory, up to 255 bytes.
    ///
    /// # Errors
    ///
    /// Those of [`KwpClient::request_raw`], and [`UdsError::Invalid`] if the address has more
    /// than three bytes or there is too much data.
    pub fn write_memory(&self, address: u32, data: &[u8]) -> Result<()> {
        let len = u8::try_from(data.len())
            .map_err(|_| UdsError::invalid("at most 255 bytes can be written at once"))?;
        let request = [&three(address)?[..], &[len], data].concat();
        self.request(Service::WRITE_MEMORY, &request).map(drop)
    }

    // Fault codes

    /// Reads the stored fault codes of a group.
    ///
    /// # Errors
    ///
    /// Those of [`KwpClient::request_raw`], and [`UdsError::Malformed`] if some are missing in
    /// the answer.
    pub fn dtcs(&self, group: DtcGroup) -> Result<Vec<KwpDtc>> {
        self.dtcs_by_status(0x02, group)
    }

    /// Reads fault codes by status. The status is a kind of question here: `00` for the stored
    /// ones as in SAE J2012, `02` for the stored ones as numbers of the manufacturer, and `01`
    /// and `03` for all that the control unit knows.
    ///
    /// # Errors
    ///
    /// Those of [`KwpClient::dtcs`].
    pub fn dtcs_by_status(&self, status: u8, group: DtcGroup) -> Result<Vec<KwpDtc>> {
        let [high, low] = group.to_bytes();
        decode_dtcs(&self.request(Service::READ_DTCS_BY_STATUS, &[status, high, low])?)
    }

    /// Reads what is known about a fault code, such as the conditions when it was found. What
    /// it means differs between manufacturers.
    ///
    /// # Errors
    ///
    /// Those of [`KwpClient::request_raw`].
    pub fn dtc_status(&self, code: u16) -> Result<Vec<u8>> {
        self.request(Service::READ_DTC_STATUS, &code.to_be_bytes())
    }

    /// Clears the fault codes of a group.
    ///
    /// # Errors
    ///
    /// Those of [`KwpClient::request_raw`].
    pub fn clear_dtcs(&self, group: DtcGroup) -> Result<()> {
        self.request(Service::CLEAR_DTCS, &group.to_bytes())
            .map(drop)
    }

    // Access

    /// Unlocks a level: asks for its seed, and sends the key that `key` makes of it. Does
    /// nothing if it is unlocked already.
    ///
    /// # Errors
    ///
    /// Those of [`KwpClient::request_raw`], [`UdsError::Invalid`] if the level is even, as
    /// those are for keys, and those of `key`.
    pub fn security_access(
        &self,
        level: u8,
        key: impl FnOnce(&[u8]) -> Result<Vec<u8>>,
    ) -> Result<()> {
        if level % 2 == 0 || level == u8::MAX {
            return Err(UdsError::invalid(
                "the level of a seed is odd, and at most FD",
            ));
        }
        let seed = self.about(Service::SECURITY_ACCESS, &[level], &[])?;
        if seed.iter().all(|byte| *byte == 0) {
            return Ok(());
        }
        let key = key(&seed)?;
        self.about(Service::SECURITY_ACCESS, &[level + 1], &key)
            .map(drop)
    }

    // Routines

    /// Starts a routine.
    ///
    /// # Errors
    ///
    /// Those of [`KwpClient::request_raw`].
    pub fn start_routine(&self, id: u8, data: &[u8]) -> Result<Vec<u8>> {
        self.about(Service::START_ROUTINE, &[id], data)
    }

    /// Stops a routine.
    ///
    /// # Errors
    ///
    /// Those of [`KwpClient::request_raw`].
    pub fn stop_routine(&self, id: u8, data: &[u8]) -> Result<Vec<u8>> {
        self.about(Service::STOP_ROUTINE, &[id], data)
    }

    /// Asks how a routine went.
    ///
    /// # Errors
    ///
    /// Those of [`KwpClient::request_raw`]. The code
    /// [`ROUTINE_NOT_COMPLETE`](super::Nrc::ROUTINE_NOT_COMPLETE) means that it still runs.
    pub fn routine_results(&self, id: u8) -> Result<Vec<u8>> {
        self.about(Service::ROUTINE_RESULTS, &[id], &[])
    }

    // Transfers

    /// Announces data for the memory. Returns how long a block may be, if the control unit says
    /// so; this counts all that follows the service. `format` says how the data is compressed
    /// and encrypted, 0 if it isn't.
    ///
    /// # Errors
    ///
    /// Those of [`KwpClient::request_raw`], and [`UdsError::Invalid`] if the address or length
    /// has more than three bytes.
    pub fn request_download(&self, address: u32, format: u8, len: u32) -> Result<Option<usize>> {
        self.request_transfer(Service::REQUEST_DOWNLOAD, address, format, len)
    }

    /// Asks for the contents of the memory, as [`KwpClient::request_download`] does.
    ///
    /// # Errors
    ///
    /// Those of [`KwpClient::request_download`].
    pub fn request_upload(&self, address: u32, format: u8, len: u32) -> Result<Option<usize>> {
        self.request_transfer(Service::REQUEST_UPLOAD, address, format, len)
    }

    fn request_transfer(
        &self,
        service: Service,
        address: u32,
        format: u8,
        len: u32,
    ) -> Result<Option<usize>> {
        let request = [&three(address)?[..], &[format], &three(len)?].concat();
        decode_block_len(&self.request(service, &request)?)
    }

    /// Sends or receives a block. Some control units want a counter at the start of `data`,
    /// others don't, so it is not added here.
    ///
    /// # Errors
    ///
    /// Those of [`KwpClient::request_raw`].
    pub fn transfer_data(&self, data: &[u8]) -> Result<Vec<u8>> {
        self.request(Service::TRANSFER_DATA, data)
    }

    /// Ends a transfer.
    ///
    /// # Errors
    ///
    /// Those of [`KwpClient::request_raw`].
    pub fn transfer_exit(&self, data: &[u8]) -> Result<Vec<u8>> {
        self.request(Service::TRANSFER_EXIT, data)
    }
}

/// An address or length of three bytes.
fn three(number: u32) -> Result<[u8; 3]> {
    match number.to_be_bytes() {
        [0, a, b, c] => Ok([a, b, c]),
        _ => Err(UdsError::invalid(format!(
            "{number:#X} doesn't fit into 3 bytes"
        ))),
    }
}
