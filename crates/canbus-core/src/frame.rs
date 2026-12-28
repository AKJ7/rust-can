//! CAN frames: what goes on the wire.
//!
//! Each kind of frame is its own type, and constructors check their input, so an
//! invalid frame (nine bytes in a classic frame, an FD remote frame) cannot be
//! represented. [`Frame`] holds any of them.
//!
//! What was *observed* about a frame (when, on which channel, in which direction)
//! is not part of it: see [`Message`](crate::Message).

use alloc::boxed::Box;
use core::fmt;

use crate::error_frame::ErrorFrame;
use crate::id::{Id, IdExt};

/// The most data bytes in a classic CAN frame.
pub const CLASSIC_MAX_LEN: usize = 8;
/// The most data bytes in a CAN FD frame.
pub const FD_MAX_LEN: usize = 64;
/// The most data bytes in a CAN XL frame.
pub const XL_MAX_LEN: usize = 2048;
/// The highest CAN XL priority (an 11-bit value).
pub const XL_MAX_PRIORITY: u16 = 0x7FF;

/// Data length for each DLC value 0–15 (CAN FD; classic frames stop at 8).
const DLC_TO_LEN: [u8; 16] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64];

/// The data length a DLC stands for, in a CAN FD frame.
///
/// In a classic frame, DLCs 9–15 all mean 8 bytes.
pub const fn dlc_to_len(dlc: u8) -> Option<usize> {
    if dlc < 16 {
        Some(DLC_TO_LEN[dlc as usize] as usize)
    } else {
        None
    }
}

/// The DLC for a data length, if that length is one a CAN FD frame can have.
pub fn len_to_dlc(len: usize) -> Option<u8> {
    DLC_TO_LEN
        .iter()
        .position(|&l| usize::from(l) == len)
        .and_then(|dlc| u8::try_from(dlc).ok())
}

/// The smallest valid CAN FD data length that holds `len` bytes.
pub fn fd_padded_len(len: usize) -> Option<usize> {
    DLC_TO_LEN
        .iter()
        .map(|&l| usize::from(l))
        .find(|&l| l >= len)
}

/// Why a frame could not be built.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum FrameError {
    /// The identifier is out of range for its format.
    InvalidId {
        /// The value given.
        raw: u32,
        /// Whether a 29-bit identifier was asked for.
        extended: bool,
    },
    /// Too much or too little data for the kind of frame.
    InvalidLength {
        /// The length given.
        len: usize,
        /// The least allowed.
        min: usize,
        /// The most allowed.
        max: usize,
    },
    /// A remote frame's DLC is above 8.
    InvalidDlc(u8),
    /// A CAN XL priority is above 0x7FF.
    InvalidPriority(u16),
    /// A LIN identifier is above 0x3F.
    InvalidLinId(u8),
}

impl fmt::Display for FrameError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::InvalidId {
                raw,
                extended: false,
            } => {
                write!(f, "standard identifier {raw:#X} is above 0x7FF")
            }
            Self::InvalidId {
                raw,
                extended: true,
            } => {
                write!(f, "extended identifier {raw:#X} is above 0x1FFFFFFF")
            }
            Self::InvalidLength { len, min, max } => {
                write!(f, "{len} data bytes, but this frame holds {min} to {max}")
            }
            Self::InvalidDlc(dlc) => write!(f, "remote frame DLC {dlc} is above 8"),
            Self::InvalidPriority(p) => write!(f, "CAN XL priority {p:#X} is above 0x7FF"),
            Self::InvalidLinId(id) => write!(f, "LIN identifier {id:#X} is above 0x3F"),
        }
    }
}

impl core::error::Error for FrameError {}

fn check_len(len: usize, min: usize, max: usize) -> Result<(), FrameError> {
    if (min..=max).contains(&len) {
        Ok(())
    } else {
        Err(FrameError::InvalidLength { len, min, max })
    }
}

/// Writes bytes as hex pairs separated by spaces.
struct Hex<'a>(&'a [u8]);

impl fmt::Display for Hex<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for (i, b) in self.0.iter().enumerate() {
            if i > 0 {
                f.write_str(" ")?;
            }
            write!(f, "{b:02X}")?;
        }
        Ok(())
    }
}

/// Writes an identifier as candump does: 3 hex digits, or 8 for extended.
struct IdHex(Id);

impl fmt::Display for IdHex {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.0.is_extended() {
            write!(f, "{:08X}", self.0.as_raw())
        } else {
            write!(f, "{:03X}", self.0.as_raw())
        }
    }
}

/// A classic CAN data frame: up to 8 bytes.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub struct DataFrame {
    id: Id,
    len: u8,
    data: [u8; CLASSIC_MAX_LEN],
}

impl DataFrame {
    /// A data frame with the given identifier and data.
    ///
    /// # Errors
    ///
    /// [`FrameError::InvalidLength`] for more than 8 bytes.
    #[allow(clippy::cast_possible_truncation)] // the length is checked first
    pub fn new(id: impl Into<Id>, data: &[u8]) -> Result<Self, FrameError> {
        check_len(data.len(), 0, CLASSIC_MAX_LEN)?;
        let mut buf = [0; CLASSIC_MAX_LEN];
        buf[..data.len()].copy_from_slice(data);
        Ok(Self {
            id: id.into(),
            // Checked above: at most 8.
            len: data.len() as u8,
            data: buf,
        })
    }

    /// The identifier.
    pub const fn id(&self) -> Id {
        self.id
    }

    /// The data bytes.
    pub fn data(&self) -> &[u8] {
        &self.data[..self.len as usize]
    }

    /// The number of data bytes, which is also the DLC.
    pub const fn len(&self) -> usize {
        self.len as usize
    }

    /// Whether the frame has no data.
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }
}

impl fmt::Debug for DataFrame {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "DataFrame({}#{})", IdHex(self.id), Hex(self.data()))
    }
}

/// A classic CAN remote frame: a request, carrying a DLC but no data.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub struct RemoteFrame {
    id: Id,
    dlc: u8,
}

impl RemoteFrame {
    /// A remote frame requesting `dlc` bytes.
    ///
    /// # Errors
    ///
    /// [`FrameError::InvalidDlc`] for a DLC above 8.
    pub fn new(id: impl Into<Id>, dlc: u8) -> Result<Self, FrameError> {
        if usize::from(dlc) > CLASSIC_MAX_LEN {
            return Err(FrameError::InvalidDlc(dlc));
        }
        Ok(Self { id: id.into(), dlc })
    }

    /// The identifier.
    pub const fn id(&self) -> Id {
        self.id
    }

    /// The requested data length.
    pub const fn dlc(&self) -> u8 {
        self.dlc
    }
}

impl fmt::Debug for RemoteFrame {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "RemoteFrame({}#R{})", IdHex(self.id), self.dlc)
    }
}

/// A CAN FD frame: up to 64 bytes, in one of the lengths CAN FD allows.
///
/// [`FdFrame::new`] pads data to the next valid length with zeros, as drivers do,
/// so [`FdFrame::data`] and [`FdFrame::len`] report the padded size.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub struct FdFrame {
    id: Id,
    len: u8,
    brs: bool,
    esi: bool,
    data: [u8; FD_MAX_LEN],
}

impl FdFrame {
    /// An FD frame with the given identifier and data, padded to a valid FD length.
    /// Bit rate switching and the error state indicator are off.
    ///
    /// # Errors
    ///
    /// [`FrameError::InvalidLength`] for more than 64 bytes.
    #[allow(clippy::cast_possible_truncation)] // the length is checked first
    pub fn new(id: impl Into<Id>, data: &[u8]) -> Result<Self, FrameError> {
        let len = fd_padded_len(data.len()).ok_or(FrameError::InvalidLength {
            len: data.len(),
            min: 0,
            max: FD_MAX_LEN,
        })?;
        let mut buf = [0; FD_MAX_LEN];
        buf[..data.len()].copy_from_slice(data);
        Ok(Self {
            id: id.into(),
            // A valid FD length: at most 64.
            len: len as u8,
            brs: false,
            esi: false,
            data: buf,
        })
    }

    /// With bit rate switching on or off: whether the data phase uses the data bitrate.
    #[must_use]
    pub const fn with_brs(mut self, brs: bool) -> Self {
        self.brs = brs;
        self
    }

    /// With the error state indicator set or cleared: whether the sender is error passive.
    #[must_use]
    pub const fn with_esi(mut self, esi: bool) -> Self {
        self.esi = esi;
        self
    }

    /// The identifier.
    pub const fn id(&self) -> Id {
        self.id
    }

    /// The data bytes, including padding.
    pub fn data(&self) -> &[u8] {
        &self.data[..self.len as usize]
    }

    /// The number of data bytes, including padding.
    pub const fn len(&self) -> usize {
        self.len as usize
    }

    /// Whether the frame has no data.
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// The DLC for this frame's length.
    pub fn dlc(&self) -> u8 {
        // `len` is always a valid FD length.
        len_to_dlc(self.len()).unwrap_or(15)
    }

    /// Whether bit rate switching is on.
    pub const fn brs(&self) -> bool {
        self.brs
    }

    /// Whether the error state indicator is set.
    pub const fn esi(&self) -> bool {
        self.esi
    }
}

impl fmt::Debug for FdFrame {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let flags = u8::from(self.brs) | u8::from(self.esi) << 1;
        write!(
            f,
            "FdFrame({}##{flags:X}{})",
            IdHex(self.id),
            Hex(self.data())
        )
    }
}

/// A CAN XL frame (`CiA` 610): up to 2048 bytes, with an 11-bit priority in place of
/// an identifier.
#[derive(Clone, PartialEq, Eq, Hash)]
pub struct XlFrame {
    priority: u16,
    sdt: u8,
    vcid: u8,
    af: u32,
    sec: bool,
    rrs: bool,
    data: Box<[u8]>,
}

impl XlFrame {
    /// An XL frame with the given priority and 1 to 2048 data bytes. SDT, VCID and
    /// the acceptance field are 0, and SEC and RRS are off.
    ///
    /// # Errors
    ///
    /// [`FrameError::InvalidPriority`] above 0x7FF, and [`FrameError::InvalidLength`]
    /// for no data or more than 2048 bytes.
    pub fn new(priority: u16, data: &[u8]) -> Result<Self, FrameError> {
        if priority > XL_MAX_PRIORITY {
            return Err(FrameError::InvalidPriority(priority));
        }
        check_len(data.len(), 1, XL_MAX_LEN)?;
        Ok(Self {
            priority,
            sdt: 0,
            vcid: 0,
            af: 0,
            sec: false,
            rrs: false,
            data: data.into(),
        })
    }

    /// With the SDU type: what the data holds.
    #[must_use]
    pub fn with_sdt(mut self, sdt: u8) -> Self {
        self.sdt = sdt;
        self
    }

    /// With the virtual CAN network ID.
    #[must_use]
    pub fn with_vcid(mut self, vcid: u8) -> Self {
        self.vcid = vcid;
        self
    }

    /// With the acceptance field.
    #[must_use]
    pub fn with_af(mut self, af: u32) -> Self {
        self.af = af;
        self
    }

    /// With the simple extended content (SEC) flag set or cleared.
    #[must_use]
    pub fn with_sec(mut self, sec: bool) -> Self {
        self.sec = sec;
        self
    }

    /// With the remote request substitution (RRS) bit set or cleared.
    #[must_use]
    pub fn with_rrs(mut self, rrs: bool) -> Self {
        self.rrs = rrs;
        self
    }

    /// The priority, which arbitrates like an 11-bit identifier.
    pub const fn priority(&self) -> u16 {
        self.priority
    }

    /// The SDU type.
    pub const fn sdt(&self) -> u8 {
        self.sdt
    }

    /// The virtual CAN network ID.
    pub const fn vcid(&self) -> u8 {
        self.vcid
    }

    /// The acceptance field.
    pub const fn af(&self) -> u32 {
        self.af
    }

    /// Whether the SEC flag is set.
    pub const fn sec(&self) -> bool {
        self.sec
    }

    /// Whether the RRS bit is set.
    pub const fn rrs(&self) -> bool {
        self.rrs
    }

    /// The data bytes.
    pub fn data(&self) -> &[u8] {
        &self.data
    }

    /// The number of data bytes (1 to 2048).
    pub fn len(&self) -> usize {
        self.data.len()
    }

    /// Always false: an XL frame has at least one byte.
    pub fn is_empty(&self) -> bool {
        self.data.is_empty()
    }
}

impl fmt::Debug for XlFrame {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("XlFrame")
            .field("priority", &format_args!("{:03X}", self.priority))
            .field("sdt", &self.sdt)
            .field("vcid", &self.vcid)
            .field("af", &format_args!("{:08X}", self.af))
            .field("sec", &self.sec)
            .field("rrs", &self.rrs)
            .field("len", &self.data.len())
            .finish()
    }
}

/// The CAN protocol generation a frame needs, or a bus speaks.
///
/// Ordered: a bus carries every frame whose protocol is at most its own, since CAN
/// FD controllers also handle classic frames and CAN XL controllers handle both.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[non_exhaustive]
pub enum Protocol {
    /// Classic CAN (CAN 2.0).
    Classic,
    /// CAN FD.
    Fd,
    /// CAN XL.
    Xl,
}

/// Any CAN frame.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Frame {
    /// A classic data frame.
    Data(DataFrame),
    /// A classic remote frame.
    Remote(RemoteFrame),
    /// A CAN FD frame.
    Fd(FdFrame),
    /// A CAN XL frame.
    Xl(XlFrame),
    /// An error reported by the controller. Received only, never sent.
    Error(ErrorFrame),
}

impl Frame {
    /// The identifier, for data, remote and FD frames.
    pub fn id(&self) -> Option<Id> {
        match self {
            Self::Data(f) => Some(f.id()),
            Self::Remote(f) => Some(f.id()),
            Self::Fd(f) => Some(f.id()),
            Self::Xl(_) | Self::Error(_) => None,
        }
    }

    /// The data bytes: empty for remote and error frames.
    pub fn data(&self) -> &[u8] {
        match self {
            Self::Data(f) => f.data(),
            Self::Fd(f) => f.data(),
            Self::Xl(f) => f.data(),
            Self::Remote(_) | Self::Error(_) => &[],
        }
    }

    /// The number of data bytes.
    pub fn len(&self) -> usize {
        self.data().len()
    }

    /// Whether there are no data bytes.
    pub fn is_empty(&self) -> bool {
        self.data().is_empty()
    }

    /// The DLC of a data, remote or FD frame.
    #[allow(clippy::cast_possible_truncation)] // a data frame holds at most 8 bytes
    pub fn dlc(&self) -> Option<u8> {
        match self {
            // At most 8.
            Self::Data(f) => Some(f.len() as u8),
            Self::Remote(f) => Some(f.dlc()),
            Self::Fd(f) => Some(f.dlc()),
            Self::Xl(_) | Self::Error(_) => None,
        }
    }

    /// The protocol generation this frame needs.
    pub fn protocol(&self) -> Protocol {
        match self {
            Self::Data(_) | Self::Remote(_) | Self::Error(_) => Protocol::Classic,
            Self::Fd(_) => Protocol::Fd,
            Self::Xl(_) => Protocol::Xl,
        }
    }
}

impl From<DataFrame> for Frame {
    fn from(f: DataFrame) -> Self {
        Self::Data(f)
    }
}

impl From<RemoteFrame> for Frame {
    fn from(f: RemoteFrame) -> Self {
        Self::Remote(f)
    }
}

impl From<FdFrame> for Frame {
    fn from(f: FdFrame) -> Self {
        Self::Fd(f)
    }
}

impl From<XlFrame> for Frame {
    fn from(f: XlFrame) -> Self {
        Self::Xl(f)
    }
}

impl From<ErrorFrame> for Frame {
    fn from(f: ErrorFrame) -> Self {
        Self::Error(f)
    }
}

impl embedded_can::Frame for DataFrame {
    fn new(id: impl Into<Id>, data: &[u8]) -> Option<Self> {
        Self::new(id, data).ok()
    }

    fn new_remote(_id: impl Into<Id>, _dlc: usize) -> Option<Self> {
        None
    }

    fn is_extended(&self) -> bool {
        self.id.is_extended()
    }

    fn is_remote_frame(&self) -> bool {
        false
    }

    fn id(&self) -> Id {
        self.id
    }

    fn dlc(&self) -> usize {
        self.len()
    }

    fn data(&self) -> &[u8] {
        self.data()
    }
}

impl embedded_can::Frame for RemoteFrame {
    fn new(_id: impl Into<Id>, _data: &[u8]) -> Option<Self> {
        None
    }

    fn new_remote(id: impl Into<Id>, dlc: usize) -> Option<Self> {
        Self::new(id, u8::try_from(dlc).ok()?).ok()
    }

    fn is_extended(&self) -> bool {
        self.id.is_extended()
    }

    fn is_remote_frame(&self) -> bool {
        true
    }

    fn id(&self) -> Id {
        self.id
    }

    fn dlc(&self) -> usize {
        self.dlc.into()
    }

    fn data(&self) -> &[u8] {
        &[]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::id::{extended, standard};

    #[test]
    fn dlc_tables() {
        for dlc in 0..16 {
            let len = dlc_to_len(dlc).unwrap();
            assert_eq!(len_to_dlc(len), Some(dlc));
            assert_eq!(fd_padded_len(len), Some(len));
        }
        assert_eq!(dlc_to_len(16), None);
        assert_eq!(len_to_dlc(9), None);
        assert_eq!(fd_padded_len(9), Some(12));
        assert_eq!(fd_padded_len(33), Some(48));
        assert_eq!(fd_padded_len(65), None);
    }

    #[test]
    fn classic_lengths() {
        let id = standard(0x123).unwrap();
        assert_eq!(DataFrame::new(id, &[1; 8]).unwrap().len(), 8);
        assert_eq!(
            DataFrame::new(id, &[1; 9]),
            Err(FrameError::InvalidLength {
                len: 9,
                min: 0,
                max: 8
            })
        );
        assert!(RemoteFrame::new(id, 8).is_ok());
        assert_eq!(RemoteFrame::new(id, 9), Err(FrameError::InvalidDlc(9)));
    }

    #[test]
    fn fd_pads() {
        let f = FdFrame::new(extended(0x1234).unwrap(), &[0xAA; 9]).unwrap();
        assert_eq!(f.len(), 12);
        assert_eq!(f.dlc(), 9);
        assert_eq!(&f.data()[..9], &[0xAA; 9]);
        assert_eq!(&f.data()[9..], &[0; 3]);
        assert!(FdFrame::new(extended(1).unwrap(), &[0; 65]).is_err());
    }

    #[test]
    fn xl_limits() {
        assert!(XlFrame::new(0x7FF, &[1]).is_ok());
        assert_eq!(
            XlFrame::new(0x800, &[1]),
            Err(FrameError::InvalidPriority(0x800))
        );
        assert!(XlFrame::new(1, &[]).is_err());
        assert_eq!(XlFrame::new(1, &[0; 2048]).unwrap().len(), 2048);
        assert!(XlFrame::new(1, &[0; 2049]).is_err());
    }

    #[test]
    fn frame_accessors() {
        let id = standard(0x10).unwrap();
        let fd: Frame = FdFrame::new(id, &[1, 2, 3]).unwrap().with_brs(true).into();
        assert_eq!(fd.id(), Some(id));
        assert_eq!(fd.dlc(), Some(3));
        assert_eq!(fd.protocol(), Protocol::Fd);
        let remote: Frame = RemoteFrame::new(id, 4).unwrap().into();
        assert!(remote.is_empty());
        assert_eq!(remote.dlc(), Some(4));
        let xl: Frame = XlFrame::new(5, &[1, 2]).unwrap().into();
        assert_eq!(xl.id(), None);
        assert_eq!(xl.protocol(), Protocol::Xl);
        assert!(Protocol::Classic < Protocol::Fd && Protocol::Fd < Protocol::Xl);
    }

    #[test]
    fn debug_output() {
        let f = DataFrame::new(standard(0x123).unwrap(), &[0xDE, 0xAD]).unwrap();
        assert_eq!(alloc::format!("{f:?}"), "DataFrame(123#DE AD)");
        let r = RemoteFrame::new(extended(0x123).unwrap(), 2).unwrap();
        assert_eq!(alloc::format!("{r:?}"), "RemoteFrame(00000123#R2)");
    }
}
