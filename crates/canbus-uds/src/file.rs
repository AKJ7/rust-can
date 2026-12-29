//! `RequestFileTransfer` (`0x38`): files of a control unit that has them.

use alloc::string::String;
use alloc::vec::Vec;

use crate::codec::{Reader, put_number, put_prefixed, width};
use crate::error::{Result, UdsError};

/// What to do with a file.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum FileRequest {
    /// `0x01`: add one.
    Add(FileUpload),
    /// `0x02`: delete one.
    Delete {
        /// Which.
        path: String,
    },
    /// `0x03`: replace one, or add it.
    Replace(FileUpload),
    /// `0x04`: read one.
    Read {
        /// Which.
        path: String,
        /// How the data may be compressed and encrypted; 0 for not at all.
        format: u8,
    },
    /// `0x05`: list a directory.
    ReadDirectory {
        /// Which.
        path: String,
    },
    /// `0x06`: go on with one that was interrupted.
    Resume(FileUpload),
}

/// A file that will be sent.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub struct FileUpload {
    /// Where it goes.
    pub path: String,
    /// How the data is compressed and encrypted; 0 for not at all.
    pub format: u8,
    /// Its size.
    pub size: u64,
    /// How many bytes will be sent for it.
    pub compressed_size: u64,
}

impl FileUpload {
    /// A file that is sent as it is.
    pub fn new(path: impl Into<String>, size: u64) -> Self {
        Self {
            path: path.into(),
            format: 0,
            size,
            compressed_size: size,
        }
    }

    /// With a format, and how many bytes will be sent.
    #[must_use]
    pub const fn with_format(mut self, format: u8, compressed_size: u64) -> Self {
        self.format = format;
        self.compressed_size = compressed_size;
        self
    }
}

impl FileRequest {
    /// The mode of operation.
    pub const fn mode(&self) -> u8 {
        match self {
            Self::Add(_) => 1,
            Self::Delete { .. } => 2,
            Self::Replace(_) => 3,
            Self::Read { .. } => 4,
            Self::ReadDirectory { .. } => 5,
            Self::Resume(_) => 6,
        }
    }

    pub(crate) fn put(&self, to: &mut Vec<u8>) -> Result<()> {
        to.push(self.mode());
        let (Self::Add(FileUpload { path, .. })
        | Self::Replace(FileUpload { path, .. })
        | Self::Resume(FileUpload { path, .. })
        | Self::Delete { path }
        | Self::Read { path, .. }
        | Self::ReadDirectory { path }) = self;
        if path.is_empty() || !path.is_ascii() {
            return Err(UdsError::invalid("a path has to be ASCII, and not empty"));
        }
        put_prefixed(to, path.as_bytes(), "path")?;
        match self {
            Self::Read { format, .. } => to.push(*format),
            Self::Add(file) | Self::Replace(file) | Self::Resume(file) => {
                let width = width(file.size.max(file.compressed_size));
                to.extend([file.format, width]);
                put_number(to, file.size, width, "size")?;
                put_number(to, file.compressed_size, width, "size")?;
            }
            Self::Delete { .. } | Self::ReadDirectory { .. } => {}
        }
        Ok(())
    }

    pub(crate) fn read(r: &mut Reader<'_>) -> Result<Self> {
        let mode = r.u8("mode")?;
        let path = String::from_utf8(r.prefixed("path")?)
            .map_err(|_| UdsError::malformed("the path is no text"))?;
        Ok(match mode {
            2 => Self::Delete { path },
            4 => Self::Read {
                path,
                format: r.u8("format")?,
            },
            5 => Self::ReadDirectory { path },
            1 | 3 | 6 => {
                let format = r.u8("format")?;
                let width = r.u8("length of the size")?;
                let file = FileUpload {
                    path,
                    format,
                    size: r.number(width.into(), "size")?,
                    compressed_size: r.number(width.into(), "compressed size")?,
                };
                match mode {
                    1 => Self::Add(file),
                    3 => Self::Replace(file),
                    _ => Self::Resume(file),
                }
            }
            _ => {
                let what = alloc::format!("there is no file transfer mode {mode:#04X}");
                return Err(UdsError::malformed(what));
            }
        })
    }
}

/// The answer to a [`FileRequest`].
#[derive(Debug, Clone, PartialEq, Eq, Hash, Default)]
#[non_exhaustive]
pub struct FileResponse {
    /// The mode that is answered.
    pub mode: u8,
    /// How long a [`TransferData`](crate::Request::TransferData) message may be, with its first
    /// two bytes. Not for deleting.
    pub max_block_len: u64,
    /// How the data is compressed and encrypted.
    pub format: u8,
    /// The size of the file that is read, or of the list.
    pub size: u64,
    /// How many bytes will be sent for a file that is read.
    pub compressed_size: u64,
    /// Where to go on, for [`FileRequest::Resume`].
    pub position: u64,
}

impl FileResponse {
    /// An answer to this mode.
    pub fn new(mode: u8, max_block_len: u64) -> Self {
        Self {
            mode,
            max_block_len,
            ..Self::default()
        }
    }

    pub(crate) fn put(&self, to: &mut Vec<u8>) -> Result<()> {
        to.push(self.mode);
        if self.mode == 2 {
            return Ok(());
        }
        let length = width(self.max_block_len);
        to.push(length);
        put_number(to, self.max_block_len, length, "block length")?;
        to.push(self.format);
        if let 4 | 5 = self.mode {
            let length = width(self.size.max(self.compressed_size));
            to.extend([0, length]);
            put_number(to, self.size, length, "size")?;
            if self.mode == 4 {
                put_number(to, self.compressed_size, length, "size")?;
            }
        }
        if self.mode == 6 {
            to.extend(self.position.to_be_bytes());
        }
        Ok(())
    }

    pub(crate) fn read(r: &mut Reader<'_>) -> Result<Self> {
        let mut response = Self::new(r.u8("mode")?, 0);
        if response.mode == 2 {
            return Ok(response);
        }
        let length = r.u8("length of the block length")?;
        response.max_block_len = r.number(length.into(), "block length")?;
        response.format = r.u8("format")?;
        if let 4 | 5 = response.mode {
            let length = r.u16("length of the size")?;
            response.size = r.number(length.into(), "size")?;
            if response.mode == 4 {
                response.compressed_size = r.number(length.into(), "compressed size")?;
            }
        }
        if response.mode == 6 {
            response.position = r.number(8, "position")?;
        }
        Ok(response)
    }
}
