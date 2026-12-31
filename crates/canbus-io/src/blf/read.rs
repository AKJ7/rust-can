//! [`Reader`]: the objects of a BLF file, which a thread reads and decompresses.

use std::fmt;
use std::fs::File;
use std::io::{self, BufRead, BufReader, Read, Seek as _, SeekFrom};
use std::path::Path;
use std::sync::mpsc::{Receiver, Sender, SyncSender, channel, sync_channel};
use std::thread;

use canbus_core::{Error, ErrorKind, Result};

use super::{
    BASE_HEADER_SIZE, FILE_HEADER_USED, Header, LOG_CONTAINER, NOT_COMPRESSED, OBJECT_SIGNATURE,
    Object, ZLIB, u16_at, u32_at,
};
use crate::reader::failed;

/// How much is decompressed at a time.
const PIECE: usize = 256 * 1024;
/// How many pieces the thread prepares.
const PIECES_AHEAD: usize = 4;
/// The largest object that is believed to be one.
const MAX_OBJECT: usize = 64 * 1024 * 1024;
/// Up to this many bytes can be between two objects.
const MAX_PADDING: usize = 8;

/// What the thread passes on.
enum Piece {
    /// The next bytes of the object stream.
    Data(Vec<u8>),
    /// Some of it is missing here, and this is why.
    Gap(String),
    /// Reading failed.
    Failed(io::Error),
}

/// Why there are not as many bytes as wanted.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Missing {
    Gap,
    End,
}

/// Reads the objects of a BLF file.
///
/// Where the file is damaged, reading goes on with the next object that is intact. This is
/// logged as a warning and counted in [`Reader::damaged`].
pub struct Reader {
    /// What messages about it call the file.
    name: String,
    header: Header,
    pieces: Receiver<Piece>,
    /// Gives the thread its memory back.
    used: Sender<Vec<u8>>,
    buffer: Vec<u8>,
    position: usize,
    /// What ended the buffer, and can't be read past.
    border: Option<Missing>,
    /// Whether nothing intact was found since the last warning.
    in_damage: bool,
    damaged: u64,
}

impl fmt::Debug for Reader {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Reader")
            .field("name", &self.name)
            .field("header", &self.header)
            .field("damaged", &self.damaged)
            .finish_non_exhaustive()
    }
}

impl Reader {
    /// Opens a file.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Operation`] if it can't be opened or read, and
    /// [`ErrorKind::InvalidInput`] if it is no BLF file.
    pub fn open(path: impl AsRef<Path>) -> Result<Self> {
        let name = path.as_ref().display().to_string();
        let file = File::open(path).map_err(|e| failed(&name, "can't open it", e))?;
        Self::with_name(file, name)
    }

    /// Reads objects from anything that has bytes. Reads the header at once.
    ///
    /// # Errors
    ///
    /// Those of [`Reader::open`].
    pub fn new(input: impl Read + Send + 'static) -> Result<Self> {
        Self::with_name(input, "the log".to_owned())
    }

    pub(crate) fn with_name(input: impl Read + Send + 'static, name: String) -> Result<Self> {
        let mut input = Input {
            inner: BufReader::with_capacity(64 * 1024, input),
            error: None,
        };
        let mut start = [0; FILE_HEADER_USED];
        let complete = input.read_exact(&mut start).is_ok();
        if let Some(e) = input.error {
            return Err(failed(&name, "reading failed", e));
        }
        let header = complete.then(|| Header::decode(&start)).flatten();
        let Some((header, size)) = header else {
            return Err(Error::new(
                ErrorKind::InvalidInput,
                format!("{name}: this is not a BLF file"),
            ));
        };
        Self::start(input, (size - FILE_HEADER_USED) as u64, header, name)
    }

    /// Starts the thread, which passes over `skip` bytes first.
    fn start(
        input: Input<impl Read + Send + 'static>,
        skip: u64,
        header: Header,
        name: String,
    ) -> Result<Self> {
        let (send, pieces) = sync_channel(PIECES_AHEAD);
        let (used, reuse) = channel();
        let unpacker = Unpacker { input, send, reuse };
        // It ends by itself: at the end of the file, or when nobody receives any more.
        thread::Builder::new()
            .name("canbus-blf".into())
            .spawn(move || unpacker.run(skip))
            .map_err(|e| failed(&name, "can't start a thread", e))?;
        Ok(Self {
            name,
            header,
            pieces,
            used,
            buffer: Vec::new(),
            position: 0,
            border: None,
            in_damage: false,
            damaged: 0,
        })
    }

    /// Opens a file at the last container that starts with a message before this time. `None`
    /// if that is the first one, or if the containers can't be passed over.
    pub(crate) fn open_near(path: &Path, name: &str, target: u64) -> Result<Option<Self>> {
        let failed = |e| failed(name, "reading failed", e);
        let mut file = BufReader::new(File::open(path).map_err(failed)?);
        let Some((header, containers)) = containers(&mut file).map_err(failed)? else {
            return Ok(None);
        };
        // The container at `low` starts before the time, and that at `high` doesn't.
        let (mut low, mut high) = (0, containers.len());
        while high - low > 1 {
            let middle = low + (high - low) / 2;
            let time = first_time(&mut file, containers[middle], &header).map_err(failed)?;
            let Some(time) = time else {
                return Ok(None);
            };
            if time < target {
                low = middle;
            } else {
                high = middle;
            }
        }
        if low == 0 {
            return Ok(None);
        }
        file.seek(SeekFrom::Start(containers[low]))
            .map_err(failed)?;
        let input = Input {
            inner: file,
            error: None,
        };
        let mut reader = Self::start(input, 0, header, name.to_owned())?;
        // It can start in the middle of an object, which is no damage.
        reader.in_damage = true;
        Ok(Some(reader))
    }

    /// What the file's header says.
    pub fn header(&self) -> &Header {
        &self.header
    }

    /// In how many places the file was damaged so far.
    pub fn damaged(&self) -> u64 {
        self.damaged
    }

    /// The next object. `None` at the end.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Operation`] if reading fails.
    pub fn next_object(&mut self) -> Result<Option<Object<'_>>> {
        let mut skipped = 0;
        loop {
            if let Some(missing) = self.fill(BASE_HEADER_SIZE)? {
                // Zeros can fill up the end.
                if self.rest().iter().any(|b| *b != 0) {
                    self.damage("it ends in the middle of an object");
                }
                self.position = self.buffer.len();
                if missing == Missing::End {
                    return Ok(None);
                }
                self.border = None;
                skipped = 0;
                continue;
            }
            let rest = self.rest();
            if !rest.starts_with(OBJECT_SIGNATURE) {
                skipped += 1;
                self.position += 1;
                if skipped > MAX_PADDING {
                    self.damage("there is no object where one should be");
                }
                continue;
            }
            let header_size = usize::from(u16_at(rest, 4).unwrap_or_default());
            let size = u32_at(rest, 8).unwrap_or_default() as usize;
            let kind = u32_at(rest, 12).unwrap_or_default();
            if header_size < BASE_HEADER_SIZE || size < header_size || size > MAX_OBJECT {
                self.damage("an object has an impossible size");
            } else if self.fill(size)?.is_some() {
                self.damage("an object is not complete");
            } else {
                self.in_damage = false;
                let start = self.position;
                self.position += size;
                let (header, data) = self.buffer[start..self.position].split_at(header_size);
                return Ok(Some(Object {
                    kind,
                    start: self.header.start.map_or(0, |t| t.as_nanos()),
                    header,
                    data,
                }));
            }
            // There may be an intact one inside.
            self.position += OBJECT_SIGNATURE.len();
        }
    }

    fn rest(&self) -> &[u8] {
        &self.buffer[self.position..]
    }

    /// Gets at least this many bytes after the position, unless something is missing.
    fn fill(&mut self, wanted: usize) -> Result<Option<Missing>> {
        while self.buffer.len() - self.position < wanted {
            if self.border.is_some() {
                return Ok(self.border);
            }
            match self.pieces.recv() {
                Ok(Piece::Data(mut piece)) => {
                    if self.position == self.buffer.len() {
                        std::mem::swap(&mut self.buffer, &mut piece);
                    } else {
                        self.buffer.drain(..self.position);
                        self.buffer.extend_from_slice(&piece);
                    }
                    self.position = 0;
                    let _ = self.used.send(piece);
                }
                Ok(Piece::Gap(why)) => {
                    self.damage(&why);
                    self.border = Some(Missing::Gap);
                }
                Ok(Piece::Failed(e)) => {
                    self.border = Some(Missing::End);
                    self.position = self.buffer.len();
                    return Err(failed(&self.name, "reading failed", e));
                }
                Err(_) => self.border = Some(Missing::End),
            }
        }
        Ok(None)
    }

    /// Warns once about each damaged place.
    fn damage(&mut self, why: &str) {
        if !std::mem::replace(&mut self.in_damage, true) {
            self.damaged += 1;
            log::warn!("{}: damaged, as {why}", self.name);
        }
    }
}

/// Where the containers of a file are. `None` if there are other objects between them, or if
/// it is damaged.
fn containers(file: &mut BufReader<File>) -> io::Result<Option<(Header, Vec<u64>)>> {
    let size = file.get_ref().metadata()?.len();
    let mut start = [0; FILE_HEADER_USED];
    file.read_exact(&mut start)?;
    let Some((header, header_size)) = Header::decode(&start) else {
        return Ok(None);
    };
    let mut at = header_size as u64;
    let mut containers = Vec::new();
    // The last bytes can be padding, or what a crash left.
    while at + ((BASE_HEADER_SIZE + MAX_PADDING) as u64) < size {
        let mut bytes = [0; BASE_HEADER_SIZE + MAX_PADDING];
        file.seek(SeekFrom::Start(at))?;
        file.read_exact(&mut bytes)?;
        let padding = (0..=MAX_PADDING).find(|n| bytes[*n..].starts_with(OBJECT_SIGNATURE));
        let object = padding.map_or(&[][..], |n| &bytes[n..]);
        let object_size = u32_at(object, 8).unwrap_or_default();
        if u32_at(object, 12) != Some(LOG_CONTAINER)
            || (object_size as usize) < BASE_HEADER_SIZE + 16
        {
            return Ok(None);
        }
        at += padding.unwrap_or_default() as u64;
        containers.push(at);
        at += u64::from(object_size);
    }
    Ok((!containers.is_empty()).then_some((header, containers)))
}

/// The time of the first message that starts in a container, in nanoseconds. `None` if none is
/// found.
fn first_time(file: &mut BufReader<File>, at: u64, header: &Header) -> io::Result<Option<u64>> {
    file.seek(SeekFrom::Start(at))?;
    let mut container = [0; BASE_HEADER_SIZE + 16];
    file.read_exact(&mut container)?;
    let size = u32_at(&container, 8).unwrap_or_default() as usize;
    let packed = (&mut *file).take(size.saturating_sub(container.len()) as u64);
    let mut bytes = Vec::new();
    // What can't be decompressed is just not there.
    let _ = match u16_at(&container, BASE_HEADER_SIZE) {
        Some(NOT_COMPRESSED) => packed.take(PIECE as u64).read_to_end(&mut bytes),
        Some(ZLIB) => flate2::bufread::ZlibDecoder::new(packed)
            .take(PIECE as u64)
            .read_to_end(&mut bytes),
        _ => return Ok(None),
    };
    let start = header.start.map_or(0, |t| t.as_nanos());
    for at in 0..bytes.len() {
        let rest = &bytes[at..];
        if !rest.starts_with(OBJECT_SIGNATURE) {
            continue;
        }
        let header_size = usize::from(u16_at(rest, 4).unwrap_or_default());
        let size = u32_at(rest, 8).unwrap_or_default() as usize;
        let Some(object) = rest.get(..size).filter(|o| o.len() >= header_size) else {
            continue;
        };
        let (head, data) = object.split_at(header_size);
        let object = Object {
            kind: u32_at(rest, 12).unwrap_or_default(),
            start,
            header: head,
            data,
        };
        let time = match object.message() {
            Some(msg) => msg.ok().map(|msg| msg.timestamp),
            None => object
                .lin_message()
                .and_then(|msg| Some(msg.ok()?.timestamp)),
        };
        if let Some(time) = time {
            return Ok(Some(time.as_nanos()));
        }
    }
    Ok(None)
}

/// Remembers the input's own errors, to tell them from those of the decompression.
struct Input<R> {
    inner: BufReader<R>,
    error: Option<io::Error>,
}

impl<R: Read> Input<R> {
    fn check<T>(&mut self, result: io::Result<T>) -> io::Result<T> {
        result.map_err(|e| {
            let kind = e.kind();
            if kind != io::ErrorKind::Interrupted {
                self.error = Some(e);
            }
            kind.into()
        })
    }
}

impl<R: Read> Read for Input<R> {
    fn read(&mut self, bytes: &mut [u8]) -> io::Result<usize> {
        let result = self.inner.read(bytes);
        self.check(result)
    }
}

impl<R: Read> BufRead for Input<R> {
    fn fill_buf(&mut self) -> io::Result<&[u8]> {
        if self.inner.buffer().is_empty() {
            let result = self.inner.fill_buf().map(drop);
            self.check(result)?;
        }
        Ok(self.inner.buffer())
    }

    fn consume(&mut self, n: usize) {
        self.inner.consume(n);
    }
}

/// Why the thread stops.
enum Stop {
    /// At the end of the file.
    End,
    /// Nobody receives any more.
    Unwanted,
    Failed(io::Error),
}

impl From<io::Error> for Stop {
    fn from(e: io::Error) -> Self {
        if e.kind() == io::ErrorKind::UnexpectedEof {
            Self::End
        } else {
            Self::Failed(e)
        }
    }
}

/// Reads the file's outer objects, and passes on what their contents add up to. Objects can
/// continue from one container to the next.
struct Unpacker<R> {
    input: Input<R>,
    send: SyncSender<Piece>,
    reuse: Receiver<Vec<u8>>,
}

impl<R: Read> Unpacker<R> {
    fn run(mut self, rest_of_header: u64) {
        let result: Result<(), Stop> = self.skip(rest_of_header).and_then(|()| {
            loop {
                self.object()?;
            }
        });
        let failed = match (self.input.error.take(), result) {
            (_, Err(Stop::Unwanted)) => None,
            (None, Err(Stop::Failed(e))) => Some(e),
            (e, _) => e,
        };
        if let Some(e) = failed {
            let _ = self.send.send(Piece::Failed(e));
        }
    }

    fn skip(&mut self, n: u64) -> Result<(), Stop> {
        io::copy(&mut (&mut self.input).take(n), &mut io::sink())?;
        Ok(())
    }

    fn gap(&self, why: impl Into<String>) -> Result<(), Stop> {
        let piece = Piece::Gap(why.into());
        self.send.send(piece).map_err(|_| Stop::Unwanted)
    }

    fn object(&mut self) -> Result<(), Stop> {
        let mut header = [0; BASE_HEADER_SIZE];
        let (signature, rest) = header.split_at_mut(OBJECT_SIGNATURE.len());
        let mut skipped = 0;
        self.input.read_exact(signature)?;
        while signature != OBJECT_SIGNATURE {
            signature.rotate_left(1);
            self.input.read_exact(&mut signature[3..])?;
            skipped += 1;
            if skipped == MAX_PADDING + 1 {
                self.gap("there is no object where one should be")?;
            }
        }
        if let Err(e) = self.input.read_exact(rest) {
            if e.kind() == io::ErrorKind::UnexpectedEof {
                self.gap("it ends in the middle of an object")?;
            }
            return Err(e.into());
        }
        let size = u32_at(&header, 8).unwrap_or_default() as usize;
        if u32_at(&header, 12) != Some(LOG_CONTAINER) {
            // Objects can also be outside of containers.
            let Some(size) = size.checked_sub(BASE_HEADER_SIZE) else {
                return self.gap("an object has an impossible size");
            };
            self.data(header.to_vec())?;
            return self.pass_on(size as u64, NOT_COMPRESSED);
        }
        let Some(size) = size.checked_sub(BASE_HEADER_SIZE + 16) else {
            return self.gap("a container has an impossible size");
        };
        // The compression method and the size without it.
        let mut container = [0; 16];
        if let Err(e) = self.input.read_exact(&mut container) {
            if e.kind() == io::ErrorKind::UnexpectedEof {
                self.gap("it ends in the middle of a container")?;
            }
            return Err(e.into());
        }
        self.pass_on(size as u64, u16_at(&container, 0).unwrap_or_default())
    }

    fn data(&self, piece: Vec<u8>) -> Result<(), Stop> {
        let piece = Piece::Data(piece);
        self.send.send(piece).map_err(|_| Stop::Unwanted)
    }

    /// Passes on the contents of the next `size` bytes.
    fn pass_on(&mut self, size: u64, method: u16) -> Result<(), Stop> {
        let mut limited = (&mut self.input).take(size);
        let result = match method {
            NOT_COMPRESSED => pieces(&mut limited, &self.send, &self.reuse),
            ZLIB => {
                let mut contents = flate2::bufread::ZlibDecoder::new(&mut limited);
                pieces(&mut contents, &self.send, &self.reuse)
            }
            _ => Err(Stop::Failed(io::Error::other(format!(
                "a container has the unknown compression method {method}"
            )))),
        };
        let left = limited.limit();
        match result {
            Ok(()) => {
                if method == NOT_COMPRESSED && left > 0 {
                    self.gap("it ends in the middle of a container")?;
                }
            }
            Err(Stop::Failed(e)) if self.input.error.is_none() => {
                self.gap(format!("a container can't be decompressed: {e}"))?;
            }
            Err(e) => return Err(e),
        }
        self.skip(left)
    }
}

/// Reads to the end, one piece after the other.
fn pieces(
    from: &mut impl Read,
    send: &SyncSender<Piece>,
    reuse: &Receiver<Vec<u8>>,
) -> Result<(), Stop> {
    loop {
        let mut piece = reuse.try_recv().unwrap_or_default();
        piece.clear();
        // If this fails, what it could read is still there.
        let result = from.take(PIECE as u64).read_to_end(&mut piece);
        let len = piece.len();
        if len > 0 {
            send.send(Piece::Data(piece)).map_err(|_| Stop::Unwanted)?;
        }
        result.map_err(Stop::Failed)?;
        if len < PIECE {
            return Ok(());
        }
    }
}
