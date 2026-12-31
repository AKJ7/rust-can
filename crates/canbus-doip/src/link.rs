//! [`Link`]: a TCP connection, with TLS or not, that threads read from and write to at once.

use std::io::{self, Read as _, Write as _};
use std::net::{Shutdown, TcpStream};
use std::sync::{Mutex, PoisonError};
use std::time::Duration;

/// A peer that takes nothing for this long is gone.
const WRITE_TIMEOUT: Duration = Duration::from_secs(5);
const PIECE: usize = 16 * 1024;

#[derive(Debug)]
pub(crate) struct Link {
    stream: TcpStream,
    /// Held for the whole of a message, so that those of several threads don't mix.
    writing: Mutex<()>,
    #[cfg(feature = "tls")]
    tls: Option<Mutex<rustls::Connection>>,
}

impl Link {
    pub(crate) fn new(stream: TcpStream) -> io::Result<Self> {
        stream.set_nodelay(true)?;
        stream.set_write_timeout(Some(WRITE_TIMEOUT))?;
        Ok(Self {
            stream,
            writing: Mutex::new(()),
            #[cfg(feature = "tls")]
            tls: None,
        })
    }

    /// Does the handshake, for no longer than `timeout` between two answers.
    #[cfg(feature = "tls")]
    pub(crate) fn with_tls(
        mut self,
        mut tls: rustls::Connection,
        timeout: Duration,
    ) -> io::Result<Self> {
        self.stream.set_read_timeout(Some(timeout))?;
        while tls.is_handshaking() {
            tls.complete_io(&mut self.stream)?;
        }
        self.stream.set_read_timeout(None)?;
        self.tls = Some(Mutex::new(tls));
        Ok(self)
    }

    pub(crate) fn set_read_timeout(&self, timeout: Option<Duration>) -> io::Result<()> {
        self.stream.set_read_timeout(timeout)
    }

    /// Waits for bytes and adds them to `out`. Returns how many; 0 is the end. Only one
    /// thread may read.
    pub(crate) fn read(&self, out: &mut Vec<u8>) -> io::Result<usize> {
        #[cfg(feature = "tls")]
        if let Some(tls) = &self.tls {
            return self.read_tls(tls, out);
        }
        let mut piece = [0; PIECE];
        let n = self.read_stream(&mut piece)?;
        out.extend_from_slice(&piece[..n]);
        Ok(n)
    }

    fn read_stream(&self, piece: &mut [u8]) -> io::Result<usize> {
        loop {
            match (&self.stream).read(piece) {
                Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
                other => return other,
            }
        }
    }

    #[cfg(feature = "tls")]
    fn read_tls(&self, tls: &Mutex<rustls::Connection>, out: &mut Vec<u8>) -> io::Result<usize> {
        let before = out.len();
        // Some may have come along with the end of the handshake.
        drain(&mut tls.lock().unwrap_or_else(PoisonError::into_inner), out)?;
        let mut piece = [0; PIECE];
        while out.len() == before {
            // Without the lock, so that others can write meanwhile.
            let n = self.read_stream(&mut piece)?;
            if n == 0 {
                return Ok(0);
            }
            let mut tls = tls.lock().unwrap_or_else(PoisonError::into_inner);
            let mut encrypted = &piece[..n];
            while !encrypted.is_empty() {
                tls.read_tls(&mut encrypted)?;
                let state = tls.process_new_packets().map_err(io::Error::other);
                // Also if it failed, as the other side is told why.
                self.flush_tls(&mut tls)?;
                let closed = state?.peer_has_closed();
                drain(&mut tls, out)?;
                if closed {
                    return Ok(out.len() - before);
                }
            }
        }
        Ok(out.len() - before)
    }

    #[cfg(feature = "tls")]
    fn flush_tls(&self, tls: &mut rustls::Connection) -> io::Result<()> {
        while tls.wants_write() {
            tls.write_tls(&mut &self.stream)?;
        }
        Ok(())
    }

    pub(crate) fn write(&self, bytes: &[u8]) -> io::Result<()> {
        let _writing = self.writing.lock().unwrap_or_else(PoisonError::into_inner);
        #[cfg(feature = "tls")]
        if let Some(tls) = &self.tls {
            // In pieces, as rustls only buffers some.
            for piece in bytes.chunks(PIECE) {
                let mut tls = tls.lock().unwrap_or_else(PoisonError::into_inner);
                tls.writer().write_all(piece)?;
                self.flush_tls(&mut tls)?;
            }
            return Ok(());
        }
        (&self.stream).write_all(bytes)
    }

    /// Ends the connection. A thread that reads notices it.
    pub(crate) fn shut_down(&self) {
        #[cfg(feature = "tls")]
        if let Some(Ok(mut tls)) = self.tls.as_ref().map(Mutex::try_lock) {
            tls.send_close_notify();
            let _ = self.flush_tls(&mut tls);
        }
        // Fails if the other side was faster.
        let _ = self.stream.shutdown(Shutdown::Both);
    }
}

/// Takes what was decrypted.
#[cfg(feature = "tls")]
fn drain(tls: &mut rustls::Connection, out: &mut Vec<u8>) -> io::Result<()> {
    match tls.reader().read_to_end(out) {
        Ok(_) => Ok(()),
        // There is no more for now, or the other side didn't say goodbye.
        Err(e)
            if matches!(
                e.kind(),
                io::ErrorKind::WouldBlock | io::ErrorKind::UnexpectedEof
            ) =>
        {
            Ok(())
        }
        Err(e) => Err(e),
    }
}
