//! The event a driver signals while frames are waiting.

#[cfg(unix)]
pub use unix::Event;
#[cfg(windows)]
pub use windows::Event;
#[cfg(windows)]
pub(crate) use windows::set_raw;

#[cfg(unix)]
mod unix {
    use std::io::{self, Read, Write};
    use std::os::fd::{AsRawFd, RawFd};
    use std::os::unix::net::UnixStream;

    /// A file descriptor that is readable while the event is set.
    #[derive(Debug)]
    pub struct Event {
        writer: UnixStream,
        reader: UnixStream,
    }

    impl Event {
        pub(crate) fn new() -> io::Result<Self> {
            let (writer, reader) = UnixStream::pair()?;
            writer.set_nonblocking(true)?;
            reader.set_nonblocking(true)?;
            Ok(Self { writer, reader })
        }

        pub(crate) fn set(&self) {
            // It can only fail when full, and then it is set already.
            let _ = (&self.writer).write(&[1]);
        }

        pub(crate) fn reset(&self) {
            let mut bytes = [0; 256];
            while matches!((&self.reader).read(&mut bytes), Ok(n) if n > 0) {}
        }

        /// The descriptor to hand to the program. It stays this event's.
        pub fn raw(&self) -> RawFd {
            self.reader.as_raw_fd()
        }
    }
}

#[cfg(windows)]
#[allow(unsafe_code)]
mod windows {
    use std::io;
    use std::os::windows::io::{AsRawHandle, FromRawHandle, OwnedHandle, RawHandle};
    use std::ptr;

    use windows_sys::Win32::System::Threading::{CreateEventW, SetEvent};

    /// Signals an event the program gave the driver, if it gave one.
    pub(crate) fn set_raw(handle: isize) {
        if handle != 0 {
            // SAFETY: the program keeps the event open while the driver has it. If it
            // doesn't, this fails and changes nothing.
            unsafe { SetEvent(handle as RawHandle) };
        }
    }

    /// An event handle that is signalled once for every frame, and resets itself.
    #[derive(Debug)]
    pub struct Event(OwnedHandle);

    impl Event {
        pub(crate) fn new() -> io::Result<Self> {
            // SAFETY: every argument may be null or zero.
            let handle = unsafe { CreateEventW(ptr::null(), 0, 0, ptr::null()) };
            if handle.is_null() {
                return Err(io::Error::last_os_error());
            }
            // SAFETY: a new handle that nothing else owns.
            Ok(Self(unsafe { OwnedHandle::from_raw_handle(handle) }))
        }

        pub(crate) fn set(&self) {
            // SAFETY: the handle is open while `self` exists.
            unsafe { SetEvent(self.0.as_raw_handle()) };
        }

        /// Nothing to do: waiting resets it.
        #[allow(clippy::unused_self)]
        pub(crate) fn reset(&self) {}

        /// The handle to hand to the program. It stays this event's.
        pub fn raw(&self) -> RawHandle {
            self.0.as_raw_handle()
        }
    }
}
