//! [`EventWaiter`]: waiting for a driver's receive event.

#[cfg(unix)]
pub use unix::EventWaiter;
#[cfg(windows)]
pub use windows::EventWaiter;

#[cfg(unix)]
mod unix {
    use std::os::fd::{AsFd, AsRawFd, BorrowedFd, OwnedFd, RawFd};
    use std::sync::Arc;
    use std::time::Duration;

    use crate::poll::{self, Interest};
    use crate::{Error, ErrorKind, Result};

    #[derive(Debug)]
    enum Descriptor {
        Owned(OwnedFd),
        Borrowed(RawFd),
    }

    impl AsRawFd for Descriptor {
        fn as_raw_fd(&self) -> RawFd {
            match self {
                Self::Owned(fd) => fd.as_raw_fd(),
                Self::Borrowed(fd) => *fd,
            }
        }
    }

    impl AsFd for Descriptor {
        fn as_fd(&self) -> BorrowedFd<'_> {
            // SAFETY: open while `self` exists: it is owned, or `borrowed`'s caller
            // promised so.
            unsafe { BorrowedFd::borrow_raw(self.as_raw_fd()) }
        }
    }

    /// Waits for a driver to say that frames are waiting: on Unix with a file
    /// descriptor that is readable while they are, on Windows with an event handle.
    ///
    /// Read the driver's queue until it is empty before each wait, as Windows events
    /// may be signalled only once for several frames.
    #[derive(Debug)]
    pub struct EventWaiter {
        descriptor: Arc<Descriptor>,
        #[cfg(feature = "tokio")]
        registered: std::sync::Mutex<Option<Arc<tokio::io::unix::AsyncFd<Arc<Descriptor>>>>>,
    }

    impl EventWaiter {
        fn new(descriptor: Descriptor) -> Self {
            Self {
                descriptor: Arc::new(descriptor),
                #[cfg(feature = "tokio")]
                registered: std::sync::Mutex::new(None),
            }
        }

        /// A waiter that closes the descriptor when dropped.
        pub fn owned(fd: OwnedFd) -> Self {
            Self::new(Descriptor::Owned(fd))
        }

        /// A waiter for a descriptor that stays the driver's.
        ///
        /// # Safety
        ///
        /// The descriptor must stay open until the waiter is dropped.
        pub unsafe fn borrowed(fd: RawFd) -> Self {
            Self::new(Descriptor::Borrowed(fd))
        }

        /// Waits for the event. `false` means the timeout ran out; `None` waits
        /// forever.
        ///
        /// # Errors
        ///
        /// [`ErrorKind::Operation`] if the system can't wait for it.
        pub fn wait(&self, timeout: Option<Duration>) -> Result<bool> {
            poll::wait(self.descriptor.as_fd(), Interest::Readable, timeout).map_err(failed)
        }

        /// Waits for the event without blocking the thread. Can be cancelled without
        /// losing an event.
        ///
        /// The first call ties the waiter to the tokio runtime it is made in, which
        /// must have I/O enabled.
        ///
        /// # Errors
        ///
        /// [`ErrorKind::Operation`] if the system can't wait for it.
        #[cfg(feature = "tokio")]
        pub async fn wait_async(&self) -> Result<()> {
            let registered = self.register()?;
            loop {
                let mut guard = registered.readable().await.map_err(failed)?;
                // Tokio reports changes, but the driver's event is a level.
                if self.wait(Some(Duration::ZERO))? {
                    return Ok(());
                }
                guard.clear_ready();
            }
        }

        #[cfg(feature = "tokio")]
        fn register(&self) -> Result<Arc<tokio::io::unix::AsyncFd<Arc<Descriptor>>>> {
            use std::sync::PoisonError;
            use tokio::io::{Interest, unix::AsyncFd};

            let mut registered = self
                .registered
                .lock()
                .unwrap_or_else(PoisonError::into_inner);
            if let Some(fd) = &*registered {
                return Ok(Arc::clone(fd));
            }
            let descriptor = Arc::clone(&self.descriptor);
            // SAFETY: the descriptor is never replaced, and stays open while the `Arc`
            // exists: it is owned, or `borrowed`'s caller promised so.
            let fd = unsafe { AsyncFd::register_with_interest(descriptor, Interest::READABLE) }
                .map_err(|e| failed(e.into()))?;
            Ok(Arc::clone(registered.insert(Arc::new(fd))))
        }
    }

    fn failed(e: std::io::Error) -> Error {
        Error::new(
            ErrorKind::Operation,
            format!("can't wait for the driver's event: {e}"),
        )
        .with_source(e)
    }

    #[cfg(test)]
    mod tests {
        use std::io::{Read, Write};
        use std::os::unix::net::UnixStream;

        use super::*;

        #[test]
        fn waits_for_a_descriptor() {
            let (mut driver, mut program) = UnixStream::pair().unwrap();
            // SAFETY: `program` outlives the waiter.
            let waiter = unsafe { EventWaiter::borrowed(program.as_raw_fd()) };
            assert!(!waiter.wait(Some(Duration::ZERO)).unwrap());
            assert!(!waiter.wait(Some(Duration::from_millis(20))).unwrap());
            driver.write_all(&[1]).unwrap();
            assert!(waiter.wait(None).unwrap());
            program.read_exact(&mut [0]).unwrap();
            assert!(!waiter.wait(Some(Duration::ZERO)).unwrap());
        }

        #[cfg(feature = "tokio")]
        #[tokio::test]
        async fn waits_asynchronously() {
            let (mut driver, mut program) = UnixStream::pair().unwrap();
            let waiter = EventWaiter::owned(program.try_clone().unwrap().into());
            let short = Duration::from_millis(20);
            for _ in 0..3 {
                assert!(
                    tokio::time::timeout(short, waiter.wait_async())
                        .await
                        .is_err()
                );
                driver.write_all(&[1]).unwrap();
                // Still signalled until the queue is read.
                waiter.wait_async().await.unwrap();
                waiter.wait_async().await.unwrap();
                program.read_exact(&mut [0]).unwrap();
            }
        }
    }
}

#[cfg(windows)]
mod windows {
    use std::io;
    use std::os::windows::io::{AsRawHandle, FromRawHandle, OwnedHandle, RawHandle};
    use std::ptr;
    use std::time::{Duration, Instant};

    use windows_sys::Win32::Foundation::{WAIT_OBJECT_0, WAIT_TIMEOUT};
    use windows_sys::Win32::System::Threading::{CreateEventW, WaitForSingleObject};

    use crate::{Error, ErrorKind, Result};

    #[derive(Debug)]
    enum Handle {
        Owned(OwnedHandle),
        Borrowed(RawHandle),
    }

    /// Waits for a driver to say that frames are waiting: on Windows with an event
    /// handle, on Unix with a file descriptor.
    ///
    /// Read the driver's queue until it is empty before each wait, as events may be
    /// signalled only once for several frames.
    #[derive(Debug)]
    pub struct EventWaiter {
        handle: Handle,
    }

    // SAFETY: event handles may be used from any thread.
    unsafe impl Send for EventWaiter {}
    // SAFETY: as above, also at the same time.
    unsafe impl Sync for EventWaiter {}

    impl EventWaiter {
        /// A waiter for a new event that resets itself, for drivers that want to be
        /// given one: pass them [`EventWaiter::as_raw_handle`].
        ///
        /// # Errors
        ///
        /// [`ErrorKind::Initialization`] if Windows can't create it.
        pub fn create() -> Result<Self> {
            // SAFETY: every argument may be null or zero.
            let handle = unsafe { CreateEventW(ptr::null(), 0, 0, ptr::null()) };
            if handle.is_null() {
                let e = io::Error::last_os_error();
                return Err(Error::new(
                    ErrorKind::Initialization,
                    format!("can't create an event: {e}"),
                )
                .with_source(e));
            }
            // SAFETY: a new handle that nothing else owns.
            Ok(Self::owned(unsafe { OwnedHandle::from_raw_handle(handle) }))
        }

        /// A waiter that closes the handle when dropped.
        pub fn owned(handle: OwnedHandle) -> Self {
            Self {
                handle: Handle::Owned(handle),
            }
        }

        /// A waiter for a handle that stays the driver's.
        ///
        /// # Safety
        ///
        /// It must be an event handle that stays open until the waiter is dropped.
        pub unsafe fn borrowed(handle: RawHandle) -> Self {
            Self {
                handle: Handle::Borrowed(handle),
            }
        }

        /// Waits for the event. `false` means the timeout ran out; `None` waits
        /// forever.
        ///
        /// # Errors
        ///
        /// [`ErrorKind::Operation`] if Windows can't wait for it.
        pub fn wait(&self, timeout: Option<Duration>) -> Result<bool> {
            // A timeout too long to represent is the same as none.
            let deadline = timeout.and_then(|t| Instant::now().checked_add(t));
            loop {
                let remaining = deadline.map(|d| d.saturating_duration_since(Instant::now()));
                // Rounded up, so as not to return early. u32::MAX would be forever.
                let millis = remaining.map_or(u32::MAX, |r| {
                    u32::try_from(r.as_nanos().div_ceil(1_000_000))
                        .unwrap_or(u32::MAX)
                        .min(u32::MAX - 1)
                });
                // SAFETY: the handle is open while `self` exists.
                match unsafe { WaitForSingleObject(self.as_raw_handle(), millis) } {
                    WAIT_OBJECT_0 => return Ok(true),
                    WAIT_TIMEOUT if deadline.is_some_and(|d| Instant::now() >= d) => {
                        return Ok(false);
                    }
                    WAIT_TIMEOUT => {}
                    _ => return Err(failed(io::Error::last_os_error())),
                }
            }
        }

        /// Waits for the event without blocking the thread. Can be cancelled without
        /// losing an event.
        ///
        /// # Errors
        ///
        /// [`ErrorKind::Operation`] if Windows can't wait for it.
        #[cfg(feature = "tokio")]
        pub async fn wait_async(&self) -> Result<()> {
            registered::Wait::new(self.as_raw_handle())
                .map_err(failed)?
                .finish()
                .await;
            Ok(())
        }
    }

    impl AsRawHandle for EventWaiter {
        fn as_raw_handle(&self) -> RawHandle {
            match &self.handle {
                Handle::Owned(h) => h.as_raw_handle(),
                Handle::Borrowed(h) => *h,
            }
        }
    }

    fn failed(e: io::Error) -> Error {
        Error::new(
            ErrorKind::Operation,
            format!("can't wait for the driver's event: {e}"),
        )
        .with_source(e)
    }

    /// A wait on Windows' thread pool.
    #[cfg(feature = "tokio")]
    mod registered {
        use std::ffi::c_void;
        use std::io;
        use std::os::windows::io::RawHandle;
        use std::sync::atomic::{AtomicBool, Ordering};

        use tokio::sync::Notify;
        use windows_sys::Win32::Foundation::{HANDLE, INVALID_HANDLE_VALUE};
        use windows_sys::Win32::System::Threading::{
            INFINITE, RegisterWaitForSingleObject, SetEvent, UnregisterWaitEx, WT_EXECUTEONLYONCE,
        };

        #[derive(Default)]
        struct Shared {
            fired: AtomicBool,
            notify: Notify,
        }

        pub(super) struct Wait {
            event: HANDLE,
            registration: HANDLE,
            /// Boxed, as the callback has its address.
            shared: Box<Shared>,
            observed: bool,
        }

        // SAFETY: the handles may be used from any thread.
        unsafe impl Send for Wait {}
        // SAFETY: as above, and `&Wait` does nothing.
        unsafe impl Sync for Wait {}

        unsafe extern "system" fn signalled(shared: *mut c_void, _timed_out: bool) {
            // SAFETY: `Wait` keeps it alive until no callback can run.
            let shared = unsafe { &*shared.cast::<Shared>() };
            shared.fired.store(true, Ordering::Release);
            shared.notify.notify_one();
        }

        impl Wait {
            pub(super) fn new(event: RawHandle) -> io::Result<Self> {
                let shared = Box::<Shared>::default();
                let mut registration: HANDLE = std::ptr::null_mut();
                // SAFETY: the event is open, and `shared` lives until the wait is
                // unregistered in `drop`.
                let ok = unsafe {
                    RegisterWaitForSingleObject(
                        &raw mut registration,
                        event,
                        Some(signalled),
                        (&raw const *shared).cast(),
                        INFINITE,
                        WT_EXECUTEONLYONCE,
                    )
                };
                if ok == 0 {
                    return Err(io::Error::last_os_error());
                }
                Ok(Self {
                    event,
                    registration,
                    shared,
                    observed: false,
                })
            }

            pub(super) async fn finish(mut self) {
                self.shared.notify.notified().await;
                self.observed = true;
            }
        }

        impl Drop for Wait {
            fn drop(&mut self) {
                // SAFETY: registered in `new`. This returns once no callback runs.
                unsafe { UnregisterWaitEx(self.registration, INVALID_HANDLE_VALUE) };
                if self.shared.fired.load(Ordering::Acquire) && !self.observed {
                    // Cancelled after the event was taken, so give it back.
                    // SAFETY: the event is open, as `new`'s caller borrows it.
                    unsafe { SetEvent(self.event) };
                }
            }
        }
    }

    #[cfg(test)]
    mod tests {
        use windows_sys::Win32::System::Threading::SetEvent;

        use super::*;

        fn signal(waiter: &EventWaiter) {
            // SAFETY: the waiter owns the event.
            assert_ne!(unsafe { SetEvent(waiter.as_raw_handle()) }, 0);
        }

        #[test]
        fn waits_for_an_event() {
            let waiter = EventWaiter::create().unwrap();
            assert!(!waiter.wait(Some(Duration::ZERO)).unwrap());
            assert!(!waiter.wait(Some(Duration::from_millis(20))).unwrap());
            signal(&waiter);
            assert!(waiter.wait(None).unwrap());
            assert!(!waiter.wait(Some(Duration::ZERO)).unwrap());
        }

        #[cfg(feature = "tokio")]
        #[tokio::test]
        async fn waits_asynchronously() {
            let waiter = EventWaiter::create().unwrap();
            let short = Duration::from_millis(20);
            assert!(
                tokio::time::timeout(short, waiter.wait_async())
                    .await
                    .is_err()
            );
            signal(&waiter);
            waiter.wait_async().await.unwrap();

            // A wait that is dropped after taking the event gives it back.
            let wait = registered::Wait::new(waiter.as_raw_handle()).unwrap();
            signal(&waiter);
            tokio::time::sleep(Duration::from_millis(100)).await;
            drop(wait);
            assert!(waiter.wait(Some(Duration::ZERO)).unwrap());
        }
    }
}
