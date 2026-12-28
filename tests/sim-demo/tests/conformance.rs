//! A backend for the made-up vendor, written as a real one would be, and run through
//! the conformance suite. It checks library loading, the receive event, and the
//! simulator itself.
#![allow(unsafe_code)]

use std::env;
use std::ffi::{CString, c_char};
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::{Duration, Instant};

use canbus::conformance::Harness;
use canbus::conformance::asynchronous::AsyncHarness;
use canbus::ffi::EventWaiter;
use canbus::{
    Bus, BusInfo, Capabilities, DataFrame, Direction, DynAsyncBus, Error, ErrorClass, ErrorFrame,
    ErrorKind, FdFrame, Filter, Frame, IdExt as _, Message, Protocol, ProtocolViolation, Result,
    SoftwareFilters, Threaded, Timestamp, TimestampSource, id,
};
use sim_demo::{
    DEMO_BUS_OFF, DEMO_EMPTY, DEMO_FLAG_BRS, DEMO_FLAG_ERROR, DEMO_FLAG_ESI, DEMO_FLAG_EXTENDED,
    DEMO_FLAG_FD, DEMO_FLAG_OWN, DEMO_FLAG_REMOTE, DEMO_OK, DEMO_OPEN_ECHO, DEMO_OPEN_FD,
    DEMO_OVERRUN, DEMO_QUEUE_SIZE, DemoFrame,
};

canbus::vendor_library! {
    /// The simulated library.
    struct Demo("Demo CAN") {
        env: "RUST_CAN_DEMO_LIBRARY",
        names: ["sim_demo.dll", "libsim_demo.so", "libsim_demo.dylib"],
        locations: [],
        abi: "system",
        required {
            fn demo_open(channel: *const c_char, flags: u32) -> i32;
            fn demo_close(handle: i32) -> i32;
            fn demo_write(handle: i32, frame: *const DemoFrame) -> i32;
            fn demo_read(handle: i32, frame: *mut DemoFrame) -> i32;
            fn demo_event(handle: i32, event: *mut isize) -> i32;
            fn demo_set_bus_off(handle: i32, bus_off: i32) -> i32;
        }
        optional {
            fn demo_added_in_version_9(handle: i32) -> i32;
        }
    }
}

canbus::vendor_library! {
    struct TooNew("Demo CAN") {
        env: "RUST_CAN_DEMO_LIBRARY",
        names: [],
        locations: [],
        abi: "system",
        required {
            fn demo_added_in_version_9(handle: i32) -> i32;
        }
    }
}

/// The library cargo built along with this test.
fn library() -> PathBuf {
    let name = format!(
        "{}sim_demo{}",
        env::consts::DLL_PREFIX,
        env::consts::DLL_SUFFIX
    );
    let test = env::current_exe().unwrap();
    // In older versions of cargo, everything is in `deps`.
    let beside = test.with_file_name(&name);
    if beside.exists() {
        return beside;
    }
    // In newer ones, each build has a directory: `build/sim-demo/HASH/out`. Of several, the newest
    // is from the current source.
    let builds = test.ancestors().nth(3).unwrap();
    fs::read_dir(builds)
        .unwrap()
        .map(|build| build.unwrap().path().join("out").join(&name))
        .filter_map(|path| Some((fs::metadata(&path).ok()?.modified().ok()?, path)))
        .max()
        .unwrap_or_else(|| panic!("no {name} in {} or beside the test", builds.display()))
        .1
}

struct DemoBus {
    info: BusInfo,
    demo: &'static Demo,
    handle: i32,
    event: Option<EventWaiter>,
    filters: SoftwareFilters,
}

fn error(code: i32) -> Error {
    let (kind, what) = match code {
        DEMO_BUS_OFF => (ErrorKind::Operation, "the bus is off"),
        DEMO_OVERRUN => (ErrorKind::Operation, "frames were lost"),
        _ => (ErrorKind::Operation, "the driver failed"),
    };
    Error::new(kind, what).with_code(code.into())
}

fn check(code: i32) -> Result<()> {
    if code == DEMO_OK {
        Ok(())
    } else {
        Err(error(code))
    }
}

impl DemoBus {
    fn open(library: &Path, channel: &str, fd: bool, echo: bool) -> Result<Self> {
        let demo = Demo::load(Some(library))?;
        let name = CString::new(channel).unwrap();
        let mut flags = 0;
        if fd {
            flags |= DEMO_OPEN_FD;
        }
        if echo {
            flags |= DEMO_OPEN_ECHO;
        }
        // SAFETY: `name` is a C string.
        let handle = unsafe { (demo.demo_open)(name.as_ptr(), flags) };
        if handle < 0 {
            return Err(error(handle));
        }
        let protocol = if fd { Protocol::Fd } else { Protocol::Classic };
        let mut bus = Self {
            info: BusInfo::new("demo", channel, protocol)
                .with_capabilities(Capabilities::OWN_MESSAGES),
            demo,
            handle,
            event: None,
            filters: SoftwareFilters::new(),
        };
        let mut raw = 0;
        // SAFETY: the handle is open and `raw` has room for the event.
        check(unsafe { (demo.demo_event)(handle, &raw mut raw) })?;
        #[cfg(unix)]
        let raw = i32::try_from(raw).unwrap();
        #[cfg(windows)]
        let raw = raw as std::os::windows::io::RawHandle;
        // SAFETY: the event exists until the handle is closed, and `drop` drops the
        // waiter first.
        bus.event = Some(unsafe { EventWaiter::borrowed(raw) });
        Ok(bus)
    }

    fn read(&self) -> Result<Option<Message>> {
        let mut raw = DemoFrame {
            id: 0,
            flags: 0,
            time_us: 0,
            len: 0,
            data: [0; 64],
        };
        // SAFETY: the handle is open and `raw` has room for a frame.
        match unsafe { (self.demo.demo_read)(self.handle, &raw mut raw) } {
            DEMO_EMPTY => return Ok(None),
            code => check(code)?,
        }
        let has = |flag| raw.flags & flag != 0;
        let id = if has(DEMO_FLAG_EXTENDED) {
            id::extended(raw.id)?
        } else {
            id::standard(u16::try_from(raw.id).unwrap())?
        };
        let data = &raw.data[..raw.len.into()];
        let frame: Frame = if has(DEMO_FLAG_ERROR) {
            ErrorFrame::new(ErrorClass::PROTOCOL)
                .with_protocol_violation(ProtocolViolation::Form)
                .into()
        } else if has(DEMO_FLAG_FD) {
            FdFrame::new(id, data)?
                .with_brs(has(DEMO_FLAG_BRS))
                .with_esi(has(DEMO_FLAG_ESI))
                .into()
        } else {
            DataFrame::new(id, data)?.into()
        };
        let time = Timestamp::from_nanos(raw.time_us * 1000, TimestampSource::Driver);
        Ok(Some(Message::new(frame, time).with_direction(
            if has(DEMO_FLAG_OWN) {
                Direction::Tx
            } else {
                Direction::Rx
            },
        )))
    }
}

impl Drop for DemoBus {
    fn drop(&mut self) {
        self.event = None;
        // SAFETY: the handle is open.
        unsafe { (self.demo.demo_close)(self.handle) };
    }
}

impl Bus for DemoBus {
    fn info(&self) -> &BusInfo {
        &self.info
    }

    fn send(&self, frame: &Frame, _timeout: Option<Duration>) -> Result<()> {
        self.info.check_send(frame)?;
        let id = frame.id().unwrap();
        let mut flags = 0;
        if id.is_extended() {
            flags |= DEMO_FLAG_EXTENDED;
        }
        match frame {
            Frame::Remote(_) => flags |= DEMO_FLAG_REMOTE,
            Frame::Fd(f) => {
                flags |= DEMO_FLAG_FD;
                flags |= if f.brs() { DEMO_FLAG_BRS } else { 0 };
                flags |= if f.esi() { DEMO_FLAG_ESI } else { 0 };
            }
            _ => {}
        }
        let mut raw = DemoFrame {
            id: id.as_raw(),
            flags,
            time_us: 0,
            len: u8::try_from(frame.len()).unwrap(),
            data: [0; 64],
        };
        raw.data[..frame.len()].copy_from_slice(frame.data());
        // SAFETY: the handle is open and `raw` is a frame.
        check(unsafe { (self.demo.demo_write)(self.handle, &raw const raw) })
    }

    fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message>> {
        self.filters.recv(timeout, |timeout| {
            let deadline = timeout.map(|t| Instant::now() + t);
            loop {
                if let Some(msg) = self.read()? {
                    return Ok(Some(msg));
                }
                let remaining = deadline.map(|d| d.saturating_duration_since(Instant::now()));
                if !self.event.as_ref().unwrap().wait(remaining)? {
                    return Ok(None);
                }
            }
        })
    }

    fn set_filters(&self, filters: &[Filter]) -> Result<()> {
        self.filters.set(filters, false);
        Ok(())
    }
}

/// A channel name nothing else uses.
fn channel() -> String {
    static NEXT: AtomicU32 = AtomicU32::new(0);
    format!("demo-{}", NEXT.fetch_add(1, Ordering::Relaxed))
}

struct DemoHarness {
    channel: String,
    fd: bool,
}

impl DemoHarness {
    fn new(fd: bool) -> Self {
        Self {
            channel: channel(),
            fd,
        }
    }

    fn bus(&self, echo: bool) -> DemoBus {
        DemoBus::open(&library(), &self.channel, self.fd, echo).unwrap()
    }
}

impl Harness for DemoHarness {
    fn open(&self, receive_own_messages: bool) -> Box<dyn Bus> {
        Box::new(self.bus(receive_own_messages))
    }
}

impl AsyncHarness for DemoHarness {
    #[allow(unknown_lints, clippy::unused_async_trait_impl)]
    async fn open(&self, receive_own_messages: bool) -> Box<dyn DynAsyncBus> {
        Box::new(Threaded::new(self.bus(receive_own_messages)).unwrap())
    }
}

mod fd {
    use super::*;

    canbus::conformance_tests!(DemoHarness::new(true));
    canbus::async_conformance_tests!(DemoHarness::new(true));
}

mod classic {
    use super::*;

    canbus::conformance_tests!(DemoHarness::new(false));
}

fn frame(data: u8) -> Frame {
    DataFrame::new(id::standard(1).unwrap(), &[data])
        .unwrap()
        .into()
}

#[test]
fn a_library_is_loaded_once() {
    let first = Demo::load(Some(&library())).unwrap();
    let second = Demo::load(Some(&library())).unwrap();
    assert!(std::ptr::eq(first, second));
    assert_eq!(first.library.path(), library());
}

#[test]
fn missing_functions() {
    let demo = Demo::load(Some(&library())).unwrap();
    assert!(demo.demo_added_in_version_9.is_none());

    let err = TooNew::load(Some(&library())).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Unavailable);
    assert!(err.message().contains("demo_added_in_version_9"), "{err}");
}

#[test]
fn driver_errors() {
    let channel = channel();
    let open = || DemoBus::open(&library(), &channel, false, false).unwrap();
    let (a, b) = (open(), open());
    // SAFETY: the handle is open.
    check(unsafe { (a.demo.demo_set_bus_off)(a.handle, 1) }).unwrap();
    let err = a.send(&frame(0), None).unwrap_err();
    assert_eq!(err.code(), Some(DEMO_BUS_OFF.into()));
    // SAFETY: the handle is open.
    check(unsafe { (a.demo.demo_set_bus_off)(a.handle, 0) }).unwrap();

    for _ in 0..=DEMO_QUEUE_SIZE {
        a.send(&frame(0), None).unwrap();
    }
    let err = b.recv(Some(Duration::ZERO)).unwrap_err();
    assert_eq!(err.code(), Some(DEMO_OVERRUN.into()));
    // The frames before the loss are still there.
    assert!(b.recv(Some(Duration::ZERO)).unwrap().is_some());
}

/// The driver's event wakes tokio, without a thread.
#[tokio::test]
async fn the_event_works_with_tokio() {
    let channel = channel();
    let open = || DemoBus::open(&library(), &channel, false, false).unwrap();
    let (a, b) = (open(), open());
    let event = b.event.as_ref().unwrap();
    for i in 0..100 {
        let receive = async {
            loop {
                if let Some(msg) = b.read().unwrap() {
                    return msg.frame;
                }
                event.wait_async().await.unwrap();
            }
        };
        let send = async {
            tokio::task::yield_now().await;
            a.send(&frame(i), None).unwrap();
        };
        let both = async { tokio::join!(receive, send).0 };
        let got = tokio::time::timeout(Duration::from_secs(2), both).await;
        assert_eq!(got.expect("the event was missed"), frame(i));
    }
}
