//! A simulated `WDT_DIO` library, written from what python-can knows of it: four ports on one
//! cable.
//!
//! Functions that start with `sim_` are for tests; the real library has nothing like them.
//! Structs are read and written as bytes at their documented offsets, so that a wrong
//! declaration in the backend can't be repeated here.
#![allow(unsafe_code)]
// Called from C, which has no use for Rust's safety documentation.
#![allow(clippy::missing_safety_doc)]
// A simulator may give up when a test misuses it.
#![allow(clippy::missing_panics_doc)]
// The library's own names.
#![allow(non_snake_case)]

use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread::JoinHandle;
use std::time::Duration;

use canbus_core::Protocol;
use sim_core::raw::Raw;
use sim_core::{Port, PortConfig};

sim_core::controls!();

type Received = unsafe extern "C" fn(*const [u8; 16], u32);
type Status = extern "C" fn(u32);

#[derive(Default)]
struct Channel {
    received: Option<Received>,
    status: Option<Status>,
    /// Set up, and with what.
    set_up: bool,
    port: Option<Arc<Port>>,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

static CHANNELS: Mutex<BTreeMap<u32, Channel>> = Mutex::new(BTreeMap::new());

fn channels() -> MutexGuard<'static, BTreeMap<u32, Channel>> {
    CHANNELS.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Calls `f` with a port that is not started. 0 is a failure.
fn stopped(channel: u32, f: impl FnOnce(&mut Channel) -> bool) -> i32 {
    if channel > 3 {
        return 0;
    }
    let mut channels = channels();
    let channel = channels.entry(channel).or_default();
    (channel.port.is_none() && f(channel)).into()
}

/// What to call with each message.
#[unsafe(no_mangle)]
pub extern "system" fn CAN_RegisterReceived(channel: u32, received: Received) -> i32 {
    stopped(channel, |c| {
        c.received = Some(received);
        true
    })
}

/// What to call when the controller's state changes.
#[unsafe(no_mangle)]
pub extern "system" fn CAN_RegisterStatus(channel: u32, status: Status) -> i32 {
    stopped(channel, |c| {
        c.status = Some(status);
        true
    })
}

/// Sets the bitrate and what to receive.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn CAN_Setup(channel: u32, setup: *const [u32; 4], size: u32) -> i32 {
    // SAFETY: the caller passes that many bytes.
    let [bitrate, receive, id, mask] = unsafe { setup.read_unaligned() };
    CONTROLS.set("bitrate", bitrate);
    let good = size == 16 && (receive, id, mask) == (8, 0, 0) && bitrate <= 1_000_000;
    stopped(channel, |c| {
        c.set_up = good;
        good
    })
}

/// Starts a port, and a thread that hands over its messages.
#[unsafe(no_mangle)]
pub extern "system" fn CAN_Start(channel: u32) -> i32 {
    stopped(channel, |c| {
        let (Some(received), true) = (c.received, c.set_up) else {
            return false;
        };
        let config = PortConfig {
            protocol: Protocol::Classic,
            queue_size: 4096,
            echo: false,
            node: None,
        };
        let port = Arc::new(Port::open("cable", config).unwrap());
        c.port = Some(Arc::clone(&port));
        c.stop = Arc::default();
        let stop = Arc::clone(&c.stop);
        c.thread = Some(std::thread::spawn(move || {
            while !stop.load(Ordering::SeqCst) {
                port.wait(Duration::from_millis(20));
                while let Some(message) = port.read() {
                    let raw = Raw::new(&message.frame).expect("nothing injects errors");
                    let mut m = [0; 16];
                    m[..4].copy_from_slice(&raw.id.to_ne_bytes());
                    // 0x80 is for new data.
                    let flags = 0x80 | u16::from(raw.extended) << 2 | u16::from(raw.remote) << 6;
                    m[4..6].copy_from_slice(&flags.to_ne_bytes());
                    m[7] = raw.dlc;
                    let data = message.frame.data();
                    m[8..8 + data.len()].copy_from_slice(data);
                    // SAFETY: as registered.
                    unsafe { received(&raw const m, 16) };
                }
            }
        }));
        CONTROLS.add("open", 1);
        true
    })
}

/// Sends a message.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn CAN_Send(channel: u32, message: *const [u8; 16], size: u32) -> i32 {
    if CONTROLS.tx_full() || size != 16 {
        return 0;
    }
    // SAFETY: the caller passes that many bytes.
    let m = unsafe { message.read_unaligned() };
    let flags = u16::from_ne_bytes([m[4], m[5]]);
    let raw = Raw {
        id: u32::from_ne_bytes(m[..4].try_into().unwrap()),
        extended: flags & 4 != 0,
        remote: flags & 0x40 != 0,
        dlc: m[7],
        ..Raw::default()
    };
    let port = channels().get(&channel).and_then(|c| c.port.clone());
    match (port, raw.frame(&m[8..])) {
        (Some(port), Some(frame)) => port.send(&frame).is_ok().into(),
        _ => 0,
    }
}

/// Stops a port.
#[unsafe(no_mangle)]
pub extern "system" fn CAN_Stop(channel: u32) -> i32 {
    // Not while its thread may be waiting for the lock.
    let stopped = channels().get_mut(&channel).and_then(|c| {
        c.port = None;
        c.stop.store(true, Ordering::SeqCst);
        c.thread.take()
    });
    stopped.map_or(0, |thread| {
        thread.join().unwrap();
        CONTROLS.add("open", -1);
        1
    })
}

/// Reports a state of the controller.
#[unsafe(no_mangle)]
pub extern "system" fn sim_status(channel: u32, status: u32) {
    let function = channels()[&channel].status;
    function.unwrap()(status);
}
