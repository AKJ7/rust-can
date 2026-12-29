//! What tests can do to a simulated library, and see of it: the same for every one that has
//! [`controls!`](crate::controls).

use std::collections::BTreeMap;
use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use crate::lock;

/// The state behind the functions of [`controls!`](crate::controls).
#[derive(Debug, Default)]
pub struct Controls {
    tx_full: AtomicU32,
    unplugged: AtomicBool,
    settings: Mutex<BTreeMap<String, i64>>,
}

impl Controls {
    /// Everything works, and nothing is set.
    pub const fn new() -> Self {
        Self {
            tx_full: AtomicU32::new(0),
            unplugged: AtomicBool::new(false),
            settings: Mutex::new(BTreeMap::new()),
        }
    }

    /// Has the next attempts to send fail as if the queue was full.
    pub fn set_tx_full(&self, count: u32) {
        self.tx_full.store(count, Ordering::SeqCst);
    }

    /// Whether this attempt to send is to fail.
    #[allow(deprecated)] // its new name, `try_update`, is not in Rust 1.85
    pub fn tx_full(&self) -> bool {
        self.tx_full
            .fetch_update(Ordering::SeqCst, Ordering::SeqCst, |n| n.checked_sub(1))
            .is_ok()
    }

    /// Takes the adapters away.
    pub fn unplug(&self) {
        self.unplugged.store(true, Ordering::SeqCst);
    }

    /// Whether the adapters are gone.
    pub fn unplugged(&self) -> bool {
        self.unplugged.load(Ordering::SeqCst)
    }

    /// Notes something that the backend told the library.
    pub fn set(&self, name: &str, value: impl Into<i64>) {
        lock(&self.settings).insert(name.to_owned(), value.into());
    }

    /// Counts up or down.
    pub fn add(&self, name: &str, change: i64) {
        *lock(&self.settings).entry(name.to_owned()).or_default() += change;
    }

    /// The last value of [`set`](Self::set), or `i64::MIN`.
    pub fn get(&self, name: &str) -> i64 {
        *lock(&self.settings).get(name).unwrap_or(&i64::MIN)
    }
}

/// Defines `CONTROLS`, and the functions `sim_tx_full`, `sim_unplug` and `sim_setting` that
/// tests change and read it with.
#[macro_export]
macro_rules! controls {
    () => {
        static CONTROLS: $crate::Controls = $crate::Controls::new();

        /// Has the next attempts to send fail as if the queue was full.
        #[unsafe(no_mangle)]
        pub extern "system" fn sim_tx_full(count: u32) {
            CONTROLS.set_tx_full(count);
        }

        /// Takes the adapters away.
        #[unsafe(no_mangle)]
        pub extern "system" fn sim_unplug() {
            CONTROLS.unplug();
        }

        /// What the backend told the library, or `i64::MIN`.
        #[unsafe(no_mangle)]
        pub unsafe extern "system" fn sim_setting(name: *const std::ffi::c_char) -> i64 {
            // SAFETY: the caller passes a C string.
            CONTROLS.get(&unsafe { std::ffi::CStr::from_ptr(name) }.to_string_lossy())
        }
    };
}
