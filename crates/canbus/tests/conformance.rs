//! Runs the conformance suites against the virtual bus, directly and through the
//! threaded async adapter.

use std::sync::atomic::{AtomicU32, Ordering};

use canbus::conformance::Harness;
use canbus::conformance::asynchronous::AsyncHarness;
use canbus::{Bus, BusConfig, DynAsyncBus, FdConfig, open, open_async};

/// Opens buses by name on a channel of its own, so that tests don't hear each other.
struct VirtualHarness {
    config: BusConfig,
}

impl VirtualHarness {
    fn new(fd: bool) -> Self {
        static NEXT: AtomicU32 = AtomicU32::new(0);
        let channel = format!("conformance-{}", NEXT.fetch_add(1, Ordering::Relaxed));
        Self {
            config: BusConfig::virtual_(channel).with_fd(fd.then(FdConfig::default)),
        }
    }

    fn config(&self, receive_own_messages: bool) -> BusConfig {
        self.config
            .clone()
            .with_receive_own_messages(receive_own_messages)
    }
}

impl Harness for VirtualHarness {
    fn open(&self, receive_own_messages: bool) -> Box<dyn Bus> {
        open(self.config(receive_own_messages)).unwrap()
    }
}

impl AsyncHarness for VirtualHarness {
    async fn open(&self, receive_own_messages: bool) -> Box<dyn DynAsyncBus> {
        open_async(self.config(receive_own_messages)).await.unwrap()
    }
}

mod fd {
    use super::*;

    canbus::conformance_tests!(VirtualHarness::new(true));
    canbus::async_conformance_tests!(VirtualHarness::new(true));
}

mod classic {
    use super::*;

    canbus::conformance_tests!(VirtualHarness::new(false));
    canbus::async_conformance_tests!(VirtualHarness::new(false));
}
