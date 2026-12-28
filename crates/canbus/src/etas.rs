//! ETAS's interfaces (ES581, ES582, ES584, ES891 and others), through BOA, the Basic Open API.
//!
//! BOA is for Windows and comes with ETAS's drivers. Of its libraries, this uses
//! `dll-ocdProxy.dll` and `dll-csiBind.dll`.
//!
//! The interface name is `etas`, and the channel is BOA's name for the controller, such as
//! `ETAS://USB/ES582.1:12345/CAN:1`. Detection lists them. These options are read from
//! [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `sample_point` | 80 | where bits are sampled, in percent |
//! | `btl_cycles` | 10 | how many time quanta a bit has |
//! | `sjw` | 1 | the jump width, in quanta |
//! | `data_sample_point`, `data_btl_cycles`, `data_sjw` | the same | those of CAN FD's data phase |
//! | `listen_only` | false | acknowledge nothing; `state` = `passive` is the same |
//! | `library` | | the path of `dll-ocdProxy.dll`; else `RUST_CAN_ETAS_LIBRARY` |
//!
//! `dll-csiBind.dll` is looked for next to the other one first. `RUST_CAN_ETAS_CSI_LIBRARY` is
//! its path if it is elsewhere.
//!
//! - **Bitrates** default to 500 kbit/s, and 2 Mbit/s for data. An exact timing sets the
//!   options above; the driver picks the prescaler. It may adapt what it can't do, which is
//!   then in the log.
//! - **Errors** on the bus, and frames that were lost, are not reported. [`Bus::state`] tells
//!   whether the controller is bus-off, but BOA has no way to make an open one active again.
//!
//! Ported from python-can's `etas`, with the changes that `CANExplorer` made to it: the
//! controller is asked what it can do before it opens, so that CAN FD works with those that
//! sample once per bit; nothing stays open after an error; errors have the driver's text; and
//! detection isn't misled by adapters with `CAN:` in their names. This backend also differs in
//! these:
//!
//! - The listen-only mode.
//! - Filters work in this library, and also without `receive_own_messages`.
//! - A full transmit queue is waited for as long as the timeout says. python-can waits for good.
//! - The error state indicator of CAN FD frames.
#![allow(unsafe_code)]

use std::ffi::{CStr, CString, c_char, c_void};
use std::path::Path;
use std::ptr::{null, null_mut};
use std::time::Duration;

use crate::detect::{self, DetectOptions, Detected};
use crate::vendor::{Basics, Clock, Driver, DriverBus, Outgoing, RawFrame, Reading, flags};
use crate::{
    Bus, BusConfig, BusState, Capabilities, Direction, Error, ErrorKind, Message, Options, Result,
    Timing,
};

const DEFAULT_DATA_BITRATE: u32 = 2_000_000;

/// The version of the API for CAN that is asked for. CAN FD needs 1.3.
const VERSION: [u8; 4] = [1, 4, 0, 0];

const OK: u32 = 0;
/// The library changed something of the configuration, and went on.
const ADAPTED: u32 = 0x4000_4000;
/// Errors have this bit; warnings don't.
const IS_ERROR: u32 = 0x8000_0000;
const INVALID_HANDLE: u32 = 0x8000_1002;
const QUEUE_FULL: u32 = 0x8000_3002;
const NO_RESPONSE: u32 = 0x8000_5000;
const DISCONNECTED: u32 = 0x8000_5001;

const ONE_SAMPLE: u32 = 1;
const THREE_SAMPLES: u32 = 2;
const ONE_EDGE: u32 = 1;
const HIGH_SPEED: u32 = 1;
const LISTENING: u32 = 1;
const TAKING_PART: u32 = 2;
const RUNNING: u32 = 0;
const HAS_FD: u32 = 1;
/// CAN FD controllers: classic frames as messages for those, and CAN FD frames as theirs.
const RX_CLASSIC: u32 = 2;
const RX_FD: u32 = 4;
const TX_BOTH: u32 = 4;

const STATE_PASSIVE: u32 = 2;
const STATE_WARNING: u32 = 4;
const STATE_BUS_OFF: u32 = 8;

const RECEIVED: u32 = 1;
const TO_SEND: u32 = 2;
const RECEIVED_FD: u32 = 8;
const TO_SEND_FD: u32 = 9;

const EXTENDED: u16 = 0x1;
const REMOTE: u16 = 0x2;
const OWN: u16 = 0x4;
const BRS: u16 = 0x8;
const ESI: u16 = 0x20;
const FD: u16 = 0x40;

/// Of names and texts.
const URI_START: &str = "ETAS:/";
const CONTROLLER: &[u8] = b"CAN:";

/// `CSI_Tree`: something that is connected, with what is connected to it.
#[repr(C)]
struct Tree {
    /// The service and the type of the node.
    service: [u32; 44],
    uri_name: [u8; 128],
    rest: [u32; 81],
    sibling: *const Tree,
    child: *const Tree,
    children_probed: i32,
}

/// `CSI_NodeRange`.
#[repr(C)]
#[derive(Clone, Copy)]
struct NodeRange {
    min: u32,
    max: u32,
}
const ALL_NODES: NodeRange = NodeRange {
    min: 0,
    max: 0x7FFF,
};

/// `OCI_CANConfiguration`, with `OCI_CANFDConfiguration` in it.
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Configuration {
    bitrate: u32,
    sample_point: u32,
    samples: u32,
    cycles: u32,
    sjw: u32,
    edges: u32,
    media: u32,
    own_messages: u32,
    mode: u32,
    fd: u32,
    data_bitrate: u32,
    data_sample_point: u32,
    data_cycles: u32,
    data_sjw: u32,
    data_flags: u32,
    data_ssp: u32,
    rx_classic: u32,
    rx_fd: u32,
    tx: u32,
    data_ssp_window: u16,
    reserved: u16,
    tx_policy: u32,
}

/// `OCI_CANControllerCapabilities`. Zeros are for what the driver doesn't know.
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Abilities {
    samples: u32,
    edges: u32,
    media: u32,
    reserved: u32,
    events: u32,
    errors: u32,
    flags: u32,
    fd: u32,
    fd_size: u32,
    fd_qualified_bitrate: u32,
    fd_bitrate: u32,
    fd_rx_classic: u32,
    fd_rx: u32,
    fd_tx: u32,
    modes: u32,
    tx_policies: u32,
}

/// `OCI_CANRxQueueConfiguration`. The functions would be called for frames and events.
#[repr(C)]
struct ReceiveQueue {
    on_frame: [*const c_void; 2],
    on_event: [*const c_void; 2],
    own_messages: u32,
}

/// `OCI_CANRxFilterEx`.
#[repr(C)]
struct ReceiveFilter {
    id: u32,
    id_mask: u32,
    tag: u32,
    flags: u16,
    flags_mask: u16,
}

/// `OCI_TimerCapabilities`.
#[repr(C)]
struct Timer {
    clock_id: [u8; 40],
    format: u32,
    ticks_per_second: u32,
    ticks_per_increment: u32,
    stratum: u32,
    scale: u32,
    origin: [u8; 40],
    synchronization: [u32; 2],
}

/// `OCI_CANFDRxMessage`. `OCI_CANRxMessage` is the same with only eight bytes of data.
#[repr(C)]
#[derive(Clone, Copy)]
struct Incoming {
    time: i64,
    tag: u32,
    id: u32,
    flags: u16,
    reserved: u8,
    /// In bytes for CAN FD, else the length code.
    len: u8,
    reserved1: [u8; 4],
    data: [u8; 64],
}

/// `OCI_CANFDTxMessage`, and `OCI_CANTxMessage` in the same way.
#[repr(C)]
#[derive(Clone, Copy)]
struct ToSend {
    id: u32,
    flags: u16,
    reserved: u8,
    len: u8,
    data: [u8; 64],
}

/// `OCI_CANMessageDataEx`, without the kinds that aren't used, which are smaller.
#[repr(C)]
union Contents {
    received: Incoming,
    to_send: ToSend,
}

/// `OCI_CANMessageEx`.
#[repr(C)]
struct RawMessage {
    kind: u32,
    reserved: u32,
    contents: Contents,
}

impl RawMessage {
    fn new(kind: u32) -> Self {
        let received = Incoming {
            time: 0,
            tag: 0,
            id: 0,
            flags: 0,
            reserved: 0,
            len: 0,
            reserved1: [0; 4],
            data: [0; 64],
        };
        Self {
            kind,
            reserved: 0,
            contents: Contents { received },
        }
    }
}

crate::vendor_library! {
    struct Oci("ETAS's BOA") {
        env: "RUST_CAN_ETAS_LIBRARY",
        names: ["dll-ocdProxy.dll"],
        locations: [
            r"C:\Program Files\ETAS\BOA_V2\Bin\x64\Dll\Framework",
            r"C:\Program Files (x86)\ETAS\BOA_V2\Bin\Win32\Dll\Framework",
        ],
        abi: "system",
        required {
            fn OCI_CreateCANControllerNoSearch(
                uri: *const c_char, version: *const [u8; 4], tree: *const Tree,
                controller: *mut i32,
            ) -> u32;
            fn OCI_GetCANControllerCapabilities(controller: i32, abilities: *mut Abilities) -> u32;
            fn OCI_OpenCANController(
                controller: i32, configuration: *mut Configuration, mode: *mut u32,
            ) -> u32;
            // The state is the second number.
            fn OCI_GetCANControllerStatus(controller: i32, status: *mut [u32; 2]) -> u32;
            fn OCI_CloseCANController(controller: i32) -> u32;
            fn OCI_DestroyCANController(controller: i32) -> u32;
            fn OCI_GetTimerCapabilities(controller: i32, timer: *mut Timer) -> u32;
            fn OCI_GetTimerValue(controller: i32, ticks: *mut i64) -> u32;
            fn OCI_CreateCANRxQueue(
                controller: i32, configuration: *const ReceiveQueue, queue: *mut i32,
            ) -> u32;
            fn OCI_DestroyCANRxQueue(queue: i32) -> u32;
            fn OCI_AddCANFrameFilterEx(
                queue: i32, filters: *const *const ReceiveFilter, count: u32,
            ) -> u32;
            fn OCI_ReadCANDataEx(
                queue: i32, timeout: i64, messages: *const *mut RawMessage, size: u32,
                count: *mut u32, remaining: *mut u32,
            ) -> u32;
            fn OCI_CreateCANTxQueue(
                controller: i32, reserved: *const u32, queue: *mut i32,
            ) -> u32;
            fn OCI_DestroyCANTxQueue(queue: i32) -> u32;
            fn OCI_WriteCANDataEx(
                queue: i32, timeout: i64, messages: *const *mut RawMessage, size: u32,
                remaining: *mut u32,
            ) -> u32;
            fn OCI_ResetQueue(queue: i32) -> u32;
            fn OCI_GetError(handle: i32, code: u32, text: *mut c_char, size: u32) -> u32;
        }
    }
}

crate::vendor_library! {
    struct Csi("ETAS's BOA") {
        env: "RUST_CAN_ETAS_CSI_LIBRARY",
        names: ["dll-csiBind.dll"],
        locations: [
            r"C:\Program Files\ETAS\BOA_V2\Bin\x64\Dll\Framework",
            r"C:\Program Files (x86)\ETAS\BOA_V2\Bin\Win32\Dll\Framework",
        ],
        abi: "system",
        required {
            fn CSI_CreateProtocolTree(
                start: *const c_char, range: NodeRange, tree: *mut *const Tree,
            ) -> u32;
            fn CSI_DestroyProtocolTree(tree: *const Tree) -> u32;
        }
    }
}

/// The library that goes with this one.
fn csi(oci: &Path) -> Result<&'static Csi> {
    let sibling = oci.with_file_name("dll-csiBind.dll");
    if sibling.exists() {
        return Csi::load(Some(&sibling));
    }
    // The simulator has everything in one file.
    Csi::load(None).or_else(|e| Csi::load(Some(oci)).map_err(|_| e))
}

fn failed(kind: ErrorKind, doing: &str, code: u32, text: &str) -> Error {
    let kind = match code {
        INVALID_HANDLE | NO_RESPONSE | DISCONNECTED if kind == ErrorKind::Operation => {
            ErrorKind::Closed
        }
        _ => kind,
    };
    let why = match code {
        _ if !text.is_empty() => text,
        0x8000_3003 | 0x8000_4002 => "another program may be using it",
        NO_RESPONSE | DISCONNECTED => "the adapter was disconnected",
        0x8000_2005 => "it is not connected",
        0x8000_2007 => "a license is missing",
        _ => "BOA reports an error",
    };
    Error::new(kind, format!("{doing}: {why} ({code:#010x})")).with_code(code.into())
}

/// What is connected, as long as it is needed.
struct Connected {
    csi: &'static Csi,
    tree: *const Tree,
}

// SAFETY: the tree only changes when it is destroyed, which any thread can do.
unsafe impl Send for Connected {}
// SAFETY: as above.
unsafe impl Sync for Connected {}

impl Connected {
    fn new(csi: &'static Csi) -> Result<Self> {
        let mut tree = null();
        // SAFETY: the text is a C string, and there is room for the pointer.
        let code = unsafe { (csi.CSI_CreateProtocolTree)(c"".as_ptr(), ALL_NODES, &raw mut tree) };
        if code & IS_ERROR != 0 {
            let doing = "can't list ETAS's interfaces";
            return Err(failed(ErrorKind::Initialization, doing, code, ""));
        }
        Ok(Self { csi, tree })
    }

    fn controllers(&self) -> Vec<String> {
        let mut uris = Vec::new();
        // SAFETY: the library's own tree, which is still there.
        unsafe { controllers(self.tree, URI_START, &mut uris) };
        uris
    }
}

impl Drop for Connected {
    fn drop(&mut self) {
        // SAFETY: it is not used again.
        unsafe { (self.csi.CSI_DestroyProtocolTree)(self.tree) };
    }
}

/// Adds the names of the CAN controllers from this node on.
unsafe fn controllers(mut node: *const Tree, prefix: &str, uris: &mut Vec<String>) {
    // SAFETY: the caller passes a node of a tree, or null.
    while let Some(tree) = unsafe { node.as_ref() } {
        let name = CStr::from_bytes_until_nul(&tree.uri_name).unwrap_or_default();
        let uri = format!("{prefix}/{}", name.to_string_lossy());
        if name.to_bytes().starts_with(CONTROLLER) {
            uris.push(uri);
        } else {
            // SAFETY: as above.
            unsafe { controllers(tree.child, &uri, uris) };
        }
        node = tree.sibling;
    }
}

/// A controller. BOA keeps it locked until it is destroyed, whatever else failed.
struct Controller {
    oci: &'static Oci,
    raw: i32,
    is_open: bool,
}

impl Drop for Controller {
    fn drop(&mut self) {
        if self.is_open {
            // SAFETY: it is open, and its queues are gone.
            unsafe { (self.oci.OCI_CloseCANController)(self.raw) };
        }
        // SAFETY: the handle is not used again.
        unsafe { (self.oci.OCI_DestroyCANController)(self.raw) };
    }
}

impl Controller {
    fn new(oci: &'static Oci, channel: &CStr, connected: &Connected) -> Result<Self> {
        let mut raw = 0;
        // SAFETY: the name is a C string, the tree is there, and there is room for the handle.
        let code = unsafe {
            (oci.OCI_CreateCANControllerNoSearch)(
                channel.as_ptr(),
                &VERSION,
                connected.tree,
                &raw mut raw,
            )
        };
        if code & IS_ERROR != 0 {
            let doing = format!("can't use the controller {}", channel.to_string_lossy());
            return Err(failed(ErrorKind::Initialization, &doing, code, ""));
        }
        Ok(Self {
            oci,
            raw,
            is_open: false,
        })
    }

    fn text(&self, code: u32) -> String {
        let mut text = [0_u8; 500];
        // SAFETY: there is room for one byte less than it is told, so that it ends with a 0.
        unsafe { (self.oci.OCI_GetError)(self.raw, code, text.as_mut_ptr().cast(), 499) };
        let text = CStr::from_bytes_until_nul(&text).unwrap_or_default();
        text.to_string_lossy().trim().to_owned()
    }

    fn checked(&self, kind: ErrorKind, doing: &str, code: u32) -> Result<()> {
        if code == OK {
            return Ok(());
        }
        let text = self.text(code);
        if code & IS_ERROR == 0 {
            log::warn!("etas: {doing}: {text} ({code:#010x})");
            return Ok(());
        }
        Err(failed(kind, doing, code, &text))
    }

    /// All zeros if the driver doesn't say.
    fn abilities(&self) -> Abilities {
        let mut abilities = Abilities::default();
        // SAFETY: there is room for them.
        let code =
            unsafe { (self.oci.OCI_GetCANControllerCapabilities)(self.raw, &raw mut abilities) };
        let doing = "can't read what the controller can do";
        match self.checked(ErrorKind::Initialization, doing, code) {
            Ok(()) => abilities,
            Err(e) => {
                log::warn!("etas: {e}");
                Abilities {
                    fd: HAS_FD,
                    ..Abilities::default()
                }
            }
        }
    }

    fn open(&mut self, channel: &str, mut configuration: Configuration) -> Result<()> {
        let mut mode = RUNNING;
        // SAFETY: both can be read and changed.
        let code = unsafe {
            (self.oci.OCI_OpenCANController)(self.raw, &raw mut configuration, &raw mut mode)
        };
        let doing = if code == ADAPTED {
            format!("{channel}: the driver changed the configuration")
        } else {
            format!("can't open {channel}")
        };
        self.checked(ErrorKind::Initialization, &doing, code)?;
        self.is_open = true;
        Ok(())
    }

    /// The controller's clock: how many ticks a second has, and how it compares to ours.
    fn clock(&self) -> Result<(u32, Clock)> {
        let doing = "can't read the controller's clock";
        let mut timer = Timer {
            clock_id: [0; 40],
            format: 0,
            ticks_per_second: 0,
            ticks_per_increment: 0,
            stratum: 0,
            scale: 0,
            origin: [0; 40],
            synchronization: [0; 2],
        };
        // SAFETY: there is room for it.
        let code = unsafe { (self.oci.OCI_GetTimerCapabilities)(self.raw, &raw mut timer) };
        self.checked(ErrorKind::Initialization, doing, code)?;
        let ticks_per_second = timer.ticks_per_second.max(1);
        let clock = Clock::compare(|| {
            let mut ticks = 0;
            // SAFETY: there is room for the number.
            let code = unsafe { (self.oci.OCI_GetTimerValue)(self.raw, &raw mut ticks) };
            self.checked(ErrorKind::Initialization, doing, code)?;
            Ok(nanos(ticks, ticks_per_second))
        })?;
        Ok((ticks_per_second, clock))
    }

    fn receive_queue(&self, own_messages: bool) -> Result<Queue> {
        let doing = "can't make the receive queue";
        let configuration = ReceiveQueue {
            on_frame: [null(); 2],
            on_event: [null(); 2],
            own_messages: own_messages.into(),
        };
        let mut raw = 0;
        // SAFETY: the controller is open, without functions none are called, and there is room
        // for the handle.
        let code = unsafe {
            (self.oci.OCI_CreateCANRxQueue)(self.raw, &raw const configuration, &raw mut raw)
        };
        self.checked(ErrorKind::Initialization, doing, code)?;
        let queue = Queue {
            raw,
            destroy: self.oci.OCI_DestroyCANRxQueue,
        };
        // Without a filter, it would get nothing.
        let filter = ReceiveFilter {
            id: 0,
            id_mask: 0,
            tag: 0,
            flags: 0,
            flags_mask: flags(&[(!own_messages, OWN)]),
        };
        // SAFETY: the queue is there, and the one filter is only read.
        let code = unsafe { (self.oci.OCI_AddCANFrameFilterEx)(raw, &(&raw const filter), 1) };
        self.checked(ErrorKind::Initialization, doing, code)?;
        Ok(queue)
    }

    fn transmit_queue(&self) -> Result<Queue> {
        let (reserved, mut raw) = (0, 0);
        // SAFETY: the controller is open, and there is room for the handle.
        let code =
            unsafe { (self.oci.OCI_CreateCANTxQueue)(self.raw, &raw const reserved, &raw mut raw) };
        let doing = "can't make the transmit queue";
        self.checked(ErrorKind::Initialization, doing, code)?;
        Ok(Queue {
            raw,
            destroy: self.oci.OCI_DestroyCANTxQueue,
        })
    }
}

/// A queue of an open controller.
struct Queue {
    raw: i32,
    destroy: unsafe extern "system" fn(i32) -> u32,
}

impl Drop for Queue {
    fn drop(&mut self) {
        // SAFETY: the function is that for this queue, which is not used again.
        unsafe { (self.destroy)(self.raw) };
    }
}

fn nanos(ticks: i64, ticks_per_second: u32) -> u64 {
    let ticks = u128::from(ticks.unsigned_abs());
    u64::try_from(ticks * 1_000_000_000 / u128::from(ticks_per_second)).unwrap_or(u64::MAX)
}

impl Abilities {
    /// Refuses a configuration that the controller says it can't do. The driver would only
    /// give a number.
    fn check(&self, channel: &str, wanted: &Configuration) -> Result<()> {
        let missing = |has: u32, needed: u32| has != 0 && has & needed == 0;
        let why = if missing(self.modes, wanted.mode) {
            "it has no listen-only mode".to_owned()
        } else if wanted.fd == 0 {
            return Ok(());
        } else if self.fd & HAS_FD == 0 {
            "it has no CAN FD".to_owned()
        } else if self.fd_bitrate != 0 && wanted.data_bitrate > self.fd_bitrate {
            format!("its data bitrate is at most {} bit/s", self.fd_bitrate)
        } else if missing(self.fd_rx_classic, RX_CLASSIC)
            || missing(self.fd_rx, RX_FD)
            || missing(self.fd_tx, TX_BOTH)
        {
            "it can't have CAN FD and classic frames together".to_owned()
        } else {
            return Ok(());
        };
        let message = format!("the controller {channel} can't do this: {why}");
        Err(Error::new(ErrorKind::Unsupported, message))
    }

    fn samples(&self, fd: bool) -> u32 {
        // CAN FD controllers sample once.
        if !fd && (self.samples == 0 || self.samples & THREE_SAMPLES != 0) {
            THREE_SAMPLES
        } else {
            ONE_SAMPLE
        }
    }
}

/// Sample point in percent, quanta per bit and jump width: from the options, else the timing.
fn segments(
    options: &mut Options<'_>,
    names: [&'static str; 3],
    timing: Option<(u32, u32, u32)>,
) -> Result<[u32; 3]> {
    let from_timing = timing.map(|(before, after, sjw)| {
        let cycles = 1 + before + after;
        [((1 + before) * 100 + cycles / 2) / cycles, cycles, sjw]
    });
    let mut segments = from_timing.unwrap_or([80, 10, 1]);
    for (name, value) in names.into_iter().zip(&mut segments) {
        *value = options.int(name)?.unwrap_or(*value);
    }
    let [sample_point, cycles, sjw] = segments;
    if !(1..100).contains(&sample_point) || cycles == 0 || sjw == 0 {
        let [sample_point, cycles, sjw] = names;
        let message =
            format!("`{sample_point}` must be a percentage, and `{cycles}` and `{sjw}` at least 1");
        return Err(Error::new(ErrorKind::InvalidInput, message));
    }
    Ok(segments)
}

fn configuration(basics: &Basics, options: &mut Options<'_>) -> Result<Configuration> {
    let (nominal, data) = match &basics.timing {
        Some(Timing::Classic(t)) => (Some((t.tseg1(), t.tseg2(), t.sjw())), None),
        Some(Timing::Fd(t)) => {
            let (n, d) = (t.nominal(), t.data());
            (
                Some((n.tseg1, n.tseg2, n.sjw)),
                Some((d.tseg1, d.tseg2, d.sjw)),
            )
        }
        None => (None, None),
    };
    let names = ["sample_point", "btl_cycles", "sjw"];
    let [sample_point, cycles, sjw] = segments(options, names, nominal)?;
    let names = ["data_sample_point", "data_btl_cycles", "data_sjw"];
    let [data_sample_point, data_cycles, data_sjw] = segments(options, names, data)?;
    let configuration = Configuration {
        bitrate: basics.bitrate,
        sample_point,
        cycles,
        sjw,
        edges: ONE_EDGE,
        media: HIGH_SPEED,
        own_messages: basics.own_messages.into(),
        mode: if basics.listen_only {
            LISTENING
        } else {
            TAKING_PART
        },
        ..Configuration::default()
    };
    if !basics.fd {
        return Ok(configuration);
    }
    Ok(Configuration {
        fd: 1,
        data_bitrate: basics.data_bitrate.unwrap_or(DEFAULT_DATA_BITRATE),
        data_sample_point,
        data_cycles,
        data_sjw,
        rx_classic: RX_CLASSIC,
        rx_fd: RX_FD,
        tx: TX_BOTH,
        ..configuration
    })
}

struct Etas {
    // Closed in this order.
    output: Queue,
    input: Queue,
    controller: Controller,
    _connected: Connected,
    ticks_per_second: u32,
    clock: Clock,
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    let mut options = Options::new(config);
    let mut basics = Basics::new(config, &mut options)?;
    let mut configuration = configuration(&basics, &mut options)?;
    options.finish();
    let channel = config.channel.trim();
    if channel.is_empty() {
        let message = "a channel is needed, such as ETAS://USB/ES582.1:12345/CAN:1";
        return Err(Error::new(ErrorKind::InvalidInput, message));
    }
    let uri = CString::new(channel)
        .map_err(|_| Error::new(ErrorKind::InvalidInput, "the channel contains a zero byte"))?;
    if basics.fd {
        basics.data_bitrate = Some(configuration.data_bitrate);
    }

    let oci = Oci::load(basics.library.as_deref())?;
    let connected = Connected::new(csi(oci.library.path())?)?;
    let mut controller = Controller::new(oci, &uri, &connected)?;
    let abilities = controller.abilities();
    abilities.check(channel, &configuration)?;
    configuration.samples = abilities.samples(basics.fd);
    controller.open(channel, configuration)?;
    let input = controller.receive_queue(basics.own_messages)?;
    let output = controller.transmit_queue()?;
    let (ticks_per_second, clock) = controller.clock()?;

    let capabilities = Capabilities::HARDWARE_TIMESTAMPS
        | Capabilities::LISTEN_ONLY
        | Capabilities::OWN_MESSAGES
        | Capabilities::CONFIGURE;
    let info = basics.info("etas", channel, capabilities);
    let driver = Etas {
        output,
        input,
        controller,
        _connected: connected,
        ticks_per_second,
        clock,
    };
    Ok(Box::new(DriverBus::new(info, basics.listen_only, driver)))
}

impl Driver for Etas {
    fn write(&self, frame: &Outgoing) -> Result<bool> {
        let mut message = RawMessage::new(if frame.fd { TO_SEND_FD } else { TO_SEND });
        message.contents.to_send = ToSend {
            id: frame.id,
            flags: flags(&[
                (frame.extended, EXTENDED),
                (frame.remote, REMOTE),
                (frame.fd, FD),
                (frame.brs, BRS),
                (frame.esi, ESI),
            ]),
            reserved: 0,
            len: frame.len,
            data: frame.data,
        };
        let oci = self.controller.oci;
        // SAFETY: the queue is there, there is the one message, and the number left isn't
        // wanted. 0 is not to wait.
        let code = unsafe {
            (oci.OCI_WriteCANDataEx)(self.output.raw, 0, &(&raw mut message), 1, null_mut())
        };
        if code == QUEUE_FULL {
            return Ok(false);
        }
        self.controller
            .checked(ErrorKind::Operation, "can't send", code)?;
        Ok(true)
    }

    fn read(&self, wait: Duration) -> Result<Reading> {
        let mut message = RawMessage::new(0);
        let mut count = 0;
        let ticks = wait.as_nanos() * u128::from(self.ticks_per_second);
        let ticks = i64::try_from(ticks.div_ceil(1_000_000_000)).unwrap_or(i64::MAX);
        let oci = self.controller.oci;
        // SAFETY: the queue is there, there is room for one message and their number, and how
        // many are left isn't wanted.
        let code = unsafe {
            (oci.OCI_ReadCANDataEx)(
                self.input.raw,
                ticks,
                &(&raw mut message),
                1,
                &raw mut count,
                null_mut(),
            )
        };
        self.controller
            .checked(ErrorKind::Operation, "can't receive", code)?;
        if count == 0 {
            return Ok(Reading::Empty);
        }
        let fd = match message.kind {
            RECEIVED => false,
            RECEIVED_FD => true,
            _ => return Ok(Reading::Skip),
        };
        // SAFETY: both kinds have these fields, and all bytes were set before.
        let received = unsafe { message.contents.received };
        let has = |flag| received.flags & flag != 0;
        let frame = RawFrame {
            id: received.id,
            extended: has(EXTENDED),
            remote: has(REMOTE),
            fd,
            brs: has(BRS),
            esi: has(ESI),
            len: received.len.into(),
            data: &received.data,
        };
        let time = nanos(received.time, self.ticks_per_second);
        let direction = if has(OWN) {
            Direction::Tx
        } else {
            Direction::Rx
        };
        let message = Message::new(frame.build()?, self.clock.timestamp(time));
        Ok(Reading::Message(message.with_direction(direction)))
    }

    fn state(&self) -> Result<BusState> {
        let mut status = [0; 2];
        let Controller { oci, raw, .. } = self.controller;
        // SAFETY: the controller is open, and there is room for the status.
        let code = unsafe { (oci.OCI_GetCANControllerStatus)(raw, &raw mut status) };
        self.controller
            .checked(ErrorKind::Operation, "can't read the status", code)?;
        let has = |bit| status[1] & bit != 0;
        Ok(if has(STATE_BUS_OFF) {
            BusState::BusOff
        } else if has(STATE_PASSIVE) {
            BusState::Passive
        } else if has(STATE_WARNING) {
            BusState::Warning
        } else {
            BusState::Active
        })
    }

    fn flush(&self) -> Result<()> {
        // SAFETY: the queue is there.
        let code = unsafe { (self.controller.oci.OCI_ResetQueue)(self.output.raw) };
        self.controller
            .checked(ErrorKind::Operation, "can't empty the queue", code)
    }
}

/// The CAN controllers of everything that is connected.
pub(crate) fn detect(_: &DetectOptions) -> Result<Vec<Detected>> {
    let connected = Connected::new(csi(Oci::load(None)?.library.path())?)?;
    let uris = connected.controllers().into_iter();
    let detected = uris.map(|uri| {
        // As in ETAS://USB/ES582.1:12345/CAN:1.
        let mut parts = uri.rsplit('/');
        let (controller, device) = (parts.next(), parts.next());
        let label = format!(
            "ETAS {}, {}",
            device.unwrap_or_default(),
            controller.unwrap_or_default()
        );
        Detected::new(BusConfig::new("etas", uri.as_str()), label)
    });
    Ok(detected.collect())
}

/// The libraries.
pub(crate) fn check() -> Result<String> {
    let oci = Oci::load(None)?;
    csi(oci.library.path())?;
    Ok(detect::library(oci.library.path(), ""))
}

#[cfg(test)]
mod tests {
    use std::mem::offset_of;

    use super::*;
    use crate::BitTiming;

    /// As python-can declares them.
    #[test]
    fn layout() {
        assert_eq!(offset_of!(Tree, uri_name), 176);
        assert_eq!(offset_of!(Tree, rest) + size_of::<[u32; 81]>(), 628);
        #[cfg(target_pointer_width = "64")]
        {
            assert_eq!(offset_of!(Tree, sibling), 632);
            assert_eq!(size_of::<Tree>(), 656);
            assert_eq!(size_of::<ReceiveQueue>(), 40);
        }
        assert_eq!(size_of::<Configuration>(), 84);
        assert_eq!(offset_of!(Configuration, data_bitrate), 40);
        assert_eq!(offset_of!(Configuration, rx_classic), 64);
        assert_eq!(offset_of!(Configuration, tx_policy), 80);
        assert_eq!(size_of::<Abilities>(), 64);
        assert_eq!(offset_of!(Abilities, fd), 28);
        assert_eq!(offset_of!(Abilities, modes), 56);
        assert_eq!(size_of::<ReceiveFilter>(), 16);
        assert_eq!(size_of::<Timer>(), 108);
        assert_eq!(offset_of!(Timer, ticks_per_second), 44);
        assert_eq!(size_of::<Incoming>(), 88);
        assert_eq!(offset_of!(Incoming, data), 24);
        assert_eq!(size_of::<ToSend>(), 72);
        assert_eq!(offset_of!(ToSend, data), 8);
        assert_eq!(size_of::<RawMessage>(), 96);
        assert_eq!(offset_of!(RawMessage, contents), 8);
    }

    #[test]
    fn segments_from_options_and_timings() {
        let names = ["sample_point", "btl_cycles", "sjw"];
        let config = BusConfig::new("etas", "x");
        let of = |config: &BusConfig, timing| segments(&mut Options::new(config), names, timing);
        assert_eq!(of(&config, None).unwrap(), [80, 10, 1]);
        let t = BitTiming::from_registers(8_000_000, 0x40, 0x1C).unwrap();
        let timing = Some((t.tseg1(), t.tseg2(), t.sjw()));
        assert_eq!(of(&config, timing).unwrap(), [88, 16, 2]);
        let config = config.with_extra("sample_point", 75);
        assert_eq!(of(&config, timing).unwrap(), [75, 16, 2]);
        let config = config.with_extra("sample_point", 100);
        assert!(of(&config, None).is_err());
    }

    #[test]
    fn what_controllers_can_do() {
        let mut wanted = Configuration {
            mode: TAKING_PART,
            ..Configuration::default()
        };
        let classic = Abilities {
            samples: THREE_SAMPLES,
            ..Abilities::default()
        };
        classic.check("x", &wanted).unwrap();
        assert_eq!(classic.samples(false), THREE_SAMPLES);
        assert_eq!(Abilities::default().samples(true), ONE_SAMPLE);
        (wanted.fd, wanted.data_bitrate) = (1, 5_000_000);
        assert!(classic.check("x", &wanted).is_err());
        let fd = Abilities {
            samples: ONE_SAMPLE,
            fd: HAS_FD,
            ..Abilities::default()
        };
        fd.check("x", &wanted).unwrap();
        assert_eq!(fd.samples(false), ONE_SAMPLE);
        for limited in [
            Abilities {
                fd_bitrate: 4_000_000,
                ..fd
            },
            Abilities { fd_tx: 1, ..fd },
            Abilities { modes: 1, ..fd },
        ] {
            let err = limited.check("x", &wanted).unwrap_err();
            assert_eq!(err.kind(), ErrorKind::Unsupported);
        }
    }
}
