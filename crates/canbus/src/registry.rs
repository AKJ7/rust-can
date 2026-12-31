//! Opening buses by interface name: the compiled-in backends, and those that other
//! crates register.

use std::collections::BTreeMap;
use std::sync::{Arc, PoisonError, RwLock};

use crate::detect::{DetectOptions, Detected};
use crate::{Bus, BusConfig, ConfigLoader, Error, ErrorKind, Result};

type OpenFn = dyn Fn(&BusConfig) -> Result<Box<dyn Bus>> + Send + Sync;

#[cfg(feature = "tokio")]
type OpenAsyncFn = fn(&BusConfig) -> Result<Box<dyn crate::DynAsyncBus>>;

/// A backend compiled into this crate.
#[derive(Clone, Copy)]
struct Builtin {
    name: &'static str,
    open: fn(&BusConfig) -> Result<Box<dyn Bus>>,
    /// For backends that need no thread to be async.
    #[cfg(feature = "tokio")]
    open_async: Option<OpenAsyncFn>,
    detect: Option<DetectFn>,
    check: Option<CheckFn>,
}

/// Lists a backend's channels.
pub(crate) type DetectFn = fn(&DetectOptions) -> Result<Vec<Detected>>;
/// Loads a vendor's library, and says which it is.
pub(crate) type CheckFn = fn() -> Result<String>;

#[allow(dead_code)] // depends on the backends
impl Builtin {
    const fn new(name: &'static str, open: fn(&BusConfig) -> Result<Box<dyn Bus>>) -> Self {
        Self {
            name,
            open,
            #[cfg(feature = "tokio")]
            open_async: None,
            detect: None,
            check: None,
        }
    }

    #[cfg(feature = "tokio")]
    const fn asynchronous(self, open: OpenAsyncFn) -> Self {
        Self {
            open_async: Some(open),
            ..self
        }
    }

    const fn detecting(self, detect: DetectFn) -> Self {
        Self {
            detect: Some(detect),
            ..self
        }
    }

    /// For those that use a vendor's library.
    const fn checking(self, check: CheckFn) -> Self {
        Self {
            check: Some(check),
            ..self
        }
    }
}

/// The backends whose cargo features are on.
const BUILTIN: &[Builtin] = &[
    #[cfg(feature = "virtual")]
    Builtin::new("virtual", crate::virtual_bus::open).detecting(crate::virtual_bus::detect),
    #[cfg(all(feature = "socketcan", target_os = "linux", not(feature = "tokio")))]
    Builtin::new("socketcan", crate::socketcan::open).detecting(crate::socketcan::detect),
    #[cfg(all(feature = "socketcan", target_os = "linux", feature = "tokio"))]
    Builtin::new("socketcan", crate::socketcan::open)
        .detecting(crate::socketcan::detect)
        .asynchronous(crate::socketcan::open_async),
    #[cfg(feature = "socketcand")]
    Builtin::new("socketcand", crate::socketcand::open).detecting(crate::socketcand::detect),
    #[cfg(all(feature = "kvaser", any(unix, windows)))]
    Builtin::new("kvaser", crate::kvaser::open)
        .detecting(crate::kvaser::detect)
        .checking(crate::kvaser::check),
    #[cfg(all(feature = "pcan", any(unix, windows)))]
    Builtin::new("pcan", crate::pcan::open)
        .detecting(crate::pcan::detect)
        .checking(crate::pcan::check),
    #[cfg(all(feature = "kvaser_mac", any(unix, windows)))]
    Builtin::new("kvaser_mac", crate::kvaser_mac::open)
        .detecting(crate::kvaser_mac::detect)
        .checking(crate::kvaser_mac::check),
    #[cfg(all(feature = "vector", any(unix, windows)))]
    Builtin::new("vector", crate::vector::open)
        .detecting(crate::vector::detect)
        .checking(crate::vector::check),
    #[cfg(all(feature = "tosun", any(unix, windows)))]
    Builtin::new("tosun", crate::tosun::open)
        .detecting(crate::tosun::detect)
        .checking(crate::tosun::check),
    #[cfg(all(feature = "zlg", any(unix, windows)))]
    Builtin::new("zlg", crate::zlg::open).checking(crate::zlg::check),
    #[cfg(all(feature = "toomoss", any(unix, windows)))]
    Builtin::new("toomoss", crate::toomoss::open)
        .detecting(crate::toomoss::detect)
        .checking(crate::toomoss::check),
    #[cfg(all(feature = "iscan", any(unix, windows)))]
    Builtin::new("iscan", crate::iscan::open).checking(crate::iscan::check),
    #[cfg(all(feature = "neousys", any(unix, windows)))]
    Builtin::new("neousys", crate::neousys::open)
        .detecting(crate::neousys::detect)
        .checking(crate::neousys::check),
    #[cfg(all(feature = "usb2can", any(unix, windows)))]
    Builtin::new("usb2can", crate::usb2can::open)
        .detecting(crate::usb2can::detect)
        .checking(crate::usb2can::check),
    #[cfg(all(feature = "nican", any(unix, windows)))]
    Builtin::new("nican", crate::nican::open).checking(crate::nican::check),
    #[cfg(all(feature = "nixnet", any(unix, windows)))]
    Builtin::new("nixnet", crate::nixnet::open)
        .detecting(crate::nixnet::detect)
        .checking(crate::nixnet::check),
    #[cfg(all(feature = "systec", any(unix, windows)))]
    Builtin::new("systec", crate::systec::open)
        .detecting(crate::systec::detect)
        .checking(crate::systec::check),
    #[cfg(all(feature = "neovi", any(unix, windows)))]
    Builtin::new("neovi", crate::neovi::open)
        .detecting(crate::neovi::detect)
        .checking(crate::neovi::check),
    #[cfg(all(feature = "ixxat", any(unix, windows)))]
    Builtin::new("ixxat", crate::ixxat::open)
        .detecting(crate::ixxat::detect)
        .checking(crate::ixxat::check),
    #[cfg(all(feature = "etas", any(unix, windows)))]
    Builtin::new("etas", crate::etas::open)
        .detecting(crate::etas::detect)
        .checking(crate::etas::check),
    #[cfg(all(feature = "j2534", any(unix, windows)))]
    Builtin::new("j2534", crate::passthru::j2534::open).detecting(crate::passthru::j2534::detect),
    #[cfg(all(feature = "rp1210", any(unix, windows)))]
    Builtin::new("rp1210", crate::passthru::rp1210::open)
        .detecting(crate::passthru::rp1210::detect),
    #[cfg(all(feature = "kvaser_lin", any(unix, windows)))]
    Builtin::new("kvaser_lin", crate::lin::open_as_can).checking(crate::lin::kvaser::check),
    #[cfg(all(feature = "plin", any(unix, windows)))]
    Builtin::new("plin", crate::lin::open_as_can)
        .detecting(crate::lin::plin::detect)
        .checking(crate::lin::plin::check),
    #[cfg(all(feature = "tosun_lin", any(unix, windows)))]
    Builtin::new("tosun_lin", crate::lin::open_as_can)
        .detecting(crate::lin::tosun::detect)
        .checking(crate::lin::tosun::check),
    #[cfg(all(feature = "vector_lin", any(unix, windows)))]
    Builtin::new("vector_lin", crate::lin::open_as_can)
        .detecting(crate::vector::lin::detect)
        .checking(crate::vector::lin::check),
    #[cfg(all(feature = "elm327", any(unix, windows)))]
    Builtin::new("elm327", crate::legacy::elm327::open).detecting(crate::legacy::elm327::detect),
    #[cfg(all(feature = "elm327_kline", any(unix, windows)))]
    Builtin::new("elm327_kline", crate::legacy::kline::open_elm327),
    #[cfg(all(feature = "elm327_vpw", any(unix, windows)))]
    Builtin::new("elm327_vpw", crate::legacy::j1850::open),
    #[cfg(all(feature = "j1708", any(unix, windows)))]
    Builtin::new("j1708", crate::legacy::j1708::open),
    #[cfg(all(feature = "kline_raw", any(unix, windows)))]
    Builtin::new("kline_raw", crate::legacy::kline::open_raw),
    #[cfg(all(feature = "gvret", any(unix, windows)))]
    Builtin::new("gvret", crate::serial::gvret::open),
    #[cfg(all(feature = "robotell", any(unix, windows)))]
    Builtin::new("robotell", crate::serial::robotell::open),
    #[cfg(all(feature = "seeedstudio", any(unix, windows)))]
    Builtin::new("seeedstudio", crate::serial::seeed::open_seeedstudio),
    #[cfg(all(feature = "serial", any(unix, windows)))]
    Builtin::new("serial", crate::serial::framed::open).detecting(crate::serial::framed::detect),
    #[cfg(all(feature = "slcan", any(unix, windows)))]
    Builtin::new("slcan", crate::serial::slcan::open).detecting(crate::serial::slcan::detect),
    #[cfg(all(feature = "usbcan_analyzer", any(unix, windows)))]
    Builtin::new(
        "usbcan_analyzer",
        crate::serial::seeed::open_usbcan_analyzer,
    ),
    #[cfg(all(
        feature = "canalystii",
        any(target_os = "linux", target_os = "macos", windows)
    ))]
    Builtin::new("canalystii", crate::usb::canalyst::open).detecting(crate::usb::canalyst::detect),
    #[cfg(all(
        feature = "cantact",
        any(target_os = "linux", target_os = "macos", windows)
    ))]
    Builtin::new("cantact", crate::usb::gs::open_cantact).detecting(crate::usb::gs::detect_cantact),
    #[cfg(all(
        feature = "gs_usb",
        any(target_os = "linux", target_os = "macos", windows)
    ))]
    Builtin::new("gs_usb", crate::usb::gs::open).detecting(crate::usb::gs::detect_gs_usb),
    #[cfg(all(
        feature = "panda",
        any(target_os = "linux", target_os = "macos", windows)
    ))]
    Builtin::new("panda", crate::usb::panda::open).detecting(crate::usb::panda::detect),
    #[cfg(feature = "canexplorer_remote")]
    Builtin::new("canexplorer_remote", crate::remote::open).detecting(crate::remote::detect),
    #[cfg(feature = "panda_udp")]
    Builtin::new("panda_udp", crate::panda_udp::open).detecting(crate::panda_udp::detect),
    #[cfg(feature = "udp_multicast")]
    Builtin::new("udp_multicast", crate::udp_multicast::open)
        .detecting(crate::udp_multicast::detect),
];

/// Every backend this crate has, whether or not its cargo feature is on. Each feature
/// has its backend's name.
pub(crate) const FEATURES: &[&str] = &[
    "canalystii",
    "canexplorer_remote",
    "cantact",
    "elm327",
    "elm327_kline",
    "elm327_vpw",
    "etas",
    "gs_usb",
    "gvret",
    "iscan",
    "ixxat",
    "j1708",
    "j2534",
    "kline_raw",
    "kvaser",
    "kvaser_lin",
    "kvaser_mac",
    "neousys",
    "neovi",
    "nican",
    "nixnet",
    "panda",
    "panda_udp",
    "pcan",
    "plin",
    "robotell",
    "rp1210",
    "seeedstudio",
    "serial",
    "slcan",
    "socketcan",
    "socketcand",
    "systec",
    "toomoss",
    "tosun",
    "tosun_lin",
    "udp_multicast",
    "usb2can",
    "usbcan_analyzer",
    "vector",
    "vector_lin",
    "virtual",
    "zlg",
];

static REGISTERED: RwLock<BTreeMap<String, Arc<OpenFn>>> = RwLock::new(BTreeMap::new());

/// Adds a backend from another crate, so [`open`] and configuration files can use it
/// by name.
///
/// # Errors
///
/// [`ErrorKind::InvalidInput`] if the name is empty or already taken.
pub fn register(
    name: impl Into<String>,
    factory: impl Fn(&BusConfig) -> Result<Box<dyn Bus>> + Send + Sync + 'static,
) -> Result<()> {
    let name = name.into();
    let mut registered = REGISTERED.write().unwrap_or_else(PoisonError::into_inner);
    if name.is_empty() || BUILTIN.iter().any(|b| b.name == name) || registered.contains_key(&name) {
        return Err(Error::new(
            ErrorKind::InvalidInput,
            format!("can't register a backend as `{name}`: the name is empty or taken"),
        ));
    }
    registered.insert(name, Arc::new(factory));
    Ok(())
}

/// The names [`open`] accepts now, sorted.
pub fn interfaces() -> Vec<String> {
    let registered = REGISTERED.read().unwrap_or_else(PoisonError::into_inner);
    let mut names: Vec<String> = BUILTIN
        .iter()
        .map(|b| b.name.to_owned())
        .chain(registered.keys().cloned())
        .collect();
    names.sort_unstable();
    names
}

/// Opens a bus.
///
/// ```
/// use canbus::{BusConfig, DataFrame, id};
/// # #[cfg(feature = "virtual")] {
/// let a = canbus::open(BusConfig::virtual_("open-example"))?;
/// let b = canbus::open(BusConfig::virtual_("open-example"))?;
/// let frame = DataFrame::new(id::standard(0x123)?, &[1, 2])?.into();
/// a.send(&frame, None)?;
/// assert_eq!(b.recv(None)?.unwrap().frame, frame);
/// # }
/// # Ok::<(), canbus::Error>(())
/// ```
///
/// # Errors
///
/// - [`ErrorKind::Unavailable`] if there is no such backend, or it can't be used
///   here. The message says which.
/// - [`ErrorKind::InvalidInput`] if an option doesn't suit the backend.
/// - [`ErrorKind::Initialization`] if the backend can't open the channel.
#[allow(clippy::needless_pass_by_value)] // usually a literal; BusConfig::open borrows
pub fn open(config: BusConfig) -> Result<Box<dyn Bus>> {
    open_config(&config)
}

/// Opens the bus that the environment and configuration files describe. See
/// [`ConfigLoader`] for where they are looked for.
///
/// # Errors
///
/// Those of [`ConfigLoader::load`] and [`open`].
pub fn open_default() -> Result<Box<dyn Bus>> {
    ConfigLoader::new().load()?.open()
}

/// Opens the bus described by a named section of the configuration files.
///
/// # Errors
///
/// Those of [`ConfigLoader::load`] and [`open`].
pub fn open_context(context: impl Into<String>) -> Result<Box<dyn Bus>> {
    ConfigLoader::new().context(context).load()?.open()
}

pub(crate) fn open_config(config: &BusConfig) -> Result<Box<dyn Bus>> {
    let name = config.interface.as_str();
    if let Some(builtin) = BUILTIN.iter().find(|b| b.name == name) {
        return (builtin.open)(config);
    }
    // Cloned so that the lock is free while the backend opens, which can be slow.
    let registered = REGISTERED
        .read()
        .unwrap_or_else(PoisonError::into_inner)
        .get(name)
        .cloned();
    if let Some(factory) = registered {
        return factory(config);
    }
    Err(Error::new(ErrorKind::Unavailable, missing(name)))
}

/// Why there is no backend of this name.
fn missing(name: &str) -> String {
    if name == "socketcan" && !cfg!(target_os = "linux") {
        "socketcan: only Linux has it; socketcand reaches a Linux computer's interfaces".to_owned()
    } else if FEATURES.contains(&name) {
        format!("{name}: built without the `{name}` feature")
    } else {
        format!(
            "unknown interface `{name}` (available: {})",
            interfaces().join(", ")
        )
    }
}

/// What [`detect`](crate::detect) needs to know about a backend.
pub(crate) enum Kind {
    Builtin {
        detect: Option<DetectFn>,
        /// Only for those that use a vendor's library.
        check: Option<CheckFn>,
    },
    /// It is from another crate.
    Registered,
    /// There is none, for this reason.
    Missing(String),
}

pub(crate) fn kind(name: &str) -> Kind {
    if let Some(builtin) = BUILTIN.iter().find(|b| b.name == name) {
        return Kind::Builtin {
            detect: builtin.detect,
            check: builtin.check,
        };
    }
    let registered = REGISTERED.read().unwrap_or_else(PoisonError::into_inner);
    if registered.contains_key(name) {
        return Kind::Registered;
    }
    drop(registered);
    Kind::Missing(missing(name))
}

/// Opens a backend that is async by itself; `None` if this one isn't.
#[cfg(feature = "tokio")]
pub(crate) fn open_native_async(config: &BusConfig) -> Option<Result<Box<dyn crate::DynAsyncBus>>> {
    let builtin = BUILTIN.iter().find(|b| b.name == config.interface)?;
    Some(builtin.open_async?(config))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn says_why_a_backend_is_missing() {
        let message = |name: &str| {
            let err = open(BusConfig::new(name, "")).err().unwrap();
            assert_eq!(err.kind(), ErrorKind::Unavailable);
            err.message().to_owned()
        };
        assert!(message("nonsense").contains("unknown interface `nonsense`"));
        #[cfg(not(feature = "virtual"))]
        assert_eq!(
            message("virtual"),
            "virtual: built without the `virtual` feature"
        );
    }

    #[test]
    fn registered_backends_open_by_name() {
        let refuse = |c: &BusConfig| Err(Error::new(ErrorKind::Initialization, c.channel.clone()));
        register("registry-test", refuse).unwrap();
        assert!(interfaces().contains(&"registry-test".to_owned()));
        let err = open(BusConfig::new("registry-test", "ch")).err().unwrap();
        assert_eq!(err.message(), "ch");
        assert!(register("registry-test", refuse).is_err());
        #[cfg(feature = "virtual")]
        assert!(register("virtual", refuse).is_err());
    }
}
