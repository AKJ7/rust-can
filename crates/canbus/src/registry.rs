//! Opening buses by interface name: the compiled-in backends, and those that other
//! crates register.

use std::collections::BTreeMap;
use std::sync::{Arc, PoisonError, RwLock};

use crate::{Bus, BusConfig, ConfigLoader, Error, ErrorKind, Result};

type OpenFn = dyn Fn(&BusConfig) -> Result<Box<dyn Bus>> + Send + Sync;

#[cfg(feature = "tokio")]
type OpenAsyncFn = fn(&BusConfig) -> Result<Box<dyn crate::DynAsyncBus>>;

/// A backend compiled into this crate.
struct Builtin {
    name: &'static str,
    open: fn(&BusConfig) -> Result<Box<dyn Bus>>,
    /// For backends that need no thread to be async.
    #[cfg(feature = "tokio")]
    open_async: Option<OpenAsyncFn>,
}

/// The backends whose cargo features are on.
const BUILTIN: &[Builtin] = &[
    #[cfg(feature = "virtual")]
    Builtin {
        name: "virtual",
        open: crate::virtual_bus::open,
        #[cfg(feature = "tokio")]
        open_async: None,
    },
    #[cfg(all(feature = "socketcan", target_os = "linux"))]
    Builtin {
        name: "socketcan",
        open: crate::socketcan::open,
        #[cfg(feature = "tokio")]
        open_async: Some(crate::socketcan::open_async),
    },
    #[cfg(feature = "socketcand")]
    Builtin {
        name: "socketcand",
        open: crate::socketcand::open,
        #[cfg(feature = "tokio")]
        open_async: None,
    },
    #[cfg(all(feature = "kvaser", any(unix, windows)))]
    Builtin {
        name: "kvaser",
        open: crate::kvaser::open,
        #[cfg(feature = "tokio")]
        open_async: None,
    },
    #[cfg(all(feature = "pcan", any(unix, windows)))]
    Builtin {
        name: "pcan",
        open: crate::pcan::open,
        #[cfg(feature = "tokio")]
        open_async: None,
    },
    #[cfg(all(feature = "vector", any(unix, windows)))]
    Builtin {
        name: "vector",
        open: crate::vector::open,
        #[cfg(feature = "tokio")]
        open_async: None,
    },
    #[cfg(all(feature = "gvret", any(unix, windows)))]
    Builtin {
        name: "gvret",
        open: crate::serial::gvret::open,
        #[cfg(feature = "tokio")]
        open_async: None,
    },
    #[cfg(all(feature = "robotell", any(unix, windows)))]
    Builtin {
        name: "robotell",
        open: crate::serial::robotell::open,
        #[cfg(feature = "tokio")]
        open_async: None,
    },
    #[cfg(all(feature = "seeedstudio", any(unix, windows)))]
    Builtin {
        name: "seeedstudio",
        open: crate::serial::seeed::open_seeedstudio,
        #[cfg(feature = "tokio")]
        open_async: None,
    },
    #[cfg(all(feature = "serial", any(unix, windows)))]
    Builtin {
        name: "serial",
        open: crate::serial::framed::open,
        #[cfg(feature = "tokio")]
        open_async: None,
    },
    #[cfg(all(feature = "slcan", any(unix, windows)))]
    Builtin {
        name: "slcan",
        open: crate::serial::slcan::open,
        #[cfg(feature = "tokio")]
        open_async: None,
    },
    #[cfg(all(feature = "usbcan_analyzer", any(unix, windows)))]
    Builtin {
        name: "usbcan_analyzer",
        open: crate::serial::seeed::open_usbcan_analyzer,
        #[cfg(feature = "tokio")]
        open_async: None,
    },
];

/// Every backend this crate has, whether or not its cargo feature is on. Each feature
/// has its backend's name.
const FEATURES: &[&str] = &[
    "gvret",
    "kvaser",
    "pcan",
    "robotell",
    "seeedstudio",
    "serial",
    "slcan",
    "socketcan",
    "socketcand",
    "usbcan_analyzer",
    "vector",
    "virtual",
];

/// Interfaces of python-can and `CANExplorer` that have no backend here yet, so that
/// opening one says so instead of calling the name unknown.
const PLANNED: &[&str] = &[
    "canalystii",
    "canexplorer_remote",
    "cantact",
    "elm327",
    "elm327_kline",
    "elm327_vpw",
    "etas",
    "gs_usb",
    "iscan",
    "ixxat",
    "j1708",
    "j2534",
    "kline_raw",
    "kvaser_lin",
    "neousys",
    "neovi",
    "nican",
    "nixnet",
    "panda",
    "panda_udp",
    "plin",
    "rp1210",
    "systec",
    "toomoss",
    "tosun",
    "tosun_lin",
    "udp_multicast",
    "usb2can",
    "vector_lin",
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
    let message = if name == "socketcan" && !cfg!(target_os = "linux") {
        "socketcan: only Linux has it; socketcand reaches a Linux computer's interfaces".to_owned()
    } else if FEATURES.contains(&name) {
        format!("{name}: built without the `{name}` feature")
    } else if PLANNED.contains(&name) {
        format!("{name}: this version of canbus has no backend for it yet")
    } else {
        format!(
            "unknown interface `{name}` (available: {})",
            interfaces().join(", ")
        )
    };
    Err(Error::new(ErrorKind::Unavailable, message))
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
        assert!(message("ixxat").contains("no backend for it yet"));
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
