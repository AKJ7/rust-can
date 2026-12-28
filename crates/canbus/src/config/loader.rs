//! Loading a [`BusConfig`] from arguments, the environment and files, with
//! python-can's locations, keys and precedence.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use super::ini::Ini;
use super::value::wrong_type;
use super::{BusConfig, FdConfig, Timing, Value, parse_bitrate};
use crate::bit_timing::{BitTiming, BitTimingFd, Samples, Segments};
use crate::{Error, ErrorKind, Result};

type Values = BTreeMap<String, Value>;

/// Loads a [`BusConfig`] the way python-can does.
///
/// Each value comes from the first of these that has it:
///
/// 1. [`ConfigLoader::set`],
/// 2. the environment variables `CAN_INTERFACE`, `CAN_CHANNEL`, `CAN_BITRATE` and
///    `CAN_CONFIG` (a JSON object of any options) with `_<context>` appended, if there
///    is a [context](ConfigLoader::context),
/// 3. the same variables without a suffix,
/// 4. the context's section of the configuration files,
/// 5. their `[default]` section.
///
/// The files are `~/can.conf`, `/etc/can.conf`, `~/.can` and `~/.canrc`, or on Windows
/// `~/can.conf`, `can.ini` in the current directory and `%APPDATA%\can.ini`. Where
/// several have a value, the last one wins.
///
/// Options that are not fields of [`BusConfig`] go into [`BusConfig::extra`].
///
/// ```no_run
/// use canbus::ConfigLoader;
///
/// let bus = ConfigLoader::new().context("vehicle").set("bitrate", 250_000).load()?.open()?;
/// # Ok::<(), canbus::Error>(())
/// ```
#[derive(Debug, Clone, Default)]
pub struct ConfigLoader {
    explicit: Values,
    context: Option<String>,
    files: Vec<PathBuf>,
    env: Option<BTreeMap<String, String>>,
}

impl ConfigLoader {
    /// A loader for the default section of the default files.
    pub fn new() -> Self {
        Self::default()
    }

    /// Sets an option by its python-can name, over any other source.
    #[must_use]
    pub fn set(mut self, key: impl Into<String>, value: impl Into<Value>) -> Self {
        self.explicit.insert(key.into(), value.into());
        self
    }

    /// Reads a named section of the files, and environment variables with this
    /// suffix, before the defaults.
    #[must_use]
    pub fn context(mut self, context: impl Into<String>) -> Self {
        self.context = Some(context.into());
        self
    }

    /// Reads this file instead of the default ones. Can be repeated; later files
    /// win. Unlike the default files, it has to exist.
    #[must_use]
    pub fn file(mut self, path: impl Into<PathBuf>) -> Self {
        self.files.push(path.into());
        self
    }

    /// Uses these environment variables instead of the process's. The default files
    /// are then looked for in this environment's home directory.
    #[must_use]
    pub fn env<K: Into<String>, V: Into<String>>(
        mut self,
        vars: impl IntoIterator<Item = (K, V)>,
    ) -> Self {
        self.env = Some(
            vars.into_iter()
                .map(|(k, v)| (k.into(), v.into()))
                .collect(),
        );
        self
    }

    /// Loads the configuration.
    ///
    /// # Errors
    ///
    /// - [`ErrorKind::Initialization`] if a file or `CAN_CONFIG` can't be read or
    ///   parsed, no source names an interface, or no source knows the context.
    ///   (python-can silently uses the defaults for an unknown context.)
    /// - [`ErrorKind::InvalidInput`] if a value has the wrong type.
    pub fn load(self) -> Result<BusConfig> {
        let ini = self.read_files()?;
        let mut layers = vec![self.explicit.clone()];
        if let Some(context) = &self.context {
            let env = self.env_layer(&format!("_{context}"))?;
            let section = ini.section(context)?;
            if env.is_empty() && section.is_none() {
                return Err(Error::new(
                    ErrorKind::Initialization,
                    format!("no configuration for the context `{context}`"),
                ));
            }
            layers.push(env);
            layers.push(self.env_layer("")?);
            layers.push(text_values(section));
        } else {
            layers.push(self.env_layer("")?);
        }
        layers.push(text_values(ini.section("default")?));

        let mut merged = Values::new();
        for mut layer in layers {
            // python-can's old name for `interface`.
            if let Some(old) = layer.remove("bustype") {
                layer.entry("interface".into()).or_insert(old);
            }
            for (key, value) in layer {
                merged.entry(key).or_insert(value);
            }
        }
        into_config(merged)
    }

    fn var(&self, name: &str) -> Option<String> {
        match &self.env {
            Some(vars) => vars.get(name).cloned(),
            None => std::env::var(name).ok(),
        }
        .filter(|v| !v.is_empty())
    }

    fn env_layer(&self, suffix: &str) -> Result<Values> {
        let mut values = match self.var(&format!("CAN_CONFIG{suffix}")) {
            Some(json) => json_values(&json, &format!("CAN_CONFIG{suffix}"))?,
            None => Values::new(),
        };
        for (key, name) in [
            ("interface", "CAN_INTERFACE"),
            ("channel", "CAN_CHANNEL"),
            ("bitrate", "CAN_BITRATE"),
        ] {
            if let Some(value) = self.var(&format!("{name}{suffix}")) {
                values.insert(key.into(), Value::String(value));
            }
        }
        Ok(values)
    }

    fn read_files(&self) -> Result<Ini> {
        let mut ini = Ini::default();
        if self.files.is_empty() {
            for path in self.default_files() {
                // Like python-can, skip files that aren't there or can't be read.
                match std::fs::read_to_string(&path) {
                    Ok(text) => ini.merge(&text, &path.display().to_string())?,
                    Err(e) => log::debug!("{}: {e}", path.display()),
                }
            }
        }
        for path in &self.files {
            let text = std::fs::read_to_string(path).map_err(|e| {
                Error::new(
                    ErrorKind::Initialization,
                    format!("{}: {e}", path.display()),
                )
                .with_source(e)
            })?;
            ini.merge(&text, &path.display().to_string())?;
        }
        Ok(ini)
    }

    fn default_files(&self) -> Vec<PathBuf> {
        let dir = |var| self.var(var).map(PathBuf::from);
        let home = dir(if cfg!(windows) { "USERPROFILE" } else { "HOME" });
        let in_home = |name: &str| home.as_deref().map(|h: &Path| h.join(name));
        let files = if cfg!(windows) {
            vec![
                in_home("can.conf"),
                Some("can.ini".into()),
                dir("APPDATA").map(|d| d.join("can.ini")),
            ]
        } else {
            vec![
                in_home("can.conf"),
                Some("/etc/can.conf".into()),
                in_home(".can"),
                in_home(".canrc"),
            ]
        };
        files.into_iter().flatten().collect()
    }
}

fn text_values(section: Option<BTreeMap<String, String>>) -> Values {
    section
        .unwrap_or_default()
        .into_iter()
        .map(|(k, v)| (k, Value::String(v)))
        .collect()
}

fn json_values(json: &str, name: &str) -> Result<Values> {
    let invalid = |what: String| Error::new(ErrorKind::Initialization, format!("{name}: {what}"));
    let object: serde_json::Map<String, serde_json::Value> =
        serde_json::from_str(json).map_err(|e| invalid(e.to_string()).with_source(e))?;
    let mut values = Values::new();
    for (key, value) in object {
        let value = match value {
            serde_json::Value::Null => continue,
            serde_json::Value::Bool(b) => Value::Bool(b),
            serde_json::Value::Number(n) => match (n.as_i64(), n.as_f64()) {
                (Some(i), _) => Value::Int(i),
                (None, Some(f)) => Value::Float(f),
                (None, None) => return Err(invalid(format!("`{key}` is out of range"))),
            },
            serde_json::Value::String(s) => Value::String(s),
            serde_json::Value::Array(_) | serde_json::Value::Object(_) => {
                return Err(invalid(format!(
                    "`{key}` is a list or object, which is not supported"
                )));
            }
        };
        values.insert(key, value);
    }
    Ok(values)
}

fn take_bool(values: &mut Values, key: &str) -> Result<Option<bool>> {
    values
        .remove(key)
        .map(|v| {
            v.as_bool()
                .ok_or_else(|| wrong_type(key, &v, "true or false"))
        })
        .transpose()
}

fn take_bitrate(values: &mut Values, key: &str) -> Result<Option<u32>> {
    values
        .remove(key)
        .map(|v| parse_bitrate(&v.to_string()).ok_or_else(|| wrong_type(key, &v, "a bitrate")))
        .transpose()
}

/// Takes all the keys as integers, if all of them are there.
fn take_ints<const N: usize>(values: &mut Values, keys: [&str; N]) -> Result<Option<[u32; N]>> {
    if !keys.iter().all(|k| values.contains_key(*k)) {
        return Ok(None);
    }
    let mut ints = [0; N];
    for (int, key) in ints.iter_mut().zip(keys) {
        if let Some(v) = values.remove(key) {
            *int = v
                .as_int()
                .and_then(|i| u32::try_from(i).ok())
                .ok_or_else(|| wrong_type(key, &v, "a positive integer"))?;
        }
    }
    Ok(Some(ints))
}

fn segments(brp: u32, tseg1: u32, tseg2: u32, sjw: u32) -> Segments {
    Segments {
        brp,
        tseg1,
        tseg2,
        sjw,
    }
}

/// Bit timing, when every key of one of python-can's timing classes is there.
fn take_timing(values: &mut Values) -> Result<Option<Timing>> {
    let fd = take_ints(
        values,
        [
            "f_clock",
            "nom_brp",
            "nom_tseg1",
            "nom_tseg2",
            "nom_sjw",
            "data_brp",
            "data_tseg1",
            "data_tseg2",
            "data_sjw",
        ],
    )?;
    if let Some([clock, nb, n1, n2, nj, db, d1, d2, dj]) = fd {
        let timing = BitTimingFd::new(clock, segments(nb, n1, n2, nj), segments(db, d1, d2, dj))?;
        return Ok(Some(Timing::Fd(timing)));
    }
    let classic = take_ints(
        values,
        ["f_clock", "brp", "tseg1", "tseg2", "sjw", "nof_samples"],
    )?;
    if let Some([clock, brp, tseg1, tseg2, sjw, samples]) = classic {
        let samples = match samples {
            1 => Samples::One,
            3 => Samples::Three,
            n => return Err(wrong_type("nof_samples", &n.into(), "1 or 3")),
        };
        let timing = BitTiming::new(clock, segments(brp, tseg1, tseg2, sjw))?.with_samples(samples);
        return Ok(Some(Timing::Classic(timing)));
    }
    Ok(None)
}

fn into_config(mut values: Values) -> Result<BusConfig> {
    let interface = values
        .remove("interface")
        .map(|v| v.to_string())
        .filter(|name| !name.is_empty())
        .ok_or_else(|| {
            Error::new(
                ErrorKind::Initialization,
                "no interface is configured: set CAN_INTERFACE, or `interface` in the \
                 [default] section of a configuration file",
            )
        })?;
    let timing = take_timing(&mut values)?;
    let data_bitrate = take_bitrate(&mut values, "data_bitrate")?;
    let fd = match take_bool(&mut values, "fd")? {
        Some(fd) => fd,
        None => matches!(timing, Some(Timing::Fd(_))),
    };
    if data_bitrate.is_some() && !fd {
        log::warn!("`data_bitrate` ignored, since `fd` is not set");
    }
    if !fd && matches!(timing, Some(Timing::Fd(_))) {
        return Err(Error::new(
            ErrorKind::InvalidInput,
            "a CAN FD bit timing was given, but `fd` is off",
        ));
    }
    Ok(BusConfig {
        interface,
        // Not converted to a number and back: `007` stays `007`.
        channel: values
            .remove("channel")
            .map(|v| v.to_string())
            .unwrap_or_default(),
        bitrate: take_bitrate(&mut values, "bitrate")?,
        fd: fd.then_some(FdConfig { data_bitrate }),
        timing,
        receive_own_messages: take_bool(&mut values, "receive_own_messages")?.unwrap_or(false),
        extra: values
            .into_iter()
            .map(|(key, value)| match value {
                Value::String(text) => (key, Value::from_text(&text)),
                other => (key, other),
            })
            .collect(),
    })
}
