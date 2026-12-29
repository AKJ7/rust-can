//! The INI files that describe the installed RP1210 drivers: `RP121032.INI`, and one for each.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::{env, fs};

/// A driver, as its file describes it.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Vendor {
    /// The driver's name, which is also that of its files, such as `NULN2R32`.
    pub(super) api: String,
    pub(super) name: String,
    pub(super) devices: Vec<Device>,
    pub(super) can: bool,
    /// How long a tick of its timestamps is.
    pub(super) nanos_per_tick: u64,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) struct Device {
    pub(super) id: i16,
    pub(super) description: String,
}

/// Sections and their values. Names are in lower case.
type Ini = BTreeMap<String, BTreeMap<String, String>>;

/// Where Windows is, and with it the files.
pub(super) fn windows_directory() -> PathBuf {
    env::var_os("WINDIR").map_or_else(|| r"C:\Windows".into(), PathBuf::from)
}

fn read(directory: &Path, name: &str) -> Option<Ini> {
    let bytes = fs::read(directory.join(format!("{name}.INI"))).ok()?;
    // Vendors' names may have characters of Latin-1.
    let text: String = bytes.iter().map(|&b| char::from(b)).collect();
    Some(parse(&text))
}

/// What isn't understood is left out, as Windows does. The first of two values counts.
fn parse(text: &str) -> Ini {
    let mut ini = Ini::new();
    let mut section = String::new();
    for line in text.lines().map(str::trim) {
        if line.starts_with([';', '#']) {
            continue;
        }
        if let Some(name) = line.strip_prefix('[').and_then(|l| l.split(']').next()) {
            section = name.trim().to_ascii_lowercase();
        } else if let Some((key, value)) = line.split_once('=') {
            ini.entry(section.clone())
                .or_default()
                .entry(key.trim().to_ascii_lowercase())
                .or_insert_with(|| value.trim().trim_matches('"').to_owned());
        }
    }
    ini
}

fn list(text: &str) -> impl Iterator<Item = &str> {
    text.split(',').map(str::trim).filter(|t| !t.is_empty())
}

/// The names of the installed drivers.
pub(super) fn installed(directory: &Path) -> Vec<String> {
    let ini = read(directory, "RP121032").unwrap_or_default();
    let names = ini
        .get("rp1210support")
        .and_then(|section| section.get("apiimplementations"));
    names.map_or_else(Vec::new, |names| list(names).map(str::to_owned).collect())
}

/// What a driver's file says; `None` if there is none.
pub(super) fn vendor(directory: &Path, api: &str) -> Option<Vendor> {
    let ini = read(directory, api)?;
    let info = ini.get("vendorinformation")?;
    let of = |section: &str, key: &str| ini.get(section)?.get(key).map(String::as_str);
    let numbers = |key: &str| {
        let numbers = info.get(key).map(String::as_str).unwrap_or_default();
        list(numbers).filter_map(|n| n.parse::<i16>().ok())
    };
    let devices = numbers("devices").map(|number| {
        let section = format!("deviceinformation{number}");
        let id = of(&section, "deviceid").and_then(|id| id.parse().ok());
        let description = of(&section, "devicedescription").or_else(|| of(&section, "devicename"));
        Device {
            id: id.unwrap_or(number),
            description: description.unwrap_or_default().to_owned(),
        }
    });
    let can = numbers("protocols").any(|number| {
        let name = of(&format!("protocolinformation{number}"), "protocolstring");
        name.is_some_and(|name| name.eq_ignore_ascii_case("CAN"))
    });
    // In microseconds.
    let weight = info.get("timestampweight").and_then(|w| w.parse().ok());
    let weight: f64 = weight.filter(|w| (0.001..=1e6).contains(w)).unwrap_or(1.0);
    Some(Vendor {
        api: api.to_owned(),
        name: info.get("name").map_or(api, String::as_str).to_owned(),
        devices: devices.collect(),
        can,
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)] // checked
        nanos_per_tick: (weight * 1000.0).round() as u64,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn files() {
        let directory = env::temp_dir().join(format!("canbus-rp1210-{}", std::process::id()));
        fs::create_dir_all(&directory).unwrap();
        let write = |name: &str, text: &[u8]| fs::write(directory.join(name), text).unwrap();
        write(
            "RP121032.INI",
            b"; installed\r\n[RP1210Support]\r\nAPIImplementations = ACME32, , NONE32\r\n",
        );
        write(
            "ACME32.INI",
            b"[VendorInformation]\nName=Acm\xE9 100%\nName=Again\nTimeStampWeight=1000\n\
              Devices=1,x,7\nProtocols=2,3\nnonsense\n\
              [DeviceInformation1]\nDeviceID=12\nDeviceDescription=\"USB\"\n\
              [ProtocolInformation2]\nProtocolString=J1939\n\
              [ProtocolInformation3]\nProtocolString=can\n",
        );
        let apis = installed(&directory);
        let acme = vendor(&directory, &apis[0]);
        let none = vendor(&directory, &apis[1]);
        fs::remove_dir_all(&directory).unwrap();
        assert_eq!(apis, ["ACME32", "NONE32"]);
        let device = |id, description: &str| Device {
            id,
            description: description.into(),
        };
        let expected = Vendor {
            api: "ACME32".into(),
            name: "Acmé 100%".into(),
            devices: vec![device(12, "USB"), device(7, "")],
            can: true,
            nanos_per_tick: 1_000_000,
        };
        assert_eq!(acme, Some(expected));
        assert_eq!(none, None);
        assert_eq!(installed(Path::new("/no/such/directory")), [""; 0]);
    }
}
