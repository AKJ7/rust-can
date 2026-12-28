//! The J2534 drivers that are registered in Windows.

use std::path::{Path, PathBuf};

/// A device of a registered driver.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) struct Device {
    pub(super) name: String,
    pub(super) vendor: String,
    pub(super) library: PathBuf,
    pub(super) can: bool,
}

/// What the registry says about a device.
#[derive(Debug, Clone, Default)]
#[cfg_attr(not(any(windows, test)), allow(dead_code))]
struct Entry {
    key: String,
    name: Option<String>,
    vendor: Option<String>,
    /// For programs with 32 bits, and with 64.
    libraries: [Option<String>; 2],
    can: Option<u32>,
}

/// One device for each library it has. Every one is in both views of the registry.
#[cfg_attr(not(any(windows, test)), allow(dead_code))]
fn from_entries(entries: Vec<Entry>) -> Vec<Device> {
    let mut devices: Vec<Device> = Vec::new();
    for entry in entries {
        let name = entry.name.filter(|n| !n.is_empty()).unwrap_or(entry.key);
        for library in entry.libraries.into_iter().flatten() {
            // Two devices may share a library, and are still two.
            let known = devices.iter().any(|d| {
                d.name.eq_ignore_ascii_case(&name)
                    && d.library.as_os_str().eq_ignore_ascii_case(&library)
            });
            if known || library.is_empty() {
                continue;
            }
            devices.push(Device {
                name: name.clone(),
                vendor: entry.vendor.clone().unwrap_or_default(),
                library: library.into(),
                can: entry.can != Some(0),
            });
        }
    }
    devices
}

/// Those with a name, or the library at a path. Names come first, as some have a slash.
pub(super) fn find(devices: &[Device], channel: &str) -> Vec<Device> {
    let named = devices
        .iter()
        .filter(|d| d.name.eq_ignore_ascii_case(channel));
    let named: Vec<Device> = named.cloned().collect();
    if !named.is_empty() || !is_path(channel) {
        return named;
    }
    let file = channel.rsplit(['/', '\\']).next().unwrap_or(channel);
    vec![Device {
        name: file.to_owned(),
        vendor: String::new(),
        library: channel.into(),
        can: true,
    }]
}

fn is_path(channel: &str) -> bool {
    let extension = Path::new(channel).extension();
    let is = |e| extension.is_some_and(|x| x.eq_ignore_ascii_case(e));
    channel.contains(['/', '\\']) || is("dll") || is("so") || is("dylib")
}

#[cfg(not(windows))]
pub(super) fn devices() -> Vec<Device> {
    Vec::new()
}

#[cfg(windows)]
pub(super) fn devices() -> Vec<Device> {
    from_entries(windows::entries())
}

#[cfg(windows)]
#[allow(unsafe_code)]
mod windows {
    use std::ptr;

    use windows_sys::Win32::Foundation::ERROR_SUCCESS;
    use windows_sys::Win32::System::Registry::{
        HKEY, HKEY_LOCAL_MACHINE, KEY_READ, KEY_WOW64_32KEY, KEY_WOW64_64KEY, REG_DWORD, REG_SZ,
        RegCloseKey, RegEnumKeyExW, RegOpenKeyExW, RegQueryValueExW,
    };

    use super::Entry;

    struct Key(HKEY);

    impl Drop for Key {
        fn drop(&mut self) {
            // SAFETY: it is open, and not used again.
            unsafe { RegCloseKey(self.0) };
        }
    }

    fn wide(text: &str) -> Vec<u16> {
        text.encode_utf16().chain([0]).collect()
    }

    impl Key {
        fn open(parent: HKEY, name: &str, view: u32) -> Option<Self> {
            let (name, mut key) = (wide(name), ptr::null_mut());
            // SAFETY: the parent is open, the name ends with 0, and there is room for the key.
            let status =
                unsafe { RegOpenKeyExW(parent, name.as_ptr(), 0, KEY_READ | view, &raw mut key) };
            (status == ERROR_SUCCESS).then_some(Self(key))
        }

        fn child(&self, index: u32) -> Option<String> {
            // The longest name of a key has 255 characters.
            let mut name = [0u16; 256];
            let mut len = 256;
            // SAFETY: the key is open, there is room for as many characters as `len` says,
            // and the rest may be null.
            let status = unsafe {
                RegEnumKeyExW(
                    self.0,
                    index,
                    name.as_mut_ptr(),
                    &raw mut len,
                    ptr::null(),
                    ptr::null_mut(),
                    ptr::null_mut(),
                    ptr::null_mut(),
                )
            };
            (status == ERROR_SUCCESS).then(|| String::from_utf16_lossy(&name[..len as usize]))
        }

        /// A value's type and bytes.
        fn value(&self, name: &str) -> Option<(u32, Vec<u8>)> {
            let name = wide(name);
            let (mut kind, mut bytes, mut len) = (0, vec![0u8; 2048], 2048);
            // SAFETY: the key is open, the name ends with 0, and there is room for as many
            // bytes as `len` says.
            let status = unsafe {
                RegQueryValueExW(
                    self.0,
                    name.as_ptr(),
                    ptr::null(),
                    &raw mut kind,
                    bytes.as_mut_ptr(),
                    &raw mut len,
                )
            };
            bytes.truncate(len as usize);
            (status == ERROR_SUCCESS).then_some((kind, bytes))
        }

        fn text(&self, name: &str) -> Option<String> {
            let (kind, bytes) = self.value(name)?;
            let units = bytes
                .chunks_exact(2)
                .map(|b| u16::from_ne_bytes([b[0], b[1]]));
            let units: Vec<u16> = units.take_while(|&u| u != 0).collect();
            (kind == REG_SZ).then(|| String::from_utf16_lossy(&units))
        }

        fn number(&self, name: &str) -> Option<u32> {
            let (kind, bytes) = self.value(name)?;
            let bytes = bytes.try_into().ok()?;
            (kind == REG_DWORD).then(|| u32::from_ne_bytes(bytes))
        }
    }

    pub(super) fn entries() -> Vec<Entry> {
        let mut entries = Vec::new();
        for view in [KEY_WOW64_64KEY, KEY_WOW64_32KEY] {
            let path = r"SOFTWARE\PassThruSupport.04.04";
            let Some(root) = Key::open(HKEY_LOCAL_MACHINE, path, view) else {
                continue;
            };
            for name in (0..).map_while(|index| root.child(index)) {
                let Some(key) = Key::open(root.0, &name, view) else {
                    continue;
                };
                entries.push(Entry {
                    name: key.text("Name"),
                    vendor: key.text("Vendor"),
                    libraries: [key.text("FunctionLibrary"), key.text("FunctionLibrary64")],
                    can: key.number("CAN"),
                    key: name,
                });
            }
        }
        entries
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn devices_and_paths() {
        let entry = |key: &str, name: Option<&str>, library: &str, can| Entry {
            key: key.into(),
            name: name.map(Into::into),
            vendor: None,
            libraries: [Some(library.into()), None],
            can,
        };
        let slash = "OpenPort 2.0 J2534 ISO/CAN/VPW/PWM";
        let mut both = entry("c", Some("Both"), "32.dll", None);
        both.libraries[1] = Some("64.dll".into());
        let devices = from_entries(vec![
            entry("a", Some(slash), r"C:\op20.dll", Some(1)),
            // The other view of the registry.
            entry("a", Some(slash), r"c:\OP20.dll", Some(1)),
            entry("USB", None, "flash.dll", Some(0)),
            entry("Bluetooth", Some(""), "flash.dll", None),
            both,
        ]);
        let names: Vec<&str> = devices.iter().map(|d| d.name.as_str()).collect();
        assert_eq!(names, [slash, "USB", "Bluetooth", "Both", "Both"]);
        assert!(!devices[1].can && devices[2].can);

        assert_eq!(find(&devices, slash), devices[..1]);
        assert_eq!(find(&devices, "both").len(), 2);
        assert!(find(&devices, "nothing").is_empty());
        let path = find(&devices, r"C:\drivers\x.dll");
        assert_eq!(path[0].name, "x.dll");
    }
}
