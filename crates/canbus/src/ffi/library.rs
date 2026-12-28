//! Finding and loading a shared library.

use std::env;
use std::ffi::OsStr;
use std::path::{Path, PathBuf};
use std::sync::{Mutex, PoisonError};

use super::pe;
use crate::{Error, ErrorKind, Result};

/// What [`vendor_library!`](crate::vendor_library) knows about a library.
#[derive(Debug, Clone, Copy)]
pub struct LibrarySpec {
    /// What to call it in messages.
    pub title: &'static str,
    /// The environment variable that names its path.
    pub env: &'static str,
    /// Its file names, on every system.
    pub names: &'static [&'static str],
    /// Directories the vendor installs it in.
    pub locations: &'static [&'static str],
}

impl LibrarySpec {
    fn unavailable(&self, what: &str) -> Error {
        Error::new(ErrorKind::Unavailable, format!("{}: {what}", self.title))
    }

    /// The path the user gave, by option or environment.
    fn chosen(&self, option: Option<&Path>) -> Option<PathBuf> {
        option.map(Path::to_owned).or_else(|| {
            env::var_os(self.env)
                .filter(|v| !v.is_empty())
                .map(PathBuf::from)
        })
    }

    /// Where to look, in order, when the user gave no path.
    fn candidates(&self) -> Vec<PathBuf> {
        let names = || self.names.iter().filter(|n| is_for_this_system(n));
        self.locations
            .iter()
            .flat_map(|dir| names().map(|n| Path::new(dir).join(n)))
            // Most of these don't exist, and saying so for each helps nobody.
            .filter(|path| path.exists())
            .chain(names().map(PathBuf::from))
            .collect()
    }

    fn open(&self, chosen: Option<&Path>) -> Result<Library> {
        let candidates = match chosen {
            Some(path) => vec![path.to_owned()],
            None => self.candidates(),
        };
        if candidates.is_empty() {
            return Err(self.unavailable("there is no library for this operating system"));
        }
        let mut tried = Vec::new();
        for path in candidates {
            match load(&path) {
                Ok(inner) => {
                    log::debug!("{}: loaded {}", self.title, path.display());
                    return Ok(Library {
                        inner,
                        path,
                        title: self.title,
                    });
                }
                Err(why) => tried.push(format!("{} ({why})", path.display())),
            }
        }
        let mut message = format!("can't load the library; tried {}", tried.join(", "));
        if chosen.is_none() {
            if !self.locations.is_empty() {
                message.push_str("; not found in ");
                message.push_str(&self.locations.join(", "));
            }
            message.push_str(". Install the driver, or give the path in the `library` option or ");
            message.push_str(self.env);
        }
        Err(self.unavailable(&message))
    }
}

/// Whether a file name is a library on this system: `.dll`, `.dylib`, or `.so` with or
/// without a version.
fn is_for_this_system(name: &str) -> bool {
    let extension = Path::new(name)
        .extension()
        .and_then(OsStr::to_str)
        .unwrap_or_default();
    if cfg!(windows) {
        extension.eq_ignore_ascii_case("dll")
    } else if cfg!(target_vendor = "apple") {
        extension == "dylib"
    } else {
        extension == "so" || name.contains(".so.")
    }
}

fn load(path: &Path) -> std::result::Result<libloading::Library, String> {
    if let Some(why) = pe::mismatch(path) {
        return Err(why);
    }
    // SAFETY: running the library's initialisers is what the user asked for by opening
    // this backend; see the module documentation.
    unsafe { load_raw(path) }.map_err(|e| {
        #[cfg(windows)]
        if let Some(why) = pe::mismatch_on_search_path(path) {
            return why;
        }
        // Some messages end in a line break.
        std::error::Error::source(&e)
            .map_or_else(|| e.to_string(), ToString::to_string)
            .trim()
            .to_owned()
    })
}

#[cfg(not(windows))]
unsafe fn load_raw(path: &Path) -> std::result::Result<libloading::Library, libloading::Error> {
    // SAFETY: passed on to the caller.
    unsafe { libloading::Library::new(path) }
}

#[cfg(windows)]
unsafe fn load_raw(path: &Path) -> std::result::Result<libloading::Library, libloading::Error> {
    use libloading::os::windows::{LOAD_WITH_ALTERED_SEARCH_PATH, Library};
    // Finds the DLLs that the vendor put next to this one. Only for absolute paths.
    let flags = if path.is_absolute() {
        LOAD_WITH_ALTERED_SEARCH_PATH
    } else {
        0
    };
    // SAFETY: passed on to the caller.
    unsafe { Library::load_with_flags(path, flags) }.map(Into::into)
}

/// A loaded library.
#[derive(Debug)]
pub struct Library {
    inner: libloading::Library,
    path: PathBuf,
    title: &'static str,
}

impl Library {
    /// The path or name it was loaded by.
    pub fn path(&self) -> &Path {
        &self.path
    }

    /// A function that must be there.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Unavailable`] if it isn't.
    ///
    /// # Safety
    ///
    /// `T` must be the function pointer type of that function, and must not be used
    /// after the library is dropped. (Those in a [`Cache`] never are.)
    pub unsafe fn required<T: Copy>(&self, name: &str) -> Result<T> {
        // SAFETY: passed on to the caller.
        unsafe { self.optional(name) }.ok_or_else(|| {
            Error::new(
                ErrorKind::Unavailable,
                format!(
                    "{}: {} has no function `{name}`; the driver may be too old",
                    self.title,
                    self.path.display()
                ),
            )
        })
    }

    /// A function that older versions of the library may lack.
    ///
    /// # Safety
    ///
    /// That of [`Library::required`].
    pub unsafe fn optional<T: Copy>(&self, name: &str) -> Option<T> {
        // SAFETY: passed on to the caller.
        unsafe { self.inner.get::<T>(name.as_bytes()) }
            .ok()
            .map(|symbol| *symbol)
    }
}

/// The libraries of one type loaded in this process: usually none or one, but each
/// path the user gives has its own.
#[derive(Debug)]
pub struct Cache<T: 'static> {
    loaded: Mutex<Vec<(Option<PathBuf>, &'static T)>>,
}

impl<T> Default for Cache<T> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T> Cache<T> {
    /// With nothing loaded.
    pub const fn new() -> Self {
        Self {
            loaded: Mutex::new(Vec::new()),
        }
    }

    /// The library, from the cache or else loaded and passed to `bind`.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Unavailable`] if it can't be loaded, and those of `bind`.
    pub fn get_or_load(
        &self,
        spec: &LibrarySpec,
        path: Option<&Path>,
        bind: impl FnOnce(Library) -> Result<T>,
    ) -> Result<&'static T> {
        let chosen = spec.chosen(path);
        // Held while loading, so that two threads don't load it twice.
        let mut loaded = self.loaded.lock().unwrap_or_else(PoisonError::into_inner);
        if let Some((_, library)) = loaded.iter().find(|(p, _)| *p == chosen) {
            return Ok(library);
        }
        let library: &'static T = Box::leak(Box::new(bind(spec.open(chosen.as_deref())?)?));
        loaded.push((chosen, library));
        Ok(library)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SPEC: LibrarySpec = LibrarySpec {
        title: "ACME",
        env: "RUST_CAN_TEST_NO_SUCH_VARIABLE",
        names: &["acme-none.dll", "libacme-none.so.1", "libacme-none.dylib"],
        locations: &["/no/such/directory"],
    };

    #[test]
    fn names_are_for_one_system() {
        let mine: Vec<_> = SPEC
            .names
            .iter()
            .filter(|n| is_for_this_system(n))
            .collect();
        assert_eq!(mine.len(), 1, "{mine:?}");
    }

    #[test]
    fn a_missing_library_says_where_it_was_looked_for() {
        let err = SPEC.open(None).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::Unavailable);
        for part in ["ACME", "acme-none", "/no/such/directory", SPEC.env] {
            assert!(err.message().contains(part), "no {part} in: {err}");
        }
    }

    #[test]
    fn a_chosen_path_is_the_only_one_tried() {
        let err = SPEC.open(Some(Path::new("/chosen/lib"))).unwrap_err();
        assert!(err.message().contains("/chosen/lib"), "{err}");
        assert!(!err.message().contains("acme-none"), "{err}");
    }

    #[test]
    fn failures_are_not_cached() {
        let cache = Cache::<()>::new();
        for _ in 0..2 {
            assert!(cache.get_or_load(&SPEC, None, |_| Ok(())).is_err());
        }
        assert!(cache.loaded.lock().unwrap().is_empty());
    }
}
