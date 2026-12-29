//! For the tests of simulated libraries: finding the library to load.
//!
//! Every function panics if it can't do its job, as tests do.
#![allow(clippy::missing_panics_doc)]

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, Ordering};
use std::{env, fs, process};

/// The library that cargo built from the package with this name, along with the test
/// that is running.
pub fn library(name: &str) -> PathBuf {
    let file = file_name(name);
    let test = env::current_exe().unwrap();
    // In older versions of cargo, everything is in `deps`.
    let beside = test.with_file_name(&file);
    if beside.exists() {
        return beside;
    }
    // In newer ones, each build has a directory: `build/PACKAGE/HASH/out`. Of several, the
    // newest is from the current source. The package may be another than the test's.
    let packages = test.ancestors().nth(4).unwrap();
    let builds = packages.join(name.replace('_', "-"));
    fs::read_dir(&builds)
        .unwrap_or_else(|e| panic!("no {file} beside the test, and {}: {e}", builds.display()))
        .map(|build| build.unwrap().path().join("out").join(&file))
        .filter_map(|path| Some((fs::metadata(&path).ok()?.modified().ok()?, path)))
        .max()
        .unwrap_or_else(|| panic!("no {file} in {} or beside the test", builds.display()))
        .1
}

fn file_name(name: &str) -> String {
    format!(
        "{}{name}{}",
        env::consts::DLL_PREFIX,
        env::consts::DLL_SUFFIX
    )
}

/// A copy of a simulated library that is loaded separately from every other, so it has
/// adapters and a bus of its own. Tests that run at the same time then can't disturb
/// each other, although real channel names are few.
#[derive(Debug)]
pub struct PrivateLibrary {
    directory: PathBuf,
    path: PathBuf,
}

impl PrivateLibrary {
    /// Copies the library of the package with this name.
    pub fn new(name: &str) -> Self {
        static NEXT: AtomicU32 = AtomicU32::new(0);
        let number = NEXT.fetch_add(1, Ordering::Relaxed);
        let directory = env::temp_dir().join(format!("{name}-{}-{number}", process::id()));
        fs::create_dir_all(&directory).unwrap();
        let path = directory.join(file_name(name));
        fs::copy(library(name), &path).unwrap();
        Self { directory, path }
    }

    /// Where the copy is.
    pub fn path(&self) -> &Path {
        &self.path
    }
}

impl Drop for PrivateLibrary {
    fn drop(&mut self) {
        // Windows doesn't delete a loaded library, and it is only a temporary file.
        let _ = fs::remove_dir_all(&self.directory);
    }
}
