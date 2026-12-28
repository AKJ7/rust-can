//! Reading which processor a Windows DLL is built for.
//!
//! Windows only says "not a valid Win32 application" when a 64-bit program loads a
//! 32-bit driver, which is a common mistake with older adapters.

use std::fs::File;
use std::io::{Read, Seek, SeekFrom};
use std::path::Path;

pub(crate) const I386: u16 = 0x014C;
const ARM: u16 = 0x01C4;
const AMD64: u16 = 0x8664;
const ARM64: u16 = 0xAA64;

/// What this program is built for, if Windows runs on it.
const OURS: Option<u16> = if cfg!(target_arch = "x86_64") {
    Some(AMD64)
} else if cfg!(target_arch = "x86") {
    Some(I386)
} else if cfg!(target_arch = "aarch64") {
    Some(ARM64)
} else if cfg!(target_arch = "arm") {
    Some(ARM)
} else {
    None
};

fn describe(machine: u16) -> String {
    match machine {
        I386 => "32-bit x86".into(),
        AMD64 => "64-bit x86".into(),
        ARM => "32-bit ARM".into(),
        ARM64 => "64-bit ARM".into(),
        other => format!("machine type {other:#06X}"),
    }
}

/// The machine type in a PE file's header; `None` if it isn't a PE file.
fn machine(file: &mut (impl Read + Seek)) -> Option<u16> {
    let mut magic = [0; 2];
    file.read_exact(&mut magic).ok()?;
    if &magic != b"MZ" {
        return None;
    }
    let mut offset = [0; 4];
    file.seek(SeekFrom::Start(0x3C)).ok()?;
    file.read_exact(&mut offset).ok()?;
    let mut header = [0; 6];
    file.seek(SeekFrom::Start(u32::from_le_bytes(offset).into()))
        .ok()?;
    file.read_exact(&mut header).ok()?;
    let machine = header.strip_prefix(b"PE\0\0")?;
    Some(u16::from_le_bytes([machine[0], machine[1]]))
}

/// Whether the file is a 32-bit x86 library, and this program can't load those itself.
#[cfg_attr(not(any(feature = "j2534", feature = "rp1210")), allow(dead_code))]
pub(crate) fn needs_32_bit_process(path: &Path) -> bool {
    let theirs = File::open(path).ok().and_then(|mut f| machine(&mut f));
    theirs == Some(I386) && OURS != theirs
}

/// This program's own machine type; 0 where Windows doesn't run.
#[cfg_attr(not(any(feature = "j2534", feature = "rp1210")), allow(dead_code))]
pub(crate) fn own_machine() -> u16 {
    if cfg!(windows) { OURS.unwrap_or(0) } else { 0 }
}

/// Why this program can't load the DLL at `path`, if it is one for another processor.
pub(super) fn mismatch(path: &Path) -> Option<String> {
    let theirs = machine(&mut File::open(path).ok()?)?;
    let ours = OURS?;
    (theirs != ours).then(|| {
        format!(
            "it is a {} library, but this program is {}",
            describe(theirs),
            describe(ours)
        )
    })
}

/// The same for a bare file name, looked for where Windows looks, and among the 32-bit
/// system libraries.
#[cfg(windows)]
pub(super) fn mismatch_on_search_path(name: &Path) -> Option<String> {
    use std::env;
    use std::path::PathBuf;

    if name.components().count() != 1 {
        return None;
    }
    let system = env::var_os("SystemRoot").map(PathBuf::from);
    let system = system
        .iter()
        .flat_map(|root| [root.join("System32"), root.join("SysWOW64")]);
    let path = env::var_os("PATH").unwrap_or_default();
    system.chain(env::split_paths(&path)).find_map(|dir| {
        let file = dir.join(name);
        mismatch(&file).map(|why| format!("{}: {why}", file.display()))
    })
}

#[cfg(test)]
mod tests {
    use std::io::Cursor;

    use super::*;

    fn dll(machine: u16) -> Vec<u8> {
        let mut bytes = vec![0; 0x80];
        bytes[..2].copy_from_slice(b"MZ");
        bytes[0x3C..0x40].copy_from_slice(&0x80u32.to_le_bytes());
        bytes.extend(b"PE\0\0");
        bytes.extend(machine.to_le_bytes());
        bytes
    }

    #[test]
    fn reads_the_machine_type() {
        assert_eq!(machine(&mut Cursor::new(dll(I386))), Some(I386));
        let mut truncated = dll(I386);
        truncated.pop();
        for other in [truncated, b"\x7FELF".to_vec(), b"MZ".to_vec(), vec![]] {
            assert_eq!(machine(&mut Cursor::new(other)), None);
        }
    }

    #[test]
    fn reports_the_wrong_architecture() {
        let Some(ours) = OURS else { return };
        let dir = std::env::temp_dir().join(format!("canbus-pe-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let theirs = if ours == I386 { AMD64 } else { I386 };
        let (wrong, right) = (dir.join("wrong.dll"), dir.join("right.dll"));
        std::fs::write(&wrong, dll(theirs)).unwrap();
        std::fs::write(&right, dll(ours)).unwrap();
        let why = mismatch(&wrong);
        let fine = mismatch(&right);
        std::fs::remove_dir_all(&dir).unwrap();
        assert!(why.unwrap().contains(&describe(theirs)));
        assert_eq!(fine, None);
    }
}
