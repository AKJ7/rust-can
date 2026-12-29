//! Records what a program and a vendor's library say to each other, and repeats it on a
//! simulated library, to find out where that behaves differently.
//!
//! [`interposer!`] makes a library with the vendor's functions. Each passes the call on to
//! the vendor's library and adds a line to a file. `replay` then makes the same calls to
//! another library, and lists the [`Disagreement`]s.
//!
//! What a program sees depends on when it asks. So a call that found nothing (see
//! [`Rules::not_yet`]) isn't repeated, and one that found something is repeated until it does,
//! for a second. Everything on the bus has to come from the program itself, as only that is
//! repeated: two adapters on one cable, such as in `crates/canbus/tests/rig.rs`.
#![allow(unsafe_code)]

use std::collections::BTreeMap;
use std::ffi::{CStr, c_char};
use std::fmt;
use std::fs::File;
use std::io::{BufRead, Write as _};
use std::path::{Path, PathBuf};
use std::sync::{Mutex, PoisonError};
use std::time::{Duration, Instant};

use serde_json::{Value as Json, json};

/// The environment variable with the file to write.
pub const FILE: &str = "TRACE_FILE";
/// How long to repeat a call that found something when it was recorded.
const PATIENCE: Duration = Duration::from_secs(1);

/// An argument, or what a function wrote to where one points.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Value {
    /// A number.
    Number(i64),
    /// What is at an address.
    Bytes(Vec<u8>),
    /// An address that is 0.
    Null,
    /// Room for something, before the call.
    Room,
}

impl Value {
    /// The number, or 0.
    pub fn number(&self) -> i64 {
        match self {
            Self::Number(n) => *n,
            _ => 0,
        }
    }

    /// Copies what is at an address.
    ///
    /// # Safety
    ///
    /// It has to be 0, or there have to be this many bytes.
    pub unsafe fn bytes(pointer: *const u8, len: usize) -> Self {
        if pointer.is_null() {
            return Self::Null;
        }
        // SAFETY: passed on to the caller.
        Self::Bytes(unsafe { std::slice::from_raw_parts(pointer, len) }.to_vec())
    }

    /// Copies a C string, with the 0 at its end.
    ///
    /// # Safety
    ///
    /// It has to be 0 or a C string.
    pub unsafe fn text(pointer: *const c_char) -> Self {
        if pointer.is_null() {
            return Self::Null;
        }
        // SAFETY: passed on to the caller.
        Self::Bytes(
            unsafe { CStr::from_ptr(pointer) }
                .to_bytes_with_nul()
                .to_vec(),
        )
    }

    fn to_json(&self) -> Json {
        match self {
            Self::Number(n) => json!(n),
            Self::Bytes(bytes) => {
                let digit = |b: u8| char::from_digit(b.into(), 16);
                let hex = bytes.iter().flat_map(|b| [digit(b >> 4), digit(b & 15)]);
                json!(hex.flatten().collect::<String>())
            }
            Self::Null => Json::Null,
            Self::Room => json!([]),
        }
    }

    fn from_json(json: &Json) -> Option<Self> {
        Some(match json {
            Json::Number(n) => Self::Number(n.as_i64()?),
            Json::String(hex) => {
                let digits: Vec<u8> = hex
                    .chars()
                    .map(|c| c.to_digit(16).and_then(|d| u8::try_from(d).ok()))
                    .collect::<Option<_>>()?;
                let pairs = digits.chunks(2);
                let bytes = pairs.map(|p| Some(p[0] << 4 | *p.get(1)?));
                Self::Bytes(bytes.collect::<Option<_>>()?)
            }
            Json::Null => Self::Null,
            Json::Array(_) => Self::Room,
            _ => return None,
        })
    }
}

/// A call.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Call {
    /// The function.
    pub name: String,
    /// When it was called, in nanoseconds from the first.
    pub start: u64,
    /// The arguments.
    pub arguments: Vec<Value>,
    /// What is there after the call, for those that are [`Value::Room`].
    pub outputs: Vec<Value>,
    /// What it returned.
    pub result: i64,
}

impl Call {
    fn to_json(&self) -> Json {
        let list = |values: &[Value]| values.iter().map(Value::to_json).collect::<Vec<_>>();
        json!({
            "call": self.name,
            "start": self.start,
            "arguments": list(&self.arguments),
            "outputs": list(&self.outputs),
            "result": self.result,
        })
    }

    fn from_json(json: &Json) -> Option<Self> {
        let list = |name: &str| {
            let values = json.get(name)?.as_array()?;
            values.iter().map(Value::from_json).collect::<Option<_>>()
        };
        Some(Self {
            name: json.get("call")?.as_str()?.to_owned(),
            start: json.get("start")?.as_u64()?,
            arguments: list("arguments")?,
            outputs: list("outputs")?,
            result: json.get("result")?.as_i64()?,
        })
    }
}

/// Reads a recorded file, in the order in which the functions were called.
///
/// # Errors
///
/// If it can't be read, or is no such file.
pub fn read(path: &Path) -> std::io::Result<Vec<Call>> {
    let mut calls = Vec::new();
    for (number, line) in std::io::BufReader::new(File::open(path)?)
        .lines()
        .enumerate()
    {
        let json: Option<Json> = serde_json::from_str(&line?).ok();
        let call = json.as_ref().and_then(Call::from_json).ok_or_else(|| {
            let what = format!("{}: line {} is no call", path.display(), number + 1);
            std::io::Error::new(std::io::ErrorKind::InvalidData, what)
        })?;
        calls.push(call);
    }
    // They were written when they returned.
    calls.sort_by_key(|call| call.start);
    Ok(calls)
}

/// Passes calls on and writes them down. For [`interposer!`].
#[derive(Debug)]
pub struct Recorder {
    library: libloading::Library,
    file: Mutex<File>,
    start: Instant,
}

impl Recorder {
    /// Loads the library that a variable of the environment names, and creates the file.
    /// Without them there is nothing to do, and nobody to tell: this ends the process.
    pub fn from_environment(variable: &str) -> Self {
        let result = (|| {
            let get = |name: &str| {
                let value = std::env::var_os(name).filter(|v| !v.is_empty());
                value
                    .map(PathBuf::from)
                    .ok_or_else(|| format!("{name} is not set"))
            };
            let (library, file) = (get(variable)?, get(FILE)?);
            // SAFETY: running its initialisers is what the user asked for.
            let library = unsafe { libloading::Library::new(&library) }
                .map_err(|e| format!("{}: {e}", library.display()))?;
            let file = File::create(&file).map_err(|e| format!("{}: {e}", file.display()))?;
            Ok::<_, String>(Self {
                library,
                file: Mutex::new(file),
                start: Instant::now(),
            })
        })();
        result.unwrap_or_else(|why| {
            eprintln!("can't record the calls: {why}");
            std::process::abort();
        })
    }

    /// The library's function of this name. Without it, this ends the process.
    ///
    /// # Safety
    ///
    /// `T` has to be its type.
    pub unsafe fn function<T: Copy>(&self, name: &str) -> T {
        // SAFETY: passed on to the caller.
        match unsafe { self.library.get::<T>(name.as_bytes()) } {
            Ok(function) => *function,
            Err(e) => {
                eprintln!("can't record the calls: {e}");
                std::process::abort();
            }
        }
    }

    /// The time for [`Call::start`].
    pub fn now(&self) -> u64 {
        u64::try_from(self.start.elapsed().as_nanos()).unwrap_or(u64::MAX)
    }

    /// Writes a call down.
    pub fn write(&self, call: &Call) {
        let line = format!("{}\n", call.to_json());
        let mut file = self.file.lock().unwrap_or_else(PoisonError::into_inner);
        // At once, as nothing says when the program ends.
        if let Err(e) = file.write_all(line.as_bytes()) {
            eprintln!("can't record a call: {e}");
        }
    }
}

/// How a library is, for repeating calls to it.
#[derive(Debug, Clone, Copy)]
pub struct Rules {
    /// What functions return if they worked. Only then what they wrote is compared.
    pub ok: i64,
    /// What they return if there is nothing yet.
    pub not_yet: i64,
    /// Which calls not to repeat, such as those with a handle that is of no use later.
    pub skip: fn(&Call) -> bool,
    /// What of an output (of the argument with this number) has to be the same. A time, for
    /// example, isn't.
    pub compare: fn(&Call, usize, &[u8]) -> Vec<u8>,
}

/// Where the other library behaves differently.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Disagreement {
    /// The recorded call.
    pub recorded: Call,
    /// The same with what the other library said.
    pub repeated: Call,
}

impl fmt::Display for Disagreement {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "recorded: {}\nrepeated: {}",
            self.recorded.to_json(),
            self.repeated.to_json()
        )
    }
}

/// Room for a value, aligned for every type that these libraries have.
#[derive(Debug)]
pub struct Slot {
    words: Vec<u64>,
    len: usize,
    null: bool,
}

impl Slot {
    fn new(argument: &Value, output: &Value) -> Self {
        let bytes: &[u8] = match argument {
            Value::Bytes(bytes) => bytes,
            _ => &[],
        };
        let len = match output {
            Value::Bytes(output) => output.len(),
            _ => bytes.len(),
        };
        let mut this = Self {
            words: vec![0; len.div_ceil(8)],
            len,
            null: *argument == Value::Null,
        };
        for (word, chunk) in this.words.iter_mut().zip(bytes.chunks(8)) {
            let mut raw = [0; 8];
            raw[..chunk.len()].copy_from_slice(chunk);
            *word = u64::from_ne_bytes(raw);
        }
        this
    }

    /// Where it is.
    pub fn pointer(&mut self) -> *mut u8 {
        if self.null {
            std::ptr::null_mut()
        } else {
            self.words.as_mut_ptr().cast()
        }
    }

    fn bytes(&self) -> Vec<u8> {
        let bytes = self.words.iter().flat_map(|word| word.to_ne_bytes());
        bytes.take(self.len).collect()
    }
}

/// Makes a call to the other library. For [`interposer!`].
pub type Caller = Box<dyn Fn(&[Value], &mut [Slot]) -> i64>;

/// Repeats calls. For [`interposer!`], whose `replay` is the one to use.
pub fn repeat(
    calls: &[Call],
    rules: &Rules,
    callers: &BTreeMap<&'static str, Caller>,
) -> Vec<Disagreement> {
    let mut disagreements = Vec::new();
    for call in calls {
        if call.result == rules.not_yet || (rules.skip)(call) {
            continue;
        }
        let end = Instant::now() + PATIENCE;
        let repeated = loop {
            let mut slots: Vec<Slot> = call
                .arguments
                .iter()
                .zip(&call.outputs)
                .map(|(argument, output)| Slot::new(argument, output))
                .collect();
            let caller = callers.get(call.name.as_str());
            let result = caller.map_or(i64::MIN, |f| f(&call.arguments, &mut slots));
            if result == rules.not_yet && Instant::now() < end {
                std::thread::sleep(Duration::from_millis(1));
                continue;
            }
            let outputs = call.outputs.iter().zip(&slots);
            break Call {
                result,
                outputs: outputs
                    .map(|(recorded, slot)| match recorded {
                        Value::Bytes(_) => Value::Bytes(slot.bytes()),
                        other => other.clone(),
                    })
                    .collect(),
                ..call.clone()
            };
        };
        let relevant = |call: &Call| -> Vec<Vec<u8>> {
            let outputs = call.outputs.iter().enumerate();
            outputs
                .filter_map(|(i, output)| match output {
                    Value::Bytes(bytes) => Some((rules.compare)(call, i, bytes)),
                    _ => None,
                })
                .collect()
        };
        let same = call.result == repeated.result
            && (call.result != rules.ok || relevant(call) == relevant(&repeated));
        if !same {
            disagreements.push(Disagreement {
                recorded: call.clone(),
                repeated,
            });
        }
    }
    disagreements
}

/// Makes a library that records the calls to a vendor's, and `replay`, which repeats them on
/// another one.
///
/// Every function has to be there with all its arguments, and what each is:
///
/// - `number`: passed by value
/// - `text`: a C string
/// - `input(SIZE)`: the address of so many bytes that the function reads
/// - `output(SIZE)`: the address of so many bytes that it writes
///
/// The size can depend on other arguments.
///
/// ```ignore
/// trace_core::interposer! {
///     /// The environment variable with the path of the vendor's library.
///     library: "TRACE_ACME_LIBRARY",
///     rules: RULES,
///     fn acme_open(name: *const c_char = text, flags: u32 = number) -> i32;
///     fn acme_read(handle: i32 = number, frame: *mut c_void = output(80)) -> i32;
/// }
/// ```
#[macro_export]
macro_rules! interposer {
    (
        $(#[$meta:meta])*
        library: $library:literal,
        rules: $rules:expr,
        $(
            fn $name:ident($($arg:ident: $type:ty = $kind:ident $(($size:expr))?),* $(,)?) -> $ret:ty;
        )*
    ) => {
        $(#[$meta])*
        pub const LIBRARY: &str = $library;

        static RECORDER: std::sync::LazyLock<$crate::Recorder> =
            std::sync::LazyLock::new(|| $crate::Recorder::from_environment(LIBRARY));

        $(
            /// The vendor's function of this name, with its call written down.
            #[unsafe(no_mangle)]
            #[allow(non_snake_case, clippy::missing_safety_doc)]
            pub unsafe extern "system" fn $name($($arg: $type),*) -> $ret {
                let recorder = &*RECORDER;
                // SAFETY: the type is that of this function, which has the vendor's.
                let real: unsafe extern "system" fn($($type),*) -> $ret =
                    unsafe { recorder.function(stringify!($name)) };
                let start = recorder.now();
                let arguments = vec![$($crate::interposer!(@before $kind $arg $(($size))?)),*];
                // SAFETY: passed on to the caller.
                let result = unsafe { real($($arg),*) };
                recorder.write(&$crate::Call {
                    name: stringify!($name).to_owned(),
                    start,
                    arguments,
                    outputs: vec![$($crate::interposer!(@after $kind $arg $(($size))?)),*],
                    result: i64::from(result),
                });
                result
            }
        )*

        /// Repeats recorded calls on another library, which is not unloaded again.
        ///
        /// # Errors
        ///
        /// If it can't be loaded, or lacks a function.
        pub fn replay(
            calls: &[$crate::Call],
            library: &std::path::Path,
        ) -> std::result::Result<Vec<$crate::Disagreement>, $crate::libloading::Error> {
            // SAFETY: running its initialisers is what the caller asked for.
            let library = unsafe { $crate::libloading::Library::new(library) }?;
            let library: &'static $crate::libloading::Library = Box::leak(Box::new(library));
            let mut callers = std::collections::BTreeMap::<&'static str, $crate::Caller>::new();
            $({
                type Function = unsafe extern "system" fn($($type),*) -> $ret;
                // SAFETY: the type is that of the vendor's function.
                let function: Function =
                    *unsafe { library.get::<Function>(stringify!($name).as_bytes()) }?;
                callers.insert(stringify!($name), Box::new(move |arguments, slots| {
                    let mut pairs = arguments.iter().zip(slots);
                    $(
                        let Some((argument, slot)) = pairs.next() else {
                            return i64::MIN;
                        };
                        let $arg: $type = $crate::interposer!(@again $kind argument slot);
                    )*
                    // SAFETY: the arguments are those of a call that the vendor's library
                    // could handle, with as much room.
                    i64::from(unsafe { function($($arg),*) })
                }));
            })*
            Ok($crate::repeat(calls, &$rules, &callers))
        }
    };

    (@before number $arg:ident) => { $crate::Value::Number(i64::from($arg)) };
    (@before text $arg:ident) => {
        // SAFETY: the function takes a C string.
        unsafe { $crate::Value::text($arg) }
    };
    (@before input $arg:ident ($size:expr)) => {
        // SAFETY: the function reads as much.
        unsafe { $crate::Value::bytes($arg.cast::<u8>(), $size) }
    };
    (@before output $arg:ident ($size:expr)) => {
        if $arg.is_null() { $crate::Value::Null } else { $crate::Value::Room }
    };
    (@after output $arg:ident ($size:expr)) => {
        // SAFETY: there is room for as much.
        unsafe { $crate::Value::bytes($arg.cast::<u8>(), $size) }
    };
    (@after $kind:ident $arg:ident $(($size:expr))?) => { $crate::Value::Null };
    (@again number $argument:ident $slot:ident) => {{
        let _ = $slot;
        // It was one of this type.
        $argument.number().try_into().unwrap_or_default()
    }};
    (@again $kind:ident $argument:ident $slot:ident) => {{
        let _ = $argument;
        $slot.pointer().cast()
    }};
}

#[doc(hidden)]
pub use libloading;

#[cfg(test)]
mod tests {
    use super::*;

    fn call(arguments: Vec<Value>, outputs: Vec<Value>, result: i64) -> Call {
        Call {
            name: "f".into(),
            start: 7,
            arguments,
            outputs,
            result,
        }
    }

    const RULES: Rules = Rules {
        ok: 0,
        not_yet: 1,
        skip: |call| call.arguments[0] == Value::Number(99),
        compare: |_, _, bytes| bytes[..1].to_vec(),
    };

    fn callers(
        f: impl Fn(&[Value], &mut [Slot]) -> i64 + 'static,
    ) -> BTreeMap<&'static str, Caller> {
        BTreeMap::from([("f", Box::new(f) as Caller)])
    }

    #[test]
    fn as_json_and_back() {
        let values = vec![
            Value::Number(-5),
            Value::Bytes(vec![0, 0xAB]),
            Value::Null,
            Value::Room,
        ];
        let call = call(values.clone(), values, i64::from(u32::MAX));
        assert_eq!(Call::from_json(&call.to_json()), Some(call));
        assert_eq!(Value::from_json(&json!("abc")), None);
        assert_eq!(Value::from_json(&json!("zz")), None);
    }

    #[test]
    fn repeats() {
        // Writes its number and something that is never the same, but only when asked twice.
        let asked = std::cell::Cell::new(0);
        let callers = callers(move |arguments, slots| {
            asked.set(asked.get() + 1);
            if asked.get() % 2 == 1 {
                return 1;
            }
            let number = u8::try_from(arguments[0].number()).unwrap();
            // SAFETY: there is room for two bytes.
            unsafe { slots[1].pointer().cast::<[u8; 2]>().write([number, 200]) };
            0
        });
        let recorded = |number: i64, output: u8, result| {
            let outputs = vec![Value::Null, Value::Bytes(vec![output, 1])];
            call(vec![Value::Number(number), Value::Room], outputs, result)
        };
        let good = [
            recorded(5, 5, 0),
            recorded(5, 9, 1),  // found nothing
            recorded(99, 1, 0), // skipped
        ];
        assert_eq!(repeat(&good, &RULES, &callers), []);
        let bad = [recorded(5, 6, 0), recorded(5, 5, -1)];
        let found = repeat(&bad, &RULES, &callers);
        assert_eq!(found.len(), 2);
        assert_eq!(found[0].repeated.outputs[1], Value::Bytes(vec![5, 200]));
        assert_eq!(found[1].repeated.result, 0);
    }

    #[test]
    fn nothing_comes() {
        let recorded = call(vec![Value::Number(1)], vec![Value::Null], 0);
        let found = repeat(&[recorded], &RULES, &callers(|_, _| 1));
        assert_eq!(found[0].repeated.result, 1);
    }

    #[test]
    fn slots() {
        let text = Value::Bytes(b"0123456789\0".to_vec());
        let mut slot = Slot::new(&text, &Value::Null);
        assert_eq!(slot.pointer().addr() % 8, 0);
        assert_eq!(Value::Bytes(slot.bytes()), text);
        assert!(Slot::new(&Value::Null, &Value::Null).pointer().is_null());
    }
}
