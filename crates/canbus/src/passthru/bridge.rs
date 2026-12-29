//! Running a pass-thru driver in another process, for 32-bit drivers in a 64-bit program.
//!
//! The program `rust-can-bridge32` calls [`serve`], and buses talk to it over its standard
//! input and output. For J2534 the protocol is that of `CANExplorer`'s bridge, version 1, so
//! that either program can use the other's:
//!
//! - One JSON value per line. The bridge starts with `{"bridge": 1, "machine": 332}`, where
//!   the machine is that of the PE format, or 0 if it isn't Windows.
//! - Each request is `[call, arguments…]`, and is answered by `{"result": …}` or
//!   `{"error": "…"}`. Bytes are hexadecimal strings.
//! - The first is `["load", path]`, and `["exit"]` or the end of the input ends it.
//!
//! Calls for RP1210, which `CANExplorer`'s bridge doesn't have, start with `rp1210.`.

use std::env;
use std::io::{self, BufRead, BufReader, Read as _, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError};
use std::thread;
use std::time::{Duration, Instant};

use serde_json::{Value as Json, json};

use crate::ffi::pe;
use crate::{Error, ErrorKind, Result};

/// The version of the protocol.
const PROTOCOL: u64 = 1;
/// Names the bridge's program.
const ENVIRONMENT: &str = "RUST_CAN_BRIDGE";
const PROGRAM: &str = "rust-can-bridge32.exe";
/// Drivers can take seconds to open a device.
const ANSWER_TIMEOUT: Duration = Duration::from_secs(10);
/// How long the bridge may take to end by itself.
const EXIT_TIMEOUT: Duration = Duration::from_secs(2);

/// Where a driver runs.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) enum Place {
    /// In this process.
    Here,
    /// In this program.
    Bridge(PathBuf),
}

impl Place {
    /// Where the driver at `library` has to run, given the `bridge` option.
    pub(super) fn of(library: &Path, option: Option<&Path>) -> Result<Self> {
        if let Some(program) = option {
            return Ok(Self::Bridge(program.to_owned()));
        }
        if !pe::needs_32_bit_process(library) {
            return Ok(Self::Here);
        }
        find().map(Self::Bridge).ok_or_else(|| {
            Error::new(
                ErrorKind::Unavailable,
                format!(
                    "{} is a 32-bit driver, which needs {PROGRAM}: put it next to this program, \
                     or give its path in the `bridge` option or {ENVIRONMENT}",
                    library.display()
                ),
            )
        })
    }
}

/// The bridge's program, if it is somewhere.
fn find() -> Option<PathBuf> {
    let named = env::var_os(ENVIRONMENT).filter(|v| !v.is_empty());
    named.map(PathBuf::from).or_else(|| {
        let beside = env::current_exe().ok()?.with_file_name(PROGRAM);
        beside.exists().then_some(beside)
    })
}

/// A running bridge, which ends when dropped.
#[derive(Debug)]
pub(super) struct Bridge {
    child: Child,
    input: Option<ChildStdin>,
    lines: Receiver<String>,
    /// Why it can't be used any more.
    broken: Option<String>,
}

impl Bridge {
    /// Starts the program.
    pub(super) fn start(program: &Path) -> Result<Self> {
        let failed = |why: String| {
            let message = format!("can't start the bridge {}: {why}", program.display());
            Error::new(ErrorKind::Initialization, message)
        };
        let mut command = Command::new(program);
        command
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());
        #[cfg(windows)]
        {
            use std::os::windows::process::CommandExt as _;
            const CREATE_NO_WINDOW: u32 = 0x0800_0000;
            command.creation_flags(CREATE_NO_WINDOW);
        }
        let mut child = command.spawn().map_err(|e| failed(e.to_string()))?;
        let (sender, lines) = mpsc::channel();
        if let Some(output) = child.stdout.take() {
            thread::spawn(move || {
                for line in BufReader::new(output).lines().map_while(io::Result::ok) {
                    if sender.send(line).is_err() {
                        break;
                    }
                }
            });
        }
        let mut bridge = Self {
            input: child.stdin.take(),
            child,
            lines,
            broken: None,
        };
        let hello = bridge
            .receive()
            .map_err(|e| failed(e.message().to_owned()))?;
        if hello["bridge"] != PROTOCOL {
            let why = format!("it doesn't speak version {PROTOCOL} of the protocol, but: {hello}");
            return Err(failed(why));
        }
        if ![0, pe::I386.into()].contains(&hello["machine"].as_u64().unwrap_or(0)) {
            return Err(failed("it is not a 32-bit program".into()));
        }
        Ok(bridge)
    }

    /// Makes a call, whose first argument is its name.
    pub(super) fn call(&mut self, request: &Json) -> Result<Json> {
        if let Some(why) = &self.broken {
            return Err(Error::new(ErrorKind::Closed, why.clone()));
        }
        let sent = self.input.as_mut().map_or(Ok(()), |input| {
            input.write_all(format!("{request}\n").as_bytes())?;
            input.flush()
        });
        if sent.is_err() {
            return Err(self.stopped());
        }
        let mut answer = self.receive()?;
        if let Some(why) = answer.get("error") {
            let why = why.as_str().map_or_else(|| why.to_string(), str::to_owned);
            let message = format!("the bridge can't do that: {why}");
            return Err(Error::new(ErrorKind::Operation, message));
        }
        Ok(answer["result"].take())
    }

    fn receive(&mut self) -> Result<Json> {
        let line = match self.lines.recv_timeout(ANSWER_TIMEOUT) {
            Ok(line) => line,
            Err(RecvTimeoutError::Disconnected) => return Err(self.stopped()),
            Err(RecvTimeoutError::Timeout) => {
                // Its answer may still come, and would be taken for that to the next call.
                let _ = self.child.kill();
                return Err(self.fail("the bridge doesn't answer".into()));
            }
        };
        serde_json::from_str(&line)
            .map_err(|_| self.fail(format!("the bridge doesn't speak its protocol: {line}")))
    }

    /// The error for a bridge that ended, with the last thing it said.
    fn stopped(&mut self) -> Error {
        self.wait();
        let mut said = Vec::new();
        if let Some(mut errors) = self.child.stderr.take() {
            let _ = errors.read_to_end(&mut said);
        }
        let said = String::from_utf8_lossy(&said);
        let last = said.lines().map(str::trim).rfind(|line| !line.is_empty());
        self.fail(match last {
            Some(last) => format!("the bridge stopped: {last}"),
            None => "the bridge stopped".into(),
        })
    }

    fn fail(&mut self, why: String) -> Error {
        self.broken = Some(why.clone());
        Error::new(ErrorKind::Closed, why)
    }

    /// Waits until it has ended, and ends it if that takes too long.
    fn wait(&mut self) {
        let deadline = Instant::now() + EXIT_TIMEOUT;
        while let Ok(None) = self.child.try_wait() {
            if Instant::now() >= deadline {
                let _ = self.child.kill();
                let _ = self.child.wait();
                return;
            }
            thread::sleep(Duration::from_millis(1));
        }
    }
}

impl Drop for Bridge {
    fn drop(&mut self) {
        if let Some(mut input) = self.input.take() {
            let _ = input.write_all(b"[\"exit\"]\n");
        }
        self.wait();
    }
}

/// The error for an answer of the wrong form.
pub(super) fn strange(answer: &Json) -> Error {
    let message = format!("the bridge gave a strange answer: {answer}");
    Error::new(ErrorKind::Operation, message)
}

pub(super) fn to_hex(bytes: &[u8]) -> String {
    use std::fmt::Write as _;
    bytes.iter().fold(String::new(), |mut text, byte| {
        let _ = write!(text, "{byte:02x}");
        text
    })
}

pub(super) fn from_hex(text: &str) -> Option<Vec<u8>> {
    let digits: Option<Vec<u8>> = text
        .chars()
        .map(|c| u8::try_from(c.to_digit(16)?).ok())
        .collect();
    let digits = digits.filter(|d| d.len() % 2 == 0)?;
    Some(digits.chunks(2).map(|d| d[0] << 4 | d[1]).collect())
}

/// The arguments of a call.
pub(super) struct Arguments<'a>(&'a [Json]);

impl<'a> Arguments<'a> {
    pub(super) fn number<T: TryFrom<i64>>(&self, index: usize) -> std::result::Result<T, String> {
        let number = self.0.get(index).and_then(Json::as_i64);
        number
            .and_then(|n| T::try_from(n).ok())
            .ok_or_else(|| format!("argument {} is not a number that fits", index + 1))
    }

    pub(super) fn text(&self, index: usize) -> std::result::Result<&'a str, String> {
        let text = self.0.get(index).and_then(Json::as_str);
        text.ok_or_else(|| format!("argument {} is not a string", index + 1))
    }

    pub(super) fn bytes(&self, index: usize) -> std::result::Result<Vec<u8>, String> {
        from_hex(self.text(index)?).ok_or_else(|| format!("argument {} is not hex", index + 1))
    }
}

/// The driver that a bridge has loaded.
enum Loaded {
    None,
    #[cfg(feature = "j2534")]
    J2534(super::j2534::PassThru),
    #[cfg(feature = "rp1210")]
    Rp1210(super::rp1210::Api),
}

impl Loaded {
    fn call(&mut self, name: &str, arguments: &Arguments<'_>) -> std::result::Result<Json, String> {
        #[cfg(feature = "j2534")]
        if name == "load" {
            let driver = super::j2534::PassThru::load(Path::new(arguments.text(0)?));
            *self = Self::J2534(driver.map_err(|e| e.message().to_owned())?);
            return Ok(Json::Null);
        }
        #[cfg(feature = "rp1210")]
        if name == "rp1210.load" {
            let driver = super::rp1210::Api::load(Path::new(arguments.text(0)?));
            *self = Self::Rp1210(driver.map_err(|e| e.message().to_owned())?);
            return Ok(Json::Null);
        }
        match self {
            Self::None => Err("no driver loaded".into()),
            #[cfg(feature = "j2534")]
            Self::J2534(driver) => driver.answer(name, arguments),
            #[cfg(feature = "rp1210")]
            Self::Rp1210(driver) => driver.answer(name, arguments),
        }
    }
}

/// Answers requests until `["exit"]` or the end of the input: what the bridge's program does.
///
/// Loading a driver runs its code, so requests have to come from a trusted program.
///
/// # Errors
///
/// If reading or writing fails.
pub fn serve(input: impl BufRead, mut output: impl Write) -> io::Result<()> {
    let mut send = |value: Json| {
        writeln!(output, "{value}")?;
        output.flush()
    };
    send(json!({"bridge": PROTOCOL, "machine": pe::own_machine()}))?;
    let mut loaded = Loaded::None;
    for line in input.lines() {
        let request: Option<Vec<Json>> = serde_json::from_str(&line?).ok();
        let request = request.unwrap_or_default();
        let answer = match request.split_first() {
            Some((Json::String(name), _)) if name == "exit" => {
                return send(json!({"result": null}));
            }
            Some((Json::String(name), rest)) => loaded.call(name, &Arguments(rest)),
            _ => Err("a request is a list that starts with the name of a call".into()),
        };
        send(match answer {
            Ok(result) => json!({"result": result}),
            Err(why) => json!({"error": why}),
        })?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn answers(requests: &str) -> Vec<Json> {
        let mut output = Vec::new();
        serve(requests.as_bytes(), &mut output).unwrap();
        let output = String::from_utf8(output).unwrap();
        output
            .lines()
            .map(|line| serde_json::from_str(line).unwrap())
            .collect()
    }

    #[test]
    fn hexadecimal() {
        assert_eq!(to_hex(&[0, 0xAB, 0x10]), "00ab10");
        assert_eq!(from_hex("00aB10"), Some(vec![0, 0xAB, 0x10]));
        for wrong in ["0", "0g", "+1", "é"] {
            assert_eq!(from_hex(wrong), None, "{wrong}");
        }
    }

    #[test]
    fn errors_are_answered() {
        let got = answers("[\"open\"]\nnonsense\n{}\n[\"load\", \"/none.dll\"]\n[\"exit\"]\n[1]\n");
        assert_eq!(got[0]["bridge"], PROTOCOL);
        // Nothing is answered after the end.
        assert_eq!(got.len(), 6, "{got:?}");
        for answer in &got[1..5] {
            assert!(answer["error"].is_string(), "{answer}");
        }
        assert_eq!(got[5], json!({"result": null}));
    }

    #[cfg(unix)]
    #[test]
    fn a_program_that_is_no_bridge() {
        // macOS has it only here, and other systems sometimes only there.
        let ends = ["/usr/bin/true", "/bin/true"]
            .into_iter()
            .find(|program| Path::new(program).exists())
            .unwrap();
        for (program, why) in [("/no/such/program", "can't start"), (ends, "stopped")] {
            let err = Bridge::start(Path::new(program)).unwrap_err();
            assert_eq!(err.kind(), ErrorKind::Initialization);
            assert!(err.message().contains(why), "{err}");
        }
    }
}
