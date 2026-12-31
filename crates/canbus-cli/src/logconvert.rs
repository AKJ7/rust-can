//! `can logconvert`: converts log files.

use std::borrow::Cow;
use std::fs::File;
use std::io::{self, BufWriter, Write as _};
use std::path::{Path, PathBuf};

use canbus::{Decoder as _, Decoders, Error, ErrorKind, IdExt as _, Message, Result};
use canbus_db::{Database, Decoded};

use crate::database::{LoadArgs, decode};
use crate::logger::write_options;
use crate::output::{Env, count};
use crate::protocols::{self, ProtocolArgs};

#[derive(Debug, clap::Args)]
pub(crate) struct Args {
    /// The file to read. Its extension says the format
    input: PathBuf,
    /// The file to write, replacing one that exists
    output: PathBuf,

    /// How much to compress BLF, MF4 and .gz files, from 0 (not) to 9 (slowly)
    #[arg(long, alias = "compression_level", value_name = "LEVEL", value_parser = clap::value_parser!(u32).range(0..=9))]
    compression_level: Option<u32>,

    /// Write the values that the messages have by this database, one in each row of a csv file
    #[arg(short, long, value_name = "FILE")]
    database: Option<PathBuf>,

    #[command(flatten)]
    load: LoadArgs,

    #[command(flatten)]
    protocols: ProtocolArgs,
}

pub(crate) fn run(args: &Args, env: &Env) -> Result<()> {
    if let Some(database) = &args.database {
        if args.protocols.decoders().is_some() {
            let text = "either --database or --decode";
            return Err(Error::new(ErrorKind::Unsupported, text));
        }
        return write_values(args, &args.load.open(database)?, env);
    }
    if let Some(decoders) = args.protocols.decoders() {
        return write_protocols(args, decoders, env);
    }
    let options = write_options(args.compression_level);
    let done = canbus_io::convert_with(&args.input, &args.output, options)?;
    eprintln!("converted {}", count(done.messages, "message"));
    if done.left_out > 0 {
        let left_out = count(done.left_out, "message");
        log::warn!("left out {left_out} that the new format can't hold");
    }
    if done.skipped_lines > 0 {
        log::warn!(
            "the input is damaged in {}",
            count(done.skipped_lines, "place")
        );
    }
    Ok(())
}

/// Reads the input, and writes rows for some of its messages.
fn write_table(
    args: &Args,
    header: &str,
    env: &Env,
    mut rows: impl FnMut(&mut Table, &Message) -> io::Result<()>,
) -> Result<u64> {
    let extension = args.output.extension().unwrap_or_default();
    if !extension.eq_ignore_ascii_case("csv") {
        return Err(Error::new(
            ErrorKind::Unsupported,
            "values and protocols can only be written to a csv file",
        ));
    }
    // Before the output is replaced
    let mut messages = canbus_io::read(&args.input)?;
    if is_same_file(&args.input, &args.output) {
        let text = "the input can't be the output as well";
        return Err(Error::new(ErrorKind::InvalidInput, text));
    }
    let failed = |e: io::Error| {
        let text = format!("writing {} failed: {e}", args.output.display());
        Error::new(ErrorKind::Operation, text).with_source(e)
    };
    let mut table = Table {
        out: BufWriter::new(File::create(&args.output).map_err(failed)?),
        rows: 0,
    };
    table.out.write_all(header.as_bytes()).map_err(failed)?;
    for msg in &mut messages {
        if env.stop.is_set() {
            break;
        }
        rows(&mut table, &msg?).map_err(failed)?;
    }
    table.out.flush().map_err(failed)?;
    if messages.skipped_lines() > 0 {
        let places = count(messages.skipped_lines(), "place");
        log::warn!("the input is damaged in {places}");
    }
    Ok(table.rows)
}

fn write_values(args: &Args, db: &Database, env: &Env) -> Result<()> {
    let header = "timestamp,channel,id,message,signal,value,unit,text\n";
    let mut unknown = 0;
    let written = write_table(args, header, env, |table, msg| {
        match decode(db, &msg.frame) {
            Some(decoded) => table.add(msg, &decoded, "")?,
            None => unknown += 1,
        }
        Ok(())
    })?;
    eprintln!("wrote {}", count(written, "value"));
    if unknown > 0 {
        let unknown = count(unknown, "message");
        log::warn!("left out {unknown} that the database doesn't have");
    }
    Ok(())
}

/// The payload is the whole message that the lowest protocol put together.
fn write_protocols(args: &Args, mut decoders: Decoders, env: &Env) -> Result<()> {
    let header = "timestamp,channel,id,protocol,text,payload\n";
    let mut unknown = 0;
    let written = write_table(args, header, env, |table, msg| {
        let Some(info) = decoders.feed(msg) else {
            unknown += 1;
            return Ok(());
        };
        let channel = msg.channel.as_ref().map(ToString::to_string);
        let highest = info.layers().last().unwrap_or(&info);
        writeln!(
            table.out,
            "{:.6},{},{},{},{},{}",
            msg.timestamp.as_secs_f64(),
            field(&channel.unwrap_or_default()),
            protocols::id_text(msg.frame.id()),
            field(highest.protocol),
            field(&protocols::text(&info)),
            protocols::hex(info.payload.as_deref().unwrap_or_default()),
        )?;
        table.rows += 1;
        Ok(())
    })?;
    eprintln!("wrote {}", count(written, "row"));
    if unknown > 0 {
        let unknown = count(unknown, "message");
        log::warn!("left out {unknown} of other protocols");
    }
    Ok(())
}

fn is_same_file(a: &Path, b: &Path) -> bool {
    match (a.canonicalize(), b.canonicalize()) {
        (Ok(a), Ok(b)) => a == b,
        _ => false,
    }
}

struct Table {
    out: BufWriter<File>,
    rows: u64,
}

impl Table {
    /// The names of messages in containers have that of the container before them.
    fn add(&mut self, msg: &Message, decoded: &Decoded<'_>, container: &str) -> io::Result<()> {
        let channel = msg.channel.as_ref().map(ToString::to_string);
        let channel = channel.unwrap_or_default();
        let id = msg.frame.id().map_or(0, |id| id.as_raw());
        let name = format!("{container}{}", decoded.message.name);
        for signal in &decoded.signals {
            writeln!(
                self.out,
                "{:.6},{},{id:X},{},{},{},{},{}",
                msg.timestamp.as_secs_f64(),
                field(&channel),
                field(&name),
                field(&signal.signal.name),
                signal.value(),
                field(signal.signal.unit.as_deref().unwrap_or_default()),
                field(signal.choice().unwrap_or_default()),
            )?;
            self.rows += 1;
        }
        for contained in &decoded.contained {
            if let Some(message) = &contained.message {
                self.add(msg, message, &format!("{name}."))?;
            }
        }
        Ok(())
    }
}

/// In quotes if it needs them.
fn field(text: &str) -> Cow<'_, str> {
    if text.contains([',', '"', '\n', '\r']) {
        format!("\"{}\"", text.replace('"', "\"\"")).into()
    } else {
        text.into()
    }
}
