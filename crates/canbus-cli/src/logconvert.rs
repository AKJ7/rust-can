//! `can logconvert`: converts log files.

use std::path::PathBuf;

use canbus::Result;

use crate::logger::write_options;
use crate::output::count;

#[derive(Debug, clap::Args)]
pub(crate) struct Args {
    /// The file to read. Its extension says the format
    input: PathBuf,
    /// The file to write, replacing one that exists
    output: PathBuf,

    /// How much to compress BLF, MF4 and .gz files, from 0 (not) to 9 (slowly)
    #[arg(long, alias = "compression_level", value_name = "LEVEL", value_parser = clap::value_parser!(u32).range(0..=9))]
    compression_level: Option<u32>,
}

pub(crate) fn run(args: &Args) -> Result<()> {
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
