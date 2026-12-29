//! `can send`: sends single frames.

use std::time::Duration;

use canbus::{Frame, Result};

use crate::bus_args::BusArgs;
use crate::output::count;

const TIMEOUT: Duration = Duration::from_secs(5);

/// Frames are written as for cansend: 123#DEADBEEF, 12345678# with an extended identifier,
/// 123#R8 for a remote frame, 123##1DEAD for CAN FD, where 1 means bit rate switching, and
/// 45123#80:00:12345678#DEAD for CAN XL: VCID and priority, flags, SDT, acceptance field.
#[derive(Debug, clap::Args)]
pub(crate) struct Args {
    /// The frames, such as 123#DEADBEEF
    #[arg(required = true, value_parser = frame)]
    frames: Vec<Frame>,

    #[command(flatten)]
    bus: BusArgs,
}

fn frame(text: &str) -> std::result::Result<Frame, String> {
    canbus_io::parse_frame(text).map_err(|e| e.message().to_owned())
}

pub(crate) fn run(args: &Args) -> Result<()> {
    let bus = args.bus.open()?;
    for frame in &args.frames {
        bus.send(frame, Some(TIMEOUT))?;
    }
    log::info!("sent {}", count(args.frames.len() as u64, "frame"));
    Ok(())
}
