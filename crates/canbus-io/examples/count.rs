//! Reads a log file and says how fast that was:
//! `cargo run --release -p rust-can-io --example count -- drive.blf`.

use std::time::Instant;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let path = std::env::args_os().nth(1).ok_or("usage: count FILE")?;
    let start = Instant::now();
    let mut log = canbus_io::read(&path)?;
    let mut messages = 0u64;
    for msg in &mut log {
        msg?;
        messages += 1;
    }
    let seconds = start.elapsed().as_secs_f64();
    #[allow(clippy::cast_precision_loss)] // only for display
    let (mb, millions) = (
        std::fs::metadata(&path)?.len() as f64 / 1e6,
        messages as f64 / 1e6,
    );
    println!(
        "{messages} messages, {mb:.0} MB in {seconds:.2} s: {:.1} MB/s, {:.1} million messages/s; \
         {} other objects, {} lines or places skipped",
        mb / seconds,
        millions / seconds,
        log.other_objects(),
        log.skipped_lines()
    );
    Ok(())
}
