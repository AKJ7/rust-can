//! Converts a log file: `cargo run -p rust-can-io --example convert -- in.trc out.asc`.

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let paths: Vec<_> = std::env::args_os().skip(1).collect();
    let [from, to] = &paths[..] else {
        return Err("usage: convert INPUT OUTPUT".into());
    };
    let done = canbus_io::convert(from, to)?;
    println!(
        "{} messages; {} left out, {} lines skipped",
        done.messages, done.left_out, done.skipped_lines
    );
    Ok(())
}
