//! `can`: python-can's command-line tools as one program.

#![forbid(unsafe_code)]

mod bridge;
mod bus_args;
mod database;
mod decode;
mod detect;
mod hwtest;
mod logconvert;
mod logger;
mod obd;
mod output;
mod player;
mod protocols;
mod send;
mod viewer;

#[cfg(test)]
mod tests;

use std::io;
use std::process::ExitCode;

use canbus::Result;
use clap::{CommandFactory as _, Parser, Subcommand};

use output::{Env, Printed};

/// Records, replays, shows, converts and bridges CAN traffic.
#[derive(Debug, Parser)]
#[command(name = "can", version, arg_required_else_help = true, after_help = after_help())]
struct Cli {
    /// Say more about what happens; twice for even more. `can player -v` shows the messages
    #[arg(short, long, global = true, action = clap::ArgAction::Count)]
    verbose: u8,
    #[command(subcommand)]
    command: Command,
}

#[derive(Debug, Subcommand)]
enum Command {
    /// Record a bus to a file, or print what it receives
    Logger(logger::Args),
    /// Send the messages of a log file
    Player(player::Args),
    /// Show what a bus receives as a live table
    Viewer(viewer::Args),
    /// Show the values in messages by a database, from a log file or a bus
    Decode(decode::Args),
    /// Convert a log file to another format, or its values to a table
    Logconvert(logconvert::Args),
    /// Connect two buses, so that each gets the other's messages
    Bridge(bridge::Args),
    /// Send single frames
    Send(send::Args),
    /// Show which channels there are, on all adapters
    Detect(detect::DetectArgs),
    /// Show which interfaces can work here, and with which libraries
    Check(detect::CheckArgs),
    /// Ask a car for its fault codes, values and tests (OBD-II)
    Obd(obd::Args),
    /// Test two adapters that are on one cable, and write a report
    Hwtest(hwtest::Args),
    #[command(name = detect::ANSWER, hide = true)]
    Answer { question: String },
    /// Print a script that completes these commands in a shell
    Completions {
        /// Which shell
        shell: clap_complete::Shell,
    },
}

fn after_help() -> String {
    format!(
        "Interfaces: {}.\n`can detect` shows which channels there are. Buses can also be described by python-can's configuration files and \
         environment variables.",
        canbus::interfaces().join(", ")
    )
}

fn run(cli: Cli, env: &Env) -> Result<()> {
    let show = cli.verbose > 0;
    match cli.command {
        Command::Logger(args) => logger::run(&args, env),
        Command::Player(args) => player::run(&args, show, env),
        Command::Viewer(args) => viewer::run(&args, env),
        Command::Decode(args) => decode::run(&args, env),
        Command::Logconvert(args) => logconvert::run(&args, env),
        Command::Bridge(args) => bridge::run(&args, env),
        Command::Send(args) => send::run(&args),
        Command::Detect(args) => {
            detect::detect(&args, show, env);
            Ok(())
        }
        Command::Check(args) => {
            detect::check(&args, env);
            Ok(())
        }
        Command::Obd(args) => obd::run(&args, env),
        Command::Hwtest(args) => hwtest::run(&args, env),
        Command::Answer { question } => {
            canbus::detect::Isolation::serve(&question);
            Ok(())
        }
        Command::Completions { shell } => {
            let mut script = Vec::new();
            clap_complete::generate(shell, &mut Cli::command(), "can", &mut script);
            env.print(&String::from_utf8_lossy(&script));
            Ok(())
        }
    }
}

fn main() -> ExitCode {
    let cli = Cli::parse();
    output::log_to_stderr(cli.verbose);
    let env = Env::new(io::stdout());
    let stop = env.stop.clone();
    let handler = move || {
        // The second one doesn't wait.
        if stop.set() {
            std::process::exit(130);
        }
    };
    if let Err(e) = ctrlc::set_handler(handler) {
        log::warn!("Ctrl+C will not end the program properly: {e}");
    }
    let result = run(cli, &env);
    match (result, env.printed()) {
        (Err(e), _) => {
            eprintln!("can: {}", e.message());
            ExitCode::FAILURE
        }
        (Ok(()), Printed::Failed(e)) => {
            eprintln!("can: writing the output failed: {e}");
            ExitCode::FAILURE
        }
        // Such as `can logger | head`.
        (Ok(()), Printed::Everything | Printed::Unwanted) => ExitCode::SUCCESS,
    }
}
