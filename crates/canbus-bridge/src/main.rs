//! Runs a J2534 or RP1210 driver for a program that can't load it itself. See
//! [`canbus::passthru::bridge`].

use std::io;

fn main() -> io::Result<()> {
    canbus::passthru::bridge::serve(io::stdin().lock(), io::stdout().lock())
}
