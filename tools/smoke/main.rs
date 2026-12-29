//! What a new user does first: exchanges a frame over two virtual buses. The release workflow
//! builds this with the published crate.

use std::time::Duration;

use canbus::{Bus, BusConfig, DataFrame, id};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let first = canbus::open(BusConfig::virtual_("smoke"))?;
    let second = canbus::open(BusConfig::virtual_("smoke"))?;
    let frame = DataFrame::new(id::standard(0x123)?, &[1, 2, 3])?;
    first.send(&frame.into(), None)?;
    let received = second.recv(Some(Duration::from_secs(1)))?;
    let received = received.ok_or("nothing was received")?;
    assert_eq!(received.frame, frame.into());
    println!("{received:?}");
    Ok(())
}
