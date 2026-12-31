//! What is known about the messages of NMEA 2000, the network of boats.
//!
//! NMEA 2000 is J1939 with messages of its own, and with fast packets for those of 9 to 223
//! bytes. A frame doesn't say whether it is a part of one, so a node needs a list:
//!
//! ```
//! use canbus_j1939::{Config, Pgn, nmea2000};
//!
//! let config = Config::default()
//!     .with_address(0x23)
//!     .with_fast_packets(nmea2000::fast_packets());
//! let position = Pgn::new(129_029)?;
//! assert!(config.fast_packets.contains(&position));
//! assert_eq!(nmea2000::name(position), Some("GNSS Position Data"));
//! # Ok::<(), canbus_j1939::J1939Error>(())
//! ```
//!
//! NMEA sells the standard. The list is from the project
//! [CANboat](https://github.com/canboat/canboat), whose authors found out by watching networks.
//! What the fields of a message mean, this crate doesn't know.

use crate::Pgn;

/// Sorted: the number, the name, and whether it is a fast packet.
const TABLE: &[(u32, &str, bool)] = include!("../data/nmea2000.in");
/// Every manufacturer has its own messages with these. All are fast packets.
const PROPRIETARY_TO_ONE: u32 = 0x1_EF00;
const PROPRIETARY_TO_ALL: core::ops::RangeInclusive<u32> = 0x1_FF00..=0x1_FFFF;

fn find(pgn: Pgn) -> Option<&'static (u32, &'static str, bool)> {
    let index = TABLE.binary_search_by_key(&pgn.as_raw(), |entry| entry.0);
    index.ok().map(|index| &TABLE[index])
}

/// What a message is called. `None` for unknown ones, and for those of manufacturers.
pub fn name(pgn: Pgn) -> Option<&'static str> {
    find(pgn).map(|entry| entry.1)
}

/// Whether a message goes as a fast packet, even if it is short.
pub fn is_fast_packet(pgn: Pgn) -> bool {
    let raw = pgn.as_raw();
    raw == PROPRIETARY_TO_ONE
        || PROPRIETARY_TO_ALL.contains(&raw)
        || find(pgn).is_some_and(|entry| entry.2)
}

/// All messages that go as fast packets.
pub fn fast_packets() -> impl Iterator<Item = Pgn> {
    let known = TABLE.iter().filter(|entry| entry.2).map(|entry| entry.0);
    known
        .chain([PROPRIETARY_TO_ONE])
        .chain(PROPRIETARY_TO_ALL)
        .filter_map(|raw| Pgn::new(raw).ok())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_table_is_sorted_and_valid() {
        assert!(TABLE.is_sorted_by(|a, b| a.0 < b.0));
        for &(raw, name, fast) in TABLE {
            let pgn = Pgn::new(raw).unwrap();
            assert_eq!((self::name(pgn), is_fast_packet(pgn)), (Some(name), fast));
        }
        assert!(fast_packets().all(is_fast_packet));
    }
}
