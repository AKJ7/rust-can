//! The names of the messages of RV-C, the network of motor homes.
//!
//! RV-C is J1939 with messages of its own. It calls a parameter group number a DGN.
//!
//! ```
//! use canbus_j1939::{Pgn, rvc};
//!
//! assert_eq!(rvc::name(Pgn::new(0x1_FFFD)?), Some("DC_SOURCE_STATUS_1"));
//! # Ok::<(), canbus_j1939::J1939Error>(())
//! ```
//!
//! The specification is free, at <https://www.rv-c.com>. The names are from a copy of it that
//! programs can read, of the project
//! [rvc-monitor-py](https://github.com/linuxkidd/rvc-monitor-py). What the fields of a message
//! mean, this crate doesn't know.

use crate::Pgn;

/// Sorted.
const TABLE: &[(u32, &str)] = include!("../data/rvc.in");

/// What a message is called, as in the specification.
pub fn name(pgn: Pgn) -> Option<&'static str> {
    let index = TABLE.binary_search_by_key(&pgn.as_raw(), |entry| entry.0);
    index.ok().map(|index| TABLE[index].1)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_table_is_sorted_and_valid() {
        assert!(TABLE.is_sorted_by(|a, b| a.0 < b.0));
        for &(raw, name) in TABLE {
            assert_eq!(self::name(Pgn::new(raw).unwrap()), Some(name));
        }
    }
}
