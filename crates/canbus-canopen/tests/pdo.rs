//! Putting PDOs together and taking them apart.

use canbus_canopen::{CanOpenError, Mapping, PdoConfig};
use canbus_core::{Id, StandardId};
use proptest::prelude::*;

fn config(bits: &[u8]) -> PdoConfig {
    let mapping: Vec<_> = bits.iter().map(|b| Mapping::new(0x2000, 0, *b)).collect();
    PdoConfig::new(Id::Standard(StandardId::new(0x181).unwrap()), mapping)
}

#[test]
fn objects_follow_each_other_from_the_lowest_bit_on() {
    let config = config(&[1, 1, 6, 16]);
    let data = config
        .pack(&[&true, &false, &0x3F_u8, &0x1234_u16])
        .unwrap();
    assert_eq!(data, [0b1111_1101, 0x34, 0x12]);
    let values = config.unpack(&data).unwrap();
    let values: Vec<_> = values.into_iter().map(|(_, value)| value).collect();
    assert_eq!(values, [vec![1], vec![0], vec![0x3F], vec![0x34, 0x12]]);
    assert_eq!(config.unpack(&data[..2]), None);
}

#[test]
fn a_mapping_and_values_that_do_not_fit_are_refused() {
    let zero = 0_u64;
    let result = config(&[64, 1]).pack(&[&zero, &zero]);
    assert_eq!(result, Err(CanOpenError::MappingTooLong));
    let missing = config(&[8, 8]).pack(&[&1_u8]);
    assert!(matches!(missing, Err(CanOpenError::WrongType { .. })));
    let short = config(&[16]).pack(&[&1_u8]);
    assert!(matches!(short, Err(CanOpenError::WrongType { .. })));
}

proptest! {
    #[test]
    fn what_was_packed_is_unpacked(
        objects in prop::collection::vec((1_u8..=64, any::<u64>()), 0..=64),
    ) {
        let mut total = 0;
        let objects: Vec<_> = objects
            .into_iter()
            .take_while(|(bits, _)| {
                total += u32::from(*bits);
                total <= 64
            })
            .map(|(bits, value)| (bits, value & u64::MAX >> (64 - bits)))
            .collect();
        let (bits, values): (Vec<_>, Vec<_>) = objects.into_iter().unzip();
        let config = config(&bits);
        let references: Vec<_> = values.iter().map(|v| v as _).collect();
        let data = config.pack(&references).unwrap();
        let unpacked: Vec<_> = config
            .unpack(&data)
            .unwrap()
            .into_iter()
            .map(|(_, value)| {
                let mut bytes = [0; 8];
                bytes[..value.len()].copy_from_slice(&value);
                u64::from_le_bytes(bytes)
            })
            .collect();
        prop_assert_eq!(unpacked, values);
    }
}
