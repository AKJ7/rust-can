//! `CANopen` between others: what a master and a device send, and any data at all.

mod sim;

use canbus_canopen::{CanOpenDecoder, NmtCommand, SdoMode};
use canbus_core::decoder::{Confidence, Limits};
use canbus_core::{DataFrame, Decoder as _, Frame, Message, Timestamp, id};
use proptest::prelude::*;
use sim::{Sim, dictionary, ms};

const DATA: u16 = 0x2004;

fn msg(id: u16, data: &[u8]) -> Message {
    let frame = DataFrame::new(id::standard(id).unwrap(), data).unwrap();
    Message::new(frame.into(), Timestamp::ZERO)
}

fn text(decoder: &mut CanOpenDecoder, id: u16, data: &[u8]) -> Option<String> {
    let info = decoder.feed(&msg(id, data))?;
    Some(
        info.to_string()
            .strip_prefix("CANopen ")
            .unwrap()
            .to_owned(),
    )
}

fn payloads(decoder: &mut CanOpenDecoder, sim: &Sim) -> Vec<Vec<u8>> {
    let msgs = sim
        .log
        .iter()
        .map(|(_, f)| Message::new(f.clone(), Timestamp::ZERO));
    let infos: Vec<_> = msgs.map(|msg| decoder.feed(&msg).unwrap()).collect();
    infos.into_iter().filter_map(|info| info.payload).collect()
}

#[test]
fn texts() {
    let mut decoder = CanOpenDecoder::new();
    for (id, data, expected) in [
        (0x000, &[1, 0][..], "NMT start all nodes"),
        (0x000, &[0x81, 5], "NMT reset node 5"),
        (0x080, &[], "SYNC"),
        (0x080, &[7], "SYNC 7"),
        (
            0x085,
            &[0x10, 0x81, 0x11, 1, 2, 3, 4, 5],
            "emergency of node 5: error 8110, register 11, data 01 02 03 04 05",
        ),
        (0x100, &[0xE8, 3, 0, 0, 2, 0], "TIME day 2, 1000 ms"),
        (0x185, &[1, 2], "TPDO1 of node 5: 01 02"),
        (0x505, &[], "RPDO4 of node 5: "),
        (0x705, &[0], "heartbeat of node 5: boot-up"),
        (0x705, &[0xFF], "heartbeat of node 5: pre-operational"),
        (
            0x605,
            &[0x40, 0, 0x10, 0, 0, 0, 0, 0],
            "SDO to node 5: read 1000:00",
        ),
        (
            0x585,
            &[0x4F, 1, 0x10, 0, 0x11, 0, 0, 0],
            "SDO from node 5: read 1001:00 = 11 (1 B)",
        ),
        (
            0x585,
            &[0x80, 0, 0x20, 0, 0, 0, 2, 6],
            "SDO from node 5: abort of 2000:00: the object does not exist (0x06020000)",
        ),
        (
            0x585,
            &[0; 8],
            "SDO from node 5: part (no transfer in progress)",
        ),
        (
            0x7E5,
            &[4, 1, 0, 0, 0, 0, 0, 0],
            "LSS request: switch all (04) 01 00 00 00 00 00 00",
        ),
    ] {
        assert_eq!(text(&mut decoder, id, data).as_deref(), Some(expected));
    }
    for (id, data) in [
        (0x000, &[9, 0][..]),
        (0x705, &[1]),
        (0x705, &[]),
        (0x7FF, &[0]),
        (0x605, &[]),
    ] {
        assert_eq!(text(&mut decoder, id, data), None, "{id:03X}");
    }
}

#[test]
fn names_and_values_of_a_dictionary() {
    let mut decoder = CanOpenDecoder::new().with_dictionary(sim::id(5), dictionary());
    let name = dictionary().object(0x2000).unwrap().name.clone();
    let read = text(&mut decoder, 0x605, &[0x40, 0, 0x20, 0, 0, 0, 0, 0]);
    assert_eq!(read, Some(format!("SDO to node 5: read 2000:00 {name}")));
    // As the simulated devices have it: a value of 16 bits and one of 8.
    let info = decoder.feed(&msg(0x185, &[0xDC, 0x05, 0x07])).unwrap();
    let text = info.to_string();
    assert!(
        text.starts_with(&format!("CANopen TPDO1 of node 5: {name}=1500, ")),
        "{text}"
    );
    assert_eq!(info.confidence, Confidence::High);
    // Another node's
    let info = decoder.feed(&msg(0x186, &[0xDC, 0x05, 0x07])).unwrap();
    assert_eq!(info.to_string(), "CANopen TPDO1 of node 6: DC 05 07");
}

/// Writes data and reads it back; both with the decoder listening.
fn transfer(data: &[u8], mode: SdoMode, lose: impl FnMut(&Frame) -> bool + 'static) -> Sim {
    let mut sim = Sim::with_node(5, dictionary());
    sim.lose = Box::new(lose);
    let request = sim.master.write(sim::id(5), DATA, 0, &data.to_vec(), mode);
    sim.finish(request);
    let request = sim.master.read(sim::id(5), DATA, 0, mode);
    sim.finish(request);
    sim
}

#[test]
fn a_node_starts() {
    let mut sim = Sim::with_node(5, dictionary());
    sim.master.command(NmtCommand::Start, Some(sim::id(5)));
    sim.run(ms(100));
    let mut decoder = CanOpenDecoder::new();
    let frame = sim.log[0].1.clone();
    let info = decoder.feed(&Message::new(frame, Timestamp::ZERO)).unwrap();
    assert_eq!(info.to_string(), "CANopen NMT start node 5");
}

fn mode() -> impl Strategy<Value = SdoMode> {
    prop_oneof![Just(SdoMode::Normal), Just(SdoMode::Block)]
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]

    #[test]
    fn transfers_are_put_together(
        data in prop::collection::vec(any::<u8>(), 1..2000),
        mode in mode(),
    ) {
        let sim = transfer(&data, mode, |_| false);
        let mut decoder = CanOpenDecoder::new();
        prop_assert_eq!(payloads(&mut decoder, &sim), [data.clone(), data]);
        prop_assert_eq!(decoder.unfinished(), 0);
    }

    /// Those that the other side missed are sent again, and heard twice.
    #[test]
    fn repeated_segments(
        data in prop::collection::vec(any::<u8>(), 100..2000),
        lost in prop::collection::btree_set(3_u32..200, 0..5),
    ) {
        let mut count = 0;
        let sim = transfer(&data, SdoMode::Block, move |frame| {
            // Only segments, as others are not repeated
            let is_segment = matches!(frame.data(), [1..=0x3F, ..]);
            count += u32::from(is_segment);
            is_segment && lost.contains(&count)
        });
        let found = payloads(&mut CanOpenDecoder::new(), &sim);
        prop_assert!(found.iter().all(|f| *f == data), "{} of {}", found.len(), data.len());
        prop_assert!(!found.is_empty());
    }

    #[test]
    fn any_data(
        frames in prop::collection::vec((any::<u16>(), prop::collection::vec(any::<u8>(), 0..=8)), 0..300),
    ) {
        let limits = Limits::default().with_transfers(2).with_total_bytes(50);
        let mut decoder = CanOpenDecoder::with_limits(limits).with_dictionary(sim::id(5), dictionary());
        for (n, data) in frames {
            // Mostly SDO with a few nodes
            let id = match n % 4 {
                0 => n >> 5,
                kind => 0x584 + (kind % 2) * 0x80 + (n >> 8 & 3),
            };
            if let Some(info) = decoder.feed(&msg(id, &data)) {
                prop_assert!(!info.to_string().is_empty());
                info.fields();
            }
            prop_assert!(decoder.unfinished() <= 2);
        }
    }
}
