//! SDO transfers between a master and a device.

mod sim;

use std::sync::{Arc, Mutex};
use std::time::Duration;

use canbus_canopen::{
    AbortCode, CanOpenError, Data, MasterEvent, Node, NodeConfig, ObjectHandler, SdoMode,
};
use canbus_core::{DataFrame, Frame, IdExt as _, StandardId};
use proptest::prelude::*;
use sim::{Sim, dictionary, id, ms};

type Outcome = Result<Vec<u8>, CanOpenError>;

fn read(sim: &mut Sim, index: u16, subindex: u8, mode: SdoMode) -> Outcome {
    let request = sim.master.read(id(5), index, subindex, mode);
    match sim.finish(request) {
        MasterEvent::SdoDone(_, result) => result,
        other => panic!("{other:?}"),
    }
}

fn write(sim: &mut Sim, index: u16, subindex: u8, value: &impl Data, mode: SdoMode) -> Outcome {
    let request = sim.master.write(id(5), index, subindex, value, mode);
    match sim.finish(request) {
        MasterEvent::SdoDone(_, result) => result,
        other => panic!("{other:?}"),
    }
}

fn code(result: Outcome) -> AbortCode {
    match result {
        Err(CanOpenError::Aborted { code, .. }) => code,
        other => panic!("{other:?}"),
    }
}

fn pattern(len: usize) -> Vec<u8> {
    (0..len)
        .map(|i| (i * 7 + i / 251).to_le_bytes()[0])
        .collect()
}

/// The first byte and identifier of an SDO frame.
fn command(frame: &Frame) -> Option<(u32, u8)> {
    match frame {
        Frame::Data(f) => Some((f.id().as_raw(), *f.data().first()?)),
        _ => None,
    }
}

#[test]
fn short_values_take_two_frames_with_the_bytes_of_the_standard() {
    let mut sim = Sim::with_node(5, dictionary());
    assert_eq!(
        read(&mut sim, 0x2000, 0, SdoMode::Normal),
        Ok(vec![0xDC, 5])
    );
    assert_eq!(sim.sent(0x605), [[0x40, 0, 0x20, 0, 0, 0, 0, 0]]);
    assert_eq!(sim.sent(0x585), [[0x4B, 0, 0x20, 0, 0xDC, 5, 0, 0]]);
    sim.clear();
    write(&mut sim, 0x2000, 0, &0x1234_u16, SdoMode::Normal).unwrap();
    assert_eq!(sim.sent(0x605), [[0x2B, 0, 0x20, 0, 0x34, 0x12, 0, 0]]);
    assert_eq!(sim.sent(0x585), [[0x60, 0, 0x20, 0, 0, 0, 0, 0]]);
    assert_eq!(sim.nodes[0].get::<u16>(0x2000, 0), Some(0x1234));
}

#[test]
fn long_values_take_segments_with_the_bytes_of_the_standard() {
    let mut sim = Sim::with_node(5, dictionary());
    let name = "0123456789".to_string();
    write(&mut sim, 0x2003, 0, &name, SdoMode::Normal).unwrap();
    let sent = sim.sent(0x605);
    assert_eq!(sent[0], [0x21, 3, 0x20, 0, 10, 0, 0, 0]);
    assert_eq!(sent[1], *b"\x000123456");
    assert_eq!(sent[2], *b"\x19789\0\0\0\0");
    assert_eq!(sim.sent(0x585)[2][0], 0x30);
    let data = read(&mut sim, 0x2003, 0, SdoMode::Normal);
    assert_eq!(data, Ok(name.into_bytes()));
}

#[test]
fn values_of_all_lengths_arrive_in_both_modes() {
    let mut sim = Sim::with_node(5, dictionary());
    let lengths = (0..=30).chain([888, 889, 890, 1778, 5000]);
    for (len, mode) in lengths.flat_map(|l| [(l, SdoMode::Normal), (l, SdoMode::Block)]) {
        let data = pattern(len);
        write(&mut sim, 0x2004, 0, &data, mode).unwrap();
        assert_eq!(read(&mut sim, 0x2004, 0, mode), Ok(data), "{len} {mode:?}");
        sim.clear();
    }
}

#[test]
fn blocks_have_the_bytes_of_the_standard() {
    let mut sim = Sim::with_node(5, dictionary());
    write(&mut sim, 0x2004, 0, b"123456789", SdoMode::Block).unwrap();
    let sent = sim.sent(0x605);
    assert_eq!(sent[0], [0xC6, 4, 0x20, 0, 9, 0, 0, 0]);
    assert_eq!(sent[1], *b"\x011234567");
    assert_eq!(sent[2], *b"\x8289\0\0\0\0\0");
    // 5 unused bytes, and the CRC.
    assert_eq!(sent[3], [0xD5, 0xC3, 0x31, 0, 0, 0, 0, 0]);
    let answers = sim.sent(0x585);
    assert_eq!(answers[0], [0xA4, 4, 0x20, 0, 127, 0, 0, 0]);
    assert_eq!(answers[1], [0xA2, 2, 127, 0, 0, 0, 0, 0]);
    assert_eq!(answers[2][0], 0xA1);
}

#[test]
fn blocks_are_faster_than_segments() {
    let mut sim = Sim::with_node(5, dictionary());
    write(&mut sim, 0x2004, 0, &pattern(7000), SdoMode::Block).unwrap();
    // 1000 segments in 8 blocks.
    assert!(sim.log.len() < 1020, "{} frames", sim.log.len());
}

#[test]
fn lost_segments_of_a_block_are_repeated() {
    for lost in [1, 2, 50, 126] {
        for (sender, mode) in [(0x605, "write"), (0x585, "read")] {
            let mut sim = Sim::with_node(5, dictionary());
            let data = pattern(2000);
            if mode == "read" {
                write(&mut sim, 0x2004, 0, &data, SdoMode::Block).unwrap();
            }
            let mut left = 1;
            // Only the segments have such a small first byte.
            sim.lose = Box::new(move |frame| {
                let hit = command(frame) == Some((sender, lost)) && left > 0;
                left -= i32::from(hit);
                hit
            });
            if mode == "write" {
                write(&mut sim, 0x2004, 0, &data, SdoMode::Block).unwrap();
                sim.lose = Box::new(|_| false);
            }
            let result = read(&mut sim, 0x2004, 0, SdoMode::Block);
            assert_eq!(result, Ok(data), "{mode} {lost}");
        }
    }
}

#[test]
fn a_lost_frame_ends_in_a_timeout_on_both_sides_and_the_next_transfer_works() {
    for mode in [SdoMode::Normal, SdoMode::Block] {
        for lost in 0..12 {
            let mut sim = Sim::with_node(5, dictionary());
            let data = pattern(20);
            let mut count = 0;
            sim.lose = Box::new(move |_| {
                count += 1;
                count == lost + 1
            });
            let result = write(&mut sim, 0x2004, 0, &data, mode);
            assert!(
                matches!(
                    result,
                    Ok(_) | Err(CanOpenError::Timeout | CanOpenError::Aborted { .. })
                ),
                "{mode:?} {lost}: {result:?}"
            );
            sim.lose = Box::new(|_| false);
            sim.run(ms(3000));
            write(&mut sim, 0x2004, 0, &data, mode).unwrap();
            assert_eq!(read(&mut sim, 0x2004, 0, mode), Ok(data));
            assert_eq!(sim.nodes[0].next_wakeup(), None);
            assert_eq!(sim.master.next_wakeup(), None);
        }
    }
}

#[test]
fn a_node_that_is_not_there_times_out() {
    let mut sim = Sim::new([]);
    let start = sim.now;
    let result = read(&mut sim, 0x1000, 0, SdoMode::Normal);
    assert_eq!(result, Err(CanOpenError::Timeout));
    assert_eq!(sim.now, start + ms(500));
    // The abort is sent, too.
    sim.run(Duration::ZERO);
    assert_eq!(sim.sent(0x605)[1], [0x80, 0, 0x10, 0, 0, 0, 4, 5]);
}

#[test]
fn the_device_says_why_it_refuses() {
    let mut sim = Sim::with_node(5, dictionary());
    let sim = &mut sim;
    let normal = SdoMode::Normal;
    for mode in [SdoMode::Normal, SdoMode::Block] {
        assert_eq!(code(read(sim, 0x3000, 0, mode)), AbortCode::NO_OBJECT);
        assert_eq!(code(read(sim, 0x2000, 1, mode)), AbortCode::NO_SUBINDEX);
        assert_eq!(code(read(sim, 0x2006, 0, mode)), AbortCode::WRITE_ONLY);
        let result = write(sim, 0x2005, 0, &1_u32, mode);
        assert_eq!(code(result), AbortCode::READ_ONLY);
        let result = write(sim, 0x2000, 0, &1_u32, mode);
        assert_eq!(code(result), AbortCode::TOO_LONG);
        let result = write(sim, 0x2000, 0, &1_u8, mode);
        assert_eq!(code(result), AbortCode::TOO_SHORT);
        let result = write(sim, 0x2002, 0, &11_i16, mode);
        assert_eq!(code(result), AbortCode::VALUE_TOO_HIGH);
        let result = write(sim, 0x2002, 0, &-11_i16, mode);
        assert_eq!(code(result), AbortCode::VALUE_TOO_LOW);
        write(sim, 0x2002, 0, &-10_i16, mode).unwrap();
        let result = write(sim, 0x2004, 0, &vec![0; (1 << 20) + 1], mode);
        assert_eq!(code(result), AbortCode::OUT_OF_MEMORY);
    }
    // Nothing is in the history yet.
    assert_eq!(code(read(sim, 0x1003, 1, normal)), AbortCode::NO_DATA);
}

#[test]
fn after_an_abort_no_more_segments_are_sent() {
    let mut sim = Sim::with_node(5, dictionary());
    let request = sim
        .master
        .write(id(5), 0x2004, 0, &pattern(3000), SdoMode::Block);
    let now = sim.now;
    let start = sim.master.poll_transmit(now).unwrap();
    sim.nodes[0].on_frame(&start, now);
    let answer = sim.nodes[0].poll_transmit(now).unwrap();
    sim.master.on_frame(&answer, now);
    for number in 1..=3 {
        let segment = sim.master.poll_transmit(now).unwrap();
        assert_eq!(command(&segment), Some((0x605, number)));
    }
    let abort = [0x80, 4, 0x20, 0, 0, 0, 0, 8];
    let abort = DataFrame::new(StandardId::new(0x585).unwrap(), &abort).unwrap();
    sim.master.on_frame(&abort.into(), sim.now);
    assert_eq!(sim.master.poll_transmit(sim.now), None);
    assert!(matches!(
        sim.master.poll_event(),
        Some(MasterEvent::SdoDone(id, Err(CanOpenError::Aborted { .. }))) if id == request
    ));
}

#[test]
fn an_answer_that_was_not_sent_yet_is_dropped_after_an_abort() {
    let mut sim = Sim::with_node(5, dictionary());
    let now = sim.now;
    let request = |first| {
        let data = [first, 0, 0x20, 0, 0, 0, 0, 0];
        DataFrame::new(StandardId::new(0x605).unwrap(), &data).unwrap()
    };
    sim.nodes[0].on_frame(&request(0x40).into(), now);
    sim.nodes[0].on_frame(&request(0x80).into(), now);
    assert_eq!(sim.nodes[0].poll_transmit(now), None);
}

#[test]
fn transfers_with_one_server_wait_for_each_other_and_with_several_do_not() {
    let node = |raw| Node::new(Some(id(raw)), dictionary(), NodeConfig::default()).unwrap();
    let mut sim = Sim::new([node(5), node(6)]);
    sim.run(ms(1));
    let requests = [5, 5, 6, 6].map(|n| {
        let data = [n; 100];
        sim.master.write(id(n), 0x2004, 0, &data, SdoMode::Normal)
    });
    for request in requests {
        let done = sim.finish(request);
        assert!(matches!(done, MasterEvent::SdoDone(_, Ok(_))), "{done:?}");
    }
    let first_of_6 = sim
        .log
        .iter()
        .position(|(_, f)| command(f) == Some((0x606, 0x21)));
    let last_of_5 = sim
        .log
        .iter()
        .rposition(|(_, f)| command(f).is_some_and(|c| c.0 == 0x605));
    assert!(first_of_6 < last_of_5);
}

#[derive(Clone, Default)]
struct Handler(Arc<Mutex<Written>>);

type Written = Vec<(u16, Vec<u8>)>;

impl ObjectHandler for Handler {
    fn read(&mut self, index: u16, _: u8) -> Option<Result<Vec<u8>, AbortCode>> {
        match index {
            0x2000 => Some(Ok(vec![1, 2])),
            0x2001 => Some(Err(AbortCode::DEVICE_STATE)),
            _ => None,
        }
    }

    fn write(&mut self, index: u16, _: u8, data: &[u8]) -> Result<(), AbortCode> {
        if index == 0x2000 {
            return Err(AbortCode::LOCAL_CONTROL);
        }
        self.0.lock().unwrap().push((index, data.to_vec()));
        Ok(())
    }
}

#[test]
fn a_handler_can_replace_and_refuse_values() {
    let handler = Handler::default();
    let node = Node::new(Some(id(5)), dictionary(), NodeConfig::default()).unwrap();
    let mut sim = Sim::new([node.with_handler(handler.clone())]);
    sim.run(ms(1));
    let normal = SdoMode::Normal;
    assert_eq!(read(&mut sim, 0x2000, 0, normal), Ok(vec![1, 2]));
    let result = read(&mut sim, 0x2001, 0, normal);
    assert_eq!(code(result), AbortCode::DEVICE_STATE);
    let result = write(&mut sim, 0x2000, 0, &1_u16, normal);
    assert_eq!(code(result), AbortCode::LOCAL_CONTROL);
    write(&mut sim, 0x2001, 0, &9_u8, normal).unwrap();
    assert_eq!(*handler.0.lock().unwrap(), [(0x2001, vec![9])]);
}

proptest! {
    #[test]
    fn any_data_arrives_even_if_segments_get_lost(
        data in prop::collection::vec(any::<u8>(), 0..3000),
        lost in prop::collection::btree_set(0_usize..450, 0..6),
    ) {
        let mut sim = Sim::with_node(5, dictionary());
        let mut count = 0;
        // The end of the last block can't be missed, or nothing is repeated.
        sim.lose = Box::new(move |frame| {
            let is_segment = command(frame).is_some_and(|(id, c)| id == 0x605 && (1..127).contains(&c));
            count += usize::from(is_segment);
            is_segment && lost.contains(&count)
        });
        write(&mut sim, 0x2004, 0, &data, SdoMode::Block).unwrap();
        sim.lose = Box::new(|_| false);
        prop_assert_eq!(read(&mut sim, 0x2004, 0, SdoMode::Normal), Ok(data));
    }

    #[test]
    fn garbage_does_no_harm(
        frames in prop::collection::vec((0_u16..0x800, prop::collection::vec(any::<u8>(), 0..=8)), 0..200),
        sdo in prop::collection::vec((any::<bool>(), any::<[u8; 8]>()), 0..100),
    ) {
        let mut sim = Sim::with_node(5, dictionary());
        let sdo = sdo.into_iter().map(|(to_node, data)| {
            (if to_node { 0x605 } else { 0x585 }, data.to_vec())
        });
        sim.master.read(id(5), 0x2004, 0, SdoMode::Block);
        for (raw, data) in frames.into_iter().chain(sdo) {
            let raw = StandardId::new(raw).unwrap();
            sim.inject(DataFrame::new(raw, &data).unwrap());
            sim.run(ms(1));
        }
        sim.run(ms(5000));
    }
}
