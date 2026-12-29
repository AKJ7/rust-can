//! A device's services, by the frames that it sends.

mod sim;

use canbus_canopen::{
    AbortCode, Access, CanOpenError, DataType, Emergency, Entry, Mapping, MasterEvent, NmtCommand,
    NmtState, Node, NodeConfig, NodeEvent, SdoMode, TimeOfDay, error_code,
};
use canbus_core::{DataFrame, Frame, Id, RemoteFrame, StandardId};
use sim::{Sim, dictionary, id, ms};

fn data(raw: u16, data: &[u8]) -> Frame {
    DataFrame::new(standard(raw), data).unwrap().into()
}

fn remote(raw: u16) -> Frame {
    RemoteFrame::new(standard(raw), 1).unwrap().into()
}

fn standard(raw: u16) -> Id {
    StandardId::new(raw).unwrap().into()
}

/// A node that has started, is operational, and has these values.
fn operational(changes: &[(u16, u8, u32)]) -> Sim {
    let mut objects = dictionary();
    for &(index, subindex, value) in changes {
        let entry = objects.get_mut(index, subindex).unwrap();
        let len = entry.value.len();
        entry.value = value.to_le_bytes()[..len].to_vec();
    }
    let mut sim = Sim::with_node(5, objects);
    sim.master.command(NmtCommand::Start, None);
    sim.run(ms(0));
    assert_eq!(sim.nodes[0].state(), NmtState::Operational);
    sim
}

#[test]
fn a_node_reports_that_it_started_and_then_waits_for_the_master() {
    let node = Node::new(Some(id(5)), dictionary(), NodeConfig::default()).unwrap();
    let mut sim = Sim::new([node]);
    sim.run(ms(10_000));
    assert_eq!(sim.log.len(), 1);
    assert_eq!(sim.sent(0x705), [[0]]);
    assert_eq!(sim.events, [MasterEvent::BootUp(id(5))]);
    assert_eq!(sim.nodes[0].state(), NmtState::PreOperational);
    assert_eq!(sim.nodes[0].next_wakeup(), None);
}

#[test]
fn a_node_can_start_by_itself() {
    let config = NodeConfig {
        start_operational: true,
        ..NodeConfig::default()
    };
    let mut sim = Sim::new([Node::new(Some(id(5)), dictionary(), config).unwrap()]);
    sim.run(ms(1));
    assert_eq!(sim.nodes[0].state(), NmtState::Operational);
}

#[test]
fn a_dictionary_without_the_mandatory_objects_is_refused() {
    let mut objects = dictionary();
    objects.remove(0x1018);
    let result = Node::new(Some(id(5)), objects, NodeConfig::default());
    assert!(matches!(result, Err(CanOpenError::InvalidConfig(_))));
}

#[test]
fn the_master_controls_the_state_of_one_node_or_all() {
    let mut sim = Sim::with_node(5, dictionary());
    sim.master.command(NmtCommand::Start, Some(id(6)));
    sim.run(ms(0));
    assert_eq!(sim.nodes[0].state(), NmtState::PreOperational);
    sim.master.command(NmtCommand::Start, Some(id(5)));
    sim.run(ms(0));
    assert_eq!(sim.nodes[0].state(), NmtState::Operational);
    assert_eq!(sim.sent(0), [[1, 6], [1, 5]]);
    sim.master.command(NmtCommand::Stop, None);
    sim.run(ms(0));
    assert_eq!(sim.nodes[0].state(), NmtState::Stopped);
    // It doesn't answer now.
    let request = sim.master.read(id(5), 0x1000, 0, SdoMode::Normal);
    let done = sim.finish(request);
    assert_eq!(
        done,
        MasterEvent::SdoDone(request, Err(CanOpenError::Timeout))
    );
    assert_eq!(sim.sent(0x585), [[0_u8; 0]; 0]);
    sim.master.command(NmtCommand::EnterPreOperational, None);
    sim.run(ms(0));
    let request = sim.master.read(id(5), 0x1000, 0, SdoMode::Normal);
    let done = sim.finish(request);
    assert!(matches!(done, MasterEvent::SdoDone(_, Ok(_))));
}

#[test]
fn a_reset_brings_back_the_initial_values_of_what_was_reset() {
    let mut sim = Sim::with_node(5, dictionary());
    for (command, speed) in [
        (NmtCommand::ResetCommunication, 9_u16),
        (NmtCommand::ResetNode, 1500),
    ] {
        sim.nodes[0].set(0x2000, 0, &9_u16).unwrap();
        sim.nodes[0].set(0x1017, 0, &100_u16).unwrap();
        sim.run(ms(0));
        sim.clear();
        sim.master.command(command, None);
        sim.run(ms(1000));
        assert_eq!(sim.nodes[0].get(0x2000, 0), Some(speed));
        assert_eq!(sim.nodes[0].get(0x1017, 0), Some(0_u16));
        assert_eq!(sim.sent(0x705), [[0]]);
        let application = command == NmtCommand::ResetNode;
        assert!(sim.node_events[0].contains(&NodeEvent::Reset { application }));
    }
}

#[test]
fn heartbeats_come_as_often_as_configured_and_tell_the_state() {
    let mut sim = Sim::with_node(5, dictionary());
    let start = sim.now;
    let request = sim
        .master
        .write(id(5), 0x1017, 0, &100_u16, SdoMode::Normal);
    sim.finish(request);
    sim.run(ms(350));
    assert_eq!(sim.times(0x705, start), [100, 200, 300]);
    assert_eq!(sim.sent(0x705)[0], [0x7F]);
    sim.master.command(NmtCommand::Start, None);
    sim.run(ms(100));
    assert_eq!(sim.sent(0x705)[3], [5]);
    let state = MasterEvent::StateChanged(id(5), NmtState::Operational);
    assert!(sim.events.contains(&state));
    assert_eq!(sim.master.state(id(5)), Some(NmtState::Operational));
}

#[test]
fn a_lost_heartbeat_is_reported_by_the_master_and_by_other_nodes() {
    let node = |raw, index, sub, value: u32| {
        let mut objects = dictionary();
        let entry = objects.get_mut(index, sub).unwrap();
        let len = entry.value.len();
        entry.value = value.to_le_bytes()[..len].to_vec();
        Node::new(Some(id(raw)), objects, NodeConfig::default()).unwrap()
    };
    let mut sim = Sim::new([
        node(5, 0x1017, 0, 100),
        node(6, 0x1016, 1, 0x0005_0000 + 250),
    ]);
    sim.run(ms(0));
    sim.master.watch(id(5), Some(ms(250)));
    sim.master.command(NmtCommand::Start, None);
    sim.run(ms(1000));
    sim.clear();
    sim.lose = Box::new(|f| matches!(f, Frame::Data(f) if f.id() == standard(0x705)));
    sim.run(ms(1000));
    assert!(sim.events.contains(&MasterEvent::Lost(id(5))));
    assert_eq!(sim.master.state(id(5)), None);
    assert!(sim.node_events[1].contains(&NodeEvent::HeartbeatLost(id(5))));
    // 1029 says to leave the operational state.
    assert_eq!(sim.nodes[1].state(), NmtState::PreOperational);
    assert_eq!(sim.sent(0x86), [[0x30, 0x81, 0x11, 0, 0, 0, 0, 0]]);
    assert_eq!(sim.nodes[1].get::<u8>(0x1001, 0), Some(0x11));
    sim.clear();
    sim.lose = Box::new(|_| false);
    sim.run(ms(200));
    assert!(sim.node_events[1].contains(&NodeEvent::HeartbeatBack(id(5))));
    assert_eq!(sim.sent(0x86), [[0; 8]]);
    assert_eq!(sim.master.state(id(5)), Some(NmtState::Operational));
}

#[test]
fn guarding_notices_when_either_side_is_gone() {
    let mut objects = dictionary();
    objects.get_mut(0x100C, 0).unwrap().value = vec![100, 0];
    objects.get_mut(0x100D, 0).unwrap().value = vec![3];
    let mut sim = Sim::with_node(5, objects);
    let now = sim.now;
    sim.master.guard(id(5), Some(ms(100)), 3, now);
    sim.run(ms(1000));
    // The toggle bit changes every time.
    assert_eq!(sim.sent(0x705)[..3], [[0x7F], [0xFF], [0x7F]]);
    assert_eq!(sim.master.state(id(5)), Some(NmtState::PreOperational));
    assert!(!sim.events.contains(&MasterEvent::Lost(id(5))));
    // A node that starts over starts over with the toggle bit.
    sim.master.command(NmtCommand::ResetNode, None);
    sim.run(ms(1000));
    assert!(!sim.events.contains(&MasterEvent::Lost(id(5))));
    // One lost answer is no reason to worry.
    let mut lost = false;
    sim.lose =
        Box::new(move |f| matches!(f, Frame::Data(_)) && !std::mem::replace(&mut lost, true));
    sim.run(ms(1000));
    assert!(!sim.events.contains(&MasterEvent::Lost(id(5))));
    // Answers get lost …
    sim.lose = Box::new(|f| matches!(f, Frame::Data(_)));
    sim.run(ms(1000));
    assert!(sim.events.contains(&MasterEvent::Lost(id(5))));
    assert!(!sim.node_events[0].contains(&NodeEvent::GuardingLost));
    // … or requests.
    let now = sim.now;
    sim.master.guard(id(5), None, 3, now);
    sim.run(ms(1000));
    assert!(sim.node_events[0].contains(&NodeEvent::GuardingLost));
    assert_eq!(
        sim.nodes[0].errors().collect::<Vec<_>>(),
        [error_code::HEARTBEAT]
    );
}

#[test]
fn a_changed_object_is_sent_but_not_more_often_than_allowed() {
    // 50 ms inhibit time.
    let mut sim = operational(&[(0x1800, 3, 500)]);
    let start = sim.now;
    // Once at the beginning, so that the others know the values.
    assert_eq!(sim.sent(0x185), [[0xDC, 5, 1]]);
    sim.clear();
    for speed in 1..=10_u16 {
        sim.nodes[0].set(0x2000, 0, &speed).unwrap();
        sim.run(ms(10));
    }
    sim.run(ms(1000));
    assert_eq!(sim.times(0x185, start), [50, 100]);
    assert_eq!(sim.sent(0x185), [[5, 0, 1], [10, 0, 1]]);
    sim.clear();
    // The same value again is no change.
    sim.nodes[0].set(0x2000, 0, &10_u16).unwrap();
    sim.run(ms(1000));
    assert_eq!(sim.log, []);
    sim.nodes[0].trigger_pdo(1).unwrap();
    sim.run(ms(0));
    assert_eq!(sim.sent(0x185).len(), 1);
    assert_eq!(sim.nodes[0].trigger_pdo(2), Err(CanOpenError::NoSuchPdo(2)));
}

#[test]
fn an_event_timer_sends_without_changes() {
    let mut sim = operational(&[(0x1800, 5, 100)]);
    let start = sim.now;
    sim.run(ms(350));
    assert_eq!(sim.times(0x185, start), [0, 100, 200, 300]);
}

#[test]
fn synchronous_pdos_are_sent_after_every_so_many_syncs() {
    for (transmission_type, expected) in [(1, 6), (2, 3), (3, 2)] {
        let mut sim = operational(&[(0x1800, 2, transmission_type)]);
        let now = sim.now;
        sim.master.sync(Some(ms(10)), None, now).unwrap();
        sim.run(ms(55));
        assert_eq!(sim.sent(0x80).len(), 6);
        assert_eq!(sim.sent(0x185).len(), expected, "{transmission_type}");
    }
}

#[test]
fn an_acyclic_synchronous_pdo_waits_for_a_change_and_a_sync() {
    let mut sim = operational(&[(0x1800, 2, 0)]);
    sim.master.send_sync();
    sim.run(ms(1));
    sim.clear();
    sim.master.send_sync();
    sim.run(ms(1));
    assert_eq!(sim.sent(0x185), [[0_u8; 0]; 0]);
    sim.nodes[0].set(0x2000, 0, &7_u16).unwrap();
    sim.run(ms(1));
    assert_eq!(sim.sent(0x185), [[0_u8; 0]; 0]);
    sim.master.send_sync();
    sim.run(ms(1));
    assert_eq!(sim.sent(0x185), [[7, 0, 1]]);
}

#[test]
fn a_sync_counter_says_which_node_starts_when() {
    // Every fourth SYNC, from the one with counter 3 on.
    let mut sim = operational(&[(0x1800, 2, 4), (0x1800, 6, 3), (0x1019, 0, 8)]);
    let start = sim.now;
    sim.master.sync(Some(ms(10)), Some(8), start).unwrap();
    sim.run(ms(115));
    assert_eq!(sim.sent(0x80)[..9].concat(), [1, 2, 3, 4, 5, 6, 7, 8, 1]);
    assert_eq!(sim.times(0x185, start), [20, 60, 100]);
    assert!(sim.master.sync(Some(ms(0)), None, start).is_err());
    assert!(sim.master.sync(Some(ms(1)), Some(1), start).is_err());
}

#[test]
fn a_node_can_send_sync_itself() {
    let mut sim = operational(&[
        (0x1005, 0, 0x4000_0080),
        (0x1006, 0, 20_000),
        (0x1800, 2, 1),
    ]);
    let start = sim.now;
    sim.run(ms(70));
    assert_eq!(sim.times(0x80, start), [20, 40, 60]);
    assert_eq!(sim.sent(0x185).len(), 3);
    assert!(sim.events.contains(&MasterEvent::Sync(None)));
}

#[test]
fn a_received_pdo_changes_its_objects() {
    let mut sim = operational(&[]);
    sim.inject(data(0x205, &[0x34, 0x12, 9]));
    assert_eq!(sim.nodes[0].get(0x2000, 0), Some(0x1234_u16));
    assert_eq!(sim.nodes[0].get(0x2001, 0), Some(9_u8));
    assert!(sim.node_events[0].contains(&NodeEvent::PdoReceived(1)));
    // The objects are also in the PDO that it sends.
    assert_eq!(sim.sent(0x185).last().unwrap(), &[0x34, 0x12, 9]);
    // Not in another state.
    sim.master.command(NmtCommand::EnterPreOperational, None);
    sim.run(ms(0));
    sim.inject(data(0x205, &[0, 0, 0]));
    assert_eq!(sim.nodes[0].get(0x2000, 0), Some(0x1234_u16));
}

#[test]
fn a_received_synchronous_pdo_waits_for_the_sync() {
    let mut sim = operational(&[(0x1400, 2, 1)]);
    sim.inject(data(0x205, &[1, 0, 9]));
    assert_eq!(sim.nodes[0].get(0x2000, 0), Some(1500_u16));
    sim.master.send_sync();
    sim.run(ms(0));
    assert_eq!(sim.nodes[0].get(0x2000, 0), Some(1_u16));
}

#[test]
fn a_received_pdo_that_is_too_short_or_late_is_an_error() {
    let mut sim = operational(&[(0x1400, 5, 100)]);
    sim.clear();
    sim.inject(data(0x205, &[1, 0]));
    assert_eq!(sim.nodes[0].get(0x2000, 0), Some(1500_u16));
    assert_eq!(sim.sent(0x85), [[0x10, 0x82, 0x11, 1, 0, 0, 0, 0]]);
    sim.inject(data(0x205, &[1, 0, 9]));
    assert_eq!(sim.sent(0x85).len(), 2);
    sim.run(ms(1000));
    assert!(sim.node_events[0].contains(&NodeEvent::PdoTimeout(1)));
    assert_eq!(sim.sent(0x85)[2][..2], [0x50, 0x82]);
}

#[test]
fn a_remote_frame_asks_for_a_pdo_if_that_is_allowed() {
    // Without bit 30.
    let mut sim = operational(&[(0x1800, 1, 0x180), (0x1800, 2, 253)]);
    assert_eq!(sim.sent(0x185), [[0_u8; 0]; 0]);
    sim.inject(remote(0x185));
    assert_eq!(sim.sent(0x185).len(), 1);
    let mut sim = operational(&[(0x1800, 2, 253)]);
    sim.inject(remote(0x185));
    assert_eq!(sim.sent(0x185), [[0_u8; 0]; 0]);
}

#[test]
fn a_multiplexed_pdo_goes_to_an_object_by_its_address_or_source() {
    // The first node sends with both kinds, the second receives with both.
    let mut objects = dictionary();
    for (index, sub, value) in [(0x1A00, 0, 255), (0x1A01, 0, 254)] {
        objects.get_mut(index, sub).unwrap().value = vec![value];
    }
    let sender = Node::new(Some(id(5)), objects, NodeConfig::default()).unwrap();
    let mut objects = dictionary();
    let settings = [(0x1600, 0, vec![255]), (0x1601, 0, vec![254])];
    let ids = [
        (0x1400, 1, vec![0x85, 1, 0, 0]),
        (0x1401, 1, vec![0x85, 2, 0, 0]),
    ];
    for (index, sub, value) in settings.into_iter().chain(ids) {
        let entry = objects.get_mut(index, sub).unwrap();
        entry.value = value;
        entry.adds_node_id = false;
    }
    // Object 2000:0 of node 5 goes to 2001:0: one object from sub-index 0.
    let list = [5, 0, 0, 0x20, 0, 1, 0x20, 1];
    let entry = Entry::new("List", DataType::Unsigned64, Access::ReadWrite, &list);
    objects.add_array(0x1FD0, "Object dispatching list", [entry]);
    let receiver = Node::new(Some(id(6)), objects, NodeConfig::default()).unwrap();
    let mut sim = Sim::new([sender, receiver]);
    let refused = sim.nodes[0].send_multiplexed_pdo(1, None, 0x2000, 0);
    assert_eq!(refused, Err(CanOpenError::NoSuchPdo(1)));
    sim.run(ms(0));
    let refused = sim.nodes[0].send_multiplexed_pdo(1, None, 0x2000, 0);
    assert_eq!(refused, Err(CanOpenError::WrongState));
    sim.master.command(NmtCommand::Start, None);
    sim.run(ms(0));

    sim.nodes[0].set(0x2000, 0, &0x0102_u16).unwrap();
    sim.nodes[0]
        .send_multiplexed_pdo(1, Some(id(7)), 0x2000, 0)
        .unwrap();
    sim.run(ms(0));
    assert_eq!(sim.nodes[1].get(0x2000, 0), Some(1500_u16));
    sim.nodes[0]
        .send_multiplexed_pdo(1, Some(id(6)), 0x2000, 0)
        .unwrap();
    sim.run(ms(0));
    assert_eq!(sim.sent(0x185)[1], [0x86, 0, 0x20, 0, 2, 1, 0, 0]);
    assert_eq!(sim.nodes[1].get(0x2000, 0), Some(0x0102_u16));
    sim.nodes[0]
        .send_multiplexed_pdo(2, None, 0x2000, 0)
        .unwrap();
    sim.run(ms(0));
    assert_eq!(sim.sent(0x285), [[5, 0, 0x20, 0, 2, 1, 0, 0]]);
    assert_eq!(sim.nodes[1].get(0x2001, 0), Some(2_u8));
}

#[test]
fn a_mapping_can_only_be_changed_while_the_pdo_is_off_and_must_fit() {
    let mut sim = operational(&[]);
    let mut write = |index, subindex, value: &[u8]| {
        sim.nodes[0].write_as_remote(index, subindex, &value.to_vec())
    };
    let mapped = |m: Mapping| m.as_raw().to_le_bytes();
    let speed = mapped(Mapping::new(0x2000, 0, 16));
    assert_eq!(write(0x1A00, 0, &[0]), Err(AbortCode::UNSUPPORTED_ACCESS));
    let changed = [0x86, 1, 0, 0x40];
    assert_eq!(write(0x1800, 1, &changed), Err(AbortCode::INVALID_VALUE));
    write(0x1800, 1, &[0x85, 1, 0, 0xC0]).unwrap();
    assert_eq!(write(0x1A00, 1, &speed), Err(AbortCode::UNSUPPORTED_ACCESS));
    write(0x1A00, 0, &[0]).unwrap();
    let unknown = mapped(Mapping::new(0x3000, 0, 16));
    assert_eq!(write(0x1A00, 1, &unknown), Err(AbortCode::NO_OBJECT));
    let wrong_length = mapped(Mapping::new(0x2000, 0, 8));
    assert_eq!(
        write(0x1A00, 1, &wrong_length),
        Err(AbortCode::NOT_MAPPABLE)
    );
    let not_mappable = mapped(Mapping::new(0x2005, 0, 32));
    assert_eq!(
        write(0x1A00, 1, &not_mappable),
        Err(AbortCode::NOT_MAPPABLE)
    );
    for sub in 1..=5 {
        write(0x1A00, sub, &speed).unwrap();
    }
    assert_eq!(write(0x1A00, 0, &[5]), Err(AbortCode::PDO_LENGTH));
    write(0x1A00, 0, &[4]).unwrap();
    write(0x1800, 1, &changed).unwrap();
    // An identifier that is kept for something else.
    write(0x1801, 1, &[0, 0, 0, 0x80]).unwrap();
    assert_eq!(
        write(0x1801, 1, &[1, 6, 0, 0]),
        Err(AbortCode::INVALID_VALUE)
    );
    sim.run(ms(0));
    assert_eq!(sim.sent(0x186), [[0xDC, 5, 0xDC, 5, 0xDC, 5, 0xDC, 5]]);
}

#[test]
fn errors_are_reported_once_and_kept_in_the_history() {
    let mut sim = Sim::with_node(5, dictionary());
    for _ in 0..2 {
        sim.nodes[0].raise_error(error_code::TEMPERATURE, 8, [1, 2, 3, 4, 5]);
    }
    sim.nodes[0].raise_error(error_code::VOLTAGE, 4, [0; 5]);
    sim.run(ms(1));
    assert_eq!(sim.sent(0x85)[0], [0, 0x40, 9, 1, 2, 3, 4, 5]);
    assert_eq!(sim.sent(0x85).len(), 2);
    let emergency = Emergency {
        code: error_code::VOLTAGE,
        register: 0x0D,
        data: [0; 5],
    };
    assert!(
        sim.events
            .contains(&MasterEvent::Emergency(id(5), emergency))
    );
    assert_eq!(sim.nodes[0].get(0x1003, 0), Some(2_u8));
    assert_eq!(sim.nodes[0].get(0x1003, 1), Some(0x3000_u32));
    assert_eq!(sim.nodes[0].get(0x1003, 2), Some(0x0201_4000_u32));
    sim.nodes[0].clear_error(error_code::TEMPERATURE);
    sim.nodes[0].clear_error(error_code::VOLTAGE);
    sim.run(ms(1));
    assert_eq!(sim.sent(0x85)[2..], [[0, 0, 5, 0, 0x40, 0, 0, 0], [0; 8]]);
    sim.nodes[0].write_as_remote(0x1003, 0, &0_u8).unwrap();
    assert_eq!(
        sim.nodes[0].read_as_remote(0x1003, 1),
        Err(AbortCode::NO_DATA)
    );
}

#[test]
fn emergencies_keep_their_distance() {
    // 10 ms.
    let mut sim = operational(&[(0x1015, 0, 100)]);
    let start = sim.now;
    for code in 1..=3 {
        sim.nodes[0].raise_error(error_code::DEVICE_SPECIFIC + code, 0x80, [0; 5]);
    }
    sim.run(ms(100));
    assert_eq!(sim.times(0x85, start), [0, 10, 20]);
}

#[test]
fn values_are_stored_and_restored() {
    let mut sim = Sim::with_node(5, dictionary());
    let node = &mut sim.nodes[0];
    node.write_as_remote(0x2000, 0, &7_u16).unwrap();
    node.write_as_remote(0x1017, 0, &500_u16).unwrap();
    assert_eq!(
        node.write_as_remote(0x1010, 1, &1_u32),
        Err(AbortCode::CANNOT_STORE)
    );
    node.write_as_remote(0x1010, 1, b"save").unwrap();
    sim.run(ms(0));
    assert!(sim.node_events[0].contains(&NodeEvent::Save));
    let saved = sim.nodes[0].saved().clone();

    // The device is switched off and on.
    let node = Node::new(Some(id(5)), dictionary(), NodeConfig::default()).unwrap();
    let mut sim = Sim::new([node.restore(saved)]);
    sim.run(ms(0));
    assert_eq!(sim.nodes[0].get(0x2000, 0), Some(7_u16));
    assert_eq!(sim.nodes[0].get(0x1017, 0), Some(500_u16));
    // The original values come back with the next reset.
    sim.nodes[0].write_as_remote(0x1011, 2, b"load").unwrap();
    assert_eq!(sim.nodes[0].get(0x1017, 0), Some(500_u16));
    sim.nodes[0].command(NmtCommand::ResetNode);
    sim.run(ms(0));
    assert_eq!(sim.nodes[0].get(0x1017, 0), Some(0_u16));
    assert_eq!(sim.nodes[0].get(0x2000, 0), Some(7_u16));
}

#[test]
fn the_time_is_sent_and_received() {
    let time = TimeOfDay::from_unix(std::time::Duration::from_millis(1_700_000_000_123)).unwrap();
    assert_eq!(
        time.to_unix(),
        std::time::Duration::from_millis(1_700_000_000_123)
    );
    // The first node receives it, the second sends it.
    let mut sim = operational(&[(0x1012, 0, 0x8000_0100)]);
    sim.master.send_time(time);
    sim.run(ms(0));
    assert!(sim.node_events[0].contains(&NodeEvent::Time(time)));
    assert_eq!(sim.nodes[0].send_time(time), Err(CanOpenError::WrongState));
    let mut sim = operational(&[(0x1012, 0, 0x4000_0100)]);
    sim.nodes[0].send_time(time).unwrap();
    sim.run(ms(0));
    assert!(sim.events.contains(&MasterEvent::Time(time)));
}
