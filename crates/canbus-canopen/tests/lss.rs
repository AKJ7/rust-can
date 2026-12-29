//! Giving nodes their node-ID and bitrate.

mod sim;

use canbus_canopen::{
    CanOpenError, Identity, LssAddress, LssReply, LssRequest, MasterEvent, NmtCommand, NmtState,
    Node, NodeConfig, NodeEvent, NodeId, lss_bitrate,
};
use proptest::prelude::*;
use sim::{IDENTITY, Sim, dictionary, id, ms};

fn node(raw: Option<u8>, identity: Identity) -> Node {
    let mut objects = dictionary();
    let parts = [
        identity.vendor,
        identity.product,
        identity.revision,
        identity.serial,
    ];
    for (sub, part) in (1..).zip(parts) {
        objects.get_mut(0x1018, sub).unwrap().value = part.to_le_bytes().to_vec();
    }
    let config = NodeConfig {
        lss_bitrates: vec![125_000, 500_000],
        ..NodeConfig::default()
    };
    Node::new(raw.map(id), objects, config).unwrap()
}

fn request(sim: &mut Sim, request: LssRequest) -> Result<LssReply, CanOpenError> {
    let request = sim.master.lss(request);
    match sim.finish(request) {
        MasterEvent::LssDone(_, result) => result,
        other => panic!("{other:?}"),
    }
}

fn serial(serial: u32) -> Identity {
    Identity { serial, ..IDENTITY }
}

#[test]
fn a_node_without_an_id_is_silent_until_it_gets_one() {
    let mut sim = Sim::new([node(None, IDENTITY), node(Some(9), serial(1))]);
    sim.run(ms(1000));
    assert_eq!(sim.log.len(), 1);
    let sim = &mut sim;
    assert_eq!(
        request(sim, LssRequest::Switch(IDENTITY)),
        Ok(LssReply::Done)
    );
    assert_eq!(sim.sent(0x7E5)[0], [0x40, 0x34, 0x12, 0, 0, 0, 0, 0]);
    let result = request(sim, LssRequest::InquireNodeId);
    assert_eq!(result, Ok(LssReply::NodeId(None)));
    let result = request(sim, LssRequest::InquireIdentity);
    assert_eq!(result, Ok(LssReply::Identity(IDENTITY)));
    let result = request(sim, LssRequest::SetNodeId(Some(id(5))));
    assert_eq!(result, Ok(LssReply::Done));
    assert_eq!(request(sim, LssRequest::Store), Ok(LssReply::Done));
    assert!(sim.node_events[0].contains(&NodeEvent::LssStore(Some(id(5)))));
    assert_eq!(sim.nodes[0].id(), None);
    request(sim, LssRequest::SwitchAll { configure: false }).unwrap();
    sim.run(ms(1));
    assert_eq!(sim.nodes[0].id(), Some(id(5)));
    assert!(sim.events.contains(&MasterEvent::BootUp(id(5))));
    // The identifiers depend on it.
    assert_eq!(sim.nodes[0].get(0x1014, 0), Some(0x85_u32));
    sim.master.command(NmtCommand::Start, Some(id(5)));
    sim.run(ms(1));
    assert_eq!(sim.nodes[0].state(), NmtState::Operational);
    assert_eq!(sim.sent(0x185).len(), 1);
}

#[test]
fn a_node_with_an_id_changes_it_at_the_next_reset() {
    let mut sim = Sim::new([node(Some(9), IDENTITY)]);
    let sim = &mut sim;
    sim.run(ms(1));
    request(sim, LssRequest::SwitchAll { configure: true }).unwrap();
    request(sim, LssRequest::SetNodeId(Some(id(10)))).unwrap();
    request(sim, LssRequest::SwitchAll { configure: false }).unwrap();
    sim.run(ms(1));
    assert_eq!(sim.nodes[0].id(), Some(id(9)));
    sim.master.command(NmtCommand::ResetCommunication, None);
    sim.run(ms(1));
    assert_eq!(sim.nodes[0].id(), Some(id(10)));
}

#[test]
fn only_the_supported_bitrates_are_accepted() {
    let mut sim = Sim::new([node(Some(9), IDENTITY)]);
    let sim = &mut sim;
    sim.run(ms(1));
    request(sim, LssRequest::SwitchAll { configure: true }).unwrap();
    let result = request(sim, LssRequest::SetBitrate(500_000));
    assert_eq!(result, Ok(LssReply::Done));
    assert!(sim.node_events[0].contains(&NodeEvent::LssBitrate(500_000)));
    let result = request(sim, LssRequest::SetBitrate(1_000_000));
    assert_eq!(result, Err(CanOpenError::LssRefused(1, 0)));
    let result = request(sim, LssRequest::SetBitrate(123_456));
    assert!(matches!(result, Err(CanOpenError::InvalidConfig(_))));
    request(sim, LssRequest::ActivateBitrate(ms(300))).unwrap();
    sim.run(ms(1));
    assert!(sim.node_events[0].contains(&NodeEvent::LssActivate(ms(300))));
    assert_eq!(lss_bitrate(5), None);
}

#[test]
fn a_node_in_the_waiting_state_ignores_requests() {
    let mut sim = Sim::new([node(Some(9), IDENTITY)]);
    sim.run(ms(1));
    let result = request(&mut sim, LssRequest::Switch(serial(5)));
    assert_eq!(result, Err(CanOpenError::Timeout));
    let result = request(&mut sim, LssRequest::InquireNodeId);
    assert_eq!(result, Err(CanOpenError::Timeout));
}

#[test]
fn nodes_can_be_looked_for_by_a_range_of_identities() {
    let mut sim = Sim::new([node(Some(9), serial(100)), node(None, serial(200))]);
    let sim = &mut sim;
    sim.run(ms(1));
    let mut identify = |serials| {
        let address = LssAddress {
            vendor: IDENTITY.vendor,
            product: IDENTITY.product,
            revisions: (0, u32::MAX),
            serials,
        };
        request(sim, LssRequest::Identify(address))
    };
    assert_eq!(identify((100, 100)), Ok(LssReply::Done));
    assert_eq!(identify((150, 250)), Ok(LssReply::Done));
    assert_eq!(identify((101, 199)), Ok(LssReply::Nothing));
    let result = request(sim, LssRequest::IdentifyUnconfigured);
    assert_eq!(result, Ok(LssReply::Done));
}

#[test]
fn the_fast_scan_finds_all_nodes_without_an_id() {
    let mut identities = [serial(0), serial(u32::MAX), serial(0x8000_0000), IDENTITY];
    identities[1].vendor = 0;
    let nodes = identities.map(|identity| node(None, identity));
    let mut sim = Sim::new(nodes.into_iter().chain([node(Some(100), serial(7))]));
    let sim = &mut sim;
    sim.run(ms(1));
    let mut found = Vec::new();
    for raw in 1.. {
        let result = request(sim, LssRequest::FastScan).unwrap();
        let LssReply::Identity(identity) = result else {
            assert_eq!(result, LssReply::Nothing);
            break;
        };
        found.push(identity);
        request(sim, LssRequest::SetNodeId(Some(id(raw)))).unwrap();
        request(sim, LssRequest::SwitchAll { configure: false }).unwrap();
        sim.run(ms(1));
    }
    let mut ids: Vec<_> = sim
        .nodes
        .iter()
        .map(|n| n.id().map(NodeId::as_raw))
        .collect();
    ids.sort();
    assert_eq!(ids, [1, 2, 3, 4, 100].map(Some));
    let key = |i: &Identity| (i.vendor, i.serial);
    found.sort_by_key(key);
    identities.sort_by_key(key);
    assert_eq!(found, identities);
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]

    #[test]
    fn the_fast_scan_finds_any_identity(parts in any::<[u32; 4]>()) {
        let [vendor, product, revision, serial] = parts;
        let identity = Identity { vendor, product, revision, serial };
        let mut sim = Sim::new([node(None, identity)]);
        sim.run(ms(1));
        let result = request(&mut sim, LssRequest::FastScan);
        prop_assert_eq!(result, Ok(LssReply::Identity(identity)));
        let result = request(&mut sim, LssRequest::InquireNodeId);
        prop_assert_eq!(result, Ok(LssReply::NodeId(None)));
    }
}
