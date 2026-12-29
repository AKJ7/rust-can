//! A whole network on virtual buses.

#[allow(unused)]
mod sim;

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::thread;
use std::time::{Duration, Instant};

use canbus::BusConfig;
use canbus_canopen::{
    AbortCode, CanOpenError, LocalNode, LssReply, LssRequest, Mapping, MasterConfig, MasterEvent,
    Network, NmtCommand, NmtState, Node, NodeConfig, NodeEvent, PdoConfig, PdoKind, SdoMode,
};
use canbus_core::{
    Bus, BusInfo, DataFrame, Error, ErrorKind, Filter, Frame, Id, Message, Result, StandardId,
};
use sim::{IDENTITY, dictionary, id, ms};

const LONG: Duration = Duration::from_secs(5);

fn bus(channel: &str) -> Arc<dyn Bus> {
    canbus::open(BusConfig::virtual_(channel)).unwrap().into()
}

fn standard(raw: u16) -> Id {
    StandardId::new(raw).unwrap().into()
}

/// A network with the device 5, and another one that is the master.
fn networks(channel: &str) -> (Network, LocalNode, Network) {
    let devices = Network::open(bus(channel)).unwrap();
    let node = Node::new(Some(id(5)), dictionary(), NodeConfig::default()).unwrap();
    let master = Network::open(bus(channel)).unwrap();
    let device = devices.add_device(node);
    (devices, device, master)
}

/// Waits for an event.
fn expect(network: &Network, is_it: impl Fn(&MasterEvent) -> bool) -> MasterEvent {
    let start = Instant::now();
    while start.elapsed() < LONG {
        if let Some(event) = network.recv_event(Some(ms(100))).unwrap() {
            if is_it(&event) {
                return event;
            }
        }
    }
    panic!("the event didn't come");
}

fn abort_code(e: &Error) -> Option<AbortCode> {
    let source = std::error::Error::source(e)?.downcast_ref();
    match source {
        Some(CanOpenError::Aborted { code, .. }) => Some(*code),
        _ => None,
    }
}

#[test]
fn objects_are_read_and_written_over_the_bus() {
    let (_devices, device, master) = networks("canopen-objects");
    let node = master.node(id(5));
    assert_eq!(node.read::<u16>(0x2000, 0).unwrap(), 1500);
    node.write(0x2000, 0, &7_u16).unwrap();
    assert_eq!(device.with(|n, _| n.get(0x2000, 0)), Some(7_u16));
    let data = vec![7; 50_000];
    node.write_data(0x2004, 0, &data, SdoMode::Block).unwrap();
    assert_eq!(node.read_data(0x2004, 0, SdoMode::Block).unwrap(), data);

    let error = node.read::<u16>(0x3000, 0).unwrap_err();
    assert_eq!(error.kind(), ErrorKind::Operation);
    assert_eq!(abort_code(&error), Some(AbortCode::NO_OBJECT));
    assert!(node.read::<u8>(0x2000, 0).is_err());
    let error = master.node(id(6)).read::<u16>(0x2000, 0).unwrap_err();
    assert_eq!(error.kind(), ErrorKind::Timeout);
}

#[test]
fn states_and_events_are_seen_on_both_sides() {
    let (_devices, device, master) = networks("canopen-states");
    expect(&master, |e| *e == MasterEvent::BootUp(id(5)));
    let node = master.node(id(5));
    node.write(0x1017, 0, &20_u16).unwrap();
    node.watch(Some(ms(500)));
    node.command(NmtCommand::Start);
    assert!(node.wait_for(NmtState::Operational, LONG).unwrap());
    assert!(!node.wait_for(NmtState::Stopped, ms(50)).unwrap());
    let started = NodeEvent::StateChanged(NmtState::Operational);
    while device.recv_event(Some(LONG)).unwrap().expect("no event") != started {}
    let event = expect(&master, |e| matches!(e, MasterEvent::Pdo { .. }));
    let data = vec![0xDC, 5, 1];
    assert_eq!(
        event,
        MasterEvent::Pdo {
            id: standard(0x185),
            data
        }
    );
    drop(device);
    expect(&master, |e| *e == MasterEvent::Lost(id(5)));
    assert_eq!(node.state(), None);
}

#[test]
fn a_pdo_is_set_up_and_used_in_both_directions() {
    let (_devices, device, master) = networks("canopen-pdo");
    let node = master.node(id(5));
    let before = node.pdo_config(PdoKind::Transmit, 1).unwrap();
    assert_eq!(before.id, standard(0x185));
    assert_eq!(before.mapping.len(), 2);
    assert_eq!(before.sync_start, Some(0));
    assert_eq!(
        node.pdo_config(PdoKind::Receive, 1).unwrap().sync_start,
        None
    );

    let speed = Mapping::new(0x2000, 0, 16);
    let mut config = PdoConfig::new(standard(0x1AB), [speed]);
    config.event_timer = Some(10);
    node.configure_pdo(PdoKind::Transmit, 2, &config).unwrap();
    let read = node.pdo_config(PdoKind::Transmit, 2).unwrap();
    assert_eq!((read.id, &read.mapping), (config.id, &config.mapping));
    let mut to_node = PdoConfig::new(standard(0x2AB), [speed]);
    to_node.event_timer = Some(0);
    node.configure_pdo(PdoKind::Receive, 2, &to_node).unwrap();
    node.command(NmtCommand::Start);

    let data = to_node.pack(&[&0x1234_u16]).unwrap();
    master.with(|m, _| m.send_pdo(to_node.id, &data));
    expect(&master, |e| match e {
        MasterEvent::Pdo { id, data } if *id == config.id => {
            config.unpack(data).unwrap() == [(speed, vec![0x34, 0x12])]
        }
        _ => false,
    });
    assert_eq!(device.with(|n, _| n.get(0x2000, 0)), Some(0x1234_u16));
}

#[test]
fn a_node_takes_over_a_whole_configuration() {
    let (_devices, device, master) = networks("canopen-configure");
    let mut wanted = dictionary();
    wanted.get_mut(0x2000, 0).unwrap().value = vec![1, 2];
    wanted.get_mut(0x1017, 0).unwrap().value = vec![50, 0];
    wanted.get_mut(0x1019, 0).unwrap().value = vec![10];
    wanted.get_mut(0x1006, 0).unwrap().value = vec![0, 0, 1, 0];
    wanted.map_pdo(0x1800, &[Mapping::new(0x2001, 0, 8)]);
    let node = master.node(id(5));
    // Twice, as the second time there is something configured already.
    for _ in 0..2 {
        node.configure(&wanted).unwrap();
    }
    node.command(NmtCommand::Start);
    assert!(node.wait_for(NmtState::Operational, LONG).unwrap());
    device.with(|n, _| {
        assert_eq!(n.get(0x2000, 0), Some(0x0201_u16));
        assert_eq!(n.get(0x1019, 0), Some(10_u8));
        assert_eq!(n.get(0x1800, 1), Some(0x4000_0185_u32));
    });
    let pdo = MasterEvent::Pdo {
        id: standard(0x185),
        data: vec![1],
    };
    expect(&master, |e| *e == pdo);
    node.store_parameters(None).unwrap();
    assert!(!device.with(|n, _| n.saved().is_empty()));
}

#[test]
fn a_scan_finds_the_nodes_and_devices_on_the_same_network_hear_each_other() {
    let (devices, _device, master) = networks("canopen-scan");
    let node = Node::new(Some(id(100)), dictionary(), NodeConfig::default()).unwrap();
    let _second = devices.add_device(node);
    assert_eq!(master.scan().unwrap(), [id(5), id(100)]);
    // That network's own master finds them, too.
    assert_eq!(devices.scan().unwrap(), [id(5), id(100)]);
}

#[test]
fn a_new_node_gets_its_id_over_the_bus() {
    let config = MasterConfig {
        // A busy computer needs some time to answer.
        lss_scan_timeout: ms(50),
        ..MasterConfig::default()
    };
    let master = Network::open_with(bus("canopen-lss"), config).unwrap();
    let devices = Network::open(bus("canopen-lss")).unwrap();
    let node = Node::new(None, dictionary(), NodeConfig::default()).unwrap();
    let _device = devices.add_device(node);
    let found = master.lss(LssRequest::FastScan).unwrap();
    assert_eq!(found, LssReply::Identity(IDENTITY));
    master.lss(LssRequest::SetNodeId(Some(id(33)))).unwrap();
    master
        .lss(LssRequest::SwitchAll { configure: false })
        .unwrap();
    expect(&master, |e| *e == MasterEvent::BootUp(id(33)));
    assert_eq!(master.node(id(33)).read::<u16>(0x2000, 0).unwrap(), 1500);
    let error = master.lss(LssRequest::InquireNodeId).unwrap_err();
    assert_eq!(error.kind(), ErrorKind::Timeout);
}

#[test]
fn a_request_without_a_waiting_thread_ends_with_an_event() {
    let (_devices, _device, master) = networks("canopen-async");
    let request = master.with(|m, _| m.read(id(5), 0x2001, 0, SdoMode::Normal));
    let done = MasterEvent::SdoDone(request, Ok(vec![1]));
    expect(&master, |e| *e == done);
}

#[test]
fn many_threads_can_use_a_network() {
    let (_devices, _device, master) = networks("canopen-threads");
    thread::scope(|scope| {
        for sub in 0..8_u16 {
            let node = master.node(id(5));
            scope.spawn(move || {
                for value in 0..50 {
                    node.write(0x2000, 0, &(value * sub)).unwrap();
                    assert_eq!(node.read::<u32>(0x1000, 0).unwrap(), 0x0002_0192);
                }
            });
        }
    });
}

#[test]
fn timeouts_are_noticed_on_a_busy_bus() {
    let master = Network::open(bus("canopen-busy")).unwrap();
    let stop = AtomicBool::new(false);
    thread::scope(|scope| {
        scope.spawn(|| {
            let bus = bus("canopen-busy");
            let frame = Frame::from(DataFrame::new(standard(0x123), &[1]).unwrap());
            while !stop.load(Ordering::Relaxed) {
                let _ = bus.send(&frame, None);
                thread::sleep(Duration::from_micros(100));
            }
        });
        let start = Instant::now();
        let error = master.node(id(5)).read::<u8>(0x1001, 0).unwrap_err();
        stop.store(true, Ordering::Relaxed);
        assert_eq!(error.kind(), ErrorKind::Timeout);
        assert!(start.elapsed() < ms(2000), "{:?}", start.elapsed());
    });
}

/// A bus that fails in some way.
struct Failing {
    bus: Arc<dyn Bus>,
    send: Option<ErrorKind>,
    recv: Option<ErrorKind>,
    calls: AtomicUsize,
}

impl Bus for Failing {
    fn info(&self) -> &BusInfo {
        self.bus.info()
    }

    fn send(&self, frame: &Frame, timeout: Option<Duration>) -> Result<()> {
        match self.send {
            Some(kind) => Err(Error::new(kind, "can't send")),
            None => self.bus.send(frame, timeout),
        }
    }

    fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message>> {
        self.calls.fetch_add(1, Ordering::Relaxed);
        match self.recv {
            Some(kind) => Err(Error::new(kind, "can't receive")),
            None => self.bus.recv(timeout),
        }
    }

    fn set_filters(&self, filters: &[Filter]) -> Result<()> {
        self.bus.set_filters(filters)
    }
}

fn failing(send: Option<ErrorKind>, recv: Option<ErrorKind>) -> Arc<Failing> {
    Arc::new(Failing {
        bus: bus("canopen-failing"),
        send,
        recv,
        calls: AtomicUsize::new(0),
    })
}

#[test]
fn errors_of_the_bus_are_returned() {
    let network = |bus: Arc<Failing>| Network::open(bus as Arc<dyn Bus>).unwrap();
    let master = network(failing(Some(ErrorKind::Operation), None));
    let error = master.node(id(5)).read::<u8>(0x1001, 0).unwrap_err();
    assert!(error.to_string().ends_with("can't send"));
    assert!(master.scan().is_err());
    master.command_all(NmtCommand::Start);
    assert!(master.recv_event(Some(LONG)).is_err());

    // A request ends even if nothing can be received.
    let bus = failing(None, Some(ErrorKind::Operation));
    let master = network(Arc::clone(&bus));
    let error = master.node(id(5)).read::<u8>(0x1001, 0).unwrap_err();
    assert_eq!(error.kind(), ErrorKind::Timeout);
    let calls = bus.calls.load(Ordering::Relaxed);
    assert!(calls < 200, "{calls} calls");

    let master = network(failing(None, Some(ErrorKind::Closed)));
    let node = master.node(id(5));
    let error = node.read::<u8>(0x1001, 0).unwrap_err();
    assert_eq!(error.kind(), ErrorKind::Closed);
    assert!(node.wait_for(NmtState::Stopped, LONG).is_err());
}

#[test]
fn what_is_left_of_a_dropped_network_does_not_block() {
    let (devices, device, master) = networks("canopen-drop");
    let node = master.node(id(5));
    drop(master);
    drop(devices);
    let error = node.read::<u8>(0x1001, 0).unwrap_err();
    assert_eq!(error.kind(), ErrorKind::Closed);
    while let Ok(event) = device.recv_event(None) {
        assert!(event.is_some());
    }
}
