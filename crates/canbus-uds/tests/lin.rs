//! LIN nodes on the virtual LIN bus.

use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

use canbus::BusConfig;
use canbus::lin::{self, LinBus, LinEvent, LinFrame, LinId, LinMode, Schedule};
use canbus_uds::lin::{FrameIdChange, LinTp, ProductId};
use canbus_uds::{Client, DataItem, Nrc, Server, Service, Transport, UdsError};

const SLOT: Duration = Duration::from_millis(2);
const LONG: Option<Duration> = Some(Duration::from_secs(5));

type Bus = Arc<dyn LinBus>;

fn buses() -> (Bus, Bus) {
    static NEXT: AtomicU32 = AtomicU32::new(0);
    let name = format!("lin-tp-{}", NEXT.fetch_add(1, Ordering::Relaxed));
    let open = |mode| {
        let config = BusConfig::new("virtual", format!("{name}@{mode}"));
        lin::open(&config).unwrap().into()
    };
    (open(LinMode::Master), open(LinMode::Slave))
}

fn frame(raw: u8, data: &[u8]) -> LinFrame {
    LinFrame::new(LinId::new(raw).unwrap(), data).unwrap()
}

/// A node that answers each request frame with these frames, and what it was asked.
fn node(bus: Bus, answers: &[(&str, &[&str])]) -> thread::JoinHandle<()> {
    let bytes = |text: &str| -> Vec<u8> {
        let bytes = text.split(' ').map(|b| u8::from_str_radix(b, 16).unwrap());
        bytes.collect()
    };
    let answers: Vec<(Vec<u8>, Vec<LinFrame>)> = answers
        .iter()
        .map(|(request, frames)| {
            let frames = frames.iter().map(|data| frame(0x3D, &bytes(data)));
            (bytes(request), frames.collect())
        })
        .collect();
    thread::spawn(move || {
        for (request, frames) in answers {
            // Without the headers that come too early for an answer.
            let event = loop {
                let msg = bus.recv(LONG).unwrap().expect("no request");
                if msg.frame.id() == Some(LinId::MASTER_REQUEST) {
                    break msg.frame;
                }
            };
            assert_eq!(event, LinEvent::Frame(frame(0x3C, &request)));
            bus.respond_once(LinId::SLAVE_RESPONSE, &frames).unwrap();
        }
    })
}

#[test]
fn a_client_reads_from_a_simulated_node() {
    let (master, slave) = buses();
    let long: Vec<u8> = (0..=255).cycle().take(1000).collect();
    let server = Server::new()
        .with_data(0xF190, DataItem::new(*b"WDB1234567890123"))
        .with_data(0x1234, DataItem::new(long.clone()))
        .with_data(0x4321, DataItem::new([0; 40]).writable());
    let _server = server.start(LinTp::slave(slave, 0x20).unwrap()).unwrap();
    let node = LinTp::master(master, 0x20).unwrap().with_slot(SLOT);
    let node = Client::new(node);
    assert_eq!(node.read_data(0xF190).unwrap(), b"WDB1234567890123");
    // This takes longer than the time for an answer to begin.
    assert_eq!(node.read_data(0x1234).unwrap(), long);
    node.write_data(0x4321, [7; 40]).unwrap();
    assert_eq!(node.read_data(0x4321).unwrap(), [7; 40]);
    let refused = node.read_data(0x9999).unwrap_err();
    assert_eq!(refused.code(), Some(Nrc::OUT_OF_RANGE));
}

#[test]
fn diagnostics_run_between_the_slots_of_a_schedule() {
    let (master, slave) = buses();
    let server = Server::new().with_data(0xF190, DataItem::new([5; 30]));
    let _server = server.start(LinTp::slave(slave, 0x20).unwrap()).unwrap();
    let task = Schedule::new()
        .publish(frame(1, &[1]), SLOT)
        .header(LinId::new(2).unwrap(), None, SLOT)
        .run(&master)
        .unwrap();
    let others = Arc::new(Mutex::new(0));
    let count = Arc::clone(&others);
    let node = LinTp::master(task.between(), 0x20)
        .unwrap()
        .with_slot(SLOT)
        .with_others(move |msg| {
            assert_eq!(msg.frame, LinEvent::NoResponse(LinId::new(2).unwrap()));
            *count.lock().unwrap() += 1;
        });
    let node = Client::new(node);
    assert_eq!(node.read_data(0xF190).unwrap(), [5; 30]);
    assert!(*others.lock().unwrap() >= 2);
    assert_eq!(task.failed(), 0);
}

#[test]
fn nodes_are_configured() {
    let (master, slave) = buses();
    // The slave stays on the bus until its last answer was fetched.
    let node = node(
        Arc::clone(&slave),
        &[
            // The examples of ldfparser, where it has some.
            ("01 06 B2 00 FF 7F FF FF", &["01 06 F2 4E 4E 53 45 01"]),
            ("01 06 B2 01 FF 7F FF FF", &["01 05 F2 78 56 34 12 FF"]),
            ("01 06 B0 4E 4E 53 45 20", &["01 01 F0 FF FF FF FF FF"]),
            ("20 06 B7 00 32 FF 00 FF", &["20 01 F7 FF FF FF FF FF"]),
            ("20 06 B1 4E 4E 02 00 50", &["20 01 F1 FF FF FF FF FF"]),
            ("20 01 B6 FF FF FF FF FF", &["20 01 F6 FF FF FF FF FF"]),
            ("20 06 B4 01 00 00 FF FF", &["20 03 7F B4 11 FF FF FF"]),
            ("20 06 B3 01 03 01 FF 21", &["20 01 F3 FF FF FF FF FF"]),
        ],
    );
    let mut tp = LinTp::master(master, 1).unwrap().with_slot(SLOT);
    let product = tp.read_product_id().unwrap();
    let expected = ProductId {
        variant: 1,
        ..ProductId::new(0x4E4E, 0x4553)
    };
    assert_eq!(product, expected);
    assert_eq!(tp.read_serial_number().unwrap(), 0x1234_5678);
    tp.assign_nad(product, 0x20).unwrap();
    assert_eq!(tp.nad(), 0x20);
    // The byte that is sent has the parity: 0x32 already has it.
    let id = LinId::from_low_bits(0x32);
    assert_eq!(id.protected(), 0x32);
    let changes = [
        FrameIdChange::Set(id),
        FrameIdChange::Keep,
        FrameIdChange::Remove,
    ];
    tp.assign_frame_ids(0, &changes).unwrap();
    let id = LinId::new(0x10).unwrap();
    tp.assign_frame_id(0x4E4E, 2, id).unwrap();
    tp.save_configuration().unwrap();
    let refused = tp.data_dump([1, 0, 0, 0xFF, 0xFF]).unwrap_err();
    assert!(matches!(
        refused,
        UdsError::Negative {
            service: Service(0xB4),
            code: Nrc::SERVICE_NOT_SUPPORTED
        }
    ));
    tp.change_nad_if(1, 3, 1, 0xFF, 0x21).unwrap();
    assert_eq!(tp.nad(), 0x21);
    node.join().unwrap();

    for wrong in [0, 0x7E, 0x7F] {
        assert!(tp.assign_nad(ProductId::ANY, wrong).is_err());
    }
    assert!(tp.assign_frame_ids(0, &[FrameIdChange::Keep; 5]).is_err());
    let mut tp = tp.with_timeout(Duration::from_millis(20));
    assert!(matches!(tp.save_configuration(), Err(UdsError::Timeout)));
}

#[test]
fn incomplete_answers() {
    let (master, slave) = buses();
    let answer = |frames: &[[u8; 8]]| {
        let frames: Vec<_> = frames.iter().map(|data| frame(0x3D, data)).collect();
        slave.respond_once(LinId::SLAVE_RESPONSE, &frames).unwrap();
    };
    let mut tp = LinTp::master(master, 1).unwrap().with_slot(SLOT);
    let first = [1, 0x10, 20, 1, 2, 3, 4, 5];
    // A part is missing.
    answer(&[first, [1, 0x22, 6, 7, 8, 9, 10, 11]]);
    let error = tp.recv(LONG).unwrap_err();
    assert!(error.to_string().contains("lost"), "{error}");
    // The rest never comes.
    answer(&[first]);
    let error = tp.recv(Some(Duration::from_millis(50))).unwrap_err();
    let UdsError::Transport(error) = error else {
        panic!("{error}");
    };
    assert_eq!(error.kind(), canbus::ErrorKind::Timeout);
    // Another node's, and then ours.
    answer(&[[2, 1, 9, 9, 9, 9, 9, 9], [1, 1, 8, 9, 9, 9, 9, 9]]);
    assert_eq!(tp.recv(LONG).unwrap(), Some(vec![8]));
    // Only what is there, without a header.
    answer(&[[1, 1, 7, 9, 9, 9, 9, 9]]);
    assert_eq!(tp.recv(Some(Duration::ZERO)).unwrap(), None);
    assert_eq!(tp.recv(LONG).unwrap(), Some(vec![7]));
}

#[test]
fn wrong_settings() {
    let (master, slave) = buses();
    assert!(LinTp::master(Arc::clone(&slave), 1).is_err());
    assert!(LinTp::slave(Arc::clone(&master), 1).is_err());
    assert!(LinTp::master(Arc::clone(&master), 0).is_err());
    let mut tp = LinTp::master(master, 1).unwrap();
    assert!(matches!(tp.send(&[]), Err(UdsError::Invalid(_))));
    assert!(matches!(tp.send(&[0; 4096]), Err(UdsError::Invalid(_))));
}
