//! By name, in the simulated control units of `rust-can-xcp`.

use std::time::Duration;

use canbus::Protocol;
use canbus::virtual_bus::{VirtualBus, VirtualConfig};
use canbus_a2l::{A2l, A2lError, Value, Values};
use canbus_xcp::{Can, DaqConfig, Slave, Xcp, XcpError, ccp};

const MS: Duration = Duration::from_millis(1);

fn open(channel: &str) -> VirtualBus {
    let mut config = VirtualConfig::new(channel);
    config.protocol = Protocol::Fd;
    VirtualBus::open(config).unwrap()
}

fn memory() -> Vec<u8> {
    let mut memory = vec![0; 0x2000];
    memory[0x1000..0x1002].copy_from_slice(&10_000_u16.to_le_bytes());
    memory[0x1010..0x1016].copy_from_slice(&[1, 2, 3, 4, 5, 0xFF]);
    memory
}

#[test]
fn xcp_by_name() {
    let a2l = A2l::parse(include_str!("data/example.a2l")).unwrap();
    let config = a2l.xcp_on_can().unwrap();
    assert!(config.fd && config.brs);
    assert_eq!(config.daq.len(), 1);
    let slave = Slave::new(memory())
        .with_event("10 ms", 10 * MS)
        .with_event("500 us", MS);
    let slave = slave.start(Can::new(open("a2l-xcp"), config.clone().reversed()).unwrap());
    let mut ecu = Xcp::connect(Can::new(open("a2l-xcp"), config).unwrap()).unwrap();

    a2l.write_to(&mut ecu, "Idle", &Values::new([850.0]))
        .unwrap();
    assert_eq!(slave.lock().memory()[0x1100..0x1102], [0x48, 0x0D]);
    let matrix = a2l.read_from(&mut ecu, "Matrix").unwrap();
    assert_eq!(matrix, Values::new([1.0, 2.0, 3.0, 4.0, 5.0, -1.0]));

    let big_endian = ecu.info().big_endian;
    let speed = a2l.measurement("Speed").unwrap().signal().unwrap();
    assert_eq!(speed.event, 1);
    let mut signals = a2l.signals(&["Matrix"], 0).unwrap();
    signals.push(speed);
    let mut daq = ecu.measure(&signals, &DaqConfig::default()).unwrap();
    let tables = daq.record(200 * MS).unwrap();
    daq.stop().unwrap();
    let speeds = a2l.column(&tables, "Speed", big_endian).unwrap();
    assert!(speeds.len() > 10);
    assert!(speeds.iter().all(|speed| *speed == Value::Number(2500.0)));
    let matrices = a2l.column(&tables, "Matrix", big_endian).unwrap();
    assert!(matrices.len() > 6 && matrices.len() % 6 == 0);
    assert!(a2l.column(&tables, "Idle", big_endian).is_err());

    drop(slave);
    match a2l.read_from(&mut ecu, "Matrix") {
        Err(A2lError::Memory(e)) => assert!(e.is::<XcpError>(), "{e:?}"),
        other => panic!("{other:?}"),
    }
}

#[test]
fn ccp_by_name() {
    let a2l = A2l::parse(include_str!("data/example.a2l")).unwrap();
    let settings = a2l.ccp().unwrap();
    let (ids, config) = settings.config().unwrap();
    assert_eq!((config.station, config.big_endian), (0x39, true));
    assert_eq!((settings.list_for(3), settings.list_for(4)), (0, 0));
    let slave = ccp::Slave::new(0x39, memory()).with_big_endian();
    let slave = slave.start(Can::new(open("a2l-ccp"), ids.clone().reversed()).unwrap());
    let transport = Can::new(open("a2l-ccp"), ids).unwrap();
    let mut ecu = ccp::Ccp::connect(transport, config).unwrap();
    a2l.write_to(&mut ecu, "Name", &Values::new(["EU-1"]))
        .unwrap();
    assert_eq!(&slave.lock().memory()[0x1110..0x1118], b"EU-1\0\0\0\0");
    let name = a2l.read_from(&mut ecu, "Name").unwrap();
    assert_eq!(name, Values::new(["EU-1"]));
}
