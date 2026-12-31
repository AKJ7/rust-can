//! The master of CCP against the simulated slave.

use std::time::Duration;

use canbus::id;
use canbus::virtual_bus::{VirtualBus, VirtualConfig};
use canbus_xcp::ccp::{Ccp, Config, Resources, ReturnCode, RunningSlave, Slave};
use canbus_xcp::{Can, CanConfig, Signal, XcpError};
use proptest::prelude::*;

const MS: Duration = Duration::from_millis(1);

fn memory() -> Vec<u8> {
    (0..0x4000_u32)
        .map(|i| (i * 7 % 251).to_le_bytes()[0])
        .collect()
}

fn start(channel: &str, slave: Slave, config: Config) -> (Ccp<Can<VirtualBus>>, RunningSlave) {
    let ids = CanConfig::new(id::standard(0x600).unwrap(), id::extended(0x601).unwrap());
    let open = || VirtualBus::open(VirtualConfig::new(channel)).unwrap();
    let running = slave.start(Can::new(open(), ids.clone().reversed()).unwrap());
    let config = config.with_timeout(200 * MS);
    let ccp = Ccp::connect(Can::new(open(), ids).unwrap(), config).unwrap();
    (ccp, running)
}

#[test]
fn memory_and_measuring() {
    for big_endian in [false, true] {
        let mut slave = Slave::new(0x1234, memory())
            .with_name("a longer name")
            .with_event(10 * MS)
            .with_event(2 * MS);
        let mut config = Config::new(0x1234);
        if big_endian {
            (slave, config) = (slave.with_big_endian(), config.with_big_endian());
        }
        let (mut ccp, slave) = start(&format!("ccp-{big_endian}"), slave, config);
        assert_eq!(ccp.version().unwrap(), (2, 1));
        assert_eq!(ccp.identity().unwrap().id, b"a longer name");
        for len in [1, 5, 6, 7, 12, 100] {
            let expected = slave.lock().memory()[0x100..0x100 + len].to_vec();
            assert_eq!(ccp.read(0x100, len).unwrap(), expected);
            let data: Vec<u8> = expected.iter().map(|byte| !byte).collect();
            ccp.write(0x100, &data).unwrap();
            assert_eq!(slave.lock().memory()[0x100..0x100 + len], data);
        }
        assert_eq!(ccp.checksum(0, 0x100).unwrap().len(), 4);
        ccp.set_page(0x2000, 0).unwrap();
        assert_eq!(ccp.page().unwrap(), (0x2000, 0));

        let signals = [
            Signal::new("long", 0x1001, 13).at(1),
            Signal::new("counter", 0x2000, 1).at(1),
            Signal::new("slow", 0x3000, 3),
        ];
        let mut daq = ccp.measure(&signals, 1).unwrap();
        for i in 0..10 {
            daq.ccp().write(0x2000, &[i]).unwrap();
            std::thread::sleep(3 * MS);
        }
        let tables = daq.record(100 * MS).unwrap();
        assert_eq!(daq.lost(), 0);
        daq.stop().unwrap();
        assert_eq!(tables[0].event, 1);
        assert!(tables[0].times.len() > 2 * tables[1].times.len());
        assert!(tables[1].times.len() > 3);
        let memory = slave.lock().memory().to_vec();
        let same = |mut values: std::slice::ChunksExact<'_, u8>, expected: &[u8]| {
            values.all(|value| value == expected)
        };
        assert!(same(tables[0].columns[0].values(), &memory[0x1001..0x100E]));
        assert!(same(tables[1].columns[0].values(), &memory[0x3000..0x3003]));
        assert!(tables[0].columns[1].bytes.is_sorted());

        ccp.program(0x3000, &[5; 20], Duration::from_secs(1))
            .unwrap();
        assert_eq!(slave.lock().memory()[0x3000..0x3014], [5; 20]);
        ccp.disconnect().unwrap();
        assert!(!slave.lock().is_connected());
    }
}

#[test]
fn a_silent_or_busy_slave() {
    let (mut ccp, slave) = start("ccp-silent", Slave::new(1, memory()), Config::new(1));
    let expected = memory()[0x20..0x40].to_vec();
    slave.lock().ignore(1);
    assert_eq!(ccp.read(0x20, 32).unwrap(), expected);
    slave.lock().refuse(3, ReturnCode::BUSY);
    assert_eq!(ccp.read(0x20, 32).unwrap(), expected);
    let e = ccp.read(0x7FFF_FFFF, 1).unwrap_err();
    assert_eq!(e.to_string(), "SHORT_UP was refused: out of range");
}

#[test]
fn seed_and_key() {
    let not = |_: Resources, seed: &[u8]| -> Vec<u8> { seed.iter().map(|byte| !byte).collect() };
    let slave = Slave::new(1, memory()).with_key(Resources::all(), [1, 2, 3, 4], not);
    let (mut ccp, _slave) = start("ccp-key", slave.with_event(MS), Config::new(1));
    let e = ccp.write(0, &[1; 20]).unwrap_err();
    let XcpError::Ccp { code, .. } = e else {
        panic!("{e}")
    };
    assert_eq!(code, ReturnCode::ACCESS_LOCKED);
    ccp.set_key(move |resource, seed| Some(not(resource, seed)));
    ccp.write(0, &[1; 20]).unwrap();
    let mut daq = ccp.measure(&[Signal::new("a", 0, 1)], 1).unwrap();
    assert!(daq.next(100 * MS).unwrap().is_some());
}

proptest! {
    #[test]
    fn nonsense_from_the_master(
        packets in proptest::collection::vec(
            (0_u8..0x24, proptest::collection::vec(any::<u8>(), 0..8)), 0..80),
    ) {
        let mut slave = Slave::new(0, vec![0; 256]).with_event(MS);
        slave.on_packet(&[1, 0, 0, 0], Duration::ZERO);
        for (i, (command, data)) in (0..).zip(packets) {
            slave.on_packet(&[&[command][..], &data].concat(), MS * i);
            slave.on_timeout(MS * i);
            while slave.poll_transmit().is_some() {}
        }
    }
}
