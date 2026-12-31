//! The master against the simulated slave.

use std::time::Duration;

use canbus::virtual_bus::{VirtualBus, VirtualConfig};
use canbus::{Protocol, id};
use canbus_xcp::{
    Can, CanConfig, ChecksumType, Config, DaqConfig, ErrorCode, EventCode, PageUser, ProgramConfig,
    Resources, RunningSlave, Signal, Slave, StaticList, Tcp, Transport, Udp, Xcp, XcpError,
};
use proptest::prelude::*;

const MS: Duration = Duration::from_millis(1);

fn memory() -> Vec<u8> {
    (0..0x4000_u32)
        .map(|i| (i * 7 % 251).to_le_bytes()[0])
        .collect()
}

fn open(channel: &str) -> VirtualBus {
    VirtualBus::open(VirtualConfig {
        protocol: Protocol::Fd,
        ..VirtualConfig::new(channel)
    })
    .unwrap()
}

fn ids() -> CanConfig {
    CanConfig::new(id::standard(0x7E0).unwrap(), id::standard(0x7E1).unwrap())
}

fn quick() -> Config {
    Config::default().with_timeout(200 * MS)
}

fn start(channel: &str, slave: Slave, ids: CanConfig) -> (Xcp<Can<VirtualBus>>, RunningSlave) {
    let running = slave.start(Can::new(open(channel), ids.clone().reversed()).unwrap());
    let transport = Can::new(open(channel), ids).unwrap();
    (Xcp::connect_with(transport, quick()).unwrap(), running)
}

fn read_and_write(xcp: &mut Xcp<impl Transport>, slave: &RunningSlave) {
    let granularity = u32::try_from(xcp.info().granularity).unwrap();
    for len in [1, 5, 7, 8, 100, 2000] {
        let expected = slave.lock().memory()[0x100..0x100 + len].to_vec();
        assert_eq!(xcp.read(0x100 / granularity, len).unwrap(), expected);
        let data: Vec<u8> = expected.iter().map(|byte| !byte).collect();
        let after = slave.lock().memory()[0x100 + len];
        xcp.write(0x100 / granularity, &data).unwrap();
        assert_eq!(slave.lock().memory()[0x100..0x100 + len], data);
        assert_eq!(slave.lock().memory()[0x100 + len], after);
        assert_eq!(xcp.verify(0, &slave_start(slave)).unwrap(), Some(true));
    }
    assert_eq!(xcp.id(1).unwrap(), b"a longer name");
}

fn slave_start(slave: &RunningSlave) -> Vec<u8> {
    slave.lock().memory()[..0x1000].to_vec()
}

#[test]
fn memory_of_all_kinds_of_slaves() {
    for granularity in [1, 2, 4] {
        for (block, big_endian, fd) in [
            (false, false, false),
            (true, false, false),
            (true, true, true),
            (false, true, true),
        ] {
            let channel = format!("xcp-memory-{granularity}-{block}-{big_endian}-{fd}");
            let mut slave = Slave::new(memory())
                .with_granularity(granularity)
                .with_name("a longer name")
                .with_checksum(ChecksumType::ADD_22);
            let mut config = ids();
            if block {
                slave = slave.with_block_mode();
            }
            if big_endian {
                slave = slave.with_big_endian();
            }
            if fd {
                slave = slave.with_max_len(64, 64);
                config = config.with_fd(true);
            }
            let (mut xcp, slave) = start(&channel, slave, config);
            assert_eq!(xcp.info().granularity, granularity);
            read_and_write(&mut xcp, &slave);
            xcp.disconnect().unwrap();
            assert!(!slave.lock().is_connected());
        }
    }
}

#[test]
fn over_udp_and_tcp() {
    let slave = || {
        Slave::new(memory())
            .with_max_len(255, 1400)
            .with_name("a longer name")
            .with_event("fast", 2 * MS)
            .with_block_mode()
    };
    let transport = Udp::listen("127.0.0.1:0").unwrap();
    let address = transport.local_addr().unwrap();
    let running = slave().start(transport);
    let mut xcp = Xcp::connect(Udp::connect(address).unwrap()).unwrap();
    read_and_write(&mut xcp, &running);
    measure_a_lot(&mut xcp, &running);

    let transport = Tcp::listen("127.0.0.1:0").unwrap();
    let address = transport.local_addr().unwrap();
    let running = slave().start(transport);
    for _ in 0..2 {
        // The next master comes after the first one.
        let mut xcp = Xcp::connect(Tcp::connect(address).unwrap()).unwrap();
        read_and_write(&mut xcp, &running);
        measure_a_lot(&mut xcp, &running);
    }
}

fn measure_a_lot(xcp: &mut Xcp<impl Transport>, slave: &RunningSlave) {
    // More than one packet has.
    let signals = [Signal::new("a", 0x1000, 2), Signal::new("b", 0x1100, 3000)];
    let mut daq = xcp.measure(&signals, &DaqConfig::default()).unwrap();
    let tables = daq.record(100 * MS).unwrap();
    assert_eq!(daq.lost(), canbus_xcp::Lost::default());
    daq.stop().unwrap();
    let [table] = &tables[..] else {
        panic!("{tables:?}")
    };
    assert!(table.times.len() > 10, "{}", table.times.len());
    let memory = slave.lock().memory().to_vec();
    for (column, start) in table.columns.iter().zip([0x1000, 0x1100]) {
        assert_eq!(column.values().len(), table.times.len());
        for value in column.values() {
            assert_eq!(value, &memory[start..start + column.size]);
        }
    }
}

#[test]
fn an_incomplete_block_is_repeated() {
    let slave = Slave::new(memory()).with_block_mode();
    let (mut xcp, slave) = start("xcp-block", slave, ids());
    let data = [9; 40];
    // The first packet of the block gets lost, so the next is out of sequence.
    slave.lock().ignore(2);
    xcp.write(0x10, &data).unwrap();
    assert_eq!(slave.lock().memory()[0x10..0x38], data);
}

#[test]
fn a_silent_or_busy_slave() {
    let (mut xcp, slave) = start("xcp-silent", Slave::new(memory()), ids());
    let expected = memory()[0x20..0x40].to_vec();
    slave.lock().ignore(1);
    assert_eq!(xcp.read(0x20, 32).unwrap(), expected);
    slave.lock().refuse(5, ErrorCode::BUSY);
    assert_eq!(xcp.read(0x20, 32).unwrap(), expected);
    slave.lock().refuse(1, ErrorCode::OUT_OF_RANGE);
    let e = xcp.read(0x20, 32).unwrap_err();
    assert_eq!(e.code(), Some(ErrorCode::OUT_OF_RANGE));
    assert_eq!(e.to_string(), "SET_MTA was refused: out of range");

    slave.lock().ignore(100);
    assert!(matches!(xcp.read(0x20, 1), Err(XcpError::Timeout)));
    // It goes on when the slave is back.
    slave.lock().ignore(0);
    assert_eq!(xcp.read(0x20, 32).unwrap(), expected);

    slave.lock().report(EventCode::SLEEP, &[1]);
    slave.lock().report(EventCode::COMMAND_PENDING, &[]);
    std::thread::sleep(50 * MS);
    xcp.read(0, 1).unwrap();
    let event = xcp.next_event().unwrap();
    assert_eq!((event.code, &event.data[..]), (EventCode::SLEEP, &[1][..]));
    assert_eq!(xcp.next_event(), None);
}

#[test]
fn seed_and_key() {
    let slave = || {
        let seed: Vec<u8> = (0..20).collect();
        let protected = Resources::CALIBRATION | Resources::DAQ;
        Slave::new(memory()).with_key(protected, seed, |resource, seed| {
            seed.iter().map(|byte| byte ^ resource.bits()).collect()
        })
    };
    let (mut xcp, running) = start("xcp-key", slave(), ids());
    let e = xcp.write(0, &[1; 20]).unwrap_err();
    assert_eq!(e.to_string(), "a key is needed for CALIBRATION | DAQ");
    xcp.set_key(|resource, seed| Some(seed.iter().map(|byte| byte ^ resource.bits()).collect()));
    xcp.write(0, &[1; 20]).unwrap();
    assert_eq!(running.lock().memory()[..20], [1; 20]);
    assert_eq!(xcp.locked().unwrap(), Resources::empty());

    let (mut xcp, _running) = start("xcp-wrong-key", slave(), ids());
    let result = xcp.unlock(Resources::DAQ, |_| vec![1, 2]);
    assert!(matches!(result, Err(XcpError::Locked(Resources::DAQ))));
}

#[test]
fn pages() {
    let (mut xcp, slave) = start("xcp-pages", Slave::new(memory()), ids());
    let original = slave.lock().memory()[0];
    xcp.write(0, &[!original]).unwrap();
    assert_eq!(xcp.segments().unwrap(), 1);
    xcp.set_page(0, 1, PageUser::Xcp).unwrap();
    assert_eq!(xcp.page(0, PageUser::Xcp).unwrap(), 1);
    assert_eq!(xcp.page(0, PageUser::Slave).unwrap(), 0);
    assert_eq!(xcp.read(0, 1).unwrap(), [original]);
    let e = xcp.write(0, &[0]).unwrap_err();
    assert_eq!(e.code(), Some(ErrorCode::WRITE_PROTECTED));
    xcp.copy_page(0, 1, 0).unwrap();
    xcp.set_all_pages(0, PageUser::Both).unwrap();
    assert_eq!(xcp.read(0, 1).unwrap(), [original]);
}

#[test]
fn measuring_with_all_ways_to_number_packets() {
    for (kind, granularity, big_endian, time) in [
        (0, 1, false, 4),
        (1, 1, true, 2),
        (2, 2, false, 2),
        (3, 1, true, 1),
        (0, 4, false, 0),
        (0, 1, true, 0),
    ] {
        let mut slave = Slave::new(memory())
            .with_id_field(kind)
            .with_granularity(granularity)
            .with_timestamp_size(time)
            .with_event("10 ms", 10 * MS)
            .with_event("2 ms", 2 * MS);
        if big_endian {
            slave = slave.with_big_endian();
        }
        let (mut xcp, slave) = start(&format!("xcp-daq-{kind}-{granularity}"), slave, ids());
        let g = u32::try_from(granularity).unwrap();
        let signals = [
            Signal::new("counter", 0x1000 / g, 1).at(1),
            Signal::new("long", 0x2000 / g, 13).at(1),
            Signal::new("slow", 0x3000 / g, 4),
        ];
        let events = xcp.daq_events().unwrap();
        assert_eq!(events[0].name, "10 ms");
        assert_eq!(events[1].cycle, 2 * MS);
        let mut daq = xcp.measure(&signals, &DaqConfig::default()).unwrap();
        // Reading and writing goes on meanwhile.
        for i in 0..20 {
            daq.xcp().write(0x1000 / g, &[i]).unwrap();
            assert_eq!(daq.xcp().read(0x1000 / g, 1).unwrap(), [i]);
            std::thread::sleep(3 * MS);
        }
        let tables = daq.record(200 * MS).unwrap();
        let lost = daq.lost();
        daq.stop().unwrap();
        assert_eq!(lost.samples, 0);
        let fast = tables.iter().find(|table| table.event == 1).unwrap();
        let slow = tables.iter().find(|table| table.event == 0).unwrap();
        assert!(fast.times.len() > 2 * slow.times.len());
        assert!(slow.times.len() > 5);
        assert!(fast.times.is_sorted(), "{:?}", fast.times);
        let duration = fast.times.last().unwrap() - fast.times[0];
        assert!((0.1..0.5).contains(&duration), "{duration}");
        let counter = &fast.columns[0];
        // It was changed while they were waiting to be taken.
        assert!(counter.bytes.is_sorted());
        assert!(counter.bytes[0] < 5 && *counter.bytes.last().unwrap() == 19);
        let expected = slave.lock().memory()[0x2000..0x200D].to_vec();
        assert!(fast.columns[1].values().all(|value| value == expected));
    }
}

#[test]
fn static_lists() {
    let list = |packets, entries, stimulates| StaticList {
        packets,
        entries,
        stimulates,
    };
    let slave = Slave::new(memory())
        .with_event("a", 5 * MS)
        .with_event("b", 5 * MS)
        .with_static_lists([list(1, 7, false), list(4, 2, false), list(2, 1, true)]);
    let (mut xcp, slave) = start("xcp-static", slave, ids());
    let signals = [Signal::new("x", 0x100, 9), Signal::new("y", 0x200, 1).at(1)];
    let config = DaqConfig::default().with_stimuli([Signal::new("z", 0x300, 7).at(1)]);
    let mut daq = xcp.measure(&signals, &config).unwrap();
    daq.stimulate("z", b"changed").unwrap();
    assert!(daq.stimulate("z", b"short").is_err());
    assert!(daq.stimulate("x", b"").is_err());
    let tables = daq.record(100 * MS).unwrap();
    assert!(tables.iter().all(|table| table.times.len() > 5));
    drop(daq);
    assert_eq!(slave.lock().memory()[0x300..0x307], *b"changed");
    let expected = slave.lock().memory()[0x100..0x109].to_vec();
    let x = tables.iter().find(|table| table.event == 0).unwrap();
    assert!(x.columns[0].values().all(|value| value == expected));

    // Too much for each of the lists.
    let e = xcp.measure(&[Signal::new("x", 0, 40)], &DaqConfig::default());
    assert!(matches!(e, Err(XcpError::Invalid(_))));
}

#[test]
fn programming() {
    for block in [false, true] {
        let mut slave = Slave::new(memory())
            .with_sector(0x1000, 0x400)
            .with_sector(0x1400, 0x400);
        if block {
            slave = slave.with_block_mode();
        }
        let (mut xcp, slave) = start(&format!("xcp-program-{block}"), slave, ids());
        let data = vec![0x5A; 0x500];
        let mut written = Vec::new();
        let config = ProgramConfig::default();
        xcp.program(&[(0x1100, &data), (0x1010, b"abc")], &config, |n| {
            written.push(n);
        })
        .unwrap();
        assert!(written.is_sorted());
        assert_eq!(written.last(), Some(&0x503));
        let slave = slave.lock();
        assert_eq!(slave.memory()[0x1100..0x1600], data);
        assert_eq!(slave.memory()[0x1010..0x1014], *b"abc\xFF");
        assert_eq!(slave.memory()[0x0FFF], memory()[0x0FFF]);
        assert!(!slave.is_connected());
    }
    let slave = Slave::new(memory()).with_sector(0x1000, 0x400);
    let (mut xcp, slave) = start("xcp-program-outside", slave, ids());
    let result = xcp.program(&[(0x1300, &[0; 0x200])], &ProgramConfig::default(), |_| {});
    assert_eq!(
        result.unwrap_err().to_string(),
        "the slave has no sector at 0x1400"
    );
    assert_eq!(slave.lock().flash(), memory());
}

/// Answers with whatever it is given.
struct Noise(Vec<Vec<u8>>);

impl Transport for Noise {
    fn send(&mut self, _: &[u8]) -> canbus_xcp::Result<()> {
        Ok(())
    }

    fn recv(&mut self, _: Duration) -> canbus_xcp::Result<Option<(canbus::Timestamp, Vec<u8>)>> {
        Ok(self
            .0
            .pop()
            .map(|packet| (canbus::Timestamp::now(), packet)))
    }

    fn max_len(&self) -> usize {
        64
    }
}

proptest! {
    #[test]
    fn nonsense_from_the_slave(
        mut packets in proptest::collection::vec(
            (prop_oneof![Just(0xFF_u8), Just(0xFE), any::<u8>()],
             proptest::collection::vec(any::<u8>(), 0..12)),
            0..60,
        ),
        granularity in 0_u8..3,
    ) {
        packets.push((0xFF, vec![0x1D, granularity << 1, 8, 8, 0, 1, 1]));
        let packets = packets
            .into_iter()
            .map(|(id, data)| [&[id][..], &data].concat())
            .collect();
        let config = Config::default().with_timeout(MS).with_retries(0);
        let mut xcp = Xcp::connect_with(Noise(packets), config).unwrap();
        let _ = xcp.id(1);
        let _ = xcp.read(0, 40);
        let _ = xcp.daq_events();
        let _ = xcp.program(&[(0, &[1, 2, 3])], &ProgramConfig::default(), |_| {});
        if let Ok(mut daq) = xcp.measure(&[Signal::new("a", 0, 9)], &DaqConfig::default()) {
            let _ = daq.record(MS);
        }
    }

    #[test]
    fn nonsense_from_the_master(
        packets in proptest::collection::vec(proptest::collection::vec(any::<u8>(), 0..10), 0..60),
        granularity in prop_oneof![Just(1_usize), Just(2), Just(4)],
        fixed: bool,
    ) {
        let mut slave = Slave::new(vec![0; 256])
            .with_granularity(granularity)
            .with_event("a", MS)
            .with_sector(0, 64)
            .with_block_mode();
        if fixed {
            slave = slave.with_static_lists([StaticList { packets: 2, entries: 2, stimulates: true }]);
        }
        slave.on_packet(&[0xFF, 0], Duration::ZERO);
        for (i, packet) in (0..).zip(packets) {
            slave.on_packet(&packet, MS * i);
            slave.on_timeout(MS * i);
            while slave.poll_transmit().is_some() {}
        }
    }
}
