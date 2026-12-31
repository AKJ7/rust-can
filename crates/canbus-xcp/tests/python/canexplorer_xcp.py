"""CANExplorer's masters and simulated slaves for XCP and CCP.

Arguments: `master PORT`, `slave udp|tcp OPTIONS`, `ccp-master big|little OWN_PORT PORT` or
`ccp-slave big|little`. Slaves print their port and run until their input ends."""

import asyncio
import os
import sys
import time

sys.path.insert(0, os.environ['CANEXPLORER_SOURCE'])

import can  # noqa: E402

from can_explorer.core.calibration import ccp, xcp  # noqa: E402
from can_explorer.core.calibration.can_command import CanCommandClient  # noqa: E402
from can_explorer.core.calibration.xcp_ethernet import XcpEthernetSlave, XcpEthernetTransport  # noqa: E402
from can_explorer.core.calibration.xcp_slave import DEFAULT_STATIC_LISTS, demo_key  # noqa: E402

MEMORY = bytes(i * 7 % 251 for i in range(0x10000))


async def until_the_end() -> None:
    await asyncio.get_running_loop().run_in_executor(None, sys.stdin.read)


async def slave(protocol: str, options: str) -> None:
    options = eval(options, {'DEFAULT_STATIC_LISTS': DEFAULT_STATIC_LISTS})  # Our own, from the test
    server = XcpEthernetSlave(protocol=protocol, memory=MEMORY, **options)
    print(await server.start(), flush=True)
    await until_the_end()
    await server.stop()


async def master(port: int) -> None:
    transport = XcpEthernetTransport('127.0.0.1', port)
    await transport.open()
    client = xcp.XcpClient(transport, demo_key)
    await client.connect()
    await client.unlock_all()  # It doesn't by itself for blocks
    size = client.address_granularity
    assert await client.get_id(1) == 'engine'
    assert await client.read(0x100 // size, 0, 700) == MEMORY[0x100 : 0x100 + 700]
    await client.write(0x200 // size, 0, bytes(range(200)))
    assert await client.read(0x200 // size, 0, 200) == bytes(range(200))
    assert (await client.verify_checksum(0x3000 // size, MEMORY[0x3000:0x3100]))['match']
    await client.set_cal_page(1)
    assert await client.read(0x200 // size, 0, 200) == MEMORY[0x200:0x2C8]
    await client.set_cal_page(0)
    events = await client.daq_events()
    assert [(e['name'], round(e['cycle'], 6)) for e in events] == [('10 ms', 0.01)], events

    samples = []
    signals = [xcp.DaqSignal('a', 0x1000 // size, 4), xcp.DaqSignal('b', 0x1100 // size, 1200)]
    stimuli = [xcp.DaqSignal('c', 0x1800 // size, 4)]
    measurement = await client.start_measurement(signals, samples.append, stimuli=stimuli)
    measurement.stimulate({'c': b'four'})
    await asyncio.sleep(0.3)
    await measurement.stop()
    assert len(samples) > 10 and measurement.lost == 0, (len(samples), measurement.lost)
    assert all(s.values == {'a': MEMORY[0x1000:0x1004], 'b': MEMORY[0x1100:0x15B0]} for s in samples)
    steps = [b.ecu_time - a.ecu_time for a, b in zip(samples, samples[1:])]
    assert 0.005 < sum(steps) / len(steps) < 0.02, steps
    assert await client.read(0x1800 // size, 0, 4) == b'four'

    data = bytes(range(256)) * 5
    await client.program_start()
    await client.program_clear(0x8000 // size, len(data))
    await client.program(0x8000 // size, data)
    await client.program_end()
    assert (await client.verify_checksum(0x8000 // size, data))['match']
    await client.program_reset()
    transport.close()
    print('ok')


class Session:
    """A CAN bus with two identifiers, as datagrams."""

    def __init__(self, receive_id: int):
        self.receive_id = receive_id
        self.listener = None
        self.peer = None

    async def open(self, port: int = 0) -> int:
        session = self

        class Protocol(asyncio.DatagramProtocol):
            def datagram_received(self, data, address):
                session.peer = address
                message = can.Message(
                    arbitration_id=session.receive_id, is_extended_id=False, data=data, timestamp=time.time(), is_rx=True
                )
                session.listener(message)

        loop = asyncio.get_running_loop()
        self.transport, _ = await loop.create_datagram_endpoint(Protocol, local_addr=('127.0.0.1', port))
        return self.transport.get_extra_info('sockname')[1]

    def add_message_listener(self, listener, ids=None):
        self.listener = listener

    def remove_message_listener(self, listener):
        self.listener = lambda message: None

    def send(self, message):
        self.transport.sendto(bytes(message.data), self.peer)


async def ccp_slave(order: str) -> None:
    session = Session(0x7E0)
    ccp.CcpSlaveSimulator(session, byte_order=order, memory=MEMORY, protected=3)
    print(await session.open(), flush=True)
    await until_the_end()


async def ccp_master(order: str, own_port: int, port: int) -> None:
    session = Session(0x7E1)
    await session.open(own_port)
    session.peer = ('127.0.0.1', port)
    client = ccp.CcpClient(CanCommandClient(session, 0x7E0, 0x7E1), 1, order, ccp.demo_key)
    await client.connect()
    assert (await client.exchange_id())['id'] == 'engine'
    assert await client.read(0x100, 0, 40) == MEMORY[0x100:0x128]
    await client.write(0x100, 0, bytes(range(20)))
    assert await client.read(0x100, 0, 20) == bytes(range(20))
    samples = []
    signals = [ccp.DaqSignal('a', 0x1000, 11)]
    measurement = await client.start_measurement(signals, samples.append)
    await asyncio.sleep(0.3)
    await measurement.stop()
    assert len(samples) > 10 and measurement.lost == 0, (len(samples), measurement.lost)
    assert all(s.values == {'a': MEMORY[0x1000:0x100B]} for s in samples)
    await client.disconnect()
    print('ok')


kind, *arguments = sys.argv[1:]
if kind == 'master':
    asyncio.run(master(int(arguments[0])))
elif kind == 'slave':
    asyncio.run(slave(*arguments))
elif kind == 'ccp-slave':
    asyncio.run(ccp_slave(*arguments))
else:
    asyncio.run(ccp_master(arguments[0], int(arguments[1]), int(arguments[2])))
