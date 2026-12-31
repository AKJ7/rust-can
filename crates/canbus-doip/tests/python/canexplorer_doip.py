"""CANExplorer's tester against our gateway, or its simulated entity for our tester.

Arguments: `tester PORT`, or `entity`, which prints its port and runs until its input ends."""

import asyncio
import os
import sys

sys.path.insert(0, os.environ['CANEXPLORER_SOURCE'])

from can_explorer.core.diagnostics import doip  # noqa: E402


async def tester(port: int) -> None:
    found = await doip.discover('127.0.0.1', port, timeout=0.3)
    assert [e.vin for e in found] == ['WVWZZZ1JZXW000001'], found
    async with doip.DoipClient('127.0.0.1', port) as client:
        queue = asyncio.Queue()
        client.add_receiver(0x1001, queue)
        await client.send_diagnostic(0x1001, bytes.fromhex('22f190'))
        answer = await asyncio.wait_for(queue.get(), 2)
        assert answer == bytes.fromhex('62f190') + b'WVWZZZ1JZXW000001', answer
        try:
            await client.send_diagnostic(0x2000, b'\x3e\x00')
        except doip.DoipError as e:
            assert 'unknown target address' in str(e), e
        else:
            raise AssertionError('0x2000 was acknowledged')
    print('ok')


class Echo:
    """Answers with the request, with the positive response's bit set."""

    def handle(self, request: bytes):
        return [bytes([request[0] | 0x40]) + request[1:]]


async def entity() -> None:
    parameters = {'targets': {0x1001: Echo()}, 'host': '127.0.0.1', 'port': 0}
    simulator = doip.DoipEntitySimulator(**parameters)
    await simulator.start()
    print(simulator.port, flush=True)
    await asyncio.get_running_loop().run_in_executor(None, sys.stdin.read)
    await simulator.stop()


asyncio.run(tester(int(sys.argv[2])) if sys.argv[1] == 'tester' else entity())
