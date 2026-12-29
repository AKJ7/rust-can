"""Runs the simulated control unit of CANExplorer over stdin and stdout: one message in
hexadecimal digits on each line. The argument is CANExplorer's folder."""

import sys

sys.path.insert(0, sys.argv[1])

from can_explorer.core.bench.simulation import UdsServer  # noqa: E402

server = UdsServer(slow_routines=(0x0203,), max_block_length=0x42, s3_timeout=5.0)
server.dids[0x0100] = b"\x0b\xb8"
print("ready", flush=True)
for line in sys.stdin:
    for response in server.handle(bytes.fromhex(line)):
        print(response.hex(), flush=True)
    while server.outbox:
        print(server.outbox.pop(0).hex(), flush=True)
