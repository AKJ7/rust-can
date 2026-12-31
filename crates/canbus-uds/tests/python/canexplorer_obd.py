"""Runs CANExplorer's simulated OBD-II control unit over stdin and stdout: one message in
hexadecimal digits on each line. The argument is CANExplorer's folder."""

import sys

sys.path.insert(0, sys.argv[1])

from can_explorer.core.diagnostics.obd import ObdServer  # noqa: E402

server = ObdServer()
for line in sys.stdin:
    (response,) = server.handle(bytes.fromhex(line))
    print(response.hex(), flush=True)
