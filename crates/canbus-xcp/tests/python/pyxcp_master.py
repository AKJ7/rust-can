"""pyXCP against our slave. Arguments: `UDP` or `TCP`, and the port."""

import sys
import time

from pyxcp.config import create_application_from_config, set_application
from pyxcp.daq_stim import DaqList, DaqOnlinePolicy
from pyxcp.master import Master

protocol, port = sys.argv[1], int(sys.argv[2])
memory = bytes(i * 7 % 251 for i in range(0x4000))


class Collect(DaqOnlinePolicy):
    def initialize(self):
        self.rows = []

    def on_daq_list(self, daq_list, timestamp0, timestamp1, payload):
        self.rows.append((daq_list, timestamp1, list(payload)))

    def finalize(self):
        pass


app = create_application_from_config(
    {'Transport': {'Eth': {'host': '127.0.0.1', 'port': port, 'protocol': protocol}}}, log_level=50
)
app.transport.layer = 'ETH'
app.transport.eth.host = '127.0.0.1'
app.transport.eth.port = port
app.transport.eth.protocol = protocol
set_application(app)
lists = [
    DaqList(
        name='fast',
        event_num=0,
        stim=False,
        enable_timestamps=True,
        measurements=[('a', 0x1000, 0, 'U32'), ('b', 0x2001, 0, 'U8'), ('c', 0x3000, 0, 'U16')],
        priority=0,
        prescaler=1,
    )
]
policy = Collect(lists)
with Master('eth', config=app, policy=policy) as xcp:
    xcp.connect()
    assert xcp.identifier(1) == 'engine', xcp.identifier(1)
    xcp.setMta(0x100)
    assert bytes(xcp.fetch(300)) == memory[0x100:0x100 + 300]
    xcp.setMta(0x200)
    xcp.download(bytes(range(100)))
    xcp.setMta(0x200)
    assert bytes(xcp.fetch(100)) == bytes(range(100))
    xcp.setMta(0)
    checksum = xcp.buildChecksum(0x100)
    assert checksum.checksumType == 'XCP_CRC_32', checksum
    policy.setup()
    policy.start()
    time.sleep(0.3)
    policy.stop()
    xcp.disconnect()
rows = policy.rows
assert len(rows) > 10, len(rows)
expected = {
    'a': int.from_bytes(memory[0x1000:0x1004], 'little'),
    'b': memory[0x2001],
    'c': int.from_bytes(memory[0x3000:0x3002], 'little'),
}
names = [name for name, _ in lists[0].headers]  # It sorts them
for row in rows:
    values = dict(zip(names, row[2], strict=True))
    if values != expected:
        sys.exit(f'{values} is not {expected}')
print('ok')
