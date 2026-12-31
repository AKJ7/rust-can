"""Asks a gateway through doipclient. Arguments: address and port."""

import sys

from doipclient import DoIPClient
from doipclient.messages import RoutingActivationRequest

host, port = sys.argv[1], int(sys.argv[2])
client = DoIPClient(
    host, 0x1001, tcp_port=port, udp_port=port, client_logical_address=0x0E00,
    activation_type=RoutingActivationRequest.ActivationType.Default,
)
status = client.request_entity_status()
assert (status.node_type, status.max_concurrent_sockets) == (0, 8), status
assert client.request_diagnostic_power_mode().diagnostic_power_mode == 1
client.request_alive_check  # answered by testers only
for _ in range(3):
    client.send_diagnostic(bytes.fromhex('22f190'))
    assert client.receive_diagnostic(timeout=2) == bytes.fromhex('62f190') + b'WVWZZZ1JZXW000001'
client.close()
print('ok')
