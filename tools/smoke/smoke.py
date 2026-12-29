"""The same as main.rs, with the published wheel."""

import rust_can

with (
    rust_can.Bus("smoke", interface="virtual") as first,
    rust_can.Bus("smoke", interface="virtual") as second,
):
    message = rust_can.Message(arbitration_id=0x123, data=[1, 2, 3], is_extended_id=False)
    first.send(message)
    received = second.recv(1)
    assert received is not None
    assert received.equals(message, timestamp_delta=None, check_channel=False)
    print(received)
