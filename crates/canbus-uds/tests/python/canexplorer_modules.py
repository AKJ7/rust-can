"""Runs CANExplorer's simulated modules, or its clients, on a virtual bus whose frames go over
stdin and stdout: identifier, `x` or `s` for its kind, and data on each line. The arguments are
CANExplorer's folder and what to run."""

import asyncio
import sys
import threading

sys.path.insert(0, sys.argv[1])

import can  # noqa: E402

from can_explorer.core.bus.session import BusSession  # noqa: E402
from can_explorer.core.bus.sources import BusConfig, LiveSource  # noqa: E402
from can_explorer.core.diagnostics.isotp_client import IsoTpClient  # noqa: E402
from can_explorer.core.diagnostics.gmlan import GmlanClient  # noqa: E402
from can_explorer.core.diagnostics.kw1281 import Kw1281Client, Kw1281Transport  # noqa: E402
from can_explorer.core.diagnostics.kwp2000_client import KLineTransport, KwpClient  # noqa: E402
from can_explorer.core.diagnostics.tp20 import Tp20Client  # noqa: E402
from tests.unit.core.diagnostics.kwp_fakes import IsoTpModule, KLineModule, Kw1281Module  # noqa: E402
from tests.unit.core.diagnostics.test_tp20 import FakeModule  # noqa: E402


def bridge():
    bus = can.Bus("wire", interface="virtual", receive_own_messages=False)

    def out():
        while True:
            msg = bus.recv(1)
            if msg is not None:
                kind = "x" if msg.is_extended_id else "s"
                print(f"{msg.arbitration_id:x} {kind} {msg.data.hex()}", flush=True)

    def into():
        for line in sys.stdin:
            identifier, kind, *data = line.split()
            data = bytes.fromhex("".join(data))
            bus.send(
                can.Message(
                    arbitration_id=int(identifier, 16),
                    is_extended_id=kind == "x",
                    is_fd=len(data) > 8,
                    data=data,
                )
            )

    for target in (out, into):
        threading.Thread(target=target, daemon=True).start()


def reply(request):
    if request[0] == 0x36:
        return b"\x76" + request[:0:-1]
    from tests.unit.core.diagnostics.kwp_fakes import default_handler

    return default_handler(request)


async def use_kwp(client):
    assert await client.start_diagnostic_session(0x89) is not None
    # On a K-Line, it keeps the zeros at the end of a CAN FD frame.
    assert (await client.read_ecu_identification(0x9B)).rstrip(b"\0") == b"1J0906032"
    assert (await client.read_local_identifier(1))[:3] == bytes([1, 200, 21])
    await client.write_local_identifier(5, bytes(range(40)))
    await client.security_access(1, lambda level, seed: seed[::-1])
    refused = await client.request(b"\x31")
    assert not refused.positive


async def main(what):
    session = BusSession(LiveSource(BusConfig("virtual", "wire")))
    session.start()
    bridge()
    if what == "modules":
        modules = [
            FakeModule(session, handler=reply),
            KLineModule(session, 0x11, reply),
            IsoTpModule(session, 0x7E0, 0x7E8, reply),
            Kw1281Module(session, 0x17),
        ]
        print("ready", flush=True)
        await asyncio.Event().wait()
        del modules
    elif what == "tp20":
        async with Tp20Client(session, 0x01) as transport:
            await use_kwp(KwpClient(transport))
    elif what == "kline":
        await use_kwp(KwpClient(KLineTransport(session, 0x11)))
    elif what == "kw1281":
        client = Kw1281Client(Kw1281Transport(session, 0x17))
        ident = await client.read_identification()
        assert (ident.part_number, ident.coding) == ("1J0920905L", 400), ident
        assert [c.code for c in await client.read_fault_codes()] == [500, 640, 18007, 18008]
        assert await client.read_group(1)
        await client.login(12345, 99999)
    elif what == "gmlan":
        client = GmlanClient(IsoTpClient(session, 0x241, 0x641))
        assert await client.read_data_by_identifier(0x90) == b"W0L0AHL4865000001"
        await client.initiate_diagnostic_operation(2)
        await client.security_access(1, lambda level, seed: seed[::-1])
        assert await client.report_programmed_state() == 2
        await client.clear_dtcs()
    print("done", flush=True)
    session.stop()


asyncio.run(main(sys.argv[2]))
