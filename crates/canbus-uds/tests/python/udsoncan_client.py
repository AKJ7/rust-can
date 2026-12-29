"""Uses the client of udsoncan against the Rust server, over stdin and stdout: one message in
hexadecimal digits on each line. The results go to stderr."""

import queue
import sys
import threading

import udsoncan
from udsoncan import (
    AsciiCodec,
    Baudrate,
    CommunicationType,
    DidCodec,
    DynamicDidDefinition,
    Filesize,
    MemoryLocation,
)
from udsoncan.client import Client
from udsoncan.connections import BaseConnection
from udsoncan.exceptions import NegativeResponseException, TimeoutException


class Pipe(BaseConnection):
    def __init__(self):
        super().__init__()
        self.lines = queue.Queue()
        threading.Thread(target=self.read, daemon=True).start()

    def read(self):
        for line in sys.stdin:
            self.lines.put(bytes.fromhex(line))

    def specific_send(self, payload, timeout=None):
        print(payload.hex(), flush=True)

    def specific_wait_frame(self, timeout=None):
        try:
            return self.lines.get(timeout=timeout)
        except queue.Empty:
            raise TimeoutException("nothing came") from None

    def open(self):
        return self

    def close(self):
        pass

    def is_open(self):
        return True

    def empty_rxqueue(self):
        while not self.lines.empty():
            self.lines.get()


def refused(code, function, *args, **kwargs):
    try:
        function(*args, **kwargs)
    except NegativeResponseException as e:
        assert e.response.code == code, e
    else:
        raise AssertionError(f"not refused with {code:#x}")


config = dict(udsoncan.configs.default_client_config)
config["data_identifiers"] = {0xF190: AsciiCodec(17), 0x0100: DidCodec(">H"), 0xF201: DidCodec("B")}
config["input_output"] = {0x0100: DidCodec(">H")}
config["security_algo"] = lambda level, seed, params: bytes(b ^ 0xFF for b in seed)
VIN = "WVWZZZ1JZXW000001"

with Client(Pipe(), config=config) as c:
    assert c.read_data_by_identifier_first(0xF190) == VIN
    values = c.read_data_by_identifier([0xF190, 0x0100]).service_data.values
    assert values == {0xF190: VIN, 0x0100: (0x0102,)}, values
    refused(0x31, c.test_data_identifier, [0x0999])
    timing = c.change_session(3).service_data
    assert (timing.p2_server_max, timing.p2_star_server_max) == (0.05, 5.0)
    with c.suppress_positive_response:
        c.tester_present()
    c.tester_present()

    refused(0x35, c.send_key, 1, b"\0") if c.request_seed(1).service_data.seed else None
    c.unlock_security_access(1)
    c.write_data_by_identifier(0x0100, 0x0304)
    assert c.read_data_by_identifier_first(0x0100) == (0x0304,)
    c.io_control(0x0100, control_param=3, values=[0x0909])
    c.io_control(0x0100, control_param=0)
    c.communication_control(1, CommunicationType(subnet=0, normal_msg=True))
    c.control_dtc_setting(2)
    c.control_dtc_setting(1)
    assert c.start_routine(0x0201, b"\5").service_data.routine_status_record == b"\1\5"
    refused(0x24, c.link_control, 3)
    c.link_control(2, Baudrate(500000, Baudrate.Type.Specific))
    c.link_control(3)

    dtcs = c.get_dtc_by_status_mask(0xFF).service_data.dtcs
    assert [(d.id, d.status.get_byte_as_int()) for d in dtcs] == [(0x0A9B17, 0x28), (0xC10000, 4)]
    assert c.get_number_of_dtc_by_status_mask(8).service_data.dtc_count == 1
    assert len(c.get_supported_dtc().service_data.dtcs) == 2
    assert c.get_dtc_fault_counter().service_data.dtcs[0].fault_counter == 5
    assert c.get_dtc_severity(0x0A9B17).service_data.dtcs[0].severity.get_byte_as_int() == 0x40
    assert len(c.get_dtc_by_status_severity_mask(0xFF, 0x40).service_data.dtcs) == 1
    assert len(c.get_first_confirmed_dtc().service_data.dtcs) == 1
    snapshots = c.get_dtc_snapshot_by_dtc_number(0x0A9B17).service_data.dtcs[0].snapshots
    assert (snapshots[0].record_number, snapshots[0].did) == (1, 0x0100)
    assert c.get_dtc_snapshot_identification().service_data.dtc_count == 1
    extended = c.get_dtc_extended_data_by_dtc_number(0x0A9B17, data_size=1).service_data
    assert extended.dtcs[0].extended_data[0].raw_data == b"\xab"
    assert len(c.get_wwh_obd_dtc_by_status_mask(0x33, 0xFF, 0x40, 0).service_data.dtcs) == 1
    # Not get_wwh_obd_dtc_with_permanent_status: it expects a severity in each record, which other
    # sources, and the name of the record in the standard, don't have.
    c.clear_dtc(0xC10000)
    assert len(c.get_dtc_by_status_mask(0xFF).service_data.dtcs) == 1

    c.dynamically_define_did(0xF201, DynamicDidDefinition(0x0100, position=2, memorysize=1))
    assert c.read_data_by_identifier_first(0xF201) == (4,)
    c.clear_dynamically_defined_did(0xF201)
    refused(0x31, c.read_data_by_identifier, 0xF201)

    certificate = c.verify_certificate_unidirectional(0, b"me").service_data
    c.proof_of_ownership(b"me" + certificate.challenge_server)
    c.deauthenticate()
    algorithm = bytes(range(16))
    challenge = c.request_challenge_for_authentication(0, algorithm).service_data
    assert challenge.algorithm_indicator == algorithm
    c.verify_proof_of_ownership_unidirectional(algorithm, challenge.challenge_server)
    c.authentication_configuration()

    length = c.add_file("/a", filesize=Filesize(3)).service_data.max_length
    assert length == 1026
    c.transfer_data(1, b"abc")
    c.request_transfer_exit()
    read = c.read_file("/a").service_data
    assert read.filesize.uncompressed == 3
    assert c.transfer_data(1).service_data.parameter_records == b"abc"
    c.request_transfer_exit()
    assert c.read_dir("/").service_data.dirinfo_length == 3
    c.transfer_data(1)
    c.request_transfer_exit()
    c.delete_file("/a")

    area = MemoryLocation(address=0x1000, memorysize=4, address_format=32, memorysize_format=8)
    c.write_memory_by_address(area, b"\1\2\3\4")
    assert c.read_memory_by_address(area).service_data.memory_block == b"\1\2\3\4"
    c.change_session(2)
    c.unlock_security_access(1)
    assert c.request_download(area).service_data.max_length == 1026
    c.transfer_data(1, b"\5\6\7\x08")
    c.request_transfer_exit()
    c.request_upload(area)
    assert c.transfer_data(1).service_data.parameter_records == b"\5\6\7\x08"
    c.request_transfer_exit()
    c.ecu_reset(1)
    # Answers after "response pending".
    assert c.start_routine(0x0202).service_data.routine_status_record == b""
print("done", file=sys.stderr)
