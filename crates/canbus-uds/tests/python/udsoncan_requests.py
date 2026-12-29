"""Prints requests as udsoncan makes them: a name and hexadecimal digits on each line."""

from udsoncan import (
    Baudrate,
    CommunicationType,
    DataFormatIdentifier,
    DynamicDidDefinition,
    Filesize,
    MemoryLocation,
    services as s,
)


def show(name, request):
    print(name, request.get_payload().hex())


area = MemoryLocation(address=0x1234, memorysize=0x100, address_format=16, memorysize_format=16)
algorithm = bytes(range(16))
definition = DynamicDidDefinition(0x1234, position=1, memorysize=2)
definition.add(0x5678, position=3, memorysize=4)
auth = s.Authentication.make_request
show("session", s.DiagnosticSessionControl.make_request(3))
show("reset", s.ECUReset.make_request(4))
show("clear", s.ClearDiagnosticInformation.make_request(0x123456))
show("clear-memory", s.ClearDiagnosticInformation.make_request(0x123456, memory_selection=1))
dtc = s.ReadDTCInformation.make_request
show("dtc-status", dtc(2, status_mask=0x28))
show("dtc-snapshot", dtc(4, dtc=0x123456, snapshot_record_number=0xFF))
show("dtc-extended", dtc(6, dtc=0x123456, extended_data_record_number=2))
show("dtc-severity", dtc(8, status_mask=0x28, severity_mask=0x40))
show("dtc-one", dtc(9, dtc=0x123456))
show("dtc-memory", dtc(0x17, status_mask=0x28, memory_selection=3))
show("dtc-memory-snapshot", dtc(0x18, dtc=0x123456, snapshot_record_number=1, memory_selection=3))
show("read-memory", s.ReadMemoryByAddress.make_request(area))
show("write-memory", s.WriteMemoryByAddress.make_request(area, bytes(0x100)))
show("seed", s.SecurityAccess.make_request(3, s.SecurityAccess.Mode.RequestSeed))
show("key", s.SecurityAccess.make_request(3, s.SecurityAccess.Mode.SendKey, b"\1\2"))
both = CommunicationType(subnet=0, normal_msg=True, network_management_msg=True)
show("communication", s.CommunicationControl.make_request(3, both))
show("communication-node", s.CommunicationControl.make_request(4, both, node_id=0x0102))
show("auth-certificate", auth(1, communication_configuration=0, certificate_client=b"abc"))
show("auth-both", auth(2, communication_configuration=1, certificate_client=b"abc", challenge_client=b"de"))
show("auth-prove", auth(3, proof_of_ownership_client=b"abc"))
show("auth-transmit", auth(4, certificate_evaluation_id=0x0102, certificate_data=b"abc"))
show("auth-challenge", auth(5, communication_configuration=0, algorithm_indicator=algorithm))
show(
    "auth-answer",
    auth(7, algorithm_indicator=algorithm, proof_of_ownership_client=b"abc", challenge_client=b"de", additional_parameter=b"f"),
)
define = s.DynamicallyDefineDataIdentifier.make_request
show("define", define(1, did=0xF301, diddef=definition))
show("define-clear", define(3, did=0xF301))
show("routine", s.RoutineControl.make_request(0x0203, 1, b"\4"))
compressed = DataFormatIdentifier(compression=1, encryption=2)
show("download", s.RequestDownload.make_request(area, compressed))
show("upload", s.RequestUpload.make_request(area))
show("transfer", s.TransferData.make_request(5, b"\1\2"))
show("exit", s.RequestTransferExit.make_request(b"\1"))
file = s.RequestFileTransfer.make_request
size = Filesize(uncompressed=0x1234, compressed=0x0123, width=2)
show("file-add", file(1, "/a/b", compressed, size))
show("file-delete", file(2, "/a/b"))
show("file-read", file(4, "/a/b"))
show("file-directory", file(5, "/a"))
show("file-resume", file(6, "/a/b", filesize=size))
show("tester-present", s.TesterPresent.make_request())
show("dtc-setting", s.ControlDTCSetting.make_request(2, b"\1"))
fixed = Baudrate(500000, Baudrate.Type.Fixed)
show("link-fixed", s.LinkControl.make_request(1, fixed))
show("link", s.LinkControl.make_request(2, Baudrate(150000, Baudrate.Type.Specific)))
