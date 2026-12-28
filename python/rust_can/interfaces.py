"""The bus classes, one for each interface. python-can finds them as `rust_<name>`."""

from .bus import RustBus


class RustCANalystIIBus(RustBus):
    """The interface `rust_canalystii`."""

    _name = "canalystii"


class RustCANExplorerRemoteBus(RustBus):
    """The interface `rust_canexplorer_remote`."""

    _name = "canexplorer_remote"


class RustCantactBus(RustBus):
    """The interface `rust_cantact`."""

    _name = "cantact"


class RustGsUsbBus(RustBus):
    """The interface `rust_gs_usb`."""

    _name = "gs_usb"


class RustGvretBus(RustBus):
    """The interface `rust_gvret`."""

    _name = "gvret"


class RustJ2534Bus(RustBus):
    """The interface `rust_j2534`."""

    _name = "j2534"


class RustKvaserBus(RustBus):
    """The interface `rust_kvaser`."""

    _name = "kvaser"


class RustKvaserLinBus(RustBus):
    """The interface `rust_kvaser_lin`."""

    _name = "kvaser_lin"


class RustPandaBus(RustBus):
    """The interface `rust_panda`."""

    _name = "panda"


class RustPandaUdpBus(RustBus):
    """The interface `rust_panda_udp`."""

    _name = "panda_udp"


class RustPcanBus(RustBus):
    """The interface `rust_pcan`."""

    _name = "pcan"


class RustPlinBus(RustBus):
    """The interface `rust_plin`."""

    _name = "plin"


class RustRobotellBus(RustBus):
    """The interface `rust_robotell`."""

    _name = "robotell"


class RustRP1210Bus(RustBus):
    """The interface `rust_rp1210`."""

    _name = "rp1210"


class RustSeeedstudioBus(RustBus):
    """The interface `rust_seeedstudio`."""

    _name = "seeedstudio"


class RustSerialBus(RustBus):
    """The interface `rust_serial`."""

    _name = "serial"


class RustSlcanBus(RustBus):
    """The interface `rust_slcan`."""

    _name = "slcan"


class RustSocketcanBus(RustBus):
    """The interface `rust_socketcan`."""

    _name = "socketcan"


class RustSocketcandBus(RustBus):
    """The interface `rust_socketcand`."""

    _name = "socketcand"


class RustTosunLinBus(RustBus):
    """The interface `rust_tosun_lin`."""

    _name = "tosun_lin"


class RustUdpMulticastBus(RustBus):
    """The interface `rust_udp_multicast`."""

    _name = "udp_multicast"


class RustUsbCanAnalyzerBus(RustBus):
    """The interface `rust_usbcan_analyzer`."""

    _name = "usbcan_analyzer"


class RustVectorBus(RustBus):
    """The interface `rust_vector`."""

    _name = "vector"


class RustVectorLinBus(RustBus):
    """The interface `rust_vector_lin`."""

    _name = "vector_lin"


class RustVirtualBus(RustBus):
    """The interface `rust_virtual`."""

    _name = "virtual"
