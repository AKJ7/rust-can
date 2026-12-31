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


class RustElm327Bus(RustBus):
    """The interface `rust_elm327`."""

    _name = "elm327"


class RustElm327KlineBus(RustBus):
    """The interface `rust_elm327_kline`."""

    _name = "elm327_kline"


class RustElm327VpwBus(RustBus):
    """The interface `rust_elm327_vpw`."""

    _name = "elm327_vpw"


class RustEtasBus(RustBus):
    """The interface `rust_etas`."""

    _name = "etas"


class RustGsUsbBus(RustBus):
    """The interface `rust_gs_usb`."""

    _name = "gs_usb"


class RustGvretBus(RustBus):
    """The interface `rust_gvret`."""

    _name = "gvret"


class RustIsCANBus(RustBus):
    """The interface `rust_iscan`."""

    _name = "iscan"


class RustIXXATBus(RustBus):
    """The interface `rust_ixxat`."""

    _name = "ixxat"


class RustJ1708Bus(RustBus):
    """The interface `rust_j1708`."""

    _name = "j1708"


class RustJ2534Bus(RustBus):
    """The interface `rust_j2534`."""

    _name = "j2534"


class RustKLineRawBus(RustBus):
    """The interface `rust_kline_raw`."""

    _name = "kline_raw"


class RustKvaserBus(RustBus):
    """The interface `rust_kvaser`."""

    _name = "kvaser"


class RustKvaserLinBus(RustBus):
    """The interface `rust_kvaser_lin`."""

    _name = "kvaser_lin"


class RustKvaserMacBus(RustBus):
    """The interface `rust_kvaser_mac`."""

    _name = "kvaser_mac"


class RustNeousysBus(RustBus):
    """The interface `rust_neousys`."""

    _name = "neousys"


class RustNeoViBus(RustBus):
    """The interface `rust_neovi`."""

    _name = "neovi"


class RustNiCanBus(RustBus):
    """The interface `rust_nican`."""

    _name = "nican"


class RustNiXNETBus(RustBus):
    """The interface `rust_nixnet`."""

    _name = "nixnet"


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


class RustSystecBus(RustBus):
    """The interface `rust_systec`."""

    _name = "systec"


class RustToomossBus(RustBus):
    """The interface `rust_toomoss`."""

    _name = "toomoss"


class RustTosunBus(RustBus):
    """The interface `rust_tosun`."""

    _name = "tosun"


class RustTosunLinBus(RustBus):
    """The interface `rust_tosun_lin`."""

    _name = "tosun_lin"


class RustUdpMulticastBus(RustBus):
    """The interface `rust_udp_multicast`."""

    _name = "udp_multicast"


class RustUsb2canBus(RustBus):
    """The interface `rust_usb2can`."""

    _name = "usb2can"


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


class RustZLGBus(RustBus):
    """The interface `rust_zlg`."""

    _name = "zlg"
