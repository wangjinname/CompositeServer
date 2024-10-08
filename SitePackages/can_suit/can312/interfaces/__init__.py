"""
Interfaces contain low level implementations that interact with CAN hardware.
"""

from typing import Dict, Tuple

from .._entry_points import read_entry_points

__all__ = [
    "BACKENDS",
    "VALID_INTERFACES",
    "canalystii",
    "cantact",
    "etas",
    "gs_usb",
    "ics_neovi",
    "iscan",
    "ixxat",
    "kvaser",
    "neousys",
    "nican",
    "nixnet",
    "pcan",
    "robotell",
    "seeedstudio",
    "serial",
    "slcan",
    "socketcan",
    "socketcand",
    "systec",
    "udp_multicast",
    "usb2can",
    "vector",
    "virtual",
]

# interface_name => (module, classname)
BACKENDS: Dict[str, Tuple[str, str]] = {
    "kvaser": ("SitePackages.can_suit.can312.interfaces.kvaser", "KvaserBus"),
    "socketcan": ("SitePackages.can_suit.can312.interfaces.socketcan", "SocketcanBus"),
    "serial": ("SitePackages.can_suit.can312.interfaces.serial.serial_can", "SerialBus"),
    "pcan": ("SitePackages.can_suit.can312.interfaces.pcan", "PcanBus"),
    "usb2can": ("SitePackages.can_suit.can312.interfaces.usb2can", "Usb2canBus"),
    "ixxat": ("SitePackages.can_suit.can312.interfaces.ixxat", "IXXATBus"),
    "nican": ("SitePackages.can_suit.can312.interfaces.nican", "NicanBus"),
    "iscan": ("SitePackages.can_suit.can312.interfaces.iscan", "IscanBus"),
    "virtual": ("SitePackages.can_suit.can312.interfaces.virtual", "VirtualBus"),
    "udp_multicast": ("SitePackages.can_suit.can312.interfaces.udp_multicast", "UdpMulticastBus"),
    "neovi": ("SitePackages.can_suit.can312.interfaces.ics_neovi", "NeoViBus"),
    "vector": ("SitePackages.can_suit.can312.interfaces.vector", "VectorBus"),
    "slcan": ("SitePackages.can_suit.can312.interfaces.slcan", "slcanBus"),
    "robotell": ("SitePackages.can_suit.can312.interfaces.robotell", "robotellBus"),
    "canalystii": ("SitePackages.can_suit.can312.interfaces.canalystii", "CANalystIIBus"),
    "systec": ("SitePackages.can_suit.can312.interfaces.systec", "UcanBus"),
    "seeedstudio": ("SitePackages.can_suit.can312.interfaces.seeedstudio", "SeeedBus"),
    "cantact": ("SitePackages.can_suit.can312.interfaces.cantact", "CantactBus"),
    "gs_usb": ("SitePackages.can_suit.can312.interfaces.gs_usb", "GsUsbBus"),
    "nixnet": ("SitePackages.can_suit.can312.interfaces.nixnet", "NiXNETcanBus"),
    "neousys": ("SitePackages.can_suit.can312.interfaces.neousys", "NeousysBus"),
    "etas": ("SitePackages.can_suit.can312.interfaces.etas", "EtasBus"),
    "socketcand": ("SitePackages.can_suit.can312.interfaces.socketcand", "SocketCanDaemonBus"),
}


BACKENDS.update(
    {
        interface.key: (interface.module_name, interface.class_name)
        for interface in read_entry_points(group="can.interface")
    }
)

VALID_INTERFACES = frozenset(sorted(BACKENDS.keys()))
