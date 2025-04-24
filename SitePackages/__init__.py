# -*- coding: utf-8 -*-
import sys

if sys.version_info > (3, 10):
    print("import can312")
    from .can_suit import can312 as can
    from .canopen_suit import canopen312 as canopen

    # can about
    from .can_suit.can312.interfaces.pcan.pcan import PcanError

    # canopen about
    from .canopen_suit.canopen312.network import Network
    from .canopen_suit.canopen312.node.remote import RemoteNode
    from .canopen_suit.canopen312.sdo.exceptions import SdoCommunicationError
else:
    print("import can")
    from .can_suit import can as can
    from .canopen_suit import canopen as canopen

    # can about
    from .can_suit.can.interfaces.pcan.pcan import PcanError

    # canopen about
    from .canopen_suit.canopen.network import Network
    from .canopen_suit.canopen.node.remote import RemoteNode
    from .canopen_suit.canopen.sdo.exceptions import SdoCommunicationError

# Not Version control
from .cancustom import CANBusCustom, MultiCANBusCustom
from .modbus_queuer import ModbusQueuer
from .xmltodict import xmltodict
