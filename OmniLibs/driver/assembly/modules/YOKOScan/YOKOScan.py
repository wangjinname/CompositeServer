# -*- coding: utf-8 -*-
# Thirdparty
import time
import sys

# Location
from OmniLibs.driver.assembly.modules.YOKOScan.defines import *

# Utils
from OmniLibs.utils.tools import INT2HEXS, crc16_ibm
from OmniLibs.utils.error import *
from OmniLibs import logger

# Local Thirdparty
from SitePackages import can
from SitePackages import MultiCANBusCustom


# /********************************************************************************************************************/
# /****************************************      YOKOScan CAN module EOAT      ****************************************/
# /********************************************************************************************************************/
class YOKOScan(object):
    def __init__(self, bus, config, connections, parameters):
        self.__slave_id = config['id']
        self.__bus = bus
        self.__config = config
        self.__parameters = parameters
        if connections is not None:
            self.__connection = connections[bus]['bus']
            self.__notifier = connections[bus]['notifier']
        else:
            channel = config['channel_name']
            interface = config['interface']
            bitrate = config['baud_rate']
            # Create CAN client
            self.__connection = can.interface.Bus(channel=channel, interface=interface, bitrate=bitrate)
            self.__notifier = can.Notifier(self.__connection, [])
            time.sleep(0.5)
        self.__can_id = config['can_id']
        self.__can_custom = MultiCANBusCustom(self.__can_id, self.__connection, self.__notifier)
        self.__can_custom.initialize()

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def initialize(self):
        """
            Initialize Jodell EPG gripper.

            :return:
        """
        pass

    def unload(self):
        """
            Finalize Jodell EPG gripper, close communication connection.

            :return:
        """
        if self.__bus is None:
            self.__can_custom.shutdown()
            # Shutdown CAN bus
            if self.__notifier is not None:
                self.__notifier.stop()
            if self.__connection is not None:
                self.__connection.shutdown()


if __name__ == "__main__":

    def to_frame(mode, command, length, param):
        if mode == SET:
            if length > 0 and param is not None:
                key_frame = command + INT2HEXS(mode) + '0000' \
                            + INT2HEXS(length, byte_num=2, reverse=True) \
                            + INT2HEXS(param, byte_num=length, reverse=True)
            else:
                key_frame = command + INT2HEXS(mode) + '0000' + INT2HEXS(0, byte_num=2, reverse=True)
        else:
            key_frame = command + INT2HEXS(mode) + '0000' + INT2HEXS(0, byte_num=2, reverse=True)
        start_frame = SEND_FRAME_HEAD + DEVICE_ID + key_frame
        frame = start_frame + crc16_ibm(start_frame, True) + FRAME_TAIL
        return frame

    print(to_frame(SET, SCAN, 4, 0))
    print(to_frame(SET, '030101', 0, None))
    print(to_frame(READ, '020609', 0, None))

    tbus = can.interface.Bus(channel="PCAN_USBBUS1", interface='pcan', bitrate=1000000)
    # CAN bus notifier
    tnotifier = can.Notifier(tbus, [])
    can_custom = MultiCANBusCustom(0x0B, tbus, tnotifier)
    can_custom.initialize()
    can_frame = to_frame(SET, SCAN, 4, 0)
    # print(int(len(can_frame) / 2))
    print(can_custom.transmit(can_frame, int(len(can_frame) / 2)))
    time.sleep(1)
    can_custom.shutdown()




