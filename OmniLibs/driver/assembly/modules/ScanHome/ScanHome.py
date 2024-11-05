# -*- coding: utf-8 -*-
# Thirdparty
import time
import sys

# Location
from OmniLibs.driver.assembly.modules.ScanHome.defines import *

# Utils
from OmniLibs.utils.tools import HEXS2STR
from OmniLibs.utils.error import *
from OmniLibs import logger

# Local Thirdparty
from SitePackages import can
from SitePackages import MultiCANBusCustom


# /********************************************************************************************************************/
# /****************************************      ScanHome CAN module EOAT      ****************************************/
# /********************************************************************************************************************/
class ScanHome(object):
    def __init__(self, bus, config, connections, parameters):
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

        # cache
        self.__barcode = ""

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def initialize(self):
        """
            Initialize ScanHome scanner.

            :return:
        """
        self.__setting_sound()
        self.__scan_duration(SCAN_DURATION_60S)
        self.__power_mode(POWER_MODE_CONTINUOUS)
        self.__trigger_mode(TRIGGER_MODE_TRIGGER)

    def scan(self, block=False, timeout=5):
        self.__barcode = ""
        response = self.__start_scan()
        if response:
            self.__barcode = response
        if block:
            return self.get_scan(timeout)

    def get_scan(self, timeout=5):
        start = time.monotonic()
        while True:
            if time.monotonic() - start > timeout:
                self.__barcode = ""
                return self.__barcode

            try:
                respone = self.__can_custom.transmit(raw=None)
            except Exception as err:
                respone = ""

            self.__barcode += respone
            if self.__barcode:
                data = HEXS2STR(self.__barcode)
                data = data.strip()
                if '\r' in data:
                    barcode_data = data.split("\r")
                    recv = barcode_data[-1]
                else:
                    recv = data
                self.__barcode = ""
                return recv
            time.sleep(0.01)

    def stop_scan(self):
        self.__stop_scan()

    def unload(self):
        """
            Finalize ScanHome scanner, close communication connection.

            :return:
        """
        if self.__bus is None:
            self.__can_custom.shutdown()
            # Shutdown CAN bus
            if self.__notifier is not None:
                self.__notifier.stop()
            if self.__connection is not None:
                self.__connection.shutdown()

    # ///////////////////////////////////////////////////////////
    # ScanHome function declarations
    # ///////////////////////////////////////////////////////////
    def __reset_setting(self):
        """
            恢复出厂设置
        """
        can_frame = "08C6040800F2FF00FD35"
        response = self.__can_custom.transmit(can_frame, int(len(can_frame) / 2))
        if SUCCESS_RESPONSE not in response:
            error_message = "Failed to reset setting with response: %s" % response
            raise ExecuteError(XIMAGING_ERROR_SCANHOME_EXEC, error_message)
        return response.replace(SUCCESS_RESPONSE, "")

    def __scan_duration(self, duration):
        """
            设置扫描持续时间

            :param duration: 持续时间
        """
        if duration == SCAN_DURATION_4S:
            can_frame = "07C60408008828FE77"
        elif duration == SCAN_DURATION_10S:
            can_frame = "07C60408008864FE3B"
        elif duration == SCAN_DURATION_20S:
            can_frame = "08C6040800F2CF0CFD59"
        elif duration == SCAN_DURATION_30S:
            can_frame = "08C6040800F2CF0DFD58"
        elif duration == SCAN_DURATION_60S:
            can_frame = "08C6040800F2CF0EFD57"
        else:
            error_message = "Illegal duration param in setting scan duration"
            raise ExecuteError(XIMAGING_ERROR_SCANHOME_ILLPARAM, error_message)

        response = self.__can_custom.transmit(can_frame, int(len(can_frame) / 2))
        if SUCCESS_RESPONSE not in response:
            error_message = "Failed to set scan duration with response: %s" % response
            raise ExecuteError(XIMAGING_ERROR_SCANHOME_EXEC, error_message)
        return response.replace(SUCCESS_RESPONSE, "")

    def __power_mode(self, mode):
        """
            设置电源模式

            :param mode: 模式
        """
        if mode == POWER_MODE_CONTINUOUS:
            can_frame = "07C60408008000FEA7"
        elif mode == POWER_MODE_LOW:
            can_frame = "07C60408008001FEA6"
        else:
            error_message = "Illegal mode param in setting power mode"
            raise ExecuteError(XIMAGING_ERROR_SCANHOME_ILLPARAM, error_message)

        response = self.__can_custom.transmit(can_frame, int(len(can_frame) / 2))
        if SUCCESS_RESPONSE not in response:
            error_message = "Failed to set power mode with response: %s" % response
            raise ExecuteError(XIMAGING_ERROR_SCANHOME_EXEC, error_message)
        return response

    def __trigger_mode(self, mode):
        """
            设置触发模式

            :param mode: 模式
        """
        if mode == TRIGGER_MODE_MANUAL:
            can_frame = "07C60408008A00FE9D"
        elif mode == TRIGGER_MODE_CONTINUOUS:
            can_frame = "07C60408008A04FE99"
        elif mode == TRIGGER_MODE_INDUCTION:
            can_frame = "07C60408008A09FE94"
        elif mode == TRIGGER_MODE_TRIGGER:
            can_frame = "07C60408008A08FE95"
        else:
            error_message = "Illegal mode param in setting trigger mode"
            raise ExecuteError(XIMAGING_ERROR_SCANHOME_ILLPARAM, error_message)

        response = self.__can_custom.transmit(can_frame, int(len(can_frame) / 2))
        if SUCCESS_RESPONSE not in response:
            error_message = "Failed to set trigger mode with response: %s" % response
            raise ExecuteError(XIMAGING_ERROR_SCANHOME_EXEC, error_message)
        return response.replace(SUCCESS_RESPONSE, "")

    def __setting_sound(self, enable=False):
        """
            设置码参数提示音

            :param enable: 是否使能
        """
        if enable:
            can_frame = "08C6040800F20E01FE25"
        else:
            can_frame = "08C6040800F20E00FE26"

        response = self.__can_custom.transmit(can_frame, int(len(can_frame) / 2))
        if SUCCESS_RESPONSE not in response:
            error_message = "Failed to set setting sound with response: %s" % response
            raise ExecuteError(XIMAGING_ERROR_SCANHOME_EXEC, error_message)
        return response.replace(SUCCESS_RESPONSE, "")

    def __start_scan(self):
        can_frame = "04E40400FF14"
        response = self.__can_custom.transmit(can_frame, int(len(can_frame) / 2))
        if SUCCESS_RESPONSE not in response:
            error_message = "Failed to start scan with response: %s" % response
            raise ExecuteError(XIMAGING_ERROR_SCANHOME_EXEC, error_message)
        return response.replace(SUCCESS_RESPONSE, "")

    def __stop_scan(self):
        can_frame = "04E50400FF13"
        response = self.__can_custom.transmit(can_frame, int(len(can_frame) / 2))
        if SUCCESS_RESPONSE not in response:
            error_message = "Failed to set power mode with response: %s" % response
            raise ExecuteError(XIMAGING_ERROR_SCANHOME_EXEC, error_message)
        return response.replace(SUCCESS_RESPONSE, "")






