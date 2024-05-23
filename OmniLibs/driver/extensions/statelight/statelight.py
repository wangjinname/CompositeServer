# -*- coding: utf-8 -*-
# Thirdparty
import threading
import time
import queue

from pymodbus.client.sync import ModbusSerialClient as ModbusClient

# Utils
from OmniLibs.utils.error import *
from OmniLibs import logger


# /********************************************************************************************************************/
# /**********************************************      State Light      ***********************************************/
# /********************************************************************************************************************/
# Constants used for working mode
OFFLINE = 0
ONLINE = 1

# Constants used for modbus address
ADDRESS_SET_COLOR = 0x00
ADDRESS_SET_MODE = 0x08

# Constants used for RGB
RED = 0xFF
GREEN = 0xFF
BLUE = 0xFF

# Constants used for color mode
BREATHE = 0x01
FLASH = 0x02
TUNNING = 0x03
SWITCH = 0x04


class StateLight(threading.Thread):
    def __init__(self, connection, mode=ONLINE):
        threading.Thread.__init__(self)
        self.setDaemon(True)
        # Connection params
        self.__connection = connection
        # Working mode
        self.__mode = mode
        # Communication handle
        self.__comm = None
        # Color Maps
        #   状态      名称          颜色
        #  Cease    静置状态      #005000（绿色）
        #  Pause    运动暂停      #505050（蓝青色）
        # Release   关节解锁      #505000（叶绿色）
        #  Halt     不可运动      #501000（土黄色）
        #  Error    运动错误      #500000（红色）
        #  Move     关节运动      #005050（蓝色） # 暂时屏蔽 颜色表示等同于Cease
        self.__color_maps = {"cease": "#005000", "pause": "#505050",
                             "release": "#505000", "halt": "#501000",
                             "error": "#500000", "move": "#005000"}
        self.__color = [None, None, None]
        # Queue
        self.__queue = queue.Queue()
        # Flag
        self.__is_active = False

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def initialize(self):
        # Create modbus client
        port = self.__connection['port']
        baudrate = self.__connection['baudrate']
        bytesize = self.__connection['bytesize']
        parity = self.__connection['parity']
        stopbits = self.__connection['stopbits']
        timeout = self.__connection['timeout']
        if 'color_maps' in self.__connection:
            color_maps = self.__connection['color_maps']
            for color in color_maps.keys():
                self.__color_maps[color] = color_maps[color]
        self.__comm = ModbusClient(port=port, baudrate=baudrate,
                                   databits=bytesize, parity=parity, stopbits=stopbits,
                                   errorcheck="crc", method="RTU", timeout=timeout)
        connected = self.__comm.connect()
        if not connected:
            error_message = "Open channel failed with %s" % self.__connection
            raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, error_message)
        time.sleep(0.1)
        self.start()

    def finalize(self):
        self.__is_active = False
        self.join()
        if self.__comm is not None:
            self.__comm.close()

    def run(self):
        self.__is_active = True
        while self.__is_active:
            try:
                color = self.__queue.get(timeout=0.1)
            except Exception:
                pass
            else:
                while True:
                    try:
                        self.__set_rgb(color[0], color[1], color[2])
                        break
                    except Exception as err:
                        logger.warning(repr(err))
                        time.sleep(0.1)
            time.sleep(0.2)

    def __set_rgb(self, r, g, b, w=0x00):
        """
            Set RGB value

            :param r: Red light value
            :param g: Green light value
            :param b: Blue light value
            :param w: White light value

            :return:
        """
        if self.__mode == OFFLINE:
            return
        try:
            # 设置RGB
            if self.__color != [r, g, b]:
                response = self.__comm.write_registers(address=ADDRESS_SET_COLOR,
                                                       values=[r, g, b, w],
                                                       unit=self.__connection['id'])

                if response.isError():
                    raise Exception(response.message)
                self.__color = [r, g, b]
        except Exception as err:
            error_message = "Failed to set RGB value with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_STATELIGHT_EXEC, error_message)

    def set_state(self, state):
        if state not in self.__color_maps.keys():
            error_message = "This state(%s) color not in color maps" % str(state)
            raise ExecuteError(XIMAGING_ERROR_STATELIGHT_EXEC, error_message)

        color = self.__color_maps[state]
        r = int(color[1:3], 16)
        g = int(color[3:5], 16)
        b = int(color[5:7], 16)
        self.__queue.put([r, g, b])

    def set_rgb(self, r, g, b, w=0x00):
        """
            Set RGB value

            :param r: Red light value
            :param g: Green light value
            :param b: Blue light value
            :param w: White light value

            :return:
        """
        self.__queue.put([r, g, b])
