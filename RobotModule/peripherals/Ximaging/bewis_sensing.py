# -*- coding: utf-8 -*-
import serial
import threading
import time

# Utils
from Utils.error import *
from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('BewisSensing')


# /********************************************************************************************************************/
# /*****************************************      Bewis Sensing module      *******************************************/
# /********************************************************************************************************************/
def _check_event(func):
    """
        事件检查修饰器
    """
    def _wrapped_func(*args, **kwargs):
        if len(args) < 1 or not isinstance(args[0], BWSensing):
            error_message = 'Functions that use the handle parameter wrapper need "self" as the first statement'
            raise AssertError(XIMAGING_ERROR_FROZEN, error_message)

        _self = args[0]
        _self.check_event()
        ans = func(*args, **kwargs)
        return ans
    return _wrapped_func


class Communication(threading.Thread):
    __buffer_lock = False

    def __init__(self, port, baudrate, timeout):
        super().__init__()
        self.__buffer = []
        self.__recvMsgs = dict()

        self.__serial = serial.Serial(port, baudrate, bytesize=8, parity='N', stopbits=1, timeout=timeout)
        self.__isAlive = True
        self.start()

    def __lock_buffer(self):
        self.__buffer_lock = True

    def __unlock_buffer(self):
        self.__buffer_lock = False

    def __buffer_is_locked(self):
        return self.__buffer_lock

    def send(self, command):
        if self.__isAlive:
            self.__serial.write(bytes.fromhex(command))

    def run(self):
        while self.__isAlive:
            try:
                buf = self.__serial.read()
            except Exception:
                buf = b''
            if buf != b'':
                self.__lock_buffer()
                self.__buffer.append(buf)
                self.__unlock_buffer()
            time.sleep(0.001)

    def recv(self, clear=False):
        while self.__buffer_is_locked():
            time.sleep(0.001)

        self.__lock_buffer()
        data = self.__buffer
        if clear:
            self.__buffer = []
        self.__unlock_buffer()
        return data

    def clear(self):
        while self.__buffer_is_locked():
            time.sleep(0.001)

        self.__lock_buffer()
        self.__buffer = ""
        self.__unlock_buffer()

    def stop(self):
        self.__isAlive = False
        self.__serial.close()


class BWSensing(object):
    def __init__(self):
        self.__model = None
        self.__address = None
        self.__mode = OFFLINE
        self.__comm = None
        self.__is_comm = False
        self.__is_read = False
        # 回调方法
        self.callback_model = None
        self.callback = None

    @property
    def is_initialize(self):
        return self.__is_comm

    def initialize(self, model, address, mode=ONLINE):
        if not self.__comm:
            self.__model = model
            # RS232通讯
            if self.__model == 'RS485':
                port = address["port"]
                baudrate = address["baudrate"]
                timeout = address["timeout"]
                if mode == ONLINE:
                    self.__comm = Communication(port, baudrate, timeout)
                    time.sleep(0.5)
            else:
                raise Exception("Unrecognized BWSensing model.")
            self.__address = address
            self.__mode = mode
            self.__is_comm = True

    def finalize(self):
        if self.__comm:
            if self.__model == 'RS485':
                if self.__mode == ONLINE:
                    self.__comm.stop()
                    self.__comm = None
                self.__is_comm = False
            else:
                raise Exception("Unrecognized BWSensing model.")

    def __torxry(self, vint):
        if vint > 10000:
            return (vint - 10000) / 100.00
        elif vint < 10000:
            return ((10000 - vint) / 100.00) * -1
        else:
            return 0.00

    def __check_data(self, data):
        rdata = {"rx": 0.0, "ry": 0.0}
        for i in range(6):
            crx = data[i]["rx"] - data[0]["rx"]
            cry = data[i]["ry"] - data[0]["ry"]
            rdata["rx"] += data[i]["rx"]
            rdata["ry"] += data[i]["ry"]
            if crx > 0.03 or crx < -0.03 or cry > 0.03 or cry < -0.03:
                return False, rdata
        rdata["rx"] = float(format(rdata["rx"] / 6.0, '.4f'))
        rdata["ry"] = float(format(rdata["ry"] / 6.0, '.4f'))
        return True, rdata

    @_check_event
    def get_rxry(self):
        if self.__mode == OFFLINE:
            time.sleep(1)
            raise Exception("BWSensing is offline.")
        pose = {"rx": 0.0, "ry": 0.0}
        if not self.__is_read:
            self.__is_read = True
            datacheck = False
            cnt = 0
            while not datacheck:
                xydata = []
                for i in range(6):
                    time.sleep(0.2)
                    self.__comm.send("01030001000295CB")
                    time.sleep(0.2)
                    data = self.__comm.recv(clear=True)
                    if len(data) == 9:
                        rx = self.__torxry((ord(data[3]) * 16 * 16) + ord(data[4]))
                        ry = self.__torxry((ord(data[5]) * 16 * 16) + ord(data[6]))
                        xydata.append({"rx": rx, "ry": ry})
                    else:
                        raise Exception("Received data format error.")
                datacheck, pose = self.__check_data(xydata)
                cnt += 1
                if cnt > 3:
                    raise Exception("The level data is unstable.")
            self.__is_read = False
            return pose

    @_check_event
    def set_zero_relative(self):
        if self.__mode == OFFLINE:
            time.sleep(1)
            raise Exception("BWSensing is offline.")
        self.__comm.send("01 06 00 0A 00 01 68 08")
        time.sleep(0.2)
        data = self.__comm.recv(clear=True)
        logger.info("set_zero_relative data:{0}".format(data))
        return True

    @_check_event
    def set_zero_absolute(self):
        if self.__mode == OFFLINE:
            time.sleep(1)
            raise Exception("BWSensing is offline.")
        self.__comm.send("01 06 00 0A 00 00 A9 C8")
        time.sleep(0.2)
        data = self.__comm.recv(clear=True)
        logger.info("set_zero_absolute data:{0}".format(data))
        return True

    # ///////////////////////////////////////////////////////////
    # Callback function declarations
    # ///////////////////////////////////////////////////////////
    # Add by sjhuang 20240820
    def check_event(self):
        """
            检查外围设备是否发生异常事件

            :return:
        """
        pass

    # Add by sjhuang 20240718
    def peripheral_reset(self):
        """
            外围设备事件重置

            :return:
        """
        pass

    def enable_peripheral_event(self):
        """
            使能事件回调

            :return:
        """
        pass

    def peripheral_event_callback(self, event):
        """
            回调事件，调用注册的回调函数

            :return:
        """
        pass

    def peripheral_register_callback(self, model, callback):
        """
            注册事件回调

            :param model: 外围设备名称
            :param callback: 回调方法句柄

            :return:
        """
        self.callback_model = model
        self.callback = callback
    # Add by sjhuang 20240718 end
