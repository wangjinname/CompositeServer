# -*- coding: utf-8 -*-
# Thirdparty
import serial
import threading
import random
import time

# Location
from RobotModule.peripherals.defines import *

# Utils
from Utils.error import *
from Utils.defines import OFFLINE, ONLINE
from Utils.tools import *
from Utils.logger import LoggerManager

logger = LoggerManager().getLogger('peripheral')


WORKING_TYPE_PASSIVE = 0  # 被动模式
WORKING_TYPE_ACTIVE = 1  # 主动模式


# /********************************************************************************************************************/
# /********************************************      ScanCode module      *********************************************/
# /********************************************************************************************************************/
def _check_event(func):
    """
        事件检查修饰器
    """
    def _wrapped_func(*args, **kwargs):
        if len(args) < 1 or not isinstance(args[0], ScanCode):
            error_message = 'Functions that use the handle parameter wrapper need "self" as the first statement'
            raise AssertError(XIMAGING_ERROR_FROZEN, error_message)

        _self = args[0]
        _self.check_event()
        ans = func(*args, **kwargs)
        return ans
    return _wrapped_func


class Communication(threading.Thread):
    __buffer_lock = False

    def __init__(self, port, baudrate, timeout, bytesize=8, parity='N', stopbits=1):
        super().__init__()
        self.__buffer = ""
        self.__recvMsgs = dict()

        self.__serial = serial.Serial(port, baudrate,
                                      bytesize=bytesize, parity=parity, stopbits=stopbits, timeout=timeout)
        self.__isAlive = True

        # 通讯回调
        self.callback = None

        # 启动线程
        self.start()

    def __lock_buffer(self):
        self.__buffer_lock = True

    def __unlock_buffer(self):
        self.__buffer_lock = False

    def __buffer_is_locked(self):
        return self.__buffer_lock

    def run(self):
        """
            串口通讯接收循环

            :return:
        """
        while self.__isAlive:
            try:
                buf = self.__serial.read()
            except serial.PortNotOpenError:
                error_message = 'Serial Port not open error raise in barcode scanner when recv'
                logger.error(error_message)
                if callable(self.callback):
                    callback_event = {
                        'type': PeripheralErrorType.PeripheralError_Disconnected,
                        'content': error_message
                    }
                    self.callback(callback_event)
                self.__isAlive = False
                break
            except Exception as err:
                buf = b''
            if buf != b'':
                buf = str(binascii.b2a_hex(buf))[2:-1]
                self.__lock_buffer()
                self.__buffer += buf
                self.__unlock_buffer()
            time.sleep(0.01)

    def send(self, command):
        """
            串口通讯发送命令

            :param command: 串口命令

            :return:
        """
        if self.__isAlive:
            try:
                self.__serial.write(bytes.fromhex(command))
            except serial.PortNotOpenError:
                error_message = 'Serial Port not open error raise in barcode scanner when send'
                logger.error(error_message)
                if callable(self.callback):
                    callback_event = {
                        'type': PeripheralErrorType.PeripheralError_Disconnected,
                        'content': error_message
                    }
                    self.callback(callback_event)
                self.__isAlive = False
        else:
            raise Exception('Serial is not alive when send')

    def recv(self, clear=False):
        """
            串口通讯接收命令

            :param clear: 是否清除接收缓存

            :return:
        """
        if not self.__isAlive:
            raise Exception('Serial is not alive when recv')

        while self.__buffer_is_locked():
            time.sleep(0.001)

        self.__lock_buffer()
        data = self.__buffer
        if clear:
            self.__buffer = ""
        self.__unlock_buffer()
        return data

    def clear(self):
        """
            串口通讯清除接收缓存

            :return:
        """
        while self.__buffer_is_locked():
            time.sleep(0.001)

        self.__lock_buffer()
        self.__buffer = ""
        self.__unlock_buffer()

    def stop(self):
        """
            关闭

            :return:
        """
        self.__isAlive = False
        self.__serial.close()

    def set_event_callback(self, callback):
        """
            设置串口异常回调

            :param callback: 回调方法句柄

            :return:
        """
        self.callback = callback


class ScanCode(object):
    def __init__(self):
        self.__working_type = WORKING_TYPE_PASSIVE
        self.__model = None
        self.__address = None
        self.__mode = OFFLINE
        self.__comm = None
        self.__is_comm = False
        self.__is_scan = False
        # 错误记录
        self.last_error = None
        # 回调方法
        self.callback_model = None
        self.callback = None

    @property
    def is_initialize(self):
        return self.__is_comm

    def initialize(self, model, address, working_type=WORKING_TYPE_PASSIVE, mode=ONLINE):
        try:
            # bytesize=8, parity='N', stopbits=1
            if not self.__comm:
                self.__model = model
                # RS232通讯
                if self.__model == 'RS232':
                    port = address["port"]
                    baudrate = address["baudrate"]
                    timeout = address["timeout"]
                    bytesize = 8
                    if 'bytesize' in address.keys():
                        bytesize = address["bytesize"]
                    parity = 'N'
                    if 'parity' in address.keys():
                        parity = address["parity"]
                    stopbits = 1
                    if 'stopbits' in address.keys():
                        stopbits = address["stopbits"]
                    if mode == ONLINE:
                        self.__comm = Communication(port, baudrate, timeout, bytesize, parity, stopbits)
                        time.sleep(0.5)
                elif self.__model == 'NLSCAN':
                    port = address["port"]
                    baudrate = address["baudrate"]
                    timeout = address["timeout"]
                    bytesize = 8
                    if 'bytesize' in address.keys():
                        bytesize = address["bytesize"]
                    parity = 'N'
                    if 'parity' in address.keys():
                        parity = address["parity"]
                    stopbits = 1
                    if 'stopbits' in address.keys():
                        stopbits = address["stopbits"]
                    if mode == ONLINE:
                        self.__comm = Communication(port, baudrate, timeout, bytesize, parity, stopbits)
                        time.sleep(0.5)
                else:
                    raise Exception("Unrecognized ScanCode model")
                self.__working_type = working_type
                self.__address = address
                self.__mode = mode
                self.__is_comm = True
        except Exception as err:
            raise PeripheralError(PeripheralErrorType.PeripheralError_ConnectFailed, repr(err))

    def finalize(self):
        try:
            if self.__comm:
                if self.__model == 'RS232':
                    if self.__mode == ONLINE:
                        self.__comm.stop()
                        self.__comm = None
                    self.__is_comm = False
                elif self.__model == 'NLSCAN':
                    if self.__mode == ONLINE:
                        self.__comm.stop()
                        self.__comm = None
                    self.__is_comm = False
                else:
                    raise Exception("Unrecognized ScanCode model")
        except Exception as err:
            logger.warning("Finalize failed in barcode scanner with error: %s" % (repr(err)))

    @_check_event
    def scan(self, block=False, timeout=5):
        if self.__mode == OFFLINE:
            time.sleep(1)
            return ""

        if self.__model == 'RS232':
            try:
                self.__comm.recv(clear=True)
                if self.__working_type == WORKING_TYPE_ACTIVE:
                    self.__comm.send("04E40400FF14")
                    time.sleep(0.1)
                    self.__is_scan = True
                if block:
                    barcode = self.get_scan(timeout)
                    self.stop_scan()
                    return barcode
                else:
                    return ""
            except Exception as err:
                raise PeripheralError(PeripheralErrorType.PeripheralError_ExecuteError, repr(err))
        elif self.__model == 'NLSCAN':
            try:
                self.__comm.recv(clear=True)
                if self.__working_type == WORKING_TYPE_ACTIVE:
                    self.__comm.send("015404")
                    time.sleep(0.1)
                    self.__is_scan = True
                if block:
                    barcode = self.get_scan(timeout)
                    self.stop_scan()
                    return barcode
                else:
                    return ""
            except Exception as err:
                raise PeripheralError(PeripheralErrorType.PeripheralError_ExecuteError, repr(err))

    @_check_event
    def get_scan(self, timeout=5):
        if self.__mode == OFFLINE:
            barcode = "%s%s%s%s-%s%s%s%s" % (random.randint(0, 9), random.randint(0, 9),
                                             random.randint(0, 9), random.randint(0, 9),
                                             random.randint(0, 9), random.randint(0, 9),
                                             random.randint(0, 9), random.randint(0, 9))
            return barcode

        # if not self.__is_scan:
        #     return ""

        if self.__model == 'RS232':
            try:
                data = ""
                length = 0
                start = time.monotonic()
                while self.__is_comm:
                    if time.monotonic() - start > timeout:
                        return ""

                    if self.__working_type == WORKING_TYPE_ACTIVE:
                        if not self.__is_scan:
                            data = self.__comm.recv(clear=True)
                            break

                    data = self.__comm.recv()
                    if data != "":
                        if length != len(data):
                            length = len(data)
                            time.sleep(0.1)
                        else:
                            data = self.__comm.recv(clear=True)
                            break
                    time.sleep(0.01)

                if "5c7830345c7864305c7830305c7830305c7866662c" in data:
                    data = data.replace("5c7830345c7864305c7830305c7830305c7866662c", "")
                if "04d00000ff2c" in data:
                    data = data.replace("04d00000ff2c", "")
                print(data)
                data = HEXS2STR(data)
                data = data.strip()
                if '\r' in data:
                    barcode_data = data.split("\r")
                    recv = barcode_data[-1]
                else:
                    recv = data
                return recv
            except Exception as err:
                raise PeripheralError(PeripheralErrorType.PeripheralError_ExecuteError, repr(err))
        elif self.__model == 'NLSCAN':
            try:
                data = ""
                length = 0
                start = time.monotonic()
                while self.__is_comm:
                    if time.monotonic() - start > timeout:
                        return ""

                    if self.__working_type == WORKING_TYPE_ACTIVE:
                        if not self.__is_scan:
                            data = self.__comm.recv(clear=True)
                            break

                    data = self.__comm.recv()
                    if data != "":
                        if length != len(data):
                            length = len(data)
                            time.sleep(0.1)
                        else:
                            data = self.__comm.recv(clear=True)
                            break
                    time.sleep(0.01)

                print(data)
                data = HEXS2STR(data)
                data = data.strip()
                if '\r' in data:
                    barcode_data = data.split("\r")
                    recv = barcode_data[-1]
                else:
                    recv = data
                return recv
            except Exception as err:
                raise PeripheralError(PeripheralErrorType.PeripheralError_ExecuteError, repr(err))

    @_check_event
    def stop_scan(self):
        if self.__mode == OFFLINE:
            time.sleep(1)
            return

        if self.__model == 'RS232':
            try:
                if self.__is_scan and self.__working_type == WORKING_TYPE_ACTIVE:
                    self.__is_scan = False
                    self.__comm.send("04E50400FF13")
            except Exception as err:
                raise PeripheralError(PeripheralErrorType.PeripheralError_ExecuteError, repr(err))
        elif self.__model == 'NLSCAN':
            try:
                if self.__is_scan and self.__working_type == WORKING_TYPE_ACTIVE:
                    self.__is_scan = False
                    self.__comm.send("015004")
            except Exception as err:
                raise PeripheralError(PeripheralErrorType.PeripheralError_ExecuteError, repr(err))

    # ///////////////////////////////////////////////////////////
    # Callback function declarations
    # ///////////////////////////////////////////////////////////
    # Add by sjhuang 20240820
    def check_event(self):
        """
            检查外围设备是否发生异常事件

            :return:
        """
        if self.last_error is not None:
            raise self.last_error

    # Add by sjhuang 20240718
    def peripheral_reset(self):
        """
            外围设备事件重置

            :return:
        """
        # 清除错误
        if self.last_error is not None:
            if self.last_error.message_code == PeripheralErrorType.PeripheralError_Disconnected:
                # 反初始化，断开连接
                try:
                    self.finalize()
                except Exception:
                    pass
                time.sleep(0.5)
                self.initialize(self.__model, self.__address, self.__mode)
                # 重新绑定事件
                self.enable_peripheral_event()
            self.last_error = None

    def enable_peripheral_event(self):
        """
            使能事件回调

            :return:
        """
        if self.__model == 'RS232':
            if self.__mode == ONLINE:
                self.__comm.set_event_callback(self.peripheral_event_callback)

    def peripheral_event_callback(self, event):
        """
            回调事件，调用注册的回调函数

            :return:
        """
        if self.__model == 'RS232':
            callback_event = {
                'type': event["type"],
                'model': self.callback_model,
                'content': event["content"]
            }
            self.last_error = PeripheralError(callback_event['type'], callback_event['content'])
            # 外部回调
            if callable(self.callback):
                self.callback(callback_event)
        if self.__model == 'NLSCAN':
            callback_event = {
                'type': event["type"],
                'model': self.callback_model,
                'content': event["content"]
            }
            self.last_error = PeripheralError(callback_event['type'], callback_event['content'])
            # 外部回调
            if callable(self.callback):
                self.callback(callback_event)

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
