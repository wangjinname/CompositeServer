# -*- coding: utf-8 -*-
# Thirdparty
import queue

import serial
import threading
from queue import Queue
import time
import binascii

# Location
from RobotModule.peripherals.defines import *

# Utils
from Utils.error import *
from Utils.defines import OFFLINE, ONLINE
from Utils.tools import *
from Utils.logger import LoggerManager

logger = LoggerManager().getLogger('peripheral')

def _check_event(func):
    """
        事件检查修饰器
    """

    def _wrapped_func(*args, **kwargs):
        if len(args) < 1 or not isinstance(args[0], SopaPipette):
            error_message = 'Functions that use the handle parameter wrapper need "self" as the first statement'
            raise AssertError(XIMAGING_ERROR_FROZEN, error_message)

        _self = args[0]
        _self.check_event()
        ans = func(*args, **kwargs)
        return ans

    return _wrapped_func


class SOPAPipetteCommunication(threading.Thread):
    def __init__(self, port, address=2, baudrate=115200):
        super().__init__()
        # 通讯回调
        self.callback = None
        self.__buffer = ""
        self.ser = serial.Serial(port=port, baudrate=baudrate,
                                 bytesize=8, parity='N', stopbits=1, timeout=10)
        self.__isAlive = True
        self.data_queue = queue.Queue()
        self.address = str(address)
        self.data_queue_clear()
        self.start()

    def data_queue_clear(self):
        if not self.data_queue.empty():
            data = self.data_queue.get()

    def run(self):
        check_buff = False
        while self.__isAlive:
            try:
                buf = self.ser.read()
            except Exception as err:
                print("read Exception: ", str(err))
                buf = b''
            if buf is not None and buf != b'':
                if not check_buff:
                    if buf == b'/':
                        self.__buffer = ""
                    if buf == b'E':
                        check_buff = True
                    self.__buffer += str(binascii.b2a_hex(buf))[2:-1]
                else:
                    # todo: check
                    check_buff = False
                    self.data_queue.put(self.__buffer)
                    time.sleep(0.1)
                    self.__buffer = ""
            time.sleep(0.01)

    def rev(self):
        try:
            data = self.data_queue.get(block=True, timeout=30)
        except Exception as err:
            error_message = "SOPA Pipette Communication Time Out: get data ", repr(err)
            print(error_message)
            if callable(self.callback):
                callback_event = {
                    'type': PeripheralErrorType.PeripheralError_Disconnected,
                    'content': error_message
                }
                self.callback(callback_event)
            return ""
        else:
            return data

    def send_command(self, command: object) -> None:
        self.data_queue_clear()
        # 构建完整帧: 头码(0x5B) + 地址 + 命令 + 尾码(0x45)
        frame = f"[{self.address}{command}E"
        frame = frame.encode("latin-1")
        # 计算校验和(所有字节累加和)
        checksum = sum(frame) & 0xFF
        # 添加校验和并发送
        full_command = frame.decode('latin-1') + chr(checksum)
        print("SOPA Pipette Communication send data : ", "".join(hex(ord(char))[2:] for char in full_command))
        self.ser.write(full_command.encode("latin-1"))

    def set_event_callback(self, callback):
        """
            设置串口异常回调

            :param callback: 回调方法句柄

            :return:
        """
        self.callback = callback

class SopaPipette(object):
    def __init__(self, port, address=2, baudrate=115200):
        self.__mode = OFFLINE
        self.__is_comm = False
        self.port = port
        self.address = address
        self.baudrate = baudrate
        self.comm = None
        # 错误记录
        self.last_error = None
        self.callback_model = None
        self.callback = None

    def open(self):
        self.comm = SOPAPipetteCommunication(port=self.port, address=self.address, baudrate=self.baudrate)
        self.__is_comm = True

    @property
    def is_initialize(self):
        return self.__is_comm

    def initialize(self, enable=ONLINE):
        """初始化移液器"""
        if enable == ONLINE:
            self.__mode = ONLINE
            if not self.__is_comm:
                self.open()
            self.comm.send_command("H")
            rev_data = self.comm.rev()
            if '2f02060a' in rev_data:
                # 开始执行
                print("开始初始化移液器")
            rev_data = self.comm.rev()
            if '2f020600' in rev_data:
                print("初始化移液器成功")
                return True
            else:
                print("初始化移液器失败")
                raise Exception('initialize failure')
        else:
            self.__mode = OFFLINE

    def finalize(self):
        if self.__mode == ONLINE:
            try:
                self.close()
            except Exception as err:
                logger.warning("Finalize failed in Sopa Pipette with error: %s" % (repr(err)))

    def eject_tip(self):
        if self.__mode == ONLINE:
            """顶出枪头"""
            self.comm.send_command("R")
            rev_data = self.comm.rev()
            if '2f02060a' in rev_data:
                # 开始执行
                print("开始顶出移液器枪头")
            rev_data = self.comm.rev()
            if '2f020600' in rev_data:
                print("顶出移液器枪头成功")
                return True
            else:
                print("顶出移液器枪头失败")
                raise Exception('eject tip failure')
        else:
            return True

    def abs_aspirate(self, volume):
        """
        绝对吸液操作
        :param volume: 吸液体积
        """
        if self.__mode == ONLINE:
            str_num = str(volume)
            self.comm.send_command(f"A{str_num}")
            rev_data = self.comm.rev()
            if '2f02060a' in rev_data:
                # 开始执行
                print("绝对吸排液")
            rev_data = self.comm.rev()
            if '2f020600' in rev_data:
                print("绝对吸排液成功")
                return True
            else:
                print("绝对吸排液失败")
                raise Exception('Absolute aspiration failure')
        else:
            return True

    def rel_aspirate(self, volume):
        """
        相对吸液操作
        :param volume: 吸液体积
        """
        if self.__mode == ONLINE:
            str_num = str(volume)
            self.comm.send_command(f"P{str_num}")
            rev_data = self.comm.rev()
            if '2f02060a' in rev_data:
                # 开始执行
                print("开始吸液")
            rev_data = self.comm.rev()
            if '2f020600' in rev_data:
                print("吸液成功")
                return True
            else:
                print("吸液失败")
                raise Exception('Relative aspiration maneuver failure')
        else:
            return True

    def rel_drainage(self, volume):
        """
        相对排液操作
        :param volume: 排液体积
        """
        if self.__mode == ONLINE:
            str_num = str(volume)
            self.comm.send_command(f"D{str_num}")
            rev_data = self.comm.rev()
            if '2f02060a' in rev_data:
                # 开始执行
                print("开始排液")
            rev_data = self.comm.rev()
            if '2f020600' in rev_data:
                print("排液成功")
                return True
            else:
                print("排液失败")
                raise Exception('Relative drainage maneuver failure')
        else:
            return True

    def close(self):
        """关闭串口连接"""
        if self.__mode == ONLINE:
            self.comm.ser.close()
            self.__is_comm = False

    def check_event(self):
        """
            检查外围设备是否发生异常事件

            :return:
        """
        if self.last_error is not None:
            raise self.last_error

    def peripheral_reset(self):
        if self.last_error is not None:
            try:
                self.finalize()
            except Exception:
                pass
            time.sleep(0.5)
            self.initialize()
            self.last_error = None

    def enable_peripheral_event(self):
        self.comm.set_event_callback(self.peripheral_event_callback)

    def peripheral_event_callback(self, event):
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

