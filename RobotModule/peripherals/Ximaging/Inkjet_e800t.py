import binascii
import queue
import threading
import time
from enum import Enum
import serial
from Utils.error import XIMAGING_ERROR_FROZEN, AssertError


class E800T_STS(int, Enum):
    InkLineClosed = 0
    InkLineIsClosing = 1
    InkLineIsTurnedOn_But_PrintingIsNotTurnedOn = 2
    InkLineIsOpening = 3
    InkLineIsTurnedOn_And_PrintingIsTurnedOn = 4
    Undefined = 5


class InkjetE800tCommunication(threading.Thread):
    def __init__(self, data_queuer, port, baudrate=115200):
        super().__init__()
        self.__buffer = ""
        self.__port = port
        self.__baudrate = baudrate
        self.__isAlive = False
        self.__serial = None
        self.__data_queuer = data_queuer

    def open(self):
        if not self.__isAlive:
            try:
                self.queuer_clean()
                self.__serial = serial.Serial(self.__port, self.__baudrate, bytesize=8, parity='N', stopbits=1, timeout=30)
                self.__isAlive = True
                self.start()
            except Exception as err:
                print("InkjetE800tCommunication open error: ", str(err))
                raise AssertError(XIMAGING_ERROR_FROZEN, err)

    def close(self):
        """
            关闭

            :return:
        """
        self.queuer_clean()
        self.__isAlive = False
        self.__serial.close()

    def queuer_clean(self):
        while not self.__data_queuer.empty():
            self.__data_queuer.get()

    def send(self, command):
        if self.__isAlive:
            try:
                self.queuer_clean()
                print("InkjetE800tCommunication send data: ", bytes.fromhex(command))
                self.__serial.write(bytes.fromhex(command))
            except serial.PortNotOpenError:
                error_message = 'InkjetE800tCommunication Serial Port not open error raise in barcode scanner when send'
                print(error_message)
                raise AssertError(XIMAGING_ERROR_FROZEN, error_message)
        else:
            raise AssertError(XIMAGING_ERROR_FROZEN, "InkjetE800tCommunication Serial is not alive")

    def run(self):
        while self.__isAlive:
            try:
                buf = self.__serial.read()
            except serial.PortNotOpenError:
                error_message = 'Serial Port not open error raise in barcode scanner when recv'
                print(error_message)
                self.__isAlive = False
                break
            except Exception as err:
                buf = b''
                print("error: ", str(err))
            if buf != b'':
                buf = str(binascii.b2a_hex(buf))[2:-1]
                self.__buffer += buf
            else:
                if len(self.__buffer) > 0:
                    self.__data_queuer.put(self.__buffer)
                    self.__buffer = ""
            time.sleep(0.01)


class InkjetE800t_RS232(object):
    def __init__(self, port, baudrate=115200):
        self.__is_comm = False
        self.port = port
        self.baudrate = baudrate
        self.comm = None
        # 错误记录
        self.last_error = None
        self.callback_model = None
        self.callback = None
        self.get_data_queuer = queue.Queue()

    def open(self):
        self.comm = InkjetE800tCommunication(self.get_data_queuer, port=self.port, baudrate=self.baudrate)
        self.comm.open()

    def initialize(self):
        """初始化移液器"""
        self.open()
        self.__is_comm = True
        self.get_device_status()

    def get_device_status(self):
        if self.__is_comm:
            self.comm.send("5AA58000060000000000000000000000000000000000000000000000000000000000000000AAAA")
            rev_data = self.get_data_queuer.get(block=True, timeout=5)
            # rev_data:  9655aa8100020600aaaa
            if rev_data.index("9655aa81") != 0:
                raise AssertError(XIMAGING_ERROR_FROZEN, "Received data format is abnormal")
            rev_data = rev_data.replace("9655aa81", "")
            if rev_data.index("06") != 4:
                raise AssertError(XIMAGING_ERROR_FROZEN, "Received data format is abnormal")
            if len(rev_data) <= 8:
                raise AssertError(XIMAGING_ERROR_FROZEN, "Received data format is abnormal")
            # 00020600aaaa
            if rev_data[7] == "0":
                return E800T_STS.InkLineClosed
            elif rev_data[7] == "1":
                return E800T_STS.InkLineIsClosing
            elif rev_data[7] == "2":
                return E800T_STS.InkLineIsTurnedOn_But_PrintingIsNotTurnedOn
            elif rev_data[7] == "3":
                return E800T_STS.InkLineIsOpening
            elif rev_data[7] == "4":
                return E800T_STS.InkLineIsTurnedOn_And_PrintingIsTurnedOn
            else:
                return E800T_STS.Undefined
        else:
            raise AssertError(XIMAGING_ERROR_FROZEN, "Device not connected")

    def open_print(self):
        """开启喷印"""
        if self.__is_comm:
            self.comm.send("5AA58000070000000000000000000000000000000000000000000000000000000000000000AAAA")
            rev_data = self.get_data_queuer.get(block=True, timeout=5)
            if len(rev_data) > 0:
                if rev_data.index("96") != 0:
                    raise AssertError(XIMAGING_ERROR_FROZEN, "Received data format is abnormal")
                else:
                    return True
            else:
                raise AssertError(XIMAGING_ERROR_FROZEN, "Received data is none")
        else:
            raise AssertError(XIMAGING_ERROR_FROZEN, "Device not connected")

    def close_print(self):
        """关闭喷印"""
        if self.__is_comm:
            self.comm.send("5AA58000080000000000000000000000000000000000000000000000000000000000000000AAAA")
            rev_data = self.get_data_queuer.get(block=True, timeout=5)
            if len(rev_data) > 0:
                if rev_data.index("96") != 0:
                    raise AssertError(XIMAGING_ERROR_FROZEN, "Received data format is abnormal")
                else:
                    return True
            else:
                raise AssertError(XIMAGING_ERROR_FROZEN, "Received data is none")
        else:
            raise AssertError(XIMAGING_ERROR_FROZEN, "Device not connected")

    def clean_open_ink(self):
        """清洗开墨线"""
        if self.__is_comm:
            self.comm.send("5AA58000030000000000000000000000000000000000000000000000000000000000000000AAAA")
            rev_data = self.get_data_queuer.get(block=True, timeout=5)
            if len(rev_data) > 0:
                if rev_data.index("96") != 0:
                    raise AssertError(XIMAGING_ERROR_FROZEN, "Received data format is abnormal")
                else:
                    return True
            else:
                raise AssertError(XIMAGING_ERROR_FROZEN, "Received data is none")
        else:
            raise AssertError(XIMAGING_ERROR_FROZEN, "Device not connected")

    def clean_close_ink(self):
        """清洗关墨线"""
        if self.__is_comm:
            self.comm.send("5AA58000040000000000000000000000000000000000000000000000000000000000000000AAAA")
            rev_data = self.get_data_queuer.get(block=True, timeout=5)
            if len(rev_data) > 0:
                if rev_data.index("96") != 0:
                    raise AssertError(XIMAGING_ERROR_FROZEN, "Received data format is abnormal")
                else:
                    return True
            else:
                raise AssertError(XIMAGING_ERROR_FROZEN, "Received data is none")
        else:
            raise AssertError(XIMAGING_ERROR_FROZEN, "Device not connected")

    def print_txt(self, content, fontsize):
        """
            打印文字

            :param content: 文字内容
            :param fontsize: 字体大小
            :return:
        """
        pass
