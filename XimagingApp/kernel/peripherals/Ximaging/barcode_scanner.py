# -*- coding: utf-8 -*-
import serial
import threading
import random
import time


from Utils.defines import OFFLINE, ONLINE
from Utils.tools import *


WORKING_TYPE_PASSIVE = 0  # 被动模式
WORKING_TYPE_ACTIVE = 1  # 主动模式


class Communication(threading.Thread):
    __buffer_lock = False

    def __init__(self, port, baudrate, timeout):
        super().__init__()
        self.__buffer = ""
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

    def run(self):
        while self.__isAlive:
            try:
                buf = self.__serial.read()
            except Exception as err:
                buf = b''
            if buf != b'':
                buf = str(binascii.b2a_hex(buf))[2:-1]
                self.__lock_buffer()
                self.__buffer += buf
                self.__unlock_buffer()
            time.sleep(0.01)

    def send(self, command):
        if self.__isAlive:
            self.__serial.write(bytes.fromhex(command))

    def recv(self, clear=False):
        while self.__buffer_is_locked():
            time.sleep(0.001)

        self.__lock_buffer()
        data = self.__buffer
        if clear:
            self.__buffer = ""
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


class ScanCode(object):
    def __init__(self):
        self.__working_type = WORKING_TYPE_PASSIVE
        self.__model = None
        self.__address = None
        self.__mode = OFFLINE
        self.__comm = None
        self.__is_comm = False
        self.__is_scan = False

    @property
    def is_initialize(self):
        return self.__is_comm

    def initialize(self, model, address, working_type=WORKING_TYPE_PASSIVE, mode=ONLINE):
        if not self.__comm:
            self.__model = model
            # RS232通讯
            if self.__model == 'RS232':
                port = address["port"]
                baudrate = address["baudrate"]
                timeout = address["timeout"]
                if mode == ONLINE:
                    self.__comm = Communication(port, baudrate, timeout)
                    time.sleep(0.5)
            else:
                raise Exception("Unrecognized ScanCode model.")
            self.__working_type = working_type
            self.__address = address
            self.__mode = mode
            self.__is_comm = True

    def finalize(self):
        if self.__comm:
            if self.__model == 'RS232':
                if self.__mode == ONLINE:
                    self.__comm.stop()
                    self.__comm = None
                self.__is_comm = False
            else:
                raise Exception("Unrecognized ScanCode model.")

    def scan(self, block=False, timeout=5):
        if self.__mode == OFFLINE:
            time.sleep(1)
            return ""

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

    def get_scan(self, timeout=5):
        if self.__mode == OFFLINE:
            barcode = "%s%s%s%s-%s%s%s%s" % (random.randint(0, 9), random.randint(0, 9),
                                             random.randint(0, 9), random.randint(0, 9),
                                             random.randint(0, 9), random.randint(0, 9),
                                             random.randint(0, 9), random.randint(0, 9))
            return barcode

        # if not self.__is_scan:
        #     return ""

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

    def stop_scan(self):
        if self.__mode == OFFLINE:
            time.sleep(1)
            return

        if self.__is_scan and self.__working_type == WORKING_TYPE_ACTIVE:
            self.__is_scan = False
            self.__comm.send("04E50400FF13")
