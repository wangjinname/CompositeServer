import logging

import serial
import threading
import random
import time


from Utils.defines import OFFLINE, ONLINE
from Utils.tools import *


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
        self.__model = None
        self.__address = None
        self.__mode = OFFLINE
        self.__comm = None
        self.__is_comm = False
        self.__is_scan = False

    @property
    def is_initialize(self):
        return self.__is_comm

    def initialize(self, model, address, mode=ONLINE):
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

        if not self.__is_scan:
            self.__comm.recv(clear=True)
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

        if not self.__is_scan:
            return ""

        recv = ""
        length = 0
        start = time.time()
        while self.__is_comm and self.__is_scan:
            if time.time() - start > timeout:
                return ""

            data = self.__comm.recv()
            if data != "":
                if length != len(data):
                    length = len(data)
                    time.sleep(0.1)
                else:
                    data = self.__comm.recv(clear=True)
                    if "5c7830345c7864305c7830305c7830305c7866662c" in data:
                        data = data.replace("5c7830345c7864305c7830305c7830305c7866662c", "")
                    recv = HEXS2STR(data)
                    recv = recv.strip()
                    # add by NYZ for 翔耀杂交瘤项目
                    recv = recv[recv.index(0x2c):].strip(0x2c)
                    break
            time.sleep(0.01)
        return recv

    def stop_scan(self):
        if self.__mode == OFFLINE:
            time.sleep(1)
            return

        if self.__is_scan:
            self.__is_scan = False
            self.__comm.send("04E50400FF13")


if __name__ == "__main__":
    sc = ScanCode()
    sc.initialize("/dev/ttyScan", 115200, 3)
    time.sleep(1)
    sc.scan()
    print(sc.get_scan(timeout=4))
    sc.stop_scan()
    time.sleep(1)
    sc.finalize()

