import serial
import threading
import time
import binascii
import struct
from binascii import unhexlify
from crcmod import mkCrcFun


# CRC16/IBM
def crc16_ibm(hexs, reversal=False):
    crc16 = mkCrcFun(0x18005, rev=True, initCrc=0x0000, xorOut=0x0000)
    return get_crc_value(hexs, crc16, reversal)


# common func
def get_crc_value(s, crc16, reversal):
    data = s.replace(' ', '')
    crc_out = hex(crc16(unhexlify(data))).upper()
    str_list = list(crc_out)
    if len(str_list) == 5:
        str_list.insert(2, '0')  # 位数不足补0
    crc_data = ''.join(str_list[2:])
    if reversal:
        return crc_data[2:] + crc_data[:2]
    else:
        return crc_data


# FORMAT
def HEXS2HEXB(value):
    value = value.replace(" ", "")
    return bytes.fromhex(value)


def HEXB2HEXS(value):
    return value.hex().upper()


def HEXS2FLOAT(value, byte_num=4, little=True, reverse=False):
    value = value.replace(" ", "").rjust(byte_num * 2, '0')
    if reverse:
        raw_value = ""
        for i in range(byte_num, 0, -1):
            raw_value += value[i*2-2:i*2]
        value = raw_value

    if little:
        value = struct.unpack('>f', bytes.fromhex(value))[0]
    else:
        value = struct.unpack('<f', bytes.fromhex(value))[0]
    return value


def HEXS2INT(value, byte_num=1, unsigned=True, reverse=False):
    value = value.replace(" ", "").rjust(byte_num * 2, '0')
    if reverse:
        raw_value = ""
        for i in range(byte_num, 0, -1):
            raw_value += value[i*2-2:i*2]
        value = raw_value

    if unsigned:
        value = int(value, 16)
    else:
        bit = 8 * byte_num
        value = int(value, 16)
        if value > 2 ** (bit - 1) - 1:
            value = 2 ** bit - value
            value = 0 - value
    return value


def INT2HEXS(value, byte_num=1, unsigned=True, reverse=False):
    if unsigned:
        value = hex(value)
        value = value.replace("0x", "")
    else:
        bits = 8 * byte_num
        if (value > 2 ** (bits - 1) - 1):
            raise Exception("Input data is too big, can not transform to %s bytes hex number" % str(byte_num))
        if (value < -2 ** (bits - 1)):
            raise Exception("Input data is too small, can not transform to %s bytes hex number" % str(byte_num))

        if (value < 0):
            value = 2 ** bits + value
            binary_value = bin(value)
            binary_value = binary_value[2:len(binary_value)]
            value = hex(int(binary_value, 2))
            value = value.replace("0x", "")
        else:
            binary_value = bin(value)
            binary_value = binary_value[2:len(binary_value)]
            for i in range(0, bits - len(binary_value)):
                binary_value = '0' + binary_value
            value = hex(int(binary_value, 2))
            value = value[2:len(value)]

    value = value.replace(" ", "").rjust(byte_num * 2, '0').upper()
    if reverse:
        raw_value = ""
        for i in range(byte_num, 0, -1):
            raw_value += value[i*2-2:i*2]
        value = raw_value
    return value


def HEXS2STR(value):
    str_bin = binascii.unhexlify(value)
    return str_bin.decode('utf-8')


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
                print(self.__buffer)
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
        self.__port = None
        self.__baudrate = None
        self.__timeout = None
        self.__comm = None
        self.__is_comm = False
        self.__is_scan = False

    @property
    def is_initialize(self):
        return self.__is_comm

    def initialize(self, port, baudrate, timeout=None):
        if not self.__comm:
            self.__comm = Communication(port, baudrate, timeout)
            self.__port = port
            self.__baudrate = baudrate
            self.__timeout = timeout
            time.sleep(0.5)
            self.__is_comm = True

    def finalize(self):
        if self.__comm:
            self.__comm.stop()
            self.__comm = None
            self.__is_comm = False

    def scan(self, block=False, timeout=5):
        if not self.__is_scan:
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
                    recv = HEXS2STR(data)
                    recv = recv.strip()
                    break
            time.sleep(0.01)
        return recv

    def stop_scan(self):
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

