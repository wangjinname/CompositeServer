import serial
import threading
import time
import binascii
import struct
from binascii import unhexlify
from crcmod import mkCrcFun

# 设备ID
DEVICEID = 0x01

# 功能码
FUNC_CODE_READ = 0x03
FUNC_CODE_WRITE = 0x06

# 地址
ADDRESS_INIT = 0x0100
ADDRESS_FORCE = 0x0101
ADDRESS_POSITION = 0x0103
ADDRESS_VELOCITY = 0x0104
ADDRESS_INIT_STATUS = 0x0200
ADDRESS_GRIP_STATUS = 0x0201
ADDRESS_POSITION_STATUS = 0x0202

# 初始化
FUNC_INIT = 0x01
FUNC_FULL_INIT = 0xA5

# 力值
FUNC_FORCE_MINI = 0x0014
FUNC_FORCE_MAX = 0x0064

# 位置
FUNC_POSITION_MINI = 0x0000
FUNC_POSITION_MAX = 0x03E8

# 速度
WRITE_VELOCITY_MINI = 0x0001
WRITE_VELOCITY_MAX = 0x0064

# 初始化
STATUS_NO_INIT = 0x00
STATUS_INIT = 0x01
STATUS_INITING = 0x02

# 夹持状态
STATUS_GRIPING = 0x00
STATUS_GRIP_NO_CATCH = 0x01
STATUS_GRIP_CATCH = 0x02
STATUS_GRIP_FALL = 0x03




# CRC16/IBM
def crc16_ibm(hexs, reversal=False):
    crc16 = mkCrcFun(0x18005, rev=True, initCrc=0x0000, xorOut=0x0000)
    return get_crc_value(hexs, crc16, reversal)

# CRC16/MODBUS
def crc16_modbus(hexs, reversal=False):
    crc16 = mkCrcFun(0x18005, rev=True, initCrc=0xFFFF, xorOut=0x0000)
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
        if value > 2 ** (bits - 1) - 1:
            raise Exception("Input data is too big, can not transform to %s bytes hex number" % str(byte_num))
        if value < -2 ** (bits - 1):
            raise Exception("Input data is too small, can not transform to %s bytes hex number" % str(byte_num))

        if value < 0:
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


def toFrame(mode, command, param):
    key_frame = INT2HEXS(DEVICEID) + INT2HEXS(mode) + INT2HEXS(command, byte_num=2) + INT2HEXS(param, byte_num=2)
    frame = key_frame + crc16_modbus(key_frame, True)
    return frame


class Communication(threading.Thread):
    def __init__(self, port, baudrate, timeout):
        super().__init__()
        self.setDaemon(True)

        self.__buffer = ""
        self.__recvMsgs = dict()

        self.__serial = serial.Serial(port, baudrate, timeout=timeout)
        self.__isAlive = True
        self.start()

    def run(self):
        while self.__isAlive:
            try:
                buf = self.__serial.read()
                if buf != b"":
                    buf = str(binascii.b2a_hex(buf))[2:-1]
                    self.__buffer += buf.upper()
            except Exception as err:
                pass
            finally:
                time.sleep(0.005)

    def sendData(self, mode, command, param):
        if self.__isAlive:
            self.__serial.write(bytes.fromhex(toFrame(mode, command, param)))

    def recvData(self, mode, command, length, timeout=None):
        data = None
        start = time.time()
        while self.__isAlive:
            if timeout is not None:
                timepass = time.time() - start
                if timepass > timeout:
                    return data

            if mode == FUNC_CODE_WRITE:
                frame = INT2HEXS(DEVICEID) + INT2HEXS(mode) + INT2HEXS(command, byte_num=2)
                first = self.__buffer.find(frame)
                if first != -1:
                    if len(self.__buffer) >= first + length:
                        data = self.__buffer[first: first + length]
                        self.__buffer = self.__buffer[first + length:]
                        break
                else:
                    time.sleep(0.01)
            elif mode == FUNC_CODE_READ:
                frame = INT2HEXS(DEVICEID) + INT2HEXS(mode) + INT2HEXS(0x02)
                first = self.__buffer.find(frame)
                if first != -1:
                    if len(self.__buffer) >= first + length:
                        data = self.__buffer[first: first + length]
                        self.__buffer = self.__buffer[first + length:]
                        break
                time.sleep(0.01)
            else:
                raise Exception("Unrecognized mode")
        return data

    def stop(self):
        self.__isAlive = False
        self.__serial.close()


class DHRobotics485Controller(object):
    def __init__(self):
        self.__port = None
        self.__baudrate = None
        self.__timeout = None
        self.__comm = None
        self.__is_connect = False

    @property
    def is_connected(self):
        return self.__is_connect

    def initialize(self, port, baudrate, timeout = None):
        if not self.__comm:
            self.__comm = Communication(port, baudrate, timeout)
            self.__port = port
            self.__baudrate = baudrate
            self.__timeout = timeout
            time.sleep(0.5)
            self.__is_connect = True

    def finalize(self):
        if self.__comm:
            self.__comm.stop()
            self.__comm = None
            self.__is_connect = False

    def init_gripper(self, timeout=5):
        if self.get_init_status() == STATUS_NO_INIT:
            self.__comm.sendData(FUNC_CODE_WRITE, ADDRESS_INIT, FUNC_INIT)
            self.__comm.recvData(FUNC_CODE_WRITE, ADDRESS_INIT, 16, timeout)
            start = time.time()
            while self.get_init_status() != STATUS_INIT:
                if time.time() - start > timeout:
                    raise Exception("Initialize gripper failed")
                time.sleep(0.1)
            time.sleep(1)
        elif self.get_init_status() == STATUS_INIT:
            pass
        else:
            start = time.time()
            while self.get_init_status() != STATUS_INIT:
                if time.time() - start > timeout:
                    raise Exception("Initialize gripper failed")
                time.sleep(0.1)

    def set_force(self, force, timeout=3):
        self.__comm.sendData(FUNC_CODE_WRITE, ADDRESS_FORCE, force)
        self.__comm.recvData(FUNC_CODE_WRITE, ADDRESS_FORCE, 16, timeout)

    def set_position(self, position, block=False, timeout=3):
        if self.get_position_status() != position:
            self.__comm.sendData(FUNC_CODE_WRITE, ADDRESS_POSITION, position)
            self.__comm.recvData(FUNC_CODE_WRITE, ADDRESS_POSITION, 16, timeout)
            time.sleep(0.2)
            if block:
                while self.get_grip_status() == STATUS_GRIPING:
                    time.sleep(0.1)

    def set_velocity(self, velocity, timeout=3):
        self.__comm.sendData(FUNC_CODE_WRITE, ADDRESS_VELOCITY, velocity)
        self.__comm.recvData(FUNC_CODE_WRITE, ADDRESS_VELOCITY, 16, timeout)

    def get_init_status(self, timeout=3):
        self.__comm.sendData(FUNC_CODE_READ, ADDRESS_INIT_STATUS, 0x0001)
        data = self.__comm.recvData(FUNC_CODE_READ, ADDRESS_INIT_STATUS, 14, timeout)
        return HEXS2INT(data[6:10])

    def get_grip_status(self, timeout=3):
        self.__comm.sendData(FUNC_CODE_READ, ADDRESS_GRIP_STATUS, 0x0001)
        data = self.__comm.recvData(FUNC_CODE_READ, ADDRESS_GRIP_STATUS, 14, timeout)
        return HEXS2INT(data[6:10])

    def get_position_status(self, timeout=3):
        self.__comm.sendData(FUNC_CODE_READ, ADDRESS_POSITION_STATUS, 0x0001)
        data = self.__comm.recvData(FUNC_CODE_READ, ADDRESS_POSITION_STATUS, 14, timeout)
        return HEXS2INT(data[6:10])


if __name__ == "__main__":
    sc = DHRobotics485Controller()
    sc.initialize("/dev/ttyGrip", 115200, 3)
    if sc.get_init_status() == STATUS_NO_INIT:
        sc.init_gripper()
    elif sc.get_init_status() == STATUS_INIT:
        pass
    else:
        time.sleep(1)

    sc.set_position(0, block=True)
    sc.set_position(1000, block=True)

    time.sleep(1)
    sc.finalize()
