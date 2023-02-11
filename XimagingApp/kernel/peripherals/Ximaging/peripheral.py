import serial
import threading
import time
import binascii
import struct
from binascii import unhexlify
from crcmod import mkCrcFun
import modbus_tk.modbus_tcp as mt
import modbus_tk.defines as md


class RobotIOType:
    # 控制柜IO
    ControlBox_DI = 0
    ControlBox_DO = 1
    ControlBox_AI = 2
    ControlBox_AO = 3
    # 用户IO
    User_DI = 4
    User_DO = 5
    User_AI = 6
    User_AO = 7

    def __init__(self):
        pass


TERMINATOR = "\r\n"

# modbus exception codes
ILLEGAL_FUNCTION = 1
ILLEGAL_DATA_ADDRESS = 2
ILLEGAL_DATA_VALUE = 3
SLAVE_DEVICE_FAILURE = 4
COMMAND_ACKNOWLEDGE = 5
SLAVE_DEVICE_BUSY = 6
MEMORY_PARITY_ERROR = 8

# supported modbus functions
READ_COILS = 1
READ_DISCRETE_INPUTS = 2
READ_HOLDING_REGISTERS = 3
READ_INPUT_REGISTERS = 4
WRITE_SINGLE_COIL = 5
WRITE_SINGLE_REGISTER = 6
READ_EXCEPTION_STATUS = 7
DIAGNOSTIC = 8
REPORT_SLAVE_ID = 17
WRITE_MULTIPLE_COILS = 15
WRITE_MULTIPLE_REGISTERS = 16
READ_WRITE_MULTIPLE_REGISTERS = 23
DEVICE_INFO = 43

# supported block types
COILS = 1
DISCRETE_INPUTS = 2
HOLDING_REGISTERS = 3
ANALOG_INPUTS = 4

# default address
COILS_ADDRESS = 0x00001
DISCRETE_INPUTS_ADDRESS = 0x10001
INPUT_REGISTERS_ADDRESS = 0x30001
HOLDING_REGISTERS_ADDRESS = 0x40001

# baudrate type
Baudrate1200 = 0x0000
Baudrate2400 = 0x0001
Baudrate4800 = 0x0002
Baudrate9600 = 0x0003
Baudrate19200 = 0x0004
Baudrate38400 = 0x0005
Baudrate57600 = 0x0006
Baudrate115200 = 0x0007

# parity and stop bit
PARITY_NONE_STOP_BIT_ONE = 0x0000
PARITY_ODD_STOP_BIT_ONE = 0x0001
PARITY_EVEN_STOP_BIT_ONE = 0x0002

ADDRESS_DEV_VISION = 0x40001
ADDRESS_HARDWARE = 0x40002
ADDRESS_FIRMWARE = 0x40003
ADDRESS_DEV_ID = 0x40004
ADDRESS_DEV_BAUDRATE = 0x40005
ADDRESS_PARITY_AND_STOP_BIT = 0x40006
ADDRESS_MOTOR_RELATIVE_STEP = 0x40007
ADDRESS_MOTOR_ABSOLUTE_STEP = 0x40009
ADDRESS_MOTOR_HOME = 0x4000B
ADDRESS_OUTPUT_D01 = 0x4000D
ADDRESS_OUTPUT_D02 = 0x4000E

LENGTH_MOTOR_RELATIVE_STEP = 2
LENGTH_MOTOR_ABSOLUTE_STEP = 2
LENGTH_MOTOR_HOME = 2
LENGTH_CURRENT_COMM_PARAM = 6

ADDRESS_INPUT = 0x30001
ADDRESS_OUTPUT = 0x30002
ADDRESS_MOTION_STATUS = 0x30003
ADDRESS_CURRENT_POSITION = 0x30004
ADDRESS_ERROR_CODE = 0x30006

LENGTH_CURRENT_POSITION = 2
LENGTH_ERROR_CODE = 2
LENGTH_CURRENT_STATUS = 7

OFFLINE = 0
ONLINE = 1


####################################################################################################################
# Modbus TCP工具
def read_float(*args, reverse=False):
    for n, m in args:
        n, m = '%04x' % n, '%04x' % m
    if reverse:
        v = n + m
    else:
        v = m + n
    y_bytes = bytes.fromhex(v)
    y = struct.unpack('!f', y_bytes)[0]
    y = round(y, 6)
    return y


def write_float(value, reverse=False):
    y_bytes = struct.pack('!f', value)
    # y_hex = bytes.hex(y_bytes)
    y_hex = ''.join(['%02x' % i for i in y_bytes])
    n, m = y_hex[:-4], y_hex[-4:]
    n, m = int(n, 16), int(m, 16)
    if reverse:
        v = [n, m]
    else:
        v = [m, n]
    return v


def read_dint(*args, reverse=False):
    for n, m in args:
        n, m = '%04x' % n, '%04x' % m
    if reverse:
        v = n + m
    else:
        v = m + n
    y_bytes = bytes.fromhex(v)
    y = struct.unpack('!i', y_bytes)[0]
    return y


def write_dint(value, reverse=False):
    y_bytes = struct.pack('!i', value)
    # y_hex = bytes.hex(y_bytes)
    y_hex = ''.join(['%02x' % i for i in y_bytes])
    n, m = y_hex[:-4], y_hex[-4:]
    n, m = int(n, 16), int(m, 16)
    if reverse:
        v = [n, m]
    else:
        v = [m, n]
    return v


# CRC16/MODBUS
def crc16_modbus(hexs, reversal=False):
    crc16 = mkCrcFun(0x18005, rev=True, initCrc=0xFFFF, xorOut=0x0000)
    return get_crc_value(hexs, crc16, reversal)


# CRC16/IBM
def crc16_ibm(hexs, reversal=False):
    crc16 = mkCrcFun(0x18005, rev=True, initCrc=0x0000, xorOut=0x0000)
    return get_crc_value(hexs, crc16, reversal)


# common func
def get_crc_value(s, crc16, reversal):
    data = s.replace(' ', '')
    crc_out = hex(crc16(unhexlify(data))).upper()
    str_list = list(crc_out)
    if len(str_list) == 3:
        str_list.insert(2, '0')
        str_list.insert(2, '0')
        str_list.insert(2, '0')
    if len(str_list) == 4:
        str_list.insert(2, '0')
        str_list.insert(2, '0')
    if len(str_list) == 5:
        str_list.insert(2, '0')  # 位数不足补0
    crc_data = ''.join(str_list[2:])
    if reversal:
        return crc_data[2:] + crc_data[:2]
    else:
        return crc_data


####################################################################################################################
# Modbus RTU工具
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


def toFrame(dev_id, code, address, length, param, param_len=0):
    if code == READ_COILS:
        address = address - COILS_ADDRESS
        key_frame = INT2HEXS(dev_id) + INT2HEXS(code) + INT2HEXS(address, byte_num=2) + INT2HEXS(length, byte_num=2)
    elif code == READ_DISCRETE_INPUTS:
        address = address - DISCRETE_INPUTS_ADDRESS
        key_frame = INT2HEXS(dev_id) + INT2HEXS(code) + INT2HEXS(address, byte_num=2) + INT2HEXS(length, byte_num=2)
    elif code == READ_HOLDING_REGISTERS:
        address = address - HOLDING_REGISTERS_ADDRESS
        key_frame = INT2HEXS(dev_id) + INT2HEXS(code) + INT2HEXS(address, byte_num=2) + INT2HEXS(length, byte_num=2)
    elif code == READ_INPUT_REGISTERS:
        address = address - INPUT_REGISTERS_ADDRESS
        key_frame = INT2HEXS(dev_id) + INT2HEXS(code) + INT2HEXS(address, byte_num=2) + INT2HEXS(length, byte_num=2)
    elif code == WRITE_SINGLE_COIL:
        address = address - COILS_ADDRESS
        key_frame = INT2HEXS(dev_id) + INT2HEXS(code) + INT2HEXS(address, byte_num=2) + INT2HEXS(length, byte_num=2)
    elif code == WRITE_SINGLE_REGISTER:
        address = address - HOLDING_REGISTERS_ADDRESS
        key_frame = INT2HEXS(dev_id) + INT2HEXS(code) + INT2HEXS(address, byte_num=2) + INT2HEXS(param, unsigned=False, byte_num=param_len)
    elif code == WRITE_MULTIPLE_COILS:
        address = address - COILS_ADDRESS
        key_frame = INT2HEXS(dev_id) + INT2HEXS(code) + INT2HEXS(address, byte_num=2) + INT2HEXS(length, byte_num=2)
    elif code == WRITE_MULTIPLE_REGISTERS:
        address = address - HOLDING_REGISTERS_ADDRESS
        key_frame = INT2HEXS(dev_id) + INT2HEXS(code) + INT2HEXS(address, byte_num=length) + INT2HEXS(length, byte_num=2) \
                    + INT2HEXS(param_len) + INT2HEXS(param, unsigned=False, byte_num=param_len)
    else:
        raise Exception("Unsupported function code.")

    frame = key_frame + crc16_modbus(key_frame, True)
    return frame


class Communication(threading.Thread):
    __buffer_lock = False

    def __init__(self, port, baudrate, timeout):
        super().__init__()
        self.setDaemon(True)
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
                self.__buffer += buf
            time.sleep(0.01)

    def send(self, command):
        if self.__isAlive:
            print(command)
            self.clear()
            self.__serial.write(bytes.fromhex(command))

    def recv(self, clear=False):
        data = self.__buffer
        if clear:
            self.__buffer = ""
        return data

    def clear(self):
        self.__buffer = ""

    def stop(self):
        self.__isAlive = False
        self.__serial.close()


class Peripheral(object):
    def __init__(self, parent=None):
        self.__parent = parent
        self.__model = None
        self.__address = None
        self.__comm = None
        self.__is_comm = False
        self.__mode = OFFLINE

    @property
    def is_initialize(self):
        return self.__is_comm

    def initialize(self, model, address, mode=ONLINE):
        self.__model = model
        if self.__model == 'Self-ModbusRTU':
            port = address["port"]
            baudrate = address["baudrate"]
            timeout = address["timeout"]
            if mode == ONLINE:
                if not self.__comm:
                    self.__comm = Communication(port, baudrate, timeout)
                    time.sleep(0.5)
            self.__address = address
            self.__mode = mode
            self.__is_comm = True
        elif self.__model == 'USER-IO':
            if self.__parent is None:
                raise Exception("Can not access Robot User IO.")
        elif self.__model == 'ModbusTCP-Match':
            ip = address["ip"]
            port = address["port"]
            timeout = address["timeout"]
            if mode == ONLINE:
                if not self.__comm:
                    self.__comm = mt.TcpMaster(ip, port, timeout_in_sec=timeout)
                    self.__comm.set_timeout(timeout)
                    time.sleep(0.5)
            self.__address = address
            self.__mode = mode
            self.__is_comm = True
        else:
            raise Exception("Unexception model.")

    def finalize(self):
        if self.__model == 'Self-ModbusRTU':
            if self.__mode == ONLINE:
                if self.__comm:
                    self.__comm.stop()
                    self.__comm = None
                self.__is_comm = False
        elif self.__model == "USER-IO":
            pass
        elif self.__model == 'ModbusTCP-Match':
            if self.__mode == ONLINE:
                if self.__comm:
                    self.__comm.close()
                    self.__comm = None
                self.__is_comm = False
        else:
            raise Exception("Unexception model.")

    def home(self, arg, block=True, timeout=20):
        if self.__mode == OFFLINE:
            time.sleep(1)
            return ""

        if self.__model == 'Self-ModbusRTU':
            cmd = toFrame(arg, WRITE_MULTIPLE_REGISTERS, ADDRESS_MOTOR_HOME, LENGTH_MOTOR_HOME, param=0, param_len=4)
            self.__comm.send(cmd)
            rtn = cmd[:12]

            recv = ""
            length = 0
            start = time.time()
            while self.__is_comm:
                if time.time() - start > timeout:
                    raise Exception("send home command timed out.")

                data = self.__comm.recv()
                if data != "":
                    if length != len(data):
                        length = len(data)
                        time.sleep(0.1)
                    else:
                        data = self.__comm.recv(clear=True)
                        if data[-4:len(data)].upper() != crc16_modbus(data[:-4], True):
                            self.__comm.send(cmd)
                            length = 0
                            print("**************************************************************")
                            continue
                        if rtn not in data.upper():
                            raise Exception("Unexception return.")
                        recv = data
                        print("recv home command:" + recv)
                        break
                time.sleep(0.01)

            if block:
                start = time.time()
                while self.__is_comm:
                    if time.time() - start > timeout:
                        raise Exception("homing timed out.")
                    status = HEXS2INT(self.get_status(arg)[14:18])
                    if status:
                        break
                    time.sleep(0.01)
            return recv
        elif self.__model == "USER-IO":
            if self.__parent is not None:
                user_o_name = 'U_DO_' + self.__address["CTRL-O"]["id"][arg]
                self.__parent.set_robot_board_io(RobotIOType.User_DO, user_o_name, 0)
                time.sleep(0.5)
                if block:
                    start = time.time()
                    while self.__is_comm:
                        if time.time() - start > timeout:
                            raise Exception("homing timed out.")
                        user_i_name = 'U_DI_' + self.__address["STATUS_I"]["id"][arg]
                        if not self.__parent.get_robot_board_io(RobotIOType.User_DI, user_i_name):
                            break
                        time.sleep(0.1)
        elif self.__model == 'ModbusTCP-Match':
            self.__comm.execute(1, md.WRITE_SINGLE_COIL, arg, output_value=1)
            time.sleep(0.5)

    def wait_homing(self, arg, timeout=20):
        if self.__mode == OFFLINE:
            time.sleep(0.1)
            return ""

        if self.__model == 'Self-ModbusRTU':
            start = time.time()
            while self.__is_comm:
                if time.time() - start > timeout:
                    raise Exception("homing timed out.")
                status = HEXS2INT(self.get_status(arg)[14:18])
                if status:
                    break
                time.sleep(0.01)
        elif self.__model == "USER-IO":
            if self.__parent is not None:
                start = time.time()
                while self.__is_comm:
                    if time.time() - start > timeout:
                        raise Exception("homing timed out.")
                    user_i_name = 'U_DI_' + self.__address["STATUS_I"]["id"][arg]
                    if not self.__parent.get_robot_board_io(RobotIOType.User_DI, user_i_name):
                        break
                    time.sleep(0.1)
        elif self.__model == 'ModbusTCP-Match':
            start = time.time()
            while self.__is_comm:
                if time.time() - start > timeout:
                    raise Exception("homing timed out.")
                value = self.__comm.execute(1, md.READ_COILS, arg, 1)
                if value[0]:
                    break
                time.sleep(0.1)
            time.sleep(0.5)

    def steps(self, arg, steps, block=True, timeout=5):
        if self.__mode == OFFLINE:
            time.sleep(1)
            return ""

        if self.__model == 'Self-ModbusRTU':
            cmd = toFrame(arg, WRITE_MULTIPLE_REGISTERS, ADDRESS_MOTOR_ABSOLUTE_STEP,
                          LENGTH_MOTOR_ABSOLUTE_STEP, param=steps, param_len=4)
            self.__comm.send(cmd)
            time.sleep(0.1)

            rtn = cmd[:12]

            recv = ""
            length = 0
            start = time.time()
            while self.__is_comm:
                if time.time() - start > timeout:
                    raise Exception("send steps command timed out.")

                data = self.__comm.recv()
                if data != "":
                    if length != len(data):
                        length = len(data)
                        time.sleep(0.1)
                    else:
                        data = self.__comm.recv(clear=True)
                        if data[-4:len(data)].upper() != crc16_modbus(data[:-4], True):
                            self.__comm.send(cmd)
                            length = 0
                            print("**************************************************************")
                            continue
                        if rtn not in data.upper():
                            raise Exception("Unexception return.")
                        recv = data
                        print("recv steps command:" + recv)
                        break
                time.sleep(0.01)

            if block:
                start = time.time()
                while self.__is_comm:
                    if time.time() - start > timeout:
                        raise Exception("stepping timed out.")
                    status = HEXS2INT(self.get_status(arg)[14:18])
                    if status:
                        break
                    time.sleep(0.01)
            return recv
        elif self.__model == "USER-IO":
            if self.__parent is not None:
                user_o_name = 'U_DO_' + self.__address["CTRL-O"]["id"][arg]
                self.__parent.set_robot_board_io(RobotIOType.User_DO, user_o_name, steps)
                time.sleep(0.5)
                if block:
                    start = time.time()
                    while self.__is_comm:
                        if time.time() - start > timeout:
                            raise Exception("homing timed out.")
                        user_i_name = 'U_DI_' + self.__address["STATUS_I"]["id"][arg]
                        if not self.__parent.get_robot_board_io(RobotIOType.User_DI, user_i_name):
                            break
                        time.sleep(0.1)
        elif self.__model == 'ModbusTCP-Match':
            self.__comm.execute(1, md.WRITE_SINGLE_COIL, arg, output_value=1)

    def wait_stepping(self, arg, timeout=5):
        if self.__mode == OFFLINE:
            time.sleep(0.1)
            return ""

        if self.__model == 'Self-ModbusRTU':
            start = time.time()
            while self.__is_comm:
                if time.time() - start > timeout:
                    raise Exception("stepping timed out.")
                status = HEXS2INT(self.get_status(arg)[14:18])
                if status:
                    break
                time.sleep(0.01)
        elif self.__model == "USER-IO":
            if self.__parent is not None:
                start = time.time()
                while self.__is_comm:
                    if time.time() - start > timeout:
                        raise Exception("homing timed out.")
                    user_i_name = 'U_DI_' + self.__address["STATUS_I"]["id"][arg]
                    if not self.__parent.get_robot_board_io(RobotIOType.User_DI, user_i_name):
                        break
                    time.sleep(0.1)
        elif self.__model == 'ModbusTCP-Match':
            start = time.time()
            while self.__is_comm:
                if time.time() - start > timeout:
                    raise Exception("homing timed out.")
                value = self.__comm.execute(1, md.READ_COILS, arg, 1)
                if value[0]:
                    break
                time.sleep(0.1)
            time.sleep(0.5)

    def get_status(self, arg, timeout=5):
        if self.__mode == OFFLINE:
            time.sleep(0.1)
            return ""

        if self.__model == 'Self-ModbusRTU':
            cmd = toFrame(arg, READ_INPUT_REGISTERS, ADDRESS_INPUT, LENGTH_CURRENT_STATUS, param=None)
            self.__comm.send(cmd)
            rtn = cmd[:4]

            recv = ""
            length = 0
            start = time.time()
            while self.__is_comm:
                if time.time() - start > timeout:
                    raise Exception("send status command timed out.")

                data = self.__comm.recv()
                if data != "":
                    if length != len(data):
                        length = len(data)
                        time.sleep(0.1)
                    else:
                        data = self.__comm.recv(clear=True)
                        if data[-4:len(data)].upper() != crc16_modbus(data[:-4], True):
                            self.__comm.send(cmd)
                            length = 0
                            print("**************************************************************")
                            continue
                        if rtn not in data.upper():
                            raise Exception("Unexception return.")
                        recv = data
                        print("recv status command:" + recv)
                        break
                time.sleep(0.01)
            return recv
        elif self.__model == "USER-IO":
            if self.__parent is None:
                return ""
            user_i_name = 'U_DI_' + self.__address["STATUS_I"]["id"][arg]
            return self.__parent.get_robot_board_io(RobotIOType.User_DI, user_i_name)
        elif self.__model == 'ModbusTCP-Match':
            return self.__comm.execute(1, md.READ_COILS, arg, 1)[0]


if __name__ == "__main__":
    sc = Peripheral()
    sc.initialize("Self-ModbusRTU", {'port': 'COM40', 'baudrate': 115200, 'timeout': 3}, ONLINE)
    # for i in range(10):
    #     print(sc.home(0x03, timeout=20), " 回零")
    #     sc.steps(0x03, steps=200000, timeout=8)
    #     sc.steps(0x03, steps=0, timeout=8)
    #     time.sleep(1)

    print(sc.home(0x02, timeout=20), " 回零")
    sc.steps(0x02, steps=200000, timeout=8)
    sc.finalize()
