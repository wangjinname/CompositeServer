# -*- coding: utf-8 -*-
# Thirdparty
import serial
import threading
import time
import modbus_tk.modbus_tcp as mt
import modbus_tk.defines as md

# Location
from RobotModule.peripherals.defines import *
from OmniLibs.driver import driver as omni

# Utils
from Utils.error import *
from Utils.defines import ONLINE, OFFLINE
from Utils.tools import *
from Utils.logger import LoggerManager

logger = LoggerManager().getLogger('peripheral')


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


def toFrame(dev_id, code, address, length, param, param_len=0):
    if code == READ_COILS:
        address -= COILS_ADDRESS
        key_frame = INT2HEXS(dev_id) + INT2HEXS(code) + INT2HEXS(address, byte_num=2) + INT2HEXS(length, byte_num=2)
    elif code == READ_DISCRETE_INPUTS:
        address -= DISCRETE_INPUTS_ADDRESS
        key_frame = INT2HEXS(dev_id) + INT2HEXS(code) + INT2HEXS(address, byte_num=2) + INT2HEXS(length, byte_num=2)
    elif code == READ_HOLDING_REGISTERS:
        address -= HOLDING_REGISTERS_ADDRESS
        key_frame = INT2HEXS(dev_id) + INT2HEXS(code) + INT2HEXS(address, byte_num=2) + INT2HEXS(length, byte_num=2)
    elif code == READ_INPUT_REGISTERS:
        address -= INPUT_REGISTERS_ADDRESS
        key_frame = INT2HEXS(dev_id) + INT2HEXS(code) + INT2HEXS(address, byte_num=2) + INT2HEXS(length, byte_num=2)
    elif code == WRITE_SINGLE_COIL:
        address -= COILS_ADDRESS
        key_frame = INT2HEXS(dev_id) + INT2HEXS(code) + INT2HEXS(address, byte_num=2) + INT2HEXS(length, byte_num=2)
    elif code == WRITE_SINGLE_REGISTER:
        address -= HOLDING_REGISTERS_ADDRESS
        key_frame = INT2HEXS(dev_id) + INT2HEXS(code) + INT2HEXS(address, byte_num=2) \
            + INT2HEXS(param, unsigned=False, byte_num=param_len)
    elif code == WRITE_MULTIPLE_COILS:
        address -= COILS_ADDRESS
        key_frame = INT2HEXS(dev_id) + INT2HEXS(code) + INT2HEXS(address, byte_num=2) + INT2HEXS(length, byte_num=2)
    elif code == WRITE_MULTIPLE_REGISTERS:
        address -= HOLDING_REGISTERS_ADDRESS
        key_frame = INT2HEXS(dev_id) + INT2HEXS(code) + INT2HEXS(address, byte_num=length) \
            + INT2HEXS(length, byte_num=2) + INT2HEXS(param_len) \
            + INT2HEXS(param, unsigned=False, byte_num=param_len)
    else:
        raise Exception("Unsupported function code.")

    frame = key_frame + crc16_modbus(key_frame, True)
    return frame


# /********************************************************************************************************************/
# /********************************************      ScanCode module      *********************************************/
# /********************************************************************************************************************/
def _check_event(func):
    """
        事件检查修饰器
    """
    def _wrapped_func(*args, **kwargs):
        if len(args) < 1 or not isinstance(args[0], Peripheral):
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
        self.setDaemon(True)
        self.__buffer = ""
        self.__recvMsgs = dict()

        self.__serial = serial.Serial(port, baudrate, bytesize=8, parity='N', stopbits=1, timeout=timeout)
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
                error_message = 'Serial Port not open error raise in peripheral when recv'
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
                self.__buffer += buf
            time.sleep(0.01)

    def send(self, command):
        """
            串口通讯发送命令

            :param command: 串口命令

            :return:
        """
        if self.__isAlive:
            self.clear()
            try:
                self.__serial.write(bytes.fromhex(command))
            except serial.PortNotOpenError:
                error_message = 'Serial Port not open error raise in peripheral when send'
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

        data = self.__buffer
        if clear:
            self.__buffer = ""
        return data

    def clear(self):
        """
            串口通讯清除接收缓存

            :return:
        """
        self.__buffer = ""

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


class Peripheral(object):
    def __init__(self, parent=None):
        self.__parent = parent
        self.__model = None
        self.__address = None
        self.__comm = None
        self.__is_comm = False
        self.__mode = OFFLINE
        # 错误记录
        self.last_error = None
        # 回调方法
        self.callback_model = None
        self.callback = None

    @property
    def is_initialize(self):
        """
            是否初始化

            :return:
        """
        return self.__is_comm

    def initialize(self, model, address, mode=ONLINE):
        """
            外围设备初始化

            :param model: 外围设备类型
            :param address: 外围设备通讯地址
            :param mode: 外围设备模式

            :return:
        """
        self.__model = model

        if self.__model == 'Self-ModbusRTU':
            try:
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
            except Exception as err:
                raise PeripheralError(PeripheralErrorType.PeripheralError_ConnectFailed, repr(err))

        # 2024.03.21 nyz update
        elif self.__model == 'Omni-Rotary':
            try:
                port = address["port"]
                baudrate = address["baudrate"]
                timeout = address["timeout"]
                if mode == ONLINE:
                    if not self.__comm:
                        self.__comm = omni.Driver()
                        self.__comm.load("ROTARY", mode=ONLINE,
                                         parameters={'Modbus': {'port': port, 'baudrate': baudrate, 'bytesize': 8,
                                                                'parity': 'N', 'stopbits': 1, 'timeout': timeout}})
                        time.sleep(0.5)
                self.__address = address
                self.__mode = mode
                self.__is_comm = True
            except omni.OmniError as err:
                raise PeripheralError(PeripheralErrorType.PeripheralError_ConnectFailed, err.message)
            except Exception as err:
                raise PeripheralError(PeripheralErrorType.PeripheralError_ConnectFailed, repr(err))
        # 2024.03.21 nyz update end

        # 2024.07.19 sjhuang update
        elif self.__model == 'ModbusTCP-Match' \
                or self.__model == 'ModbusTCP-Standard' \
                or self.__model == 'ModbusTCP-Action':
            try:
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
            except Exception as err:
                raise PeripheralError(PeripheralErrorType.PeripheralError_ConnectFailed, repr(err))
        # 2024.07.19 sjhuang update end

        # 2023.11.8 nyz add
        elif self.__model == 'IO':
            self.__address = address
            self.__mode = mode
            self.__is_comm = True
        # 2023.11.8 nyz add end

        else:
            raise PeripheralError(PeripheralErrorType.PeripheralError_Assert,
                                  'Unexception model')

    def finalize(self):
        if self.__model == 'Self-ModbusRTU':
            try:
                if self.__mode == ONLINE:
                    if self.__comm:
                        self.__comm.stop()
                        self.__comm = None
                    self.__is_comm = False
            except Exception as err:
                logger.warning("Finalize failed in peripheral with error: %s" % (repr(err)))

        # 2024.03.21 nyz update
        if self.__model == 'Omni-Rotary':
            try:
                if self.__mode == ONLINE:
                    if self.__comm:
                        self.__comm.finalize()
                        self.__comm = None
                    self.__is_comm = False
            except Exception as err:
                logger.warning("Finalize failed in peripheral with error: %s" % (repr(err)))
        # 2024.03.21 nyz update end

        # 2024.07.19 sjhuang update
        elif self.__model == 'ModbusTCP-Match' \
                or self.__model == 'ModbusTCP-Standard' \
                or self.__model == 'ModbusTCP-Action':
            try:
                if self.__mode == ONLINE:
                    if self.__comm:
                        self.__comm.close()
                        self.__comm = None
                    self.__is_comm = False
            except Exception as err:
                logger.warning("Finalize failed in peripheral with error: %s" % (repr(err)))
        # 2024.07.19 sjhuang update end

        elif self.__model == 'IO':
            self.__is_comm = False

        else:
            raise PeripheralError(PeripheralErrorType.PeripheralError_Assert,
                                  'Unexception model')

    @_check_event
    def home(self, arg, block=True, timeout=20):
        if self.__mode == OFFLINE:
            time.sleep(1)
            return ""

        if self.__model == 'Self-ModbusRTU':
            try:
                cmd = toFrame(arg, WRITE_MULTIPLE_REGISTERS, ADDRESS_MOTOR_HOME,
                              LENGTH_MOTOR_HOME, param=0, param_len=4)
                self.__comm.send(cmd)
                rtn = cmd[:12]

                recv = ""
                length = 0
                start = time.monotonic()
                while self.__is_comm:
                    if time.monotonic() - start > timeout:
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
                                continue
                            if rtn not in data.upper():
                                raise Exception("Unexception return.")
                            recv = data
                            break
                    time.sleep(0.01)

                if block:
                    start = time.monotonic()
                    while self.__is_comm:
                        if time.monotonic() - start > timeout:
                            raise Exception("homing timed out.")
                        status = HEXS2INT(self.get_status(arg)[14:18])
                        if status:
                            break
                        time.sleep(0.01)
                return recv
            except Exception as err:
                raise PeripheralError(PeripheralErrorType.PeripheralError_ExecuteError, repr(err))

        # 2024.03.21 nyz update
        elif self.__model == 'Omni-Rotary':
            try:
                self.__comm.calibrate(self.__comm.get_joint_ids())
                time.sleep(0.5)
            except omni.OmniError as err:
                raise PeripheralError(PeripheralErrorType.PeripheralError_ExecuteError, err.message)
        # 2024.03.21 nyz update end

        # 2023.05.04 nyz update
        elif self.__model == 'ModbusTCP-Match' \
                or self.__model == 'ModbusTCP-Standard':
            try:
                self.__comm.execute(1, md.WRITE_SINGLE_COIL, arg, output_value=1)
                time.sleep(0.5)
            except Exception as err:
                raise PeripheralError(PeripheralErrorType.PeripheralError_ExecuteError, repr(err))
        # 2023.05.04 nyz update end

        # 2023.07.10 sjhuang add
        elif self.__model == 'ModbusTCP-Action':
            try:
                self.__comm.execute(1, md.WRITE_MULTIPLE_REGISTERS, arg['Action'],
                                    output_value=write_dint(arg['Steps']))
                time.sleep(0.5)
            except Exception as err:
                raise PeripheralError(PeripheralErrorType.PeripheralError_ExecuteError, repr(err))
        # 2023.07.10 sjhuang add end

        elif self.__model == 'IO':
            pass

        else:
            raise PeripheralError(PeripheralErrorType.PeripheralError_Assert,
                                  'Unexception model')

    @_check_event
    def wait_homing(self, arg, timeout=20):
        if self.__mode == OFFLINE:
            time.sleep(0.1)
            return ""

        if self.__model == 'Self-ModbusRTU':
            try:
                start = time.monotonic()
                while self.__is_comm:
                    if time.monotonic() - start > timeout:
                        raise Exception('homing timed out')
                    status = HEXS2INT(self.get_status(arg)[14:18])
                    if status:
                        break
                    time.sleep(0.1)
            except Exception as err:
                raise PeripheralError(PeripheralErrorType.PeripheralError_ExecuteError, repr(err))

        # 2024.03.21 nyz update
        elif self.__model == 'Omni-Rotary':
            pass
        # 2024.03.21 nyz update end

        # 2023.05.04 nyz update
        elif self.__model == 'ModbusTCP-Match' \
                or self.__model == 'ModbusTCP-Standard' \
                or self.__model == 'ModbusTCP-Action':
            try:
                start = time.monotonic()
                while self.__is_comm:
                    if time.monotonic() - start > timeout:
                        raise Exception('homing timed out')
                    value = self.__comm.execute(1, md.READ_COILS, arg, 1)
                    if value[0]:
                        break
                    time.sleep(0.1)
                time.sleep(0.5)
            except Exception as err:
                raise PeripheralError(PeripheralErrorType.PeripheralError_ExecuteError, repr(err))
        # 2023.05.04 nyz update end

        elif self.__model == 'IO':
            pass

        else:
            raise PeripheralError(PeripheralErrorType.PeripheralError_Assert,
                                  'Unexception model')

    # 2023.05.04 nyz add
    @_check_event
    def set_steps(self, arg, steps):
        if self.__mode == OFFLINE:
            time.sleep(1)
            return ""

        if self.__model == 'Self-ModbusRTU':
            return ""

        # 2024.03.21 nyz update
        elif self.__model == 'Omni-Rotary':
            return ""
        # 2024.03.21 nyz update end

        # 2023.05.04 nyz update
        elif self.__model == 'ModbusTCP-Match' \
                or self.__model == 'ModbusTCP-Standard':
            return ""

        elif self.__model == 'ModbusTCP-Standard':
            try:
                self.__comm.execute(1, md.WRITE_MULTIPLE_REGISTERS, arg, output_value=write_dint(steps))
            except Exception as err:
                raise PeripheralError(PeripheralErrorType.PeripheralError_ExecuteError, repr(err))
        # 2023.05.04 nyz add end

        elif self.__model == 'IO':
            pass

        else:
            raise PeripheralError(PeripheralErrorType.PeripheralError_Assert,
                                  'Unexception model')

    @_check_event
    def steps(self, arg, steps, block=True, timeout=5):
        if self.__mode == OFFLINE:
            time.sleep(1)
            return ""

        if self.__model == 'Self-ModbusRTU':
            try:
                cmd = toFrame(arg, WRITE_MULTIPLE_REGISTERS, ADDRESS_MOTOR_ABSOLUTE_STEP,
                              LENGTH_MOTOR_ABSOLUTE_STEP, param=steps, param_len=4)
                self.__comm.send(cmd)
                time.sleep(0.1)

                rtn = cmd[:12]

                recv = ""
                length = 0
                start = time.monotonic()
                while self.__is_comm:
                    if time.monotonic() - start > timeout:
                        raise Exception('Send steps command timed out')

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
                                continue
                            if rtn not in data.upper():
                                raise Exception('Unexception return')
                            recv = data
                            break
                    time.sleep(0.01)

                if block:
                    start = time.monotonic()
                    while self.__is_comm:
                        if time.monotonic() - start > timeout:
                            raise Exception('Stepping timed out')
                        status = HEXS2INT(self.get_status(arg)[14:18])
                        if status:
                            break
                        time.sleep(0.01)
                return recv
            except Exception as err:
                raise PeripheralError(PeripheralErrorType.PeripheralError_ExecuteError, repr(err))

        # 2024.03.21 nyz update
        elif self.__model == 'Omni-Rotary':
            try:
                self.__comm.move_joints([1], [steps], 80, 80, block=block)
                time.sleep(0.1)
            except omni.OmniError as err:
                raise PeripheralError(PeripheralErrorType.PeripheralError_ExecuteError, err.message)
        # 2024.03.21 nyz update end

        # 2023.05.04 nyz update
        elif self.__model == 'ModbusTCP-Match' or self.__model == 'ModbusTCP-Standard':
            try:
                self.__comm.execute(1, md.WRITE_SINGLE_COIL, arg, output_value=1)
            except Exception as err:
                raise PeripheralError(PeripheralErrorType.PeripheralError_ExecuteError, repr(err))
        # 2023.05.04 nyz update end

        # 2023.07.10 sjhuang add
        elif self.__model == 'ModbusTCP-Action':
            try:
                self.__comm.execute(1, md.WRITE_MULTIPLE_REGISTERS, arg, output_value=write_dint(steps))
                time.sleep(0.5)
            except Exception as err:
                raise PeripheralError(PeripheralErrorType.PeripheralError_ExecuteError, repr(err))
        # 2023.07.10 sjhuang add end

        elif self.__model == 'IO':
            pass

        else:
            raise PeripheralError(PeripheralErrorType.PeripheralError_Assert,
                                  'Unexception model')

    @_check_event
    def wait_stepping(self, arg, timeout=5):
        if self.__mode == OFFLINE:
            time.sleep(0.1)
            return ""

        if self.__model == 'Self-ModbusRTU':
            try:
                time.sleep(0.1)
                start = time.monotonic()
                while self.__is_comm:
                    if time.monotonic() - start > timeout:
                        raise Exception("stepping timed out.")
                    status = HEXS2INT(self.get_status(arg)[14:18])
                    if status:
                        break
                    time.sleep(0.01)
            except Exception as err:
                raise PeripheralError(PeripheralErrorType.PeripheralError_ExecuteError, repr(err))

        # 2024.03.21 nyz update
        elif self.__model == 'Omni-Rotary':
            try:
                self.__comm.wait_for_joints([1])
            except omni.OmniError as err:
                raise PeripheralError(PeripheralErrorType.PeripheralError_ExecuteError, err.message)
        # 2024.03.21 nyz update end

        # 2023.05.04 nyz update
        elif self.__model == 'ModbusTCP-Match' \
                or self.__model == 'ModbusTCP-Standard' \
                or self.__model == 'ModbusTCP-Action':
            try:
                time.sleep(0.1)
                start = time.monotonic()
                while self.__is_comm:
                    if time.monotonic() - start > timeout:
                        # 2023.07.10 sjhuang update
                        raise Exception("stepping timed out.")
                    value = self.__comm.execute(1, md.READ_COILS, arg, 1)
                    if value[0]:
                        break
                    time.sleep(0.1)
                time.sleep(0.5)
            except Exception as err:
                raise PeripheralError(PeripheralErrorType.PeripheralError_ExecuteError, repr(err))
        # 2023.05.04 nyz update end

        elif self.__model == 'IO':
            pass

        else:
            raise PeripheralError(PeripheralErrorType.PeripheralError_Assert,
                                  'Unexception model')

    @_check_event
    def get_status(self, arg, timeout=5):
        if self.__mode == OFFLINE:
            time.sleep(0.1)
            return ""

        if self.__model == 'Self-ModbusRTU':
            try:
                cmd = toFrame(arg, READ_INPUT_REGISTERS, ADDRESS_INPUT, LENGTH_CURRENT_STATUS, param=None)
                self.__comm.send(cmd)
                rtn = cmd[:4]

                recv = ""
                length = 0
                start = time.monotonic()
                while self.__is_comm:
                    if time.monotonic() - start > timeout:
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
                                continue
                            if rtn not in data.upper():
                                raise Exception("Unexception return.")
                            recv = data
                            break
                    time.sleep(0.01)
                return recv
            except Exception as err:
                raise PeripheralError(PeripheralErrorType.PeripheralError_ExecuteError, repr(err))

        # 2024.03.21 nyz update
        elif self.__model == 'Omni-Rotary':
            # TODO 获取运动状态
            return ""
        # 2024.03.21 nyz update end

        # 2023.05.04 nyz update
        elif self.__model == 'ModbusTCP-Match' \
                or self.__model == 'ModbusTCP-Standard' \
                or self.__model == 'ModbusTCP-Action':
            try:
                return self.__comm.execute(1, md.READ_COILS, arg, 1)[0]
            except Exception as err:
                raise PeripheralError(PeripheralErrorType.PeripheralError_ExecuteError, repr(err))
        # 2023.05.04 nyz update end

        elif self.__model == 'IO':
            pass

        else:
            raise PeripheralError(PeripheralErrorType.PeripheralError_Assert,
                                  'Unexception model')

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
            if self.last_error.message_code == PeripheralErrorType.PeripheralError_Collision \
                    or self.last_error.message_code == PeripheralErrorType.PeripheralError_EmergencyStop:
                if self.__model == 'Omni-Rotary':
                    try:
                        if self.__mode == ONLINE:
                            self.__comm.recover()
                    except omni.OmniError as err:
                        raise PeripheralError(PeripheralErrorType.PeripheralError_ExecuteError, err.message)
            if self.last_error.message_code == PeripheralErrorType.PeripheralError_Disconnected:
                # 反初始化，断开连接
                try:
                    self.finalize()
                except Exception as err:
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
        # TODO 目前只支持两种类型的外围设备事件，如Modbus TCP类型的需要实现
        if self.__model == 'Self-ModbusRTU':
            if self.__mode == ONLINE:
                self.__comm.set_event_callback(self.peripheral_event_callback)

        elif self.__model == 'Omni-Rotary':
            if self.__mode == ONLINE:
                try:
                    self.__comm.set_event_callback(self.peripheral_event_callback)
                except omni.OmniError as err:
                    raise PeripheralError(PeripheralErrorType.PeripheralError_ExecuteError, err.message)

    def peripheral_event_callback(self, event):
        """
            回调事件，调用注册的回调函数

            :return:
        """
        if self.__model == 'Self-ModbusRTU':
            callback_event = {
                'type': event["type"],
                'model': self.callback_model,
                'content': event["content"]
            }
            self.last_error = PeripheralError(callback_event['type'], callback_event['content'])
            # 外部回调
            if callable(self.callback):
                self.callback(callback_event)

        elif self.__model == 'Omni-Rotary':
            callback_event = {
                'type': event["event_type"],
                'model': self.callback_model,
                'content': event["content"]
            }
            if callback_event['type'] == omni.EVENT_COLLISION:
                callback_event['type'] = PeripheralErrorType.PeripheralError_Collision
            elif callback_event['type'] == omni.EVENT_DISCONNECTED:
                callback_event['type'] = PeripheralErrorType.PeripheralError_Disconnected
            elif callback_event['type'] == omni.EVENT_ESTOP:
                callback_event['type'] = PeripheralErrorType.PeripheralError_EmergencyStop
            else:
                callback_event['type'] = PeripheralErrorType.PeripheralError_ExecuteError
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
