# -*- coding: utf-8 -*-
import threading
import time
import struct
import modbus_tk.modbus_tcp as mt
import modbus_tk.defines as md

from RobotModule.vehicle.defines import *
from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('plc')

# 2023.01.19 nyz update
# class PLCErrorType:
#     PLCError_SUCC = 0  # 无错误
#     PLCError_Base = 4000
#     PLCError_CONNECT = PLCError_Base + 1  # 连接错误
#     PLCError_INTERACT = PLCError_Base + 2  # 交互错误
#
#     def __init__(self):
#         pass
#
#
# class VehicleError(Exception):
#     def __init__(self, error_type=PLCErrorType.PLCError_SUCC, error_code=0, error_msg=''):
#         self.error_type = error_type
#         self.error_cdoe = error_code
#         self.error_msg = error_msg
#
#     def __str__(self):
#         return "VehicleError type{0} code={1} msg={2}".format(self.error_type, self.error_cdoe, self.error_msg)
# 2023.01.19 nyz update end


class PLCClientStatus(object):
    DEFAULT = 0     # 默认
    WARNING = 1     # 报警
    NO_WARNING = 2  # 无报警

    def __init__(self):
        pass


class PLCServerStatus(object):
    DEFAULT = 0         # 默认
    NO_ERROR = 1        # 无异常
    EMERGENCY_STOP = 2  # 急停
    PAUSE = 8           # 暂停
    LIGHT_CURTAIN = 6   # 光幕

    def __init__(self):
        pass


class PLCServoFunction(object):
    PAUSE = 1           # 暂停
    CONTINUE = 2        # 继续
    RESET = 3           # 复位
    ENABLE = 4          # 使能
    DISABLE = 5         # 断使能
    FORWARD = 6         # 正转
    REVERSAL = 7        # 反转
    DRIVER_RESET = 8    # 驱动器重置
    ZERO = 10           # 回零
    POSITION = 11       # 位置
    READ = 12           # 读取
    SAVE = 13           # 保存

    def __init__(self):
        pass


class PLCServoAction(object):
    DEFAULT = 0     # 默认
    WRITE = 1       # 客户端写入
    EXECUTE = 2     # 服务器执行中
    COMPLETE = 3    # 完成
    FAILED = 4      # 失败

    def __init__(self):
        pass


class PLCStepFunction(object):
    PAUSE = 1           # 暂停
    CONTINUE = 2        # 继续
    RESET = 3           # 复位
    ENABLE = 4          # 使能
    DISABLE = 5         # 断使能
    FORWARD = 6         # 正转
    REVERSAL = 7        # 反转
    DRIVER_RESET = 8    # 驱动器重置
    ZERO = 10           # 回零
    POSITION = 11       # 位置
    READ = 12           # 读取
    SAVE = 13           # 保存

    def __init__(self):
        pass


class PLCStepAction(object):
    DEFAULT = 0     # 默认
    WRITE = 1       # 客户端写入
    EXECUTE = 2     # 服务器执行中
    COMPLETE = 3    # 完成
    FAILED = 4      # 失败

    def __init__(self):
        pass


class PLCLightCurtainStatus(object):
    PAUSE = 1   # 暂停中
    RESET = 2   # 已复位

    def __init__(self):
        pass


class PLCServoStatus(object):
    ENABLE = 1      # 已使能
    DISABLE = 2     # 未使能
    ZEROING = 3     # 回原点中
    ZERO = 4        # 已回原点
    EXECUTING = 5   # 定位中
    EXECUTED = 7    # 定位已完成
    RESETTING = 8   # 复位中
    WARNING = 9     # 报警

    def __init__(self):
        pass


class PLCStepStatus(object):
    ENABLE = 1      # 已使能
    DISABLE = 2     # 未使能
    ZEROING = 3     # 回原点中
    ZERO = 4        # 已回原点
    EXECUTING = 5   # 定位中
    EXECUTED = 7    # 定位已完成

    def __init__(self):
        pass


class Listener(threading.Thread):
    ADDRESS1 = 20480
    COUNT1 = 8

    ADDRESS2 = 24576
    # COUNT2 = 8
    COUNT2 = 30

    PAUSE = 0
    RESET = 1
    EMERGENCY_STOP = 2
    # SERVO_UPPER_LIMIT = 0
    SERVO_UPPER_LIMIT = 4
    # SERVO_ZERO = 1
    SERVO_ZERO = 3
    SERVO_LOWER_LIMIT = 0
    # WARNING = 2
    # DRIVER_READY = 3
    WARNING = 6
    DRIVER_READY = 7

    # SERVO_PULSE = 8
    # SERVO_DIRECTION = 9
    # DRIVER_ENABLE = 12
    # DRIVER_ERROR_RESET = 11
    # REMOTE_START = 14
    # REMOTE_SHUTDOWN = 15
    # SAFETY_STOP = 14
    # SAFETY_RESET = 15

    SERVO_PULSE = 8
    SERVO_DIRECTION = 9
    DRIVER_ENABLE = 34
    DRIVER_ERROR_RESET = 35
    REMOTE_START = 32
    REMOTE_SHUTDOWN = 33
    SAFETY_STOP = 14
    SAFETY_RESET = 15

    def __init__(self, master):
        super(Listener, self).__init__()
        self.setDaemon(True)
        self.__master = master
        self.__address1 = list()
        self.__address2 = list()
        self.__is_active = False
        self.start()

    @property
    def is_active(self):
        return self.__is_active

    def get_status(self, index):
        if self.__is_active:
            if index < self.COUNT1:
                if len(self.__address1) < self.COUNT1:
                    return None
                return self.__address1[index]
            elif index in range(self.COUNT1, self.COUNT1 + self.COUNT2, 1):
                if len(self.__address2) < self.COUNT2:
                    return None
                return self.__address2[index - self.COUNT1]
        else:
            return None

    def run(self):
        self.__is_active = True
        while self.__is_active:
            try:
                self.__address1 = self.__master.execute(1, md.READ_COILS, self.ADDRESS1, self.COUNT1)
                self.__address2 = self.__master.execute(1, md.READ_COILS, self.ADDRESS2, self.COUNT2)
                time.sleep(0.1)
            except Exception as err:
                time.sleep(1)
                pass

    def shutdown(self):
        self.__is_active = False
        self.join()


def _connected(func):
    """ prior decorator."""

    def _wrapped_func(*args, **kwargs):
        if len(args) < 1 or not isinstance(args[0], PLC):
            error_message = 'Functions that use the handle parameter wrapper need "self" as the first statement.'
            raise Exception(error_message)

        _self = args[0]
        if not _self.is_initialized:
            error_message = "PLC is not initialized."
            raise Exception(error_message)
        ans = func(*args, **kwargs)
        return ans
    return _wrapped_func


class PLC(object):
    CLIENT_STATUS = 301
    SERVO_REQUEST = 303
    SERVO_FUNCTION = 304
    SERVO_ACTION = 305
    STEP_REQUEST = 306
    STEP_FUNCTION = 307
    STEP_ACTION = 308

    SERVER_STATUS = 350
    LIGHT_CURTAIN_STATUS = 351
    SERVO_STATUS = 352
    STEP_STATUS = 353

    SERVO_POSITION_INDEX = 41408
    SERVO_POSITION = 41409
    SERVO_VELOCITY = 41411
    SERVO_ACCELERATION = 41413
    SERVO_MANUAL_VEL = 41414
    # 2023.04.26 nyz add
    SERVO_STOP = 1201
    ROBOT_POWER_ON_STATUS = 9401
    # 2023.04.26 nyz add end

    NEW_SERVO_POSITION_INDEX = 41418
    NEW_SERVO_POSITION = 41419
    NEW_SERVO_VELOCITY = 41421
    NEW_SERVO_ACCELERATION = 41423
    NEW_SERVO_MANUAL_VEL = 41424

    STEP_POSITION_INDEX = 41418
    STEP_POSITION = 41419
    STEP_VELOCITY = 41421
    STEP_ACCELERATION = 41423
    STEP_MANUAL_VEL = 41424

    SERVO_CURRENT_POSITION = 41427

    LIGHT_CURTAIN_CLEAN = 300
    REMOTE_POWER_ON = 9301
    REMOTE_POWER_OFF = 9302

    SERVO_RESET = 24579 #24581 中冶（黑PLC用）

    def __init__(self):
        self.__master = None
        self.__listener = None
        self.__is_initialized = False
        # Add by sjhuang 20240617
        # Callback handle
        self.callback = None

    @property
    def is_initialized(self):
        return self.__is_initialized

    # 2023.01.19 nyz update
    @staticmethod
    def is_support_direction_motion():
        """
            下装是否支持 持续的方向运动
            :return: False
        """
        return False

    @staticmethod
    def get_vehicle_position_type():
        """
            下装运动定位类型
            :return: 数轴型
        """
        return VehiclePositionType.NumberAxis

    def initialize(self, address, model=None):
        ip = address["ip"]
        port = address["port"]
        try:
            if not self.__is_initialized:
                self.__master = mt.TcpMaster(ip, port, timeout_in_sec=5.0)
                self.__master.set_timeout(5.0)
                time.sleep(1)
                self.__listener = Listener(self.__master)
                time.sleep(0.5)
                self.__is_initialized = True
        except Exception as err:
            self.__is_initialized = False
            raise VehicleError(VehicleErrorType.VehicleError_CONNECT, 100, "Connect PLC failed with error: " % str(err))

    def finalize(self):
        try:
            if self.__is_initialized:
                if self.__listener.is_active:
                    self.__listener.shutdown()
                self.__master.close()
                self.__is_initialized = False
        except Exception as err:
            self.__is_initialized = False
            raise VehicleError(VehicleErrorType.VehicleError_CONNECT, 101, "Disconnect PLC failed with error: " % str(err))

    ####################################################################################################################
    # 伺服指令
    def __servo_interact(self, action, block=True):
        try:
            # value = self.__master.execute(1, md.READ_HOLDING_REGISTERS, 304, 1)
            # self.__master.execute(1, md.WRITE_SINGLE_REGISTER, self.SERVO_REQUEST, output_value=1)
            self.__master.execute(1, md.WRITE_SINGLE_REGISTER, self.SERVO_FUNCTION, output_value=action)
            time.sleep(1)
            self.__master.execute(1, md.WRITE_SINGLE_REGISTER, self.SERVO_ACTION, output_value=PLCServoAction.WRITE)
            time.sleep(0.5)
            while self.__is_initialized and block:
                value = self.__master.execute(1, md.READ_HOLDING_REGISTERS, self.SERVO_ACTION, 1)
                if value[0] == PLCServoAction.COMPLETE:
                    break
                elif value[0] == PLCServoAction.FAILED:
                    raise VehicleError(VehicleErrorType.VehicleError_INTERACT, 1000, "Execute servo interact %s failed" % action)
                time.sleep(0.1)
        except VehicleError as err:
            raise err
        except Exception as err:
            raise VehicleError(VehicleErrorType.VehicleError_INTERACT, 1001, "Execute servo interact failed with error: " % str(err))

    @_connected
    def servo_pause(self):
        self.__servo_interact(PLCServoFunction.PAUSE)

    @_connected
    def servo_continue(self):
        self.__servo_interact(PLCServoFunction.CONTINUE)

    @_connected
    def vehicle_reset(self):
        cnt = 0
        while True:
            self.__master.execute(1, md.WRITE_SINGLE_COIL, self.SERVO_RESET, output_value=1)
            time.sleep(3)
            self.__master.execute(1, md.WRITE_SINGLE_COIL, self.SERVO_RESET, output_value=0)
            time.sleep(1)
            if self.read_driver_ready():
                break
            cnt += 1
            if cnt > 3:
                break

    # 2023.01.19 nyz update
    @_connected
    def vehicle_stop(self):
        # def servo_stop(self):
        try:
            self.__master.execute(1, md.WRITE_SINGLE_COIL, self.SERVO_STOP, output_value=1)
            time.sleep(3)
            self.__master.execute(1, md.WRITE_SINGLE_COIL, self.SERVO_STOP, output_value=0)
        except Exception as err:
            raise VehicleError(VehicleErrorType.VehicleError_INTERACT, 1152, "Execute stop failed with error: " % str(err))
    # 2023.01.19 nyz update end

    @_connected
    def servo_enable(self):
        self.__servo_interact(PLCServoFunction.ENABLE)

    @_connected
    def servo_disable(self):
        self.__servo_interact(PLCServoFunction.DISABLE)

    @_connected
    def servo_forward(self, velocity):
        try:
            self.__master.execute(1, md.WRITE_MULTIPLE_REGISTERS, self.SERVO_MANUAL_VEL,
                                  output_value=self.write_dint(velocity))
        except Exception as err:
            raise VehicleError(VehicleErrorType.VehicleError_INTERACT, 1130, "Execute servo forward failed with error: " % str(err))

        self.__servo_interact(PLCServoFunction.FORWARD, block=False)

    @_connected
    def servo_reversal(self, velocity):
        try:
            self.__master.execute(1, md.WRITE_MULTIPLE_REGISTERS, self.SERVO_MANUAL_VEL,
                                  output_value=self.write_dint(velocity))
        except Exception as err:
            raise VehicleError(VehicleErrorType.VehicleError_INTERACT, 1135, "Execute servo reversal failed with error: " % str(err))

        self.__servo_interact(PLCServoFunction.REVERSAL, block=False)

    @_connected
    def servo_driver_reset(self):
        self.__servo_interact(PLCServoFunction.DRIVER_RESET)

    @_connected
    def vehicle_home(self):
        self.__servo_interact(PLCServoFunction.ZERO)

    def get_cur_lock(self):
        return None

    def get_battery(self):
        return None
    # 2023.01.19 nyz update end

    @_connected
    def vehicle_goto_position(self, position, velocity, acceleration):
        if position != self.get_vehicle_location():
            try:
                self.__master.execute(1, md.WRITE_MULTIPLE_REGISTERS, self.NEW_SERVO_POSITION,
                                      output_value=self.write_dint(int(position)))
                self.__master.execute(1, md.WRITE_MULTIPLE_REGISTERS, self.NEW_SERVO_VELOCITY,
                                      output_value=self.write_dint(int(velocity)))
                # self.__master.execute(1, md.WRITE_MULTIPLE_REGISTERS, self.NEW_SERVO_ACCELERATION,
                #                       output_value=self.write_dint(int(acceleration)))
            except Exception as err:
                raise VehicleError(VehicleErrorType.VehicleError_INTERACT, 1150, "Execute servo set position failed with error: " % str(err))

            self.__servo_interact(PLCServoFunction.POSITION)
        # return VehicleMoveReturnType.VehicleMove_SUCC_NOT_CLEAR
        return True

    # @_connected
    # def remote_power_on(self):
    #     try:
    #         self.__master.execute(1, md.WRITE_SINGLE_COIL, self.REMOTE_POWER_OFF, output_value=0)
    #         time.sleep(1)
    #         self.__master.execute(1, md.WRITE_SINGLE_COIL, self.REMOTE_POWER_ON, output_value=1)
    #     except Exception as err:
    #         raise VehicleError(VehicleErrorType.VehicleError_INTERACT, 1151, "Execute remote power on failed with error: " % str(err))

    @_connected
    def remote_power_off(self):
        try:
            self.__master.execute(1, md.WRITE_SINGLE_COIL, self.REMOTE_POWER_ON, output_value=0)
            time.sleep(1)
            self.__master.execute(1, md.WRITE_SINGLE_COIL, self.REMOTE_POWER_OFF, output_value=1)
        except Exception as err:
            raise VehicleError(VehicleErrorType.VehicleError_INTERACT, 1152, "Execute remote power off failed with error: " % str(err))

    @_connected
    def server_status(self):
        try:
            value = self.__master.execute(1, md.READ_HOLDING_REGISTERS, self.SERVER_STATUS, 1)
            return value[0]
        except Exception as err:
            raise VehicleError(VehicleErrorType.VehicleError_INTERACT, 1160, "Execute get server status failed with error: " % str(err))

    @_connected
    def light_curtain_status(self):
        try:
            value = self.__master.execute(1, md.READ_HOLDING_REGISTERS, self.LIGHT_CURTAIN_STATUS, 1)
            return value[0]
        except Exception as err:
            raise VehicleError(VehicleErrorType.VehicleError_INTERACT, 1165, "Execute get light curtain status failed with error: " % str(err))

    @_connected
    def servo_status(self):
        try:
            value = self.__master.execute(1, md.READ_HOLDING_REGISTERS, self.SERVO_STATUS, 1)
            return value[0]
        except Exception as err:
            raise VehicleError(VehicleErrorType.VehicleError_INTERACT, 1170, "Execute get servo status failed with error: " % str(err))

    @_connected
    def step_status(self):
        try:
            value = self.__master.execute(1, md.READ_HOLDING_REGISTERS, self.STEP_STATUS, 1)
            return value[0]
        except Exception as err:
            raise VehicleError(VehicleErrorType.VehicleError_INTERACT, 1175, "Execute get step status failed with error: " % str(err))

    @_connected
    def get_vehicle_location(self):
        try:
            return self.read_dint(self.__master.execute(1, md.READ_HOLDING_REGISTERS, self.SERVO_CURRENT_POSITION, 2))
        except Exception as err:
            raise VehicleError(VehicleErrorType.VehicleError_INTERACT, 1180, "Execute read servo position failed with error: " % str(err))

    @_connected
    def read_pause(self):
        return self.__listener.get_status(Listener.PAUSE)

    @_connected
    def read_reset(self):
        return self.__listener.get_status(Listener.RESET)

    @_connected
    def read_emergency_stop(self):
        ret = self.__listener.get_status(Listener.EMERGENCY_STOP)
        if ret == 1:
            ret = 0
        else:
            ret = 1
        return ret

    @_connected
    def read_servo_upper_limit(self):
        return self.__listener.get_status(Listener.SERVO_UPPER_LIMIT)

    @_connected
    def read_servo_zero(self):
        return self.__listener.get_status(Listener.SERVO_ZERO)

    @_connected
    def read_servo_lower_limit(self):
        return self.__listener.get_status(Listener.SERVO_LOWER_LIMIT)

    @_connected
    def read_warning(self):
        return self.__listener.get_status(Listener.WARNING)

    @_connected
    def read_driver_ready(self):
        return self.__listener.get_status(Listener.DRIVER_READY)

    @_connected
    def read_servo_pulse(self):
        return self.__listener.get_status(Listener.SERVO_PULSE)

    @_connected
    def read_servo_direction(self):
        return self.__listener.get_status(Listener.SERVO_DIRECTION)

    @_connected
    def read_driver_enable(self):
        return self.__listener.get_status(Listener.DRIVER_ENABLE)

    @_connected
    def read_driver_error_reset(self):
        return self.__listener.get_status(Listener.DRIVER_ERROR_RESET)

    # @_connected
    # def read_remote_power_on(self):
    #     return self.__master.execute(1, md.READ_COILS, self.ROBOT_POWER_ON_STATUS, 1)
    #     # return self.__listener.get_status(Listener.REMOTE_START)

    # @_connected
    # def read_remote_power_off(self):
    #     return self.__listener.get_status(Listener.REMOTE_SHUTDOWN)

    @_connected
    def read_safety_stop(self):
        return self.__listener.get_status(Listener.SAFETY_STOP)

    @_connected
    def read_safety_reset(self):
        return self.__listener.get_status(Listener.SAFETY_RESET)

    # ///////////////////////////////////////////////////////////
    # Callback function declarations
    # ///////////////////////////////////////////////////////////
    # Add by sjhuang 20240617
    def enable_robot_event(self):
        """
            使能事件回调

            :return
        """
        pass

    def robot_event_callback(self, event):
        """
            回调事件，调用注册的回调函数
        """
        pass
        # callback_event = {
        #     'type': event["event_type"],
        #     'code': event["error_code"],
        #     'content': event["content"]
        # }
        # if callback_event['type'] == omni.EVENT_COLLISION:
        #     callback_event['type'] = VehicleErrorType.VehicleError_COLLISION
        # if callback_event['type'] == omni.EVENT_DISCONNECTED:
        #     callback_event['type'] = VehicleErrorType.VehicleError_CONNECT
        # if callback_event['type'] == omni.EVENT_ESTOP:
        #     callback_event['type'] = VehicleErrorType.VehicleError_ESTOP
        # # 外部回调
        # if callable(self.callback):
        #     self.callback(callback_event)

    def robot_register_callback(self, callback):
        """
            注册事件回调
        """
        self.callback = callback
    # Add by sjhuang 20240617 end

    ####################################################################################################################
    # 工具
    @staticmethod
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

    @staticmethod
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

    @staticmethod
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

    @staticmethod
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
