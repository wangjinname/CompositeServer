# -*- coding: utf-8 -*-
# Thirdparty
import threading
import time
import modbus_tk.modbus_tcp as mt
import modbus_tk.defines as md

# Location
from RobotModule.vehicle.defines import *

# Utils
from Utils.tools import write_dint, read_dint, write_float
from Utils.logger import LoggerManager

logger = LoggerManager().getLogger('plc')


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

    ADDRESS3 = 320
    COUNT3 = 2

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
        self.__address3 = list()
        self.__error_data = [0, 0]
        self.__is_active = False
        self.__event_callback = None
        self.start()

    @property
    def is_active(self):
        """
            监听器激活状态

            :return: 激活状态
        """
        return self.__is_active

    def get_status(self, index):
        """
            获取PLC交互地址状态

            :param index: PLC地址索引.

            :return: PLC交互地址状态
        """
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
        """
            监听主循环

            :return:
        """
        self.__is_active = True
        while self.__is_active:
            try:
                self.__address1 = self.__master.execute(1, md.READ_COILS, self.ADDRESS1, self.COUNT1)
                self.__address2 = self.__master.execute(1, md.READ_COILS, self.ADDRESS2, self.COUNT2)
                self.__address3 = self.__master.execute(1, md.READ_COILS, self.ADDRESS3, self.COUNT3)
                event = None
                if self.__address3[0] != 0 and self.__address3[0] != self.__error_data[0]:
                    event = {'type': self.ADDRESS3, 'content': 'In case of emergency stop or power outage, safe reset is required.'}
                elif self.__address3[1] != 0 and self.__address3[1] != self.__error_data[1]:
                    event = {'type': self.ADDRESS3 + 1, 'content': 'The drive has malfunctioned.'}
                    self.__error_data[1] = self.__address3[1]
                if event is not None:
                    if callable(self.__event_callback):
                        self.__error_data[0] = self.__address3[0]
                        self.__error_data[1] = self.__address3[1]
                        self.__event_callback(event)
                time.sleep(0.1)
            except Exception:
                time.sleep(1)
                pass

    def check_event(self):
        if self.__error_data[0] != 0:
            raise VehicleError(VehicleErrorType.VehicleError_ExecuteError, "In case of emergency stop or power outage, safe reset is required.")
        if self.__error_data[1] != 0:
            raise VehicleError(VehicleErrorType.VehicleError_ExecuteError, "The drive has malfunctioned.")
        if self.read_emergency_stop() == 1:
            raise VehicleError(VehicleErrorType.VehicleError_ExecuteError, "emergency stop.")


    def reset_error_data(self):
        self.__error_data = [0, 0]

    def shutdown(self):
        """
            关闭监听器

            :return:
        """
        self.__is_active = False
        self.join()

    def set_event_callback(self, callback):
        self.__event_callback = callback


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

    SERVO_CURRENT_POSITION = 47232 #41427  英矽用 41419, 其他地方用 41427

    LIGHT_CURTAIN_CLEAN = 300
    REMOTE_POWER_ON = 9301
    REMOTE_POWER_OFF = 9302

    SERVO_RESET = 24579  # 24581 中冶（黑PLC用）

    def __init__(self):
        self.__master = None
        self.__listener = None
        self.__is_initialized = False
        # Add by sjhuang 20240617
        # Callback handle
        self.callback = None
        # Add by sjhuang 20240709
        # Homing flag
        self.__is_homed = False
        # Add by sjhuang 20240709 end

    @property
    def is_initialized(self):
        """
            是否初始化状态，True代表已初始化，False代表未初始化

            :return: 初始化状态
        """
        return self.__is_initialized

    @property
    def is_homed(self):
        """
            是否校准回零状态，True代表已校准回零，False代表未校准回零

            :return: 校准回零状态
        """
        return self.__is_homed

    # 2023.01.19 nyz update
    @staticmethod
    def is_support_direction_motion():
        """
            下装是否支持 持续的方向运动

            :return: 是否支持方向运动，PLC类型下装常见为导轨模组。无需实现持续的方向控制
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
        """
            PLC下装初始化

            :param address: 初始化连接参数.
            :param model: 无实际作用

            :return:
        """
        ip = address["ip"]
        port = address["port"]
        try:
            if not self.__is_initialized:
                self.__master = mt.TcpMaster(ip, port)
                self.__master.set_timeout(5.0)
                time.sleep(1)
                self.__listener = Listener(self.__master)
                time.sleep(0.5)
                self.__is_initialized = True
                # Add by sjhuang 20240709
                self.__is_homed = False
                # Add by sjhuang 20240709 end
        except Exception as err:
            self.__is_initialized = False
            raise VehicleError(VehicleErrorType.VehicleError_ConnectFailed,
                               "Connect PLC failed with error: " % str(err))

    def finalize(self):
        """
            PLC下装反初始化

            :return:
        """
        try:
            if self.__is_initialized:
                if self.__listener.is_active:
                    self.__listener.shutdown()
                self.__master.close()
                self.__is_initialized = False
        except Exception as err:
            self.__is_initialized = False
            raise VehicleError(VehicleErrorType.VehicleError_ConnectFailed,
                               "Disconnect PLC failed with error: " % str(err))

    ####################################################################################################################
    # 伺服指令
    def __servo_interact(self, action, block=True):
        """
            伺服交互指令

            :param action: 伺服动作.
            :param block: 是否阻塞等待.

            :return:
        """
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
                    raise VehicleError(VehicleErrorType.VehicleError_ExecuteError,
                                       "Execute servo interact %s failed" % action)
                time.sleep(0.1)
        except VehicleError as err:
            raise err
        except Exception as err:
            raise VehicleError(VehicleErrorType.VehicleError_ExecuteError,
                               "Execute servo interact failed with error: " % str(err))

    @_connected
    def servo_pause(self):
        """
            伺服运动暂停

            :return:
        """
        self.__servo_interact(PLCServoFunction.PAUSE)

    @_connected
    def servo_continue(self):
        """
            伺服运动继续

            :return:
        """
        self.__servo_interact(PLCServoFunction.CONTINUE)

    @_connected
    def vehicle_reset(self):
        """
            PLC下装事件重置

            :return:
        """
        cnt = 0
        while True:

            self.__master.execute(1, md.WRITE_SINGLE_COIL, self.SERVO_RESET, output_value=1)
            time.sleep(3)
            self.__master.execute(1, md.WRITE_SINGLE_COIL, self.SERVO_RESET, output_value=0)
            time.sleep(1)
            self.__listener.reset_error_data()
            if self.read_driver_ready():
                break
            cnt += 1
            if cnt > 3:
                break

    # 2023.01.19 nyz update
    @_connected
    def vehicle_stop(self):
        """
            PLC下装运动停止

            :return:
        """
        try:
            self.__master.execute(1, md.WRITE_SINGLE_COIL, self.SERVO_STOP, output_value=1)
            time.sleep(3)
            self.__master.execute(1, md.WRITE_SINGLE_COIL, self.SERVO_STOP, output_value=0)
        except Exception as err:
            raise VehicleError(VehicleErrorType.VehicleError_ExecuteError,
                               "Execute stop failed with error: " % str(err))

    # 2023.01.19 nyz update end

    @_connected
    def servo_enable(self):
        """
            PLC下装伺服使能

            :return:
        """
        self.__servo_interact(PLCServoFunction.ENABLE)

    @_connected
    def servo_disable(self):
        """
            PLC下装伺服失能

            :return:
        """
        self.__servo_interact(PLCServoFunction.DISABLE)

    @_connected
    def servo_forward(self, velocity):
        """
            PLC下装前向运动

            :return:
        """
        try:
            self.__master.execute(1, md.WRITE_MULTIPLE_REGISTERS, self.SERVO_MANUAL_VEL,
                                  output_value=write_dint(velocity))
        except Exception as err:
            raise VehicleError(VehicleErrorType.VehicleError_ExecuteError,
                               "Execute servo forward failed with error: " % str(err))

        self.__servo_interact(PLCServoFunction.FORWARD, block=False)

    @_connected
    def servo_reversal(self, velocity):
        """
            PLC下装反向运动

            :return:
        """
        try:
            self.__master.execute(1, md.WRITE_MULTIPLE_REGISTERS, self.SERVO_MANUAL_VEL,
                                  output_value=write_dint(velocity))
        except Exception as err:
            raise VehicleError(VehicleErrorType.VehicleError_ExecuteError,
                               "Execute servo reversal failed with error: " % str(err))

        self.__servo_interact(PLCServoFunction.REVERSAL, block=False)

    @_connected
    def servo_driver_reset(self):
        """
            PLC下装驱动器重置

            :return:
        """
        self.__servo_interact(PLCServoFunction.DRIVER_RESET)

    @_connected
    def vehicle_home(self):
        """
            PLC下装校准归零

            :return:
        """
        self.__servo_interact(PLCServoFunction.ZERO)
        # Add by sjhuang 20240709
        self.__is_homed = True
        # Add by sjhuang 20240709 end

    def get_cur_lock(self):
        """
            PLC下装获取当前控制权限信息

            :return: 当前控制权限信息，PLC类型下装常见为导轨模组。控制权信息为None
        """
        return None

    def get_battery(self):
        """
            PLC下装获取当前电池信息

            :return: 当前电池信息，PLC类型下装常见为导轨模组。电池信息为None
        """
        return None
    # 2023.01.19 nyz update end

    @_connected
    def vehicle_goto_position(self, position, velocity, acceleration):
        """
            PLC下装运动到目标位置

            :param position: 目标位置
            :param velocity: 运动速度
            :param acceleration: 运动加速度

            :return:
        """
        if position != self.get_vehicle_location():
            try:
                self.__master.execute(1, md.WRITE_MULTIPLE_REGISTERS, self.NEW_SERVO_POSITION,
                                      output_value=write_dint(int(position)))
                self.__master.execute(1, md.WRITE_MULTIPLE_REGISTERS, self.NEW_SERVO_VELOCITY,
                                      output_value=write_dint(int(velocity)))
                # self.__master.execute(1, md.WRITE_MULTIPLE_REGISTERS, self.NEW_SERVO_ACCELERATION,
                #                       output_value=self.write_dint(int(acceleration)))
            except Exception as err:
                raise VehicleError(VehicleErrorType.VehicleError_ExecuteError,
                                   "Execute servo set position failed with error: " % str(err))

            self.__servo_interact(PLCServoFunction.POSITION)
        # return VehicleMoveReturnType.VehicleMove_SUCC_NOT_CLEAR
        return True

    @_connected
    def remote_power_on(self):
        """
            远程开机

            :return:
        """
        try:
            self.__master.execute(1, md.WRITE_SINGLE_COIL, self.REMOTE_POWER_OFF, output_value=0)
            time.sleep(1)
            self.__master.execute(1, md.WRITE_SINGLE_COIL, self.REMOTE_POWER_ON, output_value=1)
        except Exception as err:
            raise VehicleError(VehicleErrorType.VehicleError_ExecuteError,
                               "Execute remote power on failed with error: " % str(err))

    @_connected
    def remote_power_off(self):
        """
            远程关机

            :return:
        """
        try:
            self.__master.execute(1, md.WRITE_SINGLE_COIL, self.REMOTE_POWER_ON, output_value=0)
            time.sleep(1)
            self.__master.execute(1, md.WRITE_SINGLE_COIL, self.REMOTE_POWER_OFF, output_value=1)
        except Exception as err:
            raise VehicleError(VehicleErrorType.VehicleError_ExecuteError,
                               "Execute remote power off failed with error: " % str(err))

    @_connected
    def server_status(self):
        """
            获取服务状态

            :return: 服务状态
        """
        try:
            value = self.__master.execute(1, md.READ_HOLDING_REGISTERS, self.SERVER_STATUS, 1)
            return value[0]
        except Exception as err:
            raise VehicleError(VehicleErrorType.VehicleError_ExecuteError,
                               "Execute get server status failed with error: " % str(err))

    @_connected
    def light_curtain_status(self):
        """
            获取光幕状态

            :return: 光幕状态
        """
        try:
            value = self.__master.execute(1, md.READ_HOLDING_REGISTERS, self.LIGHT_CURTAIN_STATUS, 1)
            return value[0]
        except Exception as err:
            raise VehicleError(VehicleErrorType.VehicleError_ExecuteError,
                               "Execute get light curtain status failed with error: " % str(err))

    @_connected
    def servo_status(self):
        """
            获取伺服状态

            :return: 伺服状态
        """
        try:
            value = self.__master.execute(1, md.READ_HOLDING_REGISTERS, self.SERVO_STATUS, 1)
            return value[0]
        except Exception as err:
            raise VehicleError(VehicleErrorType.VehicleError_ExecuteError,
                               "Execute get servo status failed with error: " % str(err))

    @_connected
    def step_status(self):
        """
            获取步进状态

            :return: 步进状态
        """
        try:
            value = self.__master.execute(1, md.READ_HOLDING_REGISTERS, self.STEP_STATUS, 1)
            return value[0]
        except Exception as err:
            raise VehicleError(VehicleErrorType.VehicleError_ExecuteError,
                               "Execute get step status failed with error: " % str(err))

    @_connected
    def get_vehicle_location(self):
        """
            PLC下装获取当前位置信息

            :return: 当前位置信息
        """
        try:
            return read_dint(self.__master.execute(1, md.READ_HOLDING_REGISTERS, self.SERVO_CURRENT_POSITION, 2))
        except Exception as err:
            raise VehicleError(VehicleErrorType.VehicleError_ExecuteError,
                               "Execute read servo position failed with error: " % str(err))

    @_connected
    def read_pause(self):
        """
            获取暂停状态

            :return: 暂停状态
        """
        return self.__listener.get_status(Listener.PAUSE)

    @_connected
    def read_reset(self):
        """
            获取重置状态

            :return: 重置状态
        """
        return self.__listener.get_status(Listener.RESET)

    @_connected
    def read_emergency_stop(self):
        """
            PLC下装获取当前急停信息

            :return: 当前急停信息
        """
        ret = self.__listener.get_status(Listener.EMERGENCY_STOP)
        if ret == 1:
            ret = 0
        else:
            ret = 1
        return ret

    @_connected
    def read_servo_upper_limit(self):
        """
            获取伺服上限光电信息

            :return: 伺服上限光电信息
        """
        return self.__listener.get_status(Listener.SERVO_UPPER_LIMIT)

    @_connected
    def read_servo_zero(self):
        """
            获取伺服零位光电信息

            :return: 伺服零位光电信息
        """
        return self.__listener.get_status(Listener.SERVO_ZERO)

    @_connected
    def read_servo_lower_limit(self):
        """
            获取伺服下限光电信息

            :return: 伺服下限光电信息
        """
        return self.__listener.get_status(Listener.SERVO_LOWER_LIMIT)

    @_connected
    def read_warning(self):
        """
            获取警告代码

            :return: 警告代码
        """
        return self.__listener.get_status(Listener.WARNING)

    @_connected
    def read_driver_ready(self):
        """
            获取伺服准备好信号

            :return: 伺服准备好信号
        """
        return self.__listener.get_status(Listener.DRIVER_READY)

    @_connected
    def read_servo_pulse(self):
        """
            获取伺服脉冲信号

            :return: 伺服脉冲信号
        """
        return self.__listener.get_status(Listener.SERVO_PULSE)

    @_connected
    def read_servo_direction(self):
        """
            获取伺服运动方向

            :return: 伺服运动方向
        """
        return self.__listener.get_status(Listener.SERVO_DIRECTION)

    @_connected
    def read_driver_enable(self):
        """
            获取驱动器使能状态

            :return: 驱动器使能状态
        """
        return self.__listener.get_status(Listener.DRIVER_ENABLE)

    @_connected
    def read_driver_error_reset(self):
        """
            获取驱动器错误重置状态

            :return: 驱动器错误重置状态
        """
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
        """
            获取安全急停状态

            :return: 安全急停状态
        """
        return self.__listener.get_status(Listener.SAFETY_STOP)

    @_connected
    def read_safety_reset(self):
        """
            获取安全急停重置状态

            :return: 安全急停重置状态
        """
        return self.__listener.get_status(Listener.SAFETY_RESET)

    # ///////////////////////////////////////////////////////////
    # Callback function declarations
    # ///////////////////////////////////////////////////////////
    def check_event(self):
        """
            检查PLC是否发生异常事件

            :return:
        """
        pass

    # Add by sjhuang 20240617
    def enable_vehicle_event(self):
        """
            使能事件回调

            :return:
        """
        try:
            self.__listener.set_event_callback(self.vehicle_event_callback)
        except Exception as err:
            raise VehicleError(VehicleErrorType.VehicleError_ExecuteError, err.message)

    def vehicle_event_callback(self, event):
        """
            回调事件，调用注册的回调函数

            :return:
        """
        callback_event = {
            'type': event["type"],
            'content': event["content"]
        }

        # 外部回调
        if callable(self.callback):
            self.callback(callback_event)

    def vehicle_register_callback(self, callback):
        """
            注册事件回调

            :return:
        """
        self.callback = callback
    # Add by sjhuang 20240617 end
