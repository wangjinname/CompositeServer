import copy
import numbers
import random
import re
import math

from .robot.aubo.controller import *
from .vehicle.plc.controller import *
from .vehicle.SEER.netprotocol import *

from .listener import StatusListener

from ..peripherals.Ximaging.barcode_scanner import ScanCode
from ..peripherals.Ximaging.peripheral import Peripheral
from ..peripherals.DHRobotics.dh485_api import *

from ..utils.defines import *
from ..utils.configureloader import ConfigureLoader
from ..utils.mysql import *

from ..peripherals.Realsense.realsense_localization import RealsenseLocalization
from ..peripherals.Daheng.daheng_localization import DahengLocalization

from Utils.tools import OrientationFilter
from Utils.error import *
from Utils.defines import *
from Utils.unit import *
from Utils.logger import LoggerManager, Sink

logger = LoggerManager().getLogger('driver')


# *********************************************************************************************************************#
#
# 驱动
#
# *********************************************************************************************************************#
def _initialized(func):
    """
        初始化检查修饰器
    """

    def _wrapped_func(*args, **kwargs):
        if len(args) < 1 or not isinstance(args[0], RobotDriver):
            error_message = 'Functions that use the handle parameter wrapper need "self" as the first statement'
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_FROZEN, error_message)

        _self = args[0]
        if _self.is_initialized != INITIALIZED:
            error_message = "Driver is not initialized"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_INIT, error_message)
        ans = func(*args, **kwargs)
        return ans

    return _wrapped_func


class RobotDriver(object):
    """
        驱动逻辑实现
    """
    ####################################################################################################################
    # 区域定义
    SAFE_AREA = "SAFE"  # 全局安全位
    SAFE_POSE = "Base"  # 全局安全位基础动作名

    # 抓手
    DEFAULT_EOAT = "DEFAULT"  # 默认抓手名称

    # 默认板位方向
    DEFAULT_ROTATION_V = RotationType.Forward0  # 默认竖板方向
    DEFAULT_ROTATION_H = RotationType.Forward90  # 默认横板方向

    ####################################################################################################################
    # region 属性
    @property
    def mode(self):
        return self.__base_mode

    @property
    def status_listener(self):
        return self.__status_listener

    # 设备
    @property
    def vehicle(self):
        if self.__vehicle_model == "SEER":
            return self.__seer
        else:
            return self.__plc

    @property
    def robot(self):
        return self.__robot

    @property
    def vehicle_enable(self):
        return self.__vehicle_enable

    @property
    def vehicle_model(self):
        return self.__vehicle_model

    @property
    def robot_model(self):
        return self.__robot_model

    # 状态位
    @property
    def is_vehicle_estop(self):
        return self.__is_vehicle_estop

    @is_vehicle_estop.setter
    def is_vehicle_estop(self, value):
        self.__is_vehicle_estop = value

    @property
    def is_robot_estop(self):
        return self.__is_robot_estop

    @is_robot_estop.setter
    def is_robot_estop(self, value):
        self.__is_robot_estop = value

    @property
    def is_estop(self):
        return self.__is_estop

    @is_estop.setter
    def is_estop(self, value):
        self.__is_estop = value

    @property
    def is_robot_startup(self):
        return self.__is_robot_startup

    @is_robot_startup.setter
    def is_robot_startup(self, value):
        self.__is_robot_startup = value

    @property
    def is_robot_connected(self):
        return self.__is_robot_connected

    @is_robot_connected.setter
    def is_robot_connected(self, value):
        self.__is_robot_connected = value

    @property
    def is_vehicle_startup(self):
        return self.__is_vehicle_startup

    @is_vehicle_startup.setter
    def is_vehicle_startup(self, value):
        self.__is_vehicle_startup = value

    @property
    def is_vehicle_connected(self):
        return self.__is_vehicle_connected

    @is_vehicle_connected.setter
    def is_vehicle_connected(self, value):
        self.__is_vehicle_connected = value

    @property
    def is_initialized(self):
        return self.__is_initialized

    @is_initialized.setter
    def is_initialized(self, value):
        self.__is_initialized = value
    # endregion

    ####################################################################################################################
    def __init__(self):
        logger.info("Loading components")

        # 配置
        logger.info("Loading configure loader handle")
        self.__config_loader = ConfigureLoader("config.ini")

        # 数据库
        logger.info("Loading mysql handle")
        self.__sql = Mysql()

        # 机械臂
        logger.info("Loading AUBO robotics handle")
        self.__robot = Auboi5Robot()
        # 连接机器人
        if Auboi5Robot.initialize() != RobotErrorType.RobotError_SUCC:
            error_message = "Robot RSHD init failed"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_INIT, error_message)
        self.__handle = self.__robot.create_context()

        # 下装移动工具
        logger.info("Loading SEER robotics handle")
        self.__seer = SEER()
        logger.info("Loading PLC module handle")
        self.__plc = PLC()

        # 抓手
        logger.info("Loading DH robotics handle")
        self.__grip = DHRobotics485Controller()

        # 视觉定位
        logger.info("Loading Apriltags Localization handle")
        self.__realsense_localize = RealsenseLocalization()
        self.__daheng_localize = DahengLocalization()

        # 外围设备
        logger.info("Loading peripherals handle")
        self.__peripherals = dict()

        # region 配置文件加载
        logger.info("Loading configure")
        logger.info("Loading base configure")
        # 基础配置
        self.__base_mode = int(self.__config_loader.get_config("Base", "mode"))
        self.__base_name = self.__config_loader.get_config("Base", "name")
        self.__base_model = self.__config_loader.get_config("Base", "model")
        self.__base_serial = self.__config_loader.get_config("Base", "serial")
        self.__base_host = self.__config_loader.get_config("Base", "host")
        self.__base_port = int(self.__config_loader.get_config("Base", "port"))
        self.__base_user = self.__config_loader.get_config("Base", "user")
        self.__base_password = self.__config_loader.get_config("Base", "password")
        self.__base_db = self.__config_loader.get_config("Base", "db")
        self.__base_charset = self.__config_loader.get_config("Base", "charset")

        logger.info("Loading robot configure")
        # 上装机器人配置
        self.__robot_model = self.__config_loader.get_config("ROBOT", "model")
        self.__robot_ip = self.__config_loader.get_config("ROBOT", "ip")
        self.__robot_port = int(self.__config_loader.get_config("ROBOT", "port"))
        self.__robot_axis_number = int(self.__config_loader.get_config("ROBOT", "axis_number"))
        self.__robot_lower = eval(self.__config_loader.get_config("ROBOT", "lower"))
        self.__robot_upper = eval(self.__config_loader.get_config("ROBOT", "upper"))
        self.__robot_collision = int(self.__config_loader.get_config("ROBOT", "collision"))
        self.__robot_payload = float(self.__config_loader.get_config("ROBOT", "payload"))
        self.__robot_COM = eval(self.__config_loader.get_config("ROBOT", "com"))
        self.__jvel = float(self.__config_loader.get_config("ROBOT", "jvel"))
        self.__jacc = float(self.__config_loader.get_config("ROBOT", "jacc"))
        self.__lvel = float(self.__config_loader.get_config("ROBOT", "lvel"))
        self.__lacc = float(self.__config_loader.get_config("ROBOT", "lacc"))

        logger.info("Loading Camera configure")
        # 摄像头配置
        self.__camera_enable = int(self.__config_loader.get_config("CAMERA", "enable"))
        self.__camera_model = self.__config_loader.get_config("CAMERA", "model")
        if self.__camera_model == "Daheng":
            self.__ranging_address = eval(self.__config_loader.get_config("CAMERA", "ranging_address"))

        logger.info("Loading EOAT configure")
        # 末端工具配置
        self.__grip_enable = int(self.__config_loader.get_config("GRIPPER", "enable"))
        self.__grip_model = self.__config_loader.get_config("GRIPPER", "model")
        self.__grip_timeout = float(self.__config_loader.get_config("GRIPPER", "timeout"))
        if self.__grip_model == "DH485":
            self.__grip_port = self.__config_loader.get_config("GRIPPER", "port")
            self.__grip_baudrate = self.__config_loader.get_config("GRIPPER", "baudrate")
            self.__grip_force = int(self.__config_loader.get_config("GRIPPER", "force"))
            self.__grip_position = eval(self.__config_loader.get_config("GRIPPER", "position"))
            self.__grip_upper = eval(self.__config_loader.get_config("GRIPPER", "upper"))
            self.__grip_lower = eval(self.__config_loader.get_config("GRIPPER", "lower"))

        logger.info("Loading vehicle configure")
        # 下装移动工具
        self.__vehicle_enable = int(self.__config_loader.get_config("VEHICLE", "enable"))
        self.__vehicle_model = self.__config_loader.get_config("VEHICLE", "model")
        self.__vehicle_needed_to_locate = int(self.__config_loader.get_config("VEHICLE", "needed_to_locate"))
        self.__vehicle_address = eval(self.__config_loader.get_config("VEHICLE", "address"))
        self.__vehicle_vel = float(self.__config_loader.get_config("VEHICLE", "vel"))
        self.__vehicle_acc = float(self.__config_loader.get_config("VEHICLE", "acc"))

        logger.info("Loading peripherals configure")
        # 外围设备
        self.__peripheral_interface = eval(self.__config_loader.get_config("PERIPHERALS", "interfaces"))
        self.__peripheral_group = eval(self.__config_loader.get_config("PERIPHERALS", "group"))

        # 相关状态
        logger.info("Initializing records and status flag")
        self.__is_robot_connected = False
        self.__is_robot_startup = False
        self.__is_vehicle_connected = False
        self.__is_vehicle_startup = False
        self.__is_initialized = NO_INITIALIZED

        self.__is_vehicle_estop = False
        self.__is_robot_estop = False
        self.__is_estop = False

        # 数据记录
        self.__area_rotation_records = dict()

        logger.info("Starting Monitor")
        # 设备监控
        self.__status_listener = StatusListener(self)
        self.__status_listener.start_monitor()

        # 连接数据库
        logger.info("Loading mysql database")
        self.__sql.initialize(host=self.__base_host,
                              port=self.__base_port,
                              user=self.__base_user,
                              password=self.__base_password,
                              db=self.__base_db,
                              charset=self.__base_charset)
        self.__sink = Sink()
        self.__sink.register_callback(self.logs_record)
        logger.info("Succeed to load")

    def initialize(self, homed, forced):
        """
            初始化

            :param homed: 是否回安全位
            :param forced: 是否强制初始化
            :return:
        """
        if not isinstance(homed, int):
            error_message = "'homed' must be type of integer"
            logger.error(error_message)
            raise ParamError(XIMAGING_ERROR_PARAMS, error_message)
        if not isinstance(forced, int):
            error_message = "'forced' must be type of integer"
            logger.error(error_message)
            raise ParamError(XIMAGING_ERROR_PARAMS, error_message)

        if self.__is_initialized == NO_INITIALIZED or forced:
            self.__is_initialized = INITIALIZING
            try:
                logger.info("Start to loading..")
                # 数据初始化
                self.__area_rotation_records.clear()

                # 仿真模式
                if self.__base_mode == Mode.OFFLINE.value:
                    logger.info("Initializing in OFFLINE mode")
                    self.__is_vehicle_connected = True
                    self.__is_robot_connected = True
                else:
                    logger.info("Initializing in ONLINE mode")
                    # 连接循环

                    if self.__vehicle_enable:
                        if not self.__is_vehicle_connected:
                            # 连接仙工AGV
                            if self.__vehicle_model == "SEER":
                                logger.info("Initializing SEER")
                                try:
                                    self.__seer.initialize(self.__vehicle_address["ip"])
                                    logger.info("Connect SEER with address: %s" % str(self.__vehicle_address))
                                    self.__is_vehicle_connected = True
                                except CommError as err:
                                    logger.warning("Connect SEER %s failed with error: %s"
                                                   % (self.__vehicle_address["ip"], err.message))
                                    raise err
                            # 连接PLC导轨
                            else:
                                logger.info("Initializing PLC Module")
                                try:
                                    self.__plc.initialize(self.__vehicle_address["ip"], self.__vehicle_address["port"])
                                    logger.info("Connect PLC Module with address: %s" % str(self.__vehicle_address))
                                    self.__is_vehicle_connected = True
                                except PLCError as err:
                                    logger.warning("Connect PLC %s:%s failed with error: %s"
                                                   % (self.__vehicle_address["ip"], str(self.__vehicle_address["port"]),
                                                      str(err)))
                                    raise err
                    else:
                        self.__is_vehicle_connected = True

                    if not self.__is_robot_connected:
                        if self.__vehicle_enable and self.__is_vehicle_connected:
                            # 仙工AGV小车前期准备
                            if self.__vehicle_model == "SEER":
                                # 等待急停打开
                                if self.__seer.GetEmergency():
                                    error_message = "Wait for SEER emergency stop reset"
                                    logger.warning(error_message)
                                    raise ExecuteError(XIMAGING_ERROR_INIT, error_message)
                            # PLC前期准备
                            else:
                                # 等待远程开机
                                while True:
                                    try:
                                        power_on_status = self.__plc.read_remote_power_on()
                                        if power_on_status is None:
                                            time.sleep(3)
                                            continue

                                        if not power_on_status:
                                            self.__plc.remote_power_on()
                                            logger.info("Wait for power on")
                                            time.sleep(55)
                                            continue
                                        else:
                                            break
                                    except Exception as err:
                                        error_message = "Wait for power on failed with error: %s" % repr(err)
                                        logger.error(error_message)
                                        raise ExecuteError(XIMAGING_ERROR_INIT, error_message)

                                # 等待急停打开
                                status = self.__plc.read_emergency_stop()
                                if status is not None and status:
                                    error_message = "Wait for PLC Module emergency stop reset"
                                    logger.error(error_message)
                                    raise ExecuteError(XIMAGING_ERROR_INIT, error_message)

                            # 加载下装移动设备
                            self.load_vehicle()

                        try:
                            if not self.__robot.connected:
                                logger.info("Connecting Robot")
                                result = self.__robot.connect(self.__robot_ip, self.__robot_port)
                                if result != RobotErrorType.RobotError_SUCC:
                                    error_message = "Connect Robot%s:%s failed" \
                                                    % (self.__robot_ip, str(self.__robot_port))
                                    logger.warning(error_message)
                                    raise ExecuteError(XIMAGING_ERROR_INIT, error_message)
                                else:
                                    # 设置状态回调
                                    self.__robot.enable_robot_event()

                            # 加载机器人
                            self.load_robot()
                            # 初始化成功
                            self.__is_robot_connected = True
                        except RobotError as err:
                            # 清理机械臂加载错误
                            self.__robot.reset_event()
                            error_message = "Connect Robot%s:%s failed with error: %s" \
                                            % (self.__robot_ip, str(self.__robot_port), str(err))
                            logger.error(error_message)
                            raise ExecuteError(XIMAGING_ERROR_INIT, error_message)
                    # 加载外围设备
                    self.load_peripherals()
                    # 加载抓手
                    self.load_grip()
                    # 加载标签定位
                    self.load_localize()

                # 初始化机械臂
                self.__robot_to_safe()
                self.__vehicle_home()

                if homed:
                    # 到初始位
                    logger.info("Go to SAFE area")
                    safe_area_data = self.__sql.fetch_one("SELECT * FROM t_areas WHERE AreaName='%s'" % self.SAFE_AREA)
                    if safe_area_data is not None:
                        self.__exec_process(self.SAFE_AREA, ProcessType.Safe)
                        logger.info("Go to SAFE area successfully")
                    else:
                        logger.info("Unable to find SAFE Area")
            except BaseError as err:
                self.__is_initialized = NO_INITIALIZED
                raise err
            except Exception as err:
                self.__is_initialized = NO_INITIALIZED
                error_message = "Unknown error: %s" % repr(err)
                logger.error(error_message)
                raise ExecuteError(XIMAGING_ERROR_INIT, error_message)
            else:
                self.__is_initialized = INITIALIZED
                logger.info("Succeed to initialization")

    def finalize(self):
        """
            结束

            :return:
        """
        if self.__is_initialized == INITIALIZED:
            # 仿真模式
            if self.__base_mode == Mode.OFFLINE.value:
                self.__is_vehicle_connected = False
                self.__is_robot_connected = False
                self.__is_initialized = NO_INITIALIZED
                return

            # 断开抓手连接
            self.unload_grip()
            # 断开定位识别
            self.unload_localize()
            # 断开外围设备连接
            self.unload_peripherals()
            # 断开机械臂连接
            self.unload_robot()
            # 断开下装移动工具连接
            self.unload_vehicle()

            self.__is_initialized = NO_INITIALIZED
        # 断开数据库连接
        self.__sql.close()

    # region 加载设备与卸载设备
    def load_robot(self):
        """
            加载上装机械臂

            :return:
        """
        logger.info("robot_startup: %s" % self.__is_robot_startup)
        if not self.__is_robot_startup:
            logger.info("Loading Robot")
            # 上电
            tool_dynamics = RobotDefaultParameters.tool_dynamics
            tool_dynamics["payload"] = self.__robot_payload
            tool_dynamics["position"] = self.__robot_COM
            self.__robot.robot_startup(self.__robot_collision, tool_dynamics)
            # 设置工具端电源为24V
            self.__robot.set_tool_power_type(RobotToolPowerType.OUT_24V)
            # 设置工具端IO_0和IO_1为输出
            self.__robot.set_tool_io_type(RobotToolIoAddr.TOOL_DIGITAL_IO_0, RobotToolDigitalIoDir.IO_OUT)
            self.__robot.set_tool_io_type(RobotToolIoAddr.TOOL_DIGITAL_IO_1, RobotToolDigitalIoDir.IO_OUT)
            # 初始化全局配置文件
            self.__robot.init_profile()
            self.__is_robot_startup = True
            logger.info("Robot Startup")

    def unload_robot(self):
        """
            卸载机械臂

            :return:
        """
        try:
            if self.__is_robot_connected:
                self.__robot.disconnect()
                self.__is_robot_connected = False
        except Exception as err:
            logger.info("Disconnect Robot failed with error: %s" % str(err))

    def load_vehicle(self):
        """
            加载下装移动工具

            :return:
        """
        # 清除定位信息
        if not self.__is_vehicle_startup:
            logger.info("Loading Vehicle")
            # 清除当前定位信息
            self.__clear_cur_location_offset()
            self.__is_vehicle_startup = True
            logger.info("Vehicle Startup")

    def unload_vehicle(self):
        """
            卸载下装移动工具

            :return:
        """
        try:
            if self.__is_vehicle_connected:
                if self.__vehicle_enable:
                    if self.__vehicle_model == "SEER":
                        self.__seer.finalize()
                    else:
                        self.__plc.finalize()
                self.__is_vehicle_connected = False
        except Exception as err:
            logger.info("Disconnect vehicle failed with error: %s" % str(err))

    def load_grip(self):
        """
            加载抓手

            :return:
        """
        try:
            logger.info("Loading EOAT")
            if self.__grip_enable:
                if self.__grip_model == "DH485":
                    self.__grip.initialize(self.__grip_port, self.__grip_baudrate, self.__grip_timeout)
                    self.__grip.init_gripper(forced=True)
                    self.__grip.set_force(self.__grip_force)
                    self.__gripper_action(GripperActionType.Open, value=None)
            logger.info("EOAT startup successfully")
        except Exception as err:
            error_message = "EOAT startup error: %s" % repr(err)
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_INIT, error_message)

    def unload_grip(self):
        """
            卸载抓手

            :return:
        """
        if self.__grip_enable:
            if self.__grip_model == "DH485":
                self.__grip.finalize()

    def load_peripherals(self):
        """
            加载外围设备

            :return:
        """
        try:
            logger.info("Loading Peripherals")
            for name in self.__peripheral_interface.keys():
                interface_class = self.__peripheral_interface[name]["class"]  # 实例类名称
                enable = int(self.__peripheral_interface[name]["enable"])    # 使能情况
                model = self.__peripheral_interface[name]["model"]      # 通讯模式
                address = self.__peripheral_interface[name]["address"]  # 通讯地址信息
                if interface_class == PeripheralClassType.Peripheral.name:
                    interface = Peripheral(self)
                    interface.initialize(model, address, enable)
                    self.__peripherals[name] = interface
                if interface_class == PeripheralClassType.ScanCode.name:
                    interface = ScanCode()
                    interface.initialize(model, address, enable)
                    self.__peripherals[name] = interface
            for peripheral in self.__peripheral_group.keys():
                interface = self.__peripherals[self.__peripheral_group[peripheral]["interface"]]
                peripheral_type = PeripheralType.check(self.__peripheral_group[peripheral]["type"])  # 检查类型
                # 转板位
                if peripheral_type == PeripheralType.Rotary:
                    self.__peripheral_rotation(peripheral, PeripheralRotaryActionType.Home, None)
                    self.__peripheral_rotation(peripheral,
                                               PeripheralRotaryActionType.Rotation, PeripheralRotaryValueType.Forward0)
                # 扫码枪
                if peripheral_type == PeripheralType.Scanner:
                    pass
                # 带定位装置板位
                if peripheral_type == PeripheralType.PlateSite:
                    interface.home(self.__peripheral_group[peripheral]["id"])
                # 导轨板位
                if peripheral_type == PeripheralType.Slider:
                    interface.home(self.__peripheral_group[peripheral]["id"])
                    have_lock = self.__peripheral_group[peripheral]["have_lock"]
                    if have_lock:
                        if "lock_interface" in self.__peripheral_group[peripheral].keys():
                            lock_interface = self.__peripherals[self.__peripheral_group[peripheral]["lock_interface"]]
                            lock_interface.home(self.__peripheral_group[peripheral]["lock_id"])
                        else:
                            interface.home(self.__peripheral_group[peripheral]["lock_id"])
            logger.info("Peripherals startup successfully")
        except Exception as err:
            error_message = "Peripherals startup error: %s" % repr(err)
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_INIT, error_message)

    def unload_peripherals(self):
        """
            卸载外围设备

            :return:
        """
        for name in self.__peripherals.keys():
            self.__peripherals[name].finalize()

    def load_localize(self):
        """
            加载标签识别

            :return:
        """
        try:
            logger.info("Loading Apriltags Localization")
            if self.__camera_model == "Realsense":
                if not self.__realsense_localize.is_connected:
                    self.__realsense_localize.initialize(self.__camera_enable, self.__sql)
            if self.__camera_model == "Daheng":
                if not self.__daheng_localize.is_connected:
                    self.__daheng_localize.initialize(self.__camera_enable, self.__ranging_address, self.__sql)
            logger.info("Apriltags Localization startup successfully")
        except Exception as err:
            error_message = "Apriltags Localization startup error: %s" % repr(err)
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_INIT, error_message)

    def unload_localize(self):
        """
            卸载标签识别

            :return:
        """
        if self.__camera_model == "Realsense":
            if self.__realsense_localize.is_connected:
                self.__realsense_localize.finalize()
        if self.__camera_model == "Daheng":
            if self.__daheng_localize.is_connected:
                self.__daheng_localize.finalize()
    # endregion

    def __robot_to_safe(self):
        """
            机械臂回安全位

            :return:
        """
        logger.info("Robot returning to safe area")
        while True:
            self.__loop_check(inited=False)

            if self.__get_area() != self.SAFE_AREA:
                if self.__get_switch():
                    break
                else:
                    self.__exec_process(self.__get_area(), ProcessType.Safe,
                                        vel=None, acc=None, consumable=None, vehicle=False)
            else:
                break
        logger.info("Robot return to safe area successfully")

    def __vehicle_home(self):
        """
            下装移动工具回安全位

            :return:
        """
        logger.info("Vehicle homing")
        if self.__base_mode != Mode.OFFLINE.value and self.__vehicle_enable:
            if self.__vehicle_model == "SEER":
                logger.info("Vehicle Reloc")
                # 判断控制权
                need_to_reloc = False
                cur_lock = self.__seer.GetCurLock()
                if not cur_lock["locked"]:
                    need_to_reloc = True
                    logger.info("Vehicle unlocked")
                else:
                    logger.info("Vehicle current lock, nick_name: %s, ip: %s, port: %s, type: %s"
                                % (cur_lock["nick_name"], cur_lock["ip"],
                                   str(cur_lock["port"]), str(cur_lock["type"])))
                    if cur_lock["type"] == CURRENT_LOCK_RDS_CORE:
                        pass
                    else:
                        need_to_reloc = True

                if need_to_reloc:
                    logger.info("Vehicle need to relocate")
                    waypoint_data = self.__sql.fetch_one("SELECT * FROM t_waypoints "
                                                         "WHERE Area='%s' AND Pose='%s'"
                                                         % (self.SAFE_AREA, self.SAFE_POSE))
                    if waypoint_data is None:
                        error_message = "Can not find waypoint Base in SAFE"
                        logger.error(error_message)
                        raise ExecuteError(XIMAGING_ERROR_INIT, error_message)
                    # 上电位进行重定位
                    if self.__seer.GetReloc() != RELOC_STATUS_SUCCESS:
                        logger.info("Vehicle is relocating")
                        location = str(waypoint_data["Location"])
                        stations = self.__seer.GetStations()
                        station = None
                        for s in stations:
                            if s["id"] == location:
                                station = s
                        if station is None:
                            error_message = "Can not find relocating station"
                            logger.error(error_message)
                            raise ExecuteError(XIMAGING_ERROR_INIT, error_message)
                        else:
                            self.__seer.Reloc(x=station["x"], y=station["y"], angle=station["r"])
                            # 清除当前定位信息
                            self.__clear_cur_location_offset()
                    logger.info("Vehicle is relocated")
            else:
                # if self.__plc.read_emergency_stop() != PLCServerStatus.EMERGENCY_STOP:
                #     if not self.__plc.read_driver_ready():
                #         self.__plc.servo_reset()
                #     while not self.__plc.read_driver_enable():
                #         self.__plc.servo_enable()
                #         time.sleep(1)

                self.__plc.servo_zero()
        else:
            time.sleep(1)
        logger.info("Vehicle homing successfully")

    ####################################################################################################################
    # region 条件检查
    def __grip_status_check(self):
        """
            抓手状态检查

            :return:
        """
        if self.__get_grip() == GripStatus.InHand:
            error_message = "Unable to execute this operation when gripper grabs an object"
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)

    def __link_check(self):
        """
            捷径检查

            :return:
        """
        # 获取当前工作区域
        area = self.__get_area()
        # 判断是否在捷径流程中
        if area == SpecialArea.LINK.name:
            error_message = "Unable to execute this operation in link process"
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)

    def __area_check(self, area, exclude=None):
        """
            区域可操作性检查
            
            :param area: 区域名称
            :param exclude: 不检查的区域名称
            :return:
        """
        # 参数类型检查
        if not isinstance(area, str):
            error_message = "'%s' must be type of string" % area
            logger.error(error_message)
            raise ParamError(XIMAGING_ERROR_PARAMS, error_message)
        # 去除头尾无效字符
        area = area.strip()
        # 检查特殊位置名称
        if exclude is not None and isinstance(exclude, list) and area in exclude:
            return area
        if area in SpecialArea.names():
            error_message = "Can not operate in special area: %s" % area
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
        # 检查区域合法性
        area_data = self.__sql.fetch_all("SELECT * FROM t_areas")
        areas = dict()
        for data in area_data:
            if data["EOAT"] == self.__get_eoat():
                areas[data["AreaName"]] = data
        for data in area_data:
            if area == data["Alias"]:
                area = data["AreaName"]
        if area not in areas.keys():
            error_message = "Unrecognized area: %s" % area
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
        return area

    def __real_area_check(self, area):
        """
            区域RealName检查

            :param area: 区域名称
            :return:
        """
        # 参数类型检查
        if not isinstance(area, str):
            error_message = "'%s' must be type of string" % area
            logger.error(error_message)
            raise ParamError(XIMAGING_ERROR_PARAMS, error_message)
        # 去除头尾无效字符
        area = area.strip()
        # 检查切分RealName
        area_data = self.__sql.fetch_all("SELECT * FROM t_areas")
        area_name = area
        real_areas = list()
        areas = dict()
        for data in area_data:
            areas[data["AreaName"]] = data
            real_areas.append(data["RealName"])
            if data["RealName"] == area:
                area_name = data["Name"]
        # 获取所有RealName
        real_areas = list(set(real_areas))
        if area not in real_areas:
            error_message = "Unrecognized real area"
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
        # 切
        area_div = re.search(r'_R\d+C\d+D\d+\Z', area_name)
        if not area_div:
            error_message = "Area %s is not support" % area
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
        # 分割
        area_row = int(re.search(r'R\d+', area_div.group()).group().replace("R", ""))
        area_col = int(re.search(r'C\d+', area_div.group()).group().replace("C", ""))
        area_deep = int(re.search(r'D\d+', area_div.group()).group().replace("D", ""))
        return areas, area_row, area_col, area_deep

    def __loop_check(self, inited=True):
        """
            循环检查，包含初始化状态、设备连接状态、急停状态

            :param inited: 是否初始化过
            :return:
        """
        if inited:
            if self.__is_initialized != INITIALIZED:
                error_message = "Driver is not initialized"
                logger.error(error_message)
                raise AssertError(XIMAGING_ERROR_INIT, error_message)
        if not self.__is_robot_connected:
            error_message = "Robot is not connected"
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_INIT, error_message)
        if not self.__is_vehicle_connected:
            error_message = "Vehicle is not connected"
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_INIT, error_message)
        if self.__is_estop:
            error_message = "Emergency stop, wait for startup"
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_ESTOP, error_message)

    def __is_link(self):
        """
            检查该位置是否有捷径路线

            :return:
        """
        area = self.__get_area()
        pose = self.__get_pose()
        process_type = self.__get_process_type()
        process_id = self.__get_process_id()
        # 正向查询
        link_from_data = self.__sql.fetch_one("SELECT * FROM t_links "
                                              "WHERE AreaFrom='%s' AND PoseFrom='%s';" % (area, pose))
        if link_from_data is not None:
            process_data = self.__sql.fetch_all("SELECT * FROM t_process "
                                                "WHERE Area='%s' AND Pose='%s' AND ProcessType='%s';"
                                                % (area, pose, process_type.name))
            if process_data is None:
                return False
            # 获取所有流程
            processes = dict()
            for index in range(len(process_data)):
                process = Process(process_data[index])
                processes[process.next_process_id] = process
            max_process_id = max(list(processes.keys()))
            if process_id == max_process_id:
                return True
        # 反向查询
        link_to_data = self.__sql.fetch_one("SELECT * FROM t_links "
                                            "WHERE AreaTo='%s' AND PoseTo='%s';" % (area, pose))
        if link_to_data is not None:
            process_data = self.__sql.fetch_all("SELECT * FROM t_process "
                                                "WHERE Area='%s' AND Pose='%s' AND ProcessType='%s';"
                                                % (area, pose, process_type.name))
            if process_data is None:
                return False
            # 获取所有流程
            processes = dict()
            for index in range(len(process_data)):
                process = Process(process_data[index])
                processes[process.next_process_id] = process
            max_process_id = max(list(processes.keys()))
            if process_id == max_process_id:
                return True
        # 正反都无法查询到，则表示当前无捷径
        return False

    def __get_key_poses(self, key_areas, areas, poses):
        """
            获取关键动作

            :param key_areas: 关键工作区域
            :param areas: 相关区域
            :param poses: 示教的目标动作
            :return:
        """
        for key_area in key_areas:
            if key_area not in areas.keys():
                error_message = "Area is not support. missing key area %s" % key_area
                logger.error(error_message)
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
            for pose in poses:
                if pose not in eval(areas[key_area]["Poses"]):
                    error_message = "Area %s is not support. missing key pose %s" % pose
                    logger.error(error_message)
                    raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

        key_poses = dict()
        for pose in poses:
            key_waypoints = dict()
            for key_area in key_areas:
                waypoint_data = self.__sql.fetch_all(
                    "SELECT * FROM t_waypoints WHERE Area='%s' AND Pose='%s'" % (key_area, pose))
                if waypoint_data is None:
                    error_message = "Can not find waypoint %s in %s" % (pose, key_area)
                    logger.error(error_message)
                    raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                waypoint = waypoint_data[0]
                key_waypoints[key_area] = waypoint
            key_poses[pose] = key_waypoints
        return key_poses

    @staticmethod
    def __calc_quaternions(source, target, percent):
        """
            计算四元数平均分割

            :param source: 四元数最小值
            :param target: 四元数最大值
            :param percent: 平均分割比
            :return:
        """
        calc = [0.0, 0.0, 0.0, 0.0]
        cosa = 0.0
        for i in range(len(source)):
            cosa += source[i] * target[i]
        if cosa < 0.0:
            for i in range(len(source)):
                target[i] = -target[i]
            cosa = -cosa
        if cosa > 0.9995:
            k0 = 1 - percent
            k1 = percent
        else:
            sina = math.sqrt(1.0 - cosa * cosa)
            a = math.atan2(sina, cosa)
            k0 = math.sin((1.0 - percent) * a) / sina
            k1 = math.sin(percent * a) / sina
        for i in range(len(source)):
            calc[i] = source[i] * k0 + target[i] * k1
        return calc

    @staticmethod
    def __motion_input_check(vel, acc):
        """
            运动参数输入检查

            :param vel: 速度输入
            :param acc: 加速度输入
            :return:
        """
        if vel is not None:
            if isinstance(vel, numbers.Number):
                vel = {"global": vel}
            if not isinstance(vel, dict):
                error_message = "'vel' must be type of dict or number"
                logger.error(error_message)
                raise ParamError(XIMAGING_ERROR_PARAMS, error_message)
        if acc is not None:
            if isinstance(acc, numbers.Number):
                acc = {"global": acc}
            if not isinstance(acc, dict):
                error_message = "'acc' must be type of dict or number"
                logger.error(error_message)
                raise ParamError(XIMAGING_ERROR_PARAMS, error_message)
        return vel, acc

    @staticmethod
    def __consumable_check(consumable):
        """
            耗材类型参数输入检查

            :param consumable: 耗材类型输入
            :return:
        """
        if isinstance(consumable, str):
            consumable = consumable.strip()
            if not consumable:
                consumable = None
        return consumable
    # endregion

    ####################################################################################################################
    # region 获取数据
    def __get_areas(self, area_type, eoat=None):
        """
            获取符合条件的区域信息

            :param area_type: 区域类型
            :param eoat: 末端工具名称
            :return:
        """
        if isinstance(area_type, list):
            area_sql = "|".join(AreaType.check(t).name for t in area_type)
            area_sql = "WHERE Type REGEXP '(^|,)(%s)(,|$)'" % area_sql
        else:
            area_sql = "WHERE Type='%s'" % AreaType.check(area_type).name

        if eoat is not None:
            if isinstance(eoat, list):
                sql_eoat = "|".join(str(t) for t in eoat)
                sql_eoat = "AND EOAT REGEXP '(^|,)(%s)(,|$)'" % sql_eoat
            else:
                sql_eoat = "AND EOAT='%s'" % AreaType.check(area_type).name
            area_sql += sql_eoat
        areas = dict()
        area_data = self.__sql.fetch_all("SELECT * FROM t_areas %s" % area_sql)
        if area_data is None:
            return areas
        for area in areas:
            areas[area["AreaName"]] = area
        return areas

    def __get_area_type(self, area):
        """
            获取区域的类型

            :param area: 区域名称
            :return:
        """
        area_data = self.__sql.fetch_one("SELECT * FROM t_areas WHERE AreaName='%s';" % area)
        if area_data is None:
            error_message = "Unable to find area %s when getting area type" % area
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
        return AreaType.check(area_data["Type"])

    def __get_area_rotation(self, area):
        """
            获取区域板材方向

            :param area: 区域名称
            :return:
        """
        area_data = self.__sql.fetch_one("SELECT * FROM t_areas WHERE AreaName='%s';" % area)
        if area_data is None:
            error_message = "Unable to find area %s when getting area rotation" % area
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
        return RotationType.check(area_data["Rotation"])

    def __get_location_area(self):
        """
            获取当前位置定位区域

            :return:
        """
        if self.__vehicle_model == "SEER":
            location = self.__seer.GetLocation()
            location_data = self.__sql.fetch_one("SELECT * FROM t_location WHERE Location='%s'" % location)
            if location_data is None:
                error_message = "Unable to find location %s" % location
                logger.error(error_message)
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
            areas = self.__get_areas(AreaType.Location, eoat=self.__get_eoat())
            for area in areas:
                if location_data["Area"] == area["AreaName"]:
                    return location_data["Area"]
            error_message = "Unable to find area %s matching location %s" % (location_data["Area"], location)
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

    def __get_location_value(self):
        """
            获取当前定位区域定位值

            :return:
        """
        if self.__vehicle_model == "SEER":
            location = self.__seer.GetLocation()
            location_data = self.__sql.fetch_one("SELECT * FROM t_location WHERE Location='%s'" % location)
            if location_data is None:
                error_message = "Unable to find location %s" % location
                logger.error(error_message)
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
            return location_data["Value"]

    def __get_link(self, area):
        """
            获取捷径

            :param area: 捷径关联的工作区域
            :return:
        """
        # 正向查询
        link_from_data = self.__sql.fetch_one("SELECT * FROM t_links "
                                              "WHERE AreaFrom='%s' AND PoseFrom='%s' AND AreaTo='%s'"
                                              % (self.__get_area(), self.__get_pose(), area))
        if link_from_data is not None:
            return link_from_data, LinkDirectionType.FORWARD
        # 反向查询
        link_to_data = self.__sql.fetch_one("SELECT * FROM t_links "
                                            "WHERE AreaTo='%s' AND PoseTo='%s' AND AreaFrom='%s'"
                                            % (self.__get_area(), self.__get_pose(), area))
        if link_to_data is not None:
            return link_to_data, LinkDirectionType.REVERSE
        # 正反都无法查询到，则表示当前无捷径
        return None, None

    def __get_peripheral_rotary(self):
        """
            获取外围设备中的转板装置
        """
        for peripheral in self.__peripheral_group.keys():
            peripheral_type = PeripheralType.check(self.__peripheral_group[peripheral]["type"])
            if peripheral_type == PeripheralType.Rotary:
                return peripheral
        error_message = "Unable to find peripheral rotary"
        logger.error(error_message)
        raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
    # endregion

    ####################################################################################################################
    # region 接口
    def get_robot_emergency(self):
        """
            获取机械臂急停状态
        """
        return self.__robot.is_estop

    def get_vehicle_emergency(self):
        """
            获取下装移动工具急停状态
        """
        if self.__vehicle_enable:
            if self.__vehicle_model == "SEER":
                return self.__seer.GetEmergency()
            else:
                return self.__plc.read_emergency_stop()
        else:
            return False

    @_initialized
    def safe(self, vel=None, acc=None, consumable=None):
        """
            回当前位置安全位

            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :return:
        """
        # 检查验证
        self.__link_check()  # 捷径区域检查，不在捷径区域才可执行
        self.__grip_status_check()  # 抓手状态检查，抓着物体时无法执行
        vel, acc = self.__motion_input_check(vel, acc)
        consumable = self.__consumable_check(consumable)
        self.__to_safe(self.__get_area(), vel=vel, acc=acc, consumable=consumable)

    @_initialized
    def face(self, target, vel=None, acc=None, consumable=None):
        """
            到目标位置安全位

            :param target: 目标位置
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :return:
        """
        # 检查验证
        self.__link_check()  # 捷径区域检查，不在捷径区域才可执行
        target = self.__area_check(target)  # 动作区域检查
        vel, acc = self.__motion_input_check(vel, acc)
        consumable = self.__consumable_check(consumable)
        # 检查当前是否在安全位置
        if not self.__get_switch():
            self.safe(vel=vel, acc=acc, consumable=consumable)
        # 朝向目标工作区域（屏蔽抓手动作，避免误掉板）
        if self.__get_area() != target:
            self.__exec_process(target, ProcessType.Safe, vel=vel, acc=acc, consumable=consumable, action=False)

    @_initialized
    def home(self):
        """
            机器人复位，根据SAFE流程使机器人回安全位

            :return:
        """
        # 状态检查
        self.__link_check()  # 捷径区域检查，不在捷径区域才可执行
        self.__grip_status_check()  # 抓手状态检查，不在抓取物体状态才可执行
        while True:
            # 循环检查
            self.__loop_check()
            # 当前区域不在全局安全位
            if self.__get_area() != self.SAFE_AREA:
                if not self.__get_switch():
                    self.safe()

                if self.__get_eoat() != self.DEFAULT_EOAT:
                    self.switch_eoat(self.DEFAULT_EOAT)

                self.__exec_process(self.SAFE_AREA, ProcessType.Safe)
            if self.__get_area() == self.SAFE_AREA:
                if not self.__get_switch():
                    self.__exec_process(self.SAFE_AREA, ProcessType.Safe)
                else:
                    break

    @_initialized
    def transfer(self, source, target, vel=None, acc=None, consumable=None, wait=0):
        """
            机器人转运

            :param source: 起始抓取板位
            :param target: 目标放置板位
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :param wait: 是否在捷径点等待
            :return:
        """
        # region 检查参数
        # source、target参数检查
        source = self.__area_check(source, [SpecialArea.ROTATION.name])  # 动作区域检查
        target = self.__area_check(target, [SpecialArea.ROTATION.name])  # 动作区域检查
        if source == target:  # 特殊情况检查
            error_message = "Can not transfer object to same area"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_PARAMS, error_message)
        vel, acc = self.__motion_input_check(vel, acc)  # 速度、加速度参数格式化
        consumable = self.__consumable_check(consumable)  # 耗材类型检查
        # wait参数检查
        if not isinstance(wait, int):
            error_message = "'wait' must be type of int"
            logger.error(error_message)
            raise ParamError(XIMAGING_ERROR_PARAMS, error_message)
        # endregion

        self.__link_check()  # 检查捷径状态，在捷径流程中无法安全回位，衔接后续流程
        self.__grip_status_check()  # 抓手状态检查，不在抓取物体状态才可执行

        origin = self.__get_area_rotation(source)
        rotation = self.__get_area_rotation(target)
        # 判断当前板位方向，动作执行前判断需不需要转板，若需要先转到起始动作方向
        # TODO 灵活板位方向实现
        if self.__get_rotation() != origin and origin != rotation and origin != RotationType.Adapting:
            self.__peripheral_rotation(self.__get_peripheral_rotary(), PeripheralRotaryActionType.Rotation, origin)
        # 从旋转板位抓取，将旋转板位转向与目标工作区域一致
        if self.__get_area_type(source) == AreaType.Rotary \
                and self.__get_rotation() != rotation and rotation != RotationType.Adapting:
            self.__peripheral_rotation(self.__get_peripheral_rotary(), PeripheralRotaryActionType.Rotation, rotation)

        to_source = False  # 是否到达source标志位
        link = None
        link_direction_type = LinkDirectionType.FORWARD
        next_process_type = ProcessType.Safe
        while True:
            # 循环检查
            self.__loop_check()
            # 当前不在捷径中
            if self.__get_process_type() != ProcessType.Link:
                # 不在初始工作区域，需要从当前工作区域到初始工作区域，通过to_source判断是否已经到达初始位，用于鉴别转板动作。
                if self.__get_area() != source and not to_source:
                    # 当前动作到初始工作区域是否有捷径
                    link, link_direction_type = self.__get_link(source)  # 获取当前关联的捷径路线
                    # 有捷径
                    if link is not None:
                        self.__exec_link_process(link, link_direction_type, vel=vel, acc=acc, consumable=consumable)
                        next_process_type = ProcessType.Safe
                    # 无捷径
                    else:
                        # 当前是否在安全位
                        if not self.__get_switch():
                            # 从当前工作区域回安全位
                            self.__exec_process(self.__get_area(), ProcessType.Safe,
                                                vel=vel, acc=acc, consumable=consumable)
                        else:
                            # 当前在安全位，去向source区域
                            self.__exec_process(source, ProcessType.Pick, vel=vel, acc=acc, consumable=consumable)
                # 到达初始工作区域
                if self.__get_area() == source:
                    # 执行初始工作区域抓动作流程
                    self.__exec_process(source, ProcessType.Pick, vel=vel, acc=acc, consumable=consumable)
                    # 判断后续的工作区域是否有捷径
                    if self.__is_link():
                        if origin != rotation and rotation != RotationType.Adapting:
                            # 当前动作到旋转板位工作区域是否有捷径
                            link, link_direction_type = self.__get_link(SpecialArea.ROTATION.name)  # 获取当前关联的捷径路线
                            # 有捷径
                            if link is not None:
                                # 执行结束，到达初始工作区域
                                to_source = True
                                # 执行捷径流程
                                self.__exec_link_process(link, link_direction_type,
                                                         vel=vel, acc=acc, consumable=consumable)
                                next_process_type = ProcessType.Work
                        else:
                            # 当前动作到初始工作区域是否有捷径
                            link, link_direction_type = self.__get_link(target)  # 获取当前关联的捷径路线
                            # 有捷径
                            if link is not None:
                                # 执行结束，到达初始工作区域
                                to_source = True
                                # 执行捷径流程
                                self.__exec_link_process(link, link_direction_type,
                                                         vel=vel, acc=acc, consumable=consumable)
                                next_process_type = ProcessType.Place
                    # 完成初始工作区域动作
                    if self.__get_switch():
                        to_source = True
                        # 目标工作区域，需要转板
                        if origin != rotation and rotation != RotationType.Adapting:
                            # 转板
                            self.__exec_process(SpecialArea.ROTATION.name, ProcessType.Work,
                                                vel=vel, acc=acc, consumable=consumable)
                        else:
                            self.__exec_process(target, ProcessType.Place, vel=vel, acc=acc, consumable=consumable)
                # 到达目标工作区域，执行目标工作区域相关流程
                if self.__get_area() == target and to_source:
                    self.__exec_process(target, ProcessType.Place, vel=vel, acc=acc, consumable=consumable)
                    # 非安全位等待
                    if wait:
                        if self.__is_link():
                            break
                    # 完成目标工作区域动作
                    if self.__get_switch():
                        break
                # 转板位转板动作
                if self.__get_area() == SpecialArea.ROTATION.name \
                        and source != SpecialArea.ROTATION.name and target != SpecialArea.ROTATION.name:
                    self.__exec_process(SpecialArea.ROTATION.name, ProcessType.Work,
                                        vel=vel, acc=acc, consumable=consumable,
                                        rotation=rotation)
                    # 当前动作到初始工作区域是否有捷径
                    link, link_direction_type = self.__get_link(target)  # 获取当前关联的捷径路线
                    # 有捷径
                    if link is not None:
                        self.__exec_link_process(link, link_direction_type, vel=vel, acc=acc, consumable=consumable)
                        next_process_type = ProcessType.Place
                    # 无捷径
                    else:
                        # 完成转板动作
                        if self.__get_switch():
                            # 前往目标工作区域
                            self.__exec_process(target, ProcessType.Place, vel=vel, acc=acc, consumable=consumable)
            # 捷径流程
            if self.__get_process_type() == ProcessType.Link:
                # 判断捷径是否规范
                if link is not None:
                    # 走捷径流程
                    self.__exec_link_process(link, link_direction_type, vel=vel, acc=acc, consumable=consumable)
                    # 当走到捷径流程的目标工作区域
                    if link_direction_type == LinkDirectionType.FORWARD:
                        area_to = link["AreaTo"]
                        pose_to = link["PoseTo"]
                    else:
                        area_to = link["AreaFrom"]
                        pose_to = link["PoseFrom"]
                    if self.__get_area() == area_to and self.__get_pose() == pose_to:
                        # 回到目标工作区域流程中
                        self.__exec_link_process(link, link_direction_type,
                                                 target_process=next_process_type, end=True,
                                                 vel=vel, acc=acc, consumable=consumable)
                else:
                    error_message = "Illegal link"
                    logger.error(error_message)
                    raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

    @_initialized
    def execute(self, target, process_type, vel=None, acc=None, consumable=None, wait=0):
        """
            执行目标工作区域的流程动作

            :param target: 目标工作区域
            :param process_type: 动作流程名
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :param wait: 是否在捷径点等待
            :return:
        """
        # 检查验证
        target = self.__area_check(target, [SpecialArea.BARCODE_SCANNER.name])  # 动作区域检查
        vel, acc = self.__motion_input_check(vel, acc)  # 速度、加速度参数格式化
        consumable = self.__consumable_check(consumable)  # 耗材类型检查
        target_process_type = ProcessType.check(process_type)  # 流程类型检查
        # wait参数检查
        if not isinstance(wait, int):
            error_message = "'wait' must be type of int"
            logger.error(error_message)
            raise ParamError(XIMAGING_ERROR_PARAMS, error_message)

        rotation = self.__get_area_rotation(target)  # 获取目标区域板位方向
        if target_process_type == ProcessType.Pick:
            self.__grip_status_check()  # 抓手状态检查，不在抓取物体状态才可执行
            # 抓取目标板位为旋转板位，则旋转板位方向为当前板位方向
            if target == SpecialArea.ROTATION.name:
                rotation = self.__get_rotation()
            # 旋转到目标板位方向
            if rotation != self.__get_rotation():
                self.__peripheral_rotation(self.__get_peripheral_rotary(),
                                           PeripheralRotaryActionType.Rotation, rotation)
        elif target_process_type == ProcessType.Work:
            # 关于BARCODE_SCANNER的特殊处理, 该流程需要扫码，且扫码枪固连于机械臂末端
            if target == SpecialArea.BARCODE_SCANNER.name:
                for peripheral in self.__peripheral_group.keys():
                    peripheral_type = self.__peripheral_group[peripheral]["type"]
                    if PeripheralType.Scanner.name == peripheral_type:
                        standalone = self.__peripheral_group[peripheral]["standalone"]
                        if standalone:
                            interface = self.__peripherals[self.__peripheral_group[peripheral]["interface"]]
                            scan_timeout = self.__peripheral_group[peripheral]["scan_timeout"]
                            barcode = interface.scan(block=True, timeout=scan_timeout)
                            return {"barcode": barcode}

        exec_result = None
        rotating = False
        link = None
        link_direction_type = LinkDirectionType.FORWARD
        next_process_type = target_process_type
        while True:
            # 循环检查
            self.__loop_check()
            # 当前不在捷径中
            if self.__get_process_type() != ProcessType.Link:
                # 抓流程
                if target_process_type == ProcessType.Pick:
                    # 当前区域与目标区域不匹配。
                    if self.__get_area() != target:
                        # 当前动作到目标区域是否有捷径
                        link, link_direction_type = self.__get_link(target)  # 获取当前关联的捷径路线
                        # 有捷径
                        if link is not None:
                            self.__exec_link_process(link, link_direction_type,
                                                     vel=vel, acc=acc, consumable=consumable)
                            next_process_type = target_process_type
                        # 无捷径
                        else:
                            # 当前是否在安全位
                            if not self.__get_switch():
                                # 从当前工作区域回安全位
                                self.__exec_process(self.__get_area(), ProcessType.Safe,
                                                    vel=vel, acc=acc, consumable=consumable)
                            else:
                                # 当前在安全位，去向target区域
                                self.__exec_process(target, target_process_type,
                                                    vel=vel, acc=acc, consumable=consumable)
                    else:
                        # 抓板目标若为转板位。不需要转板。直接抓取
                        self.__exec_process(target, target_process_type, vel=vel, acc=acc, consumable=consumable)
                        # 非安全位等待
                        if wait:
                            if self.__is_link():
                                break
                        if self.__get_switch():
                            break
                # 放流程或工作流程
                elif target_process_type == ProcessType.Place or target_process_type == ProcessType.Work:
                    # 当前位置不在目标区域
                    if self.__get_area() != target:
                        # 转板
                        if self.__get_area() == SpecialArea.ROTATION.name and rotating:
                            self.__exec_process(SpecialArea.ROTATION.name, ProcessType.Work,
                                                vel=vel, acc=acc, consumable=consumable,
                                                rotation=rotation)
                            # 当前动作到初始工作区域是否有捷径
                            link, link_direction_type = self.__get_link(target)  # 获取当前关联的捷径路线
                            # 有捷径
                            if link is not None:
                                self.__exec_link_process(link, link_direction_type,
                                                         vel=vel, acc=acc, consumable=consumable)
                                next_process_type = target_process_type
                                rotating = False
                            # 无捷径
                            else:
                                # 完成转板动作
                                if self.__get_switch():
                                    # 前往目标工作区域
                                    self.__exec_process(target, target_process_type,
                                                        vel=vel, acc=acc, consumable=consumable)
                                    rotating = False
                        # 当前区域不在旋转板位区域
                        else:
                            # 当前板位方向与目标区域板位方向不同
                            if self.__get_grip() == GripStatus.InHand and \
                                    rotation != self.__get_rotation() and rotation != RotationType.Adapting:
                                # 当前动作到转板位区域是否有捷径
                                link, link_direction_type = self.__get_link(SpecialArea.ROTATION.name)  # 获取当前关联的捷径路线
                                # 有捷径
                                if link is not None:
                                    self.__exec_link_process(link, link_direction_type, vel=vel, acc=acc,
                                                             consumable=consumable)
                                    next_process_type = ProcessType.Work
                                    rotating = True
                                # 无捷径
                                else:
                                    # 当前是否在安全位
                                    if not self.__get_switch():
                                        # 从当前工作区域回安全位
                                        self.__exec_process(self.__get_area(), ProcessType.Safe,
                                                            vel=vel, acc=acc, consumable=consumable, action=False)
                                    else:
                                        # 当前在安全位，去向转板位
                                        self.__exec_process(SpecialArea.ROTATION.name, ProcessType.Work,
                                                            vel=vel, acc=acc, consumable=consumable)
                                        rotating = True
                            else:
                                # 当前动作到转板位区域是否有捷径
                                link, link_direction_type = self.__get_link(target)  # 获取当前关联的捷径路线
                                # 有捷径
                                if link is not None:
                                    self.__exec_link_process(link, link_direction_type, vel=vel, acc=acc,
                                                             consumable=consumable)
                                    next_process_type = target_process_type
                                # 无捷径
                                else:
                                    # 当前是否在安全位
                                    if not self.__get_switch():
                                        # 从当前工作区域回安全位
                                        self.__exec_process(self.__get_area(), ProcessType.Safe,
                                                            vel=vel, acc=acc, consumable=consumable, action=False)
                                    else:
                                        # 当前在安全位，去向转板位
                                        self.__exec_process(target, target_process_type,
                                                            vel=vel, acc=acc, consumable=consumable)
                    # 当前位置在目标区域
                    else:
                        # 当前板位方向与目标区域板位方向不同
                        if self.__get_grip() == GripStatus.InHand and \
                                rotation != self.__get_rotation() and rotation != RotationType.Adapting:
                            # 当前动作到转板位区域是否有捷径
                            link, link_direction_type = self.__get_link(SpecialArea.ROTATION.name)  # 获取当前关联的捷径路线
                            # 有捷径
                            if link is not None:
                                self.__exec_link_process(link, link_direction_type, vel=vel, acc=acc,
                                                         consumable=consumable)
                                next_process_type = ProcessType.Work
                                rotating = True
                            # 无捷径
                            else:
                                # 当前是否在安全位
                                if not self.__get_switch():
                                    # 从当前工作区域回安全位
                                    self.__exec_process(self.__get_area(), ProcessType.Safe,
                                                        vel=vel, acc=acc, consumable=consumable, action=False)
                                else:
                                    # 当前在安全位，去向转板位
                                    self.__exec_process(SpecialArea.ROTATION.name, ProcessType.Work,
                                                        vel=vel, acc=acc, consumable=consumable)
                                    rotating = True
                        else:
                            # 执行流程
                            result = self.__exec_process(target, target_process_type,
                                                         vel=vel, acc=acc, consumable=consumable)
                            if result is not None:
                                exec_result = result
                            # 非安全位等待
                            if wait:
                                if self.__is_link():
                                    return exec_result
                            if self.__get_switch():
                                return exec_result
            # 捷径流程
            if self.__get_process_type() == ProcessType.Link:
                # 判断捷径是否规范
                if link is not None:
                    # 走捷径流程
                    self.__exec_link_process(link, link_direction_type, vel=vel, acc=acc, consumable=consumable)
                    # 当走到捷径流程的目标工作区域
                    if link_direction_type == LinkDirectionType.FORWARD:
                        area_to = link["AreaTo"]
                        pose_to = link["PoseTo"]
                    else:
                        area_to = link["AreaFrom"]
                        pose_to = link["PoseFrom"]
                    if self.__get_area() == area_to and self.__get_pose() == pose_to:
                        # 回到目标工作区域流程中
                        self.__exec_link_process(link, link_direction_type,
                                                 target_process=next_process_type, end=True,
                                                 vel=vel, acc=acc, consumable=consumable)
                else:
                    error_message = "Illegal link"
                    logger.error(error_message)
                    raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

    @_initialized
    def switch_eoat(self, name, vel=None, acc=None):
        """
            切换末端工具

            :param name: 工具名称
            :param vel: 速度
            :param acc: 加速度
            :return:
        """
        # 检查验证
        vel, acc = self.__motion_input_check(vel, acc)  # 速度、加速度参数格式化
        # 非安全位无法切换工具
        if not self.__get_switch():
            error_message = "Unable to switch EOAT in non switchable pose"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
        # 无法切换到同一种工具
        if self.__get_eoat() == name:
            error_message = "Unable to switch to the same EOAT"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
        # 生成EOAT名称
        if name != self.DEFAULT_EOAT:
            target = "SWITCH_" + name
            areas = self.__get_areas(AreaType.SwitchEOAT)
            if target not in areas.keys():
                error_message = "Unrecognized EOAT name"
                logger.error(error_message)
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
            process_type = ProcessType.Pick
        else:
            target = "SWITCH_" + self.__get_eoat()
            process_type = ProcessType.Place
        target_process_type = ProcessType.check(process_type)
        while True:
            # 循环检查
            self.__loop_check()
            # 工具抓取
            if target_process_type == ProcessType.Pick:
                self.__exec_process(target, target_process_type, vel=vel, acc=acc)
                if self.__get_switch():
                    self.__set_eoat(name)
                    break
            # 工具放回
            elif target_process_type == ProcessType.Place:
                self.__exec_process(target, target_process_type, vel=vel, acc=acc)
                if self.__get_switch():
                    self.__set_eoat(name)
                    break

    @_initialized
    def barcode_scan(self, target, barcode, error_target, vel=None, acc=None, consumable=None):
        """
            去指定位置扫码

            :param target: 扫码位置点
            :param barcode: 需要验证的板码
            :param error_target: 扫码不匹配后的工作区域（无实际动作）
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :return:
        """
        result = self.execute(target, ProcessType.Work, vel, acc, consumable)
        if result is None:
            error_message = "Illegal barcode scan return"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
        if result["barcode"] != barcode or result["barcode"] == "":
            result["matching"] = 0
        else:
            result["matching"] = 1
        return result

    @_initialized
    def barcode_scan_ex(self, source, target, scanner, barcode, error_target, vel=None, acc=None, consumable=None):
        """
            抓取板，去指定位置扫码，后放置到目标位置

            :param source: 抓取板的工作区域
            :param target: 放置板的工作区域
            :param scanner: 扫码位置点
            :param barcode: 需要验证的板码
            :param error_target: 扫码不匹配后的工作区域（有实际动作）
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :return:
        """
        self.execute(source, ProcessType.Pick, vel, acc, consumable)
        result = self.execute(scanner, ProcessType.Work, vel, acc, consumable)
        if result is None:
            error_message = "Illegal barcode scan return"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
        if result["barcode"] != barcode or result["barcode"] == "":
            result["matching"] = 0
            self.execute(error_target, ProcessType.Place, vel, acc, consumable)
            error_message = "Barcode mismatch"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
        else:
            result["matching"] = 1
            self.execute(target, ProcessType.Place, vel, acc, consumable)
        return result

    @_initialized
    def reset_event(self, recover, clear):
        """
            重置机器人错误

            :param recover: 是否自动回安全位
            :param clear: 是否清除当前点位姿态记录
            :return:
        """
        # 参数检查
        if not isinstance(recover, int):
            error_message = "'recover' must be type of integer"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_PARAMS, error_message)
        if not isinstance(clear, int):
            error_message = "'clear' must be type of integer"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_PARAMS, error_message)
        # 重置机器人错误事件
        self.__robot.reset_event()
        # 重新加载机器人
        self.load_robot()
        # 清除记录
        if recover:
            self.safe()
        else:
            if clear:
                self.__set_process_type(ProcessType.Safe)
                self.__set_pose("SAFE", "Base")
                self.__set_switch(1)
                self.__set_process_id(0)
                self.__set_eoat("DEFAULT")

    # region 示教
    @_initialized
    def teach(self, area, pose):
        """
            示教机器人动作

            :param area: 示教的目标工作区域
            :param pose: 示教的目标动作
            :return:
        """
        # 获取参数
        value = self.get_current_position()
        waypoint_data = self.__sql.fetch_one("SELECT * FROM t_waypoints "
                                             "WHERE Area='%s' AND Pose='%s'" % (area, pose))
        if waypoint_data is None:
            # 插入数据库
            self.__sql.commit("INSERT INTO t_waypoints SET Joints='%s', Pos='%s', "
                              "Ori='%s', Area='%s', Pose='%s';"
                              % (value['joint'], value['pos'], value['ori'], area, pose))
        else:
            # 更新数据库
            self.__sql.commit("UPDATE t_waypoints SET Joints='%s', Pos='%s', Ori='%s', Location='%s' "
                              "WHERE Area='%s' AND Pose='%s';"
                              % (value['joint'], value['pos'], value['ori'], value['location'], area, pose))

    @_initialized
    def teach_array(self, area, calc_type, poses):
        """
            示教机器人序列动作

            :param area: 示教的目标工作区域（序列表示RealName字段）
            :param calc_type: 序列计算类型
            :param poses: 示教的目标动作
            :return:
        """
        # 检查拆分RealName
        areas, area_row, area_col, area_deep = self.__real_area_check(area)
        # 检查poses类型
        if isinstance(poses, str):
            poses = eval(poses)
        if not isinstance(poses, list):
            error_message = "Unrecognized poses type"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
        # 检查计算类型
        _type = CalcType.check(calc_type)
        # 无深度板架
        if _type == CalcType.NO_DEEP_HOTEL:
            # 多列多行
            if area_row > 1 and area_col > 1:
                # 生成关键名称
                area1 = "%s_R%dC%dD%d" % (area, 1, 1, 1)
                area2 = "%s_R%dC%dD%d" % (area, 1, area_col, 1)
                area3 = "%s_R%dC%dD%d" % (area, area_row, 1, 1)
                area4 = "%s_R%dC%dD%d" % (area, area_row, area_col, 1)
                key_areas = [area1, area2, area3, area4]
                key_poses = self.__get_key_poses(key_areas, areas, poses)
                for pose in key_poses.keys():
                    way_point1 = key_poses[pose][area1]
                    way_point2 = key_poses[pose][area2]
                    way_point3 = key_poses[pose][area3]
                    way_point4 = key_poses[pose][area4]
                    # Joints
                    # Pos
                    pos1 = copy.deepcopy(eval(way_point1["Pos"]))
                    pos2 = copy.deepcopy(eval(way_point2["Pos"]))
                    pos3 = copy.deepcopy(eval(way_point3["Pos"]))
                    pos4 = copy.deepcopy(eval(way_point4["Pos"]))
                    # Ori
                    ori1 = copy.deepcopy(eval(way_point1["Ori"]))
                    ori2 = copy.deepcopy(eval(way_point2["Ori"]))
                    ori3 = copy.deepcopy(eval(way_point3["Ori"]))
                    ori4 = copy.deepcopy(eval(way_point4["Ori"]))
                    # Vehicle
                    location1 = copy.deepcopy(eval(way_point1["Location"]))
                    location2 = copy.deepcopy(eval(way_point2["Location"]))
                    location3 = copy.deepcopy(eval(way_point3["Location"]))
                    location4 = copy.deepcopy(eval(way_point4["Location"]))
                    # 计算
                    pos = None
                    ori = None
                    location = None
                    row_location_min = None
                    row_location_max = None
                    for row in range(area_row):
                        row_pos_min = [0.0, 0.0, 0.0]
                        row_pos_max = [0.0, 0.0, 0.0]
                        for index in range(3):
                            row_pos_min[index] = pos1[index] + (pos3[index] - pos1[index]) * row / (area_row - 1)
                            row_pos_max[index] = pos2[index] + (pos4[index] - pos2[index]) * row / (area_row - 1)
                        row_ori_min = self.__calc_quaternions(ori1, ori3, row / (area_row - 1))
                        row_ori_max = self.__calc_quaternions(ori2, ori4, row / (area_row - 1))
                        if self.__vehicle_enable:
                            row_location_min = location1 + (location3 - location1) * row / (area_row - 1)
                            row_location_max = location2 + (location4 - location2) * row / (area_row - 1)
                        for col in range(area_col):
                            # Pos
                            pos = [0.0, 0.0, 0.0]
                            for index in range(3):
                                pos[index] = row_pos_min[index] + \
                                             (row_pos_max[index] - row_pos_min[index]) * col / (area_col - 1)
                            ori = self.__calc_quaternions(row_ori_min, row_ori_max, col / (area_col - 1))
                            if self.__vehicle_enable:
                                location = row_location_min + \
                                           (row_location_max - row_location_min) * col / (area_col - 1)
                            else:
                                # 默认数值
                                if self.__vehicle_model == "SEER":
                                    location = ""
                                else:
                                    location = 0.0
                            preview = eval(way_point1["Joints"])
                            if row < area_row / 2 and col < area_col / 2:
                                preview = eval(way_point1["Joints"])
                            elif row < area_row / 2 and col >= area_col / 2:
                                preview = eval(way_point2["Joints"])
                            elif row >= area_row / 2 and col < area_col / 2:
                                preview = eval(way_point3["Joints"])
                            elif row >= area_row / 2 and col >= area_col / 2:
                                preview = eval(way_point4["Joints"])
                            calc_waypoint = self.__robot.inverse_kin(tuple(preview), tuple(pos), tuple(ori))
                            calc_area = "%s_R%dC%dD%d" % (area, row + 1, col + 1, 1)
                            self.__sql.commit("UPDATE t_waypoints SET Joints='%s', Pos='%s', Ori='%s', Location='%s' "
                                              "WHERE Area='%s' AND Pose='%s';"
                                              % (calc_waypoint['joint'], pos, ori, location, calc_area, pose))
            # 一列多行
            elif area_row > 1 and area_col == 1:
                # 生成关键名称
                area1 = "%s_R%dC%dD%d" % (area, 1, 1, 1)
                area2 = "%s_R%dC%dD%d" % (area, area_row, 1, 1)
                key_areas = [area1, area2]
                key_poses = self.__get_key_poses(key_areas, areas, poses)
                # 计算
                pos = None
                ori = None
                location = None
                row_location_min = None
                row_location_max = None
                for pose in key_poses.keys():
                    way_point1 = key_poses[pose][area1]
                    way_point2 = key_poses[pose][area2]
                    # Joints
                    # Pos
                    pos1 = copy.deepcopy(eval(way_point1["Pos"]))
                    pos2 = copy.deepcopy(eval(way_point2["Pos"]))
                    # Ori
                    ori1 = copy.deepcopy(eval(way_point1["Ori"]))
                    ori2 = copy.deepcopy(eval(way_point2["Ori"]))
                    # Vehicle
                    location1 = copy.deepcopy(eval(way_point1["Location"]))
                    location2 = copy.deepcopy(eval(way_point2["Location"]))
                    for row in range(area_row):
                        pos = [0.0, 0.0, 0.0]
                        for index in range(3):
                            pos[index] = pos1[index] + (pos2[index] - pos1[index]) * row / (area_row - 1)
                        ori = self.__calc_quaternions(ori1, ori2, row / (area_row - 1))
                        if self.__vehicle_enable:
                            location = location1 + (location2 - location1) * row / (area_row - 1)
                        else:
                            if self.__vehicle_model == "SEER":
                                location = ""
                            else:
                                location = 0.0
                        preview = eval(way_point1["Joints"])
                        if row < area_row / 2:
                            preview = eval(way_point1["Joints"])
                        elif row >= area_row / 2:
                            preview = eval(way_point2["Joints"])
                        calc_waypoint = self.__robot.inverse_kin(tuple(preview), tuple(pos), tuple(ori))
                        calc_area = "%s_R%dC%dD%d" % (area, row + 1, 1, 1)
                        self.__sql.commit("UPDATE t_waypoints SET Joints='%s', Pos='%s', Ori='%s', Location='%s' "
                                          "WHERE Area='%s' AND Pose='%s';"
                                          % (calc_waypoint['joint'], pos, ori, location, calc_area, pose))
            # 一行多列
            elif area_row == 1 and area_col > 1:
                pass
            else:
                error_message = "Area %s is not support" % area
                logger.error(error_message)
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
        # 有深度板架
        elif _type == CalcType.DEEP_HOTEL:
            area1 = "%s@R%dC%dD%d" % (area, 1, 1, 1)
            area2 = "%s@R%dC%dD%d" % (area, 1, area_col, 1)
            area3 = "%s@R%dC%dD%d" % (area, area_row, 1, 1)
            area4 = "%s@R%dC%dD%d" % (area, area_row, area_col, 1)
            area5 = "%s@R%dC%dD%d" % (area, 1, 1, area_deep)
            area6 = "%s@R%dC%dD%d" % (area, 1, area_col, area_deep)
            area7 = "%s@R%dC%dD%d" % (area, area_row, 1, area_deep)
            area8 = "%s@R%dC%dD%d" % (area, area_row, area_col, area_deep)
            key_areas = [area1, area2, area3, area4, area5, area6, area7, area8]
            key_poses = self.__get_key_poses(key_areas, areas, poses)
            # TODO
        # 旋转板架
        elif _type == CalcType.ROTATION_HOTEL:
            if area_row > 1 and area_col == 1:
                area1 = "%s@R%dC%dD%d" % (area, 1, 1, 1)
                area2 = "%s@R%dC%dD%d" % (area, area_row, 1, 1)
                key_areas = [area1, area2]
                key_poses = self.__get_key_poses(key_areas, areas, poses)
                # TODO
            elif area_col > 1 and area_row == 1:
                area1 = "%s@R%dC%dD%d" % (area, 1, 1, 1)
                area2 = "%s@R%dC%dD%d" % (area, 1, area_col, 1)
                key_areas = [area1, area2]
                key_poses = self.__get_key_poses(key_areas, areas, poses)
                # TODO
            else:
                error_message = "Area %s is not support. wrong row or col" % area
                logger.error(error_message)
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
        else:
            error_message = "Area %s is not support" % area
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

    @_initialized
    def get_current_position(self):
        """
            获取当前机器人位置

            :return:
        """
        value = {'joint': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 'ori': [0.0, 0.0, 0.0, 0.0], 'pos': [0.0, 0.0, 0.0],
                 'location': ""}
        try:
            if self.__base_mode != Mode.OFFLINE.value:
                robot_waypoint = self.__robot.get_current_waypoint()
                value = copy.deepcopy(robot_waypoint)
                if self.__vehicle_model == "SEER":
                    if self.__vehicle_enable:
                        vehicle_location = self.__seer.GetLocation()
                        value['location'] = copy.deepcopy(vehicle_location)
                    else:
                        value['location'] = ""
                else:
                    if self.__vehicle_enable:
                        slide_position = self.__plc.read_servo_position()
                        value['location'] = copy.deepcopy(slide_position)
                    else:
                        value['location'] = 0.0
        except RobotError as err:
            logger.error(str(err))
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, str(err))
        except PLCError as err:
            logger.error(str(err))
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, str(err))
        except BaseError as err:
            logger.error(err.message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, err.message)
        return value
    # endregion

    # region 定位相关
    @_initialized
    def calibrate_location(self, location):
        """
            校准视觉定位点

            :param location: 定位点区域名称
            :return:
        """
        if self.__camera_model == "Realsense":
            return self.__realsense_localize.calibrate(location)
        elif self.__camera_model == "Daheng":
            return self.__daheng_localize.calibrate(location)
        else:
            error_message = "Unsupported camera type"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

    @_initialized
    def get_location_offset(self, location):
        """
            获取视觉定位点定位信息

            :param location: 定位点区域名称
            :return:
        """
        if self.__camera_model == "Realsense":
            return self.__realsense_localize.get_offset(location)
        elif self.__camera_model == "Daheng":
            return self.__daheng_localize.get_offset(location)
        else:
            error_message = "Unsupported camera type"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

    @_initialized
    def set_cur_location_offset(self, location, location_offset):
        """
            设置当前定位偏差

            :param location: 设置当前定位偏差
            :param location_offset: 当前定位偏差
            :return:
        """
        self.__set_cur_location_offset(location, location_offset)

    @_initialized
    def get_cur_location_offset(self):
        """
            获取当前定位偏差

            :return:
        """
        return self.__get_cur_location_offset()

    @_initialized
    def clear_cur_location_offset(self):
        """
            清除定位偏差

            :return:
        """
        self.__clear_cur_location_offset()
    # endregion

    # region 下装移动机构控制
    @_initialized
    def vehicle_home(self):
        """
            下装移动工具回零

            :return:
        """
        try:
            self.__vehicle_home()
        except PLCError as err:
            logger.error(str(err))
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, str(err))

    @_initialized
    def vehicle_set_position(self, position, velocity, acceleration):
        """
            控制下装移动工具到指定位置

            :param position: 点位
            :param velocity: 速度
            :param acceleration: 加速度
            :return:
        """
        try:
            if self.__base_mode != Mode.OFFLINE.value and self.__vehicle_enable:
                if self.__vehicle_model == "SEER":
                    self.__seer.MoveTo(str(position))
                else:
                    self.__plc.servo_set_position(position, velocity, acceleration)
            else:
                time.sleep(1)
        except PLCError as err:
            logger.error(str(err))
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, str(err))

    @_initialized
    def vehicle_reset(self):
        """
            重置下装移动工具错误

            :return:
        """
        try:
            if self.__base_mode != Mode.OFFLINE.value and self.__vehicle_enable:
                if self.__vehicle_model == "SEER":
                    pass
                else:
                    self.__plc.servo_reset()
            else:
                time.sleep(1)
        except PLCError as err:
            logger.error(str(err))
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, str(err))

    @_initialized
    def get_vehicle_location(self):
        """
            获取当前下装工具位置信息

            :return:
        """
        if self.__vehicle_enable:
            if self.__vehicle_model == "SEER":
                vehicle_location = self.__seer.GetLocation()
                return copy.deepcopy(vehicle_location)
            else:
                slide_position = self.__plc.read_servo_position()
                return copy.deepcopy(slide_position)
        else:
            error_message = "Vehicle is not enable"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

    @_initialized
    def get_vehicle_Lock(self):
        """
            获取当前下装工具控制权信息

            :return:
        """
        if self.__vehicle_model == "SEER":
            cur_lock = self.__seer.GetCurLock()
            return copy.deepcopy(cur_lock)
        else:
            return {'create_on': '', 'locked': False, 'ret_code': 0}

    @_initialized
    def MoveTo(self, location, vel, acc):
        """
            下装移动工具运动到指定位置

            :param location: 下装移动工具位置
            :param vel: 移动速度
            :param acc: 移动加速度
            :return:
        """
        if self.__vehicle_model == "SEER":
            if self.__seer.GetLocation() != location:
                self.__seer.MoveTo(location)
                # 清除定位信息
                self.__clear_cur_location_offset()
        else:
            svel = self.__vehicle_vel * vel
            sacc = self.__vehicle_acc * acc
            return self.__plc.servo_set_position(location, svel, sacc)
    # endregion

    # region 上装机械臂控制
    @_initialized
    def get_pose(self, area, pose):
        """
            获取当前示教位置

            :param area: 工作区域
            :param pose: 对应动作
            :return:
        """
        waypoint_data = self.__sql.fetch_one(
            "SELECT * FROM t_waypoints WHERE Area='%s' AND Pose='%s'" % (area, pose))
        if waypoint_data is None:
            error_message = "Can not find waypoint %s in %s" % (pose, area)
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
        waypoint = dict()
        waypoint["joint"] = eval(waypoint_data["Joints"])
        waypoint["pos"] = eval(waypoint_data["Pos"])
        waypoint["ori"] = eval(waypoint_data["Ori"])
        return self.aubo2normal(waypoint)

    @_initialized
    def get_current_pose(self, model):
        """
            获取当前机械臂位姿

            :param model: 位姿格式 (目前支持旋转矩阵、四元数、欧拉角)
            :return:
        """
        model = PoseModelType.check(model)
        if "Aubo" in self.__robot_model:
            if self.__base_mode != Mode.OFFLINE.value:
                robot_waypoint = self.__robot.get_current_waypoint()
                waypoint = copy.deepcopy(robot_waypoint)
            else:
                waypoint = {'joint': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 'ori': [0.0, 0.0, 0.0, 0.0],
                            'pos': [0.0, 0.0, 0.0]}
            return self.aubo2normal(waypoint)
        else:
            error_message = "Unrecognized robot model"
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)

    @_initialized
    def robot_move(self, waypoint, motion, vel, acc):
        """
            机械臂运动

            :param waypoint: 路点信息
            :param motion: 运动模式
            :param vel: 速度
            :param acc: 加速度
            :return:
        """
        if isinstance(waypoint, str):
            waypoint = eval(waypoint)

        try:
            waypoint = self.normal2aubo(waypoint)
            motion_mode = MotionType.check(motion)
            motion_vel_percent = vel / 100
            motion_acc_percent = acc / 100
            if self.__base_mode != Mode.OFFLINE.value:
                if motion_mode == MotionType.Adapting:
                    if self.__get_switch():
                        motion_mode = MotionType.JMove
                    else:
                        motion_mode = MotionType.LMove

                if motion_mode == MotionType.JMove:
                    robot_joints = waypoint['joint']
                    jvel = self.__jvel * motion_vel_percent
                    jacc = self.__jacc * motion_acc_percent
                    # 设置关节最大加速度
                    self.__robot.set_joint_maxvelc((jvel, jvel, jvel, jvel, jvel, jvel))
                    # 设置关节最大加速度
                    self.__robot.set_joint_maxacc((jacc, jacc, jacc, jacc, jacc, jacc))
                    self.__robot.move_joint(tuple(robot_joints), issync=False)
                    while True:
                        time.sleep(0.2)
                        if self.__robot.get_robot_state() != RobotStatus.Running:
                            break
                elif motion_mode == MotionType.LMove:
                    waypoint = self.__robot.inverse_kin(tuple(waypoint['joint']),
                                                        tuple(waypoint['pos']), tuple(waypoint['ori']))
                    robot_joints = waypoint['joint']
                    lvel = self.__lvel * motion_vel_percent
                    lacc = self.__lacc * motion_acc_percent
                    # 获取机械臂末端最大线加速度(m/s)
                    self.__robot.set_end_max_line_velc(lvel)
                    # 设置机械臂末端最大线加速度(m/s)
                    self.__robot.set_end_max_line_acc(lacc)
                    self.__robot.move_line(tuple(robot_joints))
            else:
                time.sleep(1)
        except RobotError as err:
            logger.error(str(err))
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, str(err))

    @_initialized
    def forward(self, waypoint):
        """
            脚本控制-机械臂正解

            :param waypoint:
            :return:
        """
        if isinstance(waypoint, str):
            waypoint = eval(waypoint)
        if "joint" not in waypoint:
            error_message = "key 'joint' not in waypoint"
            logger.error(error_message)
            raise ParamError(XIMAGING_ERROR_PARAMS, error_message)
        waypoint = self.normal2aubo(waypoint)
        waypoint_forward = self.__robot.forward_kin(tuple(waypoint['joint']))
        return self.aubo2normal(waypoint_forward)

    @_initialized
    def inverse(self, waypoint):
        """
            脚本控制-机械臂逆解

            :param waypoint:
            :return:
        """
        if isinstance(waypoint, str):
            waypoint = eval(waypoint)
        if "pose" not in waypoint:
            error_message = "key 'pose' not in waypoint"
            logger.error(error_message)
            raise ParamError(XIMAGING_ERROR_PARAMS, error_message)
        waypoint = self.normal2aubo(waypoint)
        waypoint_inverse = self.__robot.inverse_kin(tuple(waypoint["joint"]),
                                                    tuple(waypoint["pos"]), tuple(waypoint["ori"]))
        return self.aubo2normal(waypoint_inverse)
    # endregion

    # region 外围设备
    @_initialized
    def grip_action(self, action_type, value, grasp=0, access=True):
        """
            抓手动作控制

            :param action_type: 抓手动作名称
            :param value: 抓手动作参数
            :param grasp: 是否抓取物体
            :param access: 是否不检查
            :return:
        """
        self.__gripper_action(action_type, value, grasp=grasp, access=access)

    @_initialized
    def peripheral_action(self, peripheral, action, value):
        """
            外围设备动作

            :param peripheral: 外围设备名称
            :param action: 动作名称
            :param value: 动作参数
            :return:
        """
        self.__peripheral_action(peripheral, action, value)
    # endregion

    # region 其他
    @_initialized
    def get_consumable(self, consumable):
        """
            获取耗材数据

            :param consumable: 耗材类型
            :return:
        """
        consumable_data = self.__sql.fetch_one("SELECT * FROM t_consumable WHERE id='%s'" % consumable)
        if consumable_data is None:
            error_message = "Can not find consumable %s" % consumable
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
        return consumable_data

    @_initialized
    def sync_areas(self):
        """
            同步点位信息

            :return:
        """
        # if self.__vehicle_model == "SEER":
        if True:
            poses_data = self.__sql.fetch_all("SELECT * FROM t_waypoints")
            areas_data = self.__sql.fetch_all("SELECT * FROM t_areas")
            areas = list()
            for data in areas_data:
                poses = list()
                for pose in poses_data:
                    if pose["Area"] == data["AreaName"]:
                        poses.append({"pose": pose["Pose"], "description": pose["Description"]})
                areas.append({"name": data["AreaName"],
                              "zone": data["RealName"],
                              "EOAT": data["EOAT"],
                              "description": data["Description"],
                              "rotation": data["Rotation"],
                              "location": "LM%s" % random.randint(1, 99),
                              "poses": poses})
            return {"equipment_id": "", "vehicle_id": "57002C000350305034303220",
                    "vehicle_name": "AMB-138", "group": "138", "areas": areas}
        else:
            poses_data = self.__sql.fetch_all("SELECT * FROM t_waypoints")
            areas_data = self.__sql.fetch_all("SELECT * FROM t_areas")
            areas = list()
            for data in areas_data:
                poses = list()
                for pose in poses_data:
                    if pose["Area"] == data["AreaName"]:
                        poses.append({"pose": pose["Pose"], "description": pose["Description"]})
                areas.append({"name": data["AreaName"],
                              "zone": data["RealName"],
                              "EOAT": data["EOAT"],
                              "description": data["Description"],
                              "rotation": data["Rotation"],
                              "poses": poses})
            return {"equipment_id": "", "areas": areas}
    # endregion
    # endregion

    ####################################################################################################################
    # region 流程相关
    def __exec_process(self, area, process_type, vel=None, acc=None, consumable=None, rotation=None,
                       vehicle=True, action=True, force_check=True):
        """
            流程动作执行

            :param area: 工作区域
            :param process_type: 流程类型
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :param rotation: 转板位板位方向
            :param vehicle: 是否控制下装移动工具
            :param action: 是否执行action
            :param force_check: 是否开启力控检测
            :return:
        """
        result = None
        process = self.__process(area, process_type)
        self.__motion(process, process_type, vel=vel, acc=acc, consumable=consumable, vehicle=vehicle)
        if action:
            try:
                result = self.__action(process.action, set_value=rotation, grasp=process.grasp)
            except ExecuteError as err:
                if "Close Gripper error" in err.message_text or "Object Falling" in err.message_text:
                    if force_check:
                        self.face(process.area)
                        raise err
                else:
                    raise err
        self.__set_process_type(process.process_type)
        self.__set_switch(process.switch)
        self.__set_process_id(process.next_process_id)
        return result

    def __exec_link_process(self, link, link_direction_type, target_process=ProcessType.Safe, end=False,
                            vel=None, acc=None, consumable=None, rotation=None, action=True, force_check=True):
        """
            执行捷径流程

            :param link: 捷径名称
            :param link_direction_type: 捷径方向
            :param target_process: 目标工作区域流程，用于恢复到正常流程中
            :param end: 捷径终点
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :return:
        """
        result = None
        process = self.__link_process(link, link_direction_type, target_process, end)
        self.__motion(process, process.process_type, vel=vel, acc=acc, consumable=consumable)
        if action:
            try:
                result = self.__action(process.action, set_value=rotation, grasp=process.grasp)
            except ExecuteError as err:
                if "Close Gripper error" in err.message_text or "Object Falling" in err.message_text:
                    if force_check:
                        self.face(process.area)
                        raise err
                else:
                    raise err
        self.__set_process_type(process.process_type)
        self.__set_switch(process.switch)
        self.__set_process_id(process.next_process_id)
        return result

    def __to_safe(self, area, vel=None, acc=None, consumable=None):
        """
            回到安全位

            :param area: 目标位置
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :return:
        """
        if not self.__get_switch():
            while True:
                # 循环检查
                self.__loop_check()
                self.__exec_process(area, ProcessType.Safe, vel=vel, acc=acc, consumable=consumable)
                if self.__get_switch():
                    break

    def __process(self, area, process_type):
        """
            生成流程

            :param area: 目标工作区域名称
            :param process_type: 流程类型
            :return:
        """
        # 检查流程类型
        process_type = ProcessType.check(process_type)
        # 获取匹配的流程数据
        process_data = self.__sql.fetch_all("SELECT * FROM t_process WHERE Area='%s' AND ProcessType='%s'"
                                            % (area, process_type.name))
        if process_data is None:
            error_message = "Can not find %s process in %s" % (process_type.name, area)
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
        # 整理
        processes = dict()
        for index in range(len(process_data)):
            process = Process(process_data[index])
            processes[process.process_id] = process
        # 安全回位流程
        if process_type == ProcessType.Safe:
            # 当前区域与目标区域不匹配
            if self.__get_area() != area:
                # 当前区域非安全位，先回安全位
                if not self.__get_switch():
                    last_process_id = max(processes.keys())
                    _p = processes[last_process_id]
                    logger.info(str(processes[last_process_id]))
                    return processes[last_process_id]
                # 找到目标区域的安全位
                else:
                    for process_id in processes.keys():
                        if processes[process_id].switch:
                            logger.info(str(processes[process_id]))
                            return processes[process_id]
            # 当前区域与目标区域匹配
            else:
                # 找到动作匹配点
                target_process = None
                for process_id in processes.keys():
                    if self.__get_pose() == processes[process_id].pose \
                            and self.__get_process_id() != processes[process_id].next_process_id:
                        logger.info(str(processes[process_id]))
                        target_process = processes[process_id]
                        break
                    elif self.__get_pose() == processes[process_id].pose \
                            and self.__get_process_id() == processes[process_id].next_process_id:
                        pid = self.__get_process_id()
                        logger.info(str(processes[pid]))
                        target_process = processes[pid]
                        break
                # 根据process_id继续执行
                if target_process is not None:
                    for process_id in processes.keys():
                        if target_process.process_id == processes[process_id].next_process_id:
                            return target_process
                    return processes[target_process.next_process_id]
                error_message = "Can not match any process"
                logger.error(error_message)
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
        # 非安全回位流程
        else:
            # 当前区域与目标区域不匹配
            if self.__get_area() != area:
                # 从目标区域的最小值开始，第一个流程点
                process_id = min(list(processes.keys()))
                logger.info(str(processes[process_id]))
                return processes[process_id]
            # 当前区域与目标区域匹配，但流程不匹配
            elif self.__get_area() == area and self.__get_process_type() != process_type:
                # 查找目标区域流程中匹配动作的第一个位置开始执行
                target_processes = dict()
                for process in processes:
                    if self.__get_pose() == processes[process].pose:
                        target_processes[processes[process].process_id] = processes[process]
                min_process_id = min(list(target_processes.keys()))
                logger.info(str(target_processes[min_process_id]))
                return target_processes[min_process_id]
            # 根据process_id执行
            else:
                pid = self.__get_process_id()
                logger.info(str(processes[pid]))
                return processes[pid]

    def __link_process(self, link, link_direction_type, target_process, end):
        """
            生成捷径流程

            :param link: 捷径名称
            :param link_direction_type: 捷径方向
            :param target_process: 目标工作区域流程，用于恢复到正常流程中
            :param end: 捷径终点
            :return:
        """
        # 检查及筛选
        link_direction_type = LinkDirectionType.check(link_direction_type)
        link_name = link["Link"]
        # 整理捷径方向
        if link_direction_type == LinkDirectionType.FORWARD:
            area_from = link["AreaFrom"]
            pose_from = link["PoseFrom"]
            area_to = link["AreaTo"]
            pose_to = link["PoseTo"]
        else:
            area_from = link["AreaTo"]
            pose_from = link["PoseTo"]
            area_to = link["AreaFrom"]
            pose_to = link["PoseFrom"]
        # 是否到达捷径终点
        if not end:
            # 获取捷径流程
            link_process_data = self.__sql.fetch_all("SELECT * FROM t_link_process WHERE Link='%s';" % link_name)
            if link_process_data is None:
                error_message = "Can not find link process: %s" % link_name
                logger.error(error_message)
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
            if link_direction_type == LinkDirectionType.FORWARD:
                link_processes = dict()
                for index in range(len(link_process_data)):
                    link_process = LinkProcess(link_process_data[index])
                    link_processes[link_process.process_id] = link_process
                # 正向获取最小process_id，获得捷径起始点process_id
                target_link_process_id = min(list(link_processes.keys()))
            else:
                link_processes = dict()
                for index in range(len(link_process_data)):
                    link_process = LinkProcess(link_process_data[index], reverse=True)
                    link_processes[link_process.process_id] = link_process
                # 反向获取最大next_process_id，获得捷径起始点process_id
                target_link_process_id = max(list(link_processes.keys()))
            # 判断是否在捷径流程中
            if self.__get_area() == area_from and self.__get_pose() == pose_from \
                    and self.__get_process_type() != ProcessType.Link:
                # 不在捷径流程中，前往捷径流程起始点
                logger.info(str(link_processes[target_link_process_id]))
                return link_processes[target_link_process_id].to_process()
            else:
                # 在捷径流程中，按照process_id执行
                pid = self.__get_process_id()
                logger.info(str(link_processes[pid]))
                return link_processes[pid].to_process()
        else:
            # 终止捷径流程，恢复到正常流程中
            area = area_to
            target_process = ProcessType.check(target_process)
            process_data = self.__sql.fetch_all("SELECT * FROM t_process WHERE Area='%s' AND ProcessType='%s'"
                                                % (area, target_process.name))
            if process_data is None:
                error_message = "Can not find %s process in %s" % (target_process.name, area)
                logger.error(error_message)
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
            # 获取所有流程，从正常流程的第一个匹配点开始进入正常流程
            processes = dict()
            for index in range(len(process_data)):
                process = Process(process_data[index])
                if pose_to == process.pose:
                    processes[process.process_id] = process
            min_process_id = min(list(processes.keys()))
            logger.info(str(processes[min_process_id]))
            return processes[min_process_id]

    def __move(self, area, pose):
        """
            运动到指定位置

            :param area: 目标工作区域
            :param pose: 目标动作
            :return:
        """
        _area = area
        _type = ProcessType.Safe
        process_data = self.__sql.fetch_all(
            "SELECT * FROM t_process WHERE Area='%s' AND ProcessType='%s'" % (_area, _type.name))
        if process_data is None:
            error_message = "Can not find %s process in %s" % (_type.name, _area)
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
        processes = dict()
        for index in range(len(process_data)):
            process = Process(process_data[index])
            processes[process.process_id] = process

        for process_id in processes.keys():
            if pose == processes[process_id].pose:
                logger.info(str(processes[process_id]))
                return processes[process_id]
        error_message = "Can not match any process"
        logger.error(error_message)
        raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

    def __motion(self, process, motion_type, vel, acc, consumable, vehicle=True):
        """
            执行流程动作

            :param process: 流程信息
            :param motion_type: 流程类型
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :param vehicle: 是否控制下装移动工具
            :return:
        """
        process_id = process.process_id
        area = process.area
        motion = process.motion
        pose = process.pose
        is_offset = process.is_offset

        waypoint_data = self.__sql.fetch_one("SELECT * FROM t_waypoints WHERE Area='%s' AND Pose='%s'" % (area, pose))
        if waypoint_data is None:
            error_message = "Can not find waypoint %s in %s" % (pose, area)
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

        offset_grip = 0.0
        offset = self.__get_offset_z()
        if area not in SpecialArea.names():
            area_data = self.__sql.fetch_one("SELECT * FROM t_areas WHERE AreaName='%s'" % area)
            if area_data is None:
                error_message = "Can not find area %s" % area
                logger.error(error_message)
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

            if consumable is not None:
                consumable_data = self.__sql.fetch_one("SELECT * FROM t_consumable WHERE id='%s'" % consumable)
                if consumable_data is None:
                    error_message = "Can not find consumable %s" % consumable
                    logger.error(error_message)
                    raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                if motion_type == ProcessType.Pick:
                    offset_bottom = consumable_data["offset_bottom"]
                    offset_grip = offset_bottom - area_data["OffsetZ"]
                    offset = offset_bottom
                else:
                    offset_bottom = self.__get_offset_z()
                    offset_grip = offset_bottom - area_data["OffsetZ"]
            else:
                if motion_type == ProcessType.Pick:
                    self.__set_offset_z(area_data["OffsetZ"])

        try:
            position = waypoint_data
            motion_mode = MotionType.check(motion.motion_type)

            motion_vel_percent = motion.vel_percent / 100
            if vel is not None:
                if "global" in vel.keys():
                    motion_vel_percent = vel["global"] / 100
                elif motion_type.name in vel.keys():
                    motion_vel_percent = vel[motion_type.name][str(process_id)] / 100

            motion_acc_percent = motion.acc_percent / 100
            if acc is not None:
                if "global" in acc.keys():
                    motion_acc_percent = acc["global"] / 100
                elif motion_type.name in acc.keys():
                    motion_acc_percent = acc[motion_type.name][str(process_id)] / 100

            # 计算
            vehicle_location = None
            if vehicle and self.__vehicle_enable:
                if self.__vehicle_model == "SEER":
                    vehicle_location = str(position["Location"])
                else:
                    vehicle_location = float(position["Location"])

            robot_joints = eval(position["Joints"])
            robot_pos = eval(position["Pos"])
            robot_ori = eval(position["Ori"])

            print("offsetGrip: " + str(offset_grip))
            if self.__base_mode != Mode.OFFLINE.value:
                if is_offset:
                    if offset_grip != 0.0:
                        robot_pos[2] = robot_pos[2] + offset_grip / 1000
                        inverse = self.__robot.inverse_kin(tuple(robot_joints), tuple(robot_pos), tuple(robot_ori))
                        if inverse is None:
                            error_message = "Can not inverse waypoint %s in %s" % (pose, area)
                            logger.error(error_message)
                            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                        else:
                            robot_joints = inverse['joint']
                            self.__set_offset_z(offset)
                else:
                    self.__set_offset_z(offset)
            else:
                time.sleep(0.5)

            if self.__base_mode != Mode.OFFLINE.value:
                # robot
                if motion_mode == MotionType.Adapting:
                    if self.__get_switch():
                        motion_mode = MotionType.JMove
                    else:
                        motion_mode = MotionType.LMove

                if "First" not in motion_mode.name:
                    # vehicle
                    if vehicle and self.__vehicle_enable:
                        if self.__vehicle_model == "SEER":
                            cur_lock = self.__seer.GetCurLock()
                            vehicle_available = True
                            if cur_lock["locked"]:
                                if cur_lock["type"] != CURRENT_LOCK_RDS_CORE:
                                    vehicle_available = False
                            if vehicle_available:
                                if self.__seer.GetLocation() != vehicle_location:
                                    self.__seer.MoveTo(vehicle_location)
                                    # 清除定位信息
                                    self.__clear_cur_location_offset()
                        else:
                            svel = self.__vehicle_vel * motion_vel_percent
                            sacc = self.__vehicle_acc * motion_acc_percent
                            self.__plc.servo_set_position(vehicle_location, svel, sacc)

                    if motion_mode == MotionType.JMove:
                        jvel = self.__jvel * motion_vel_percent
                        jacc = self.__jacc * motion_acc_percent
                        # 设置关节最大加速度
                        self.__robot.set_joint_maxvelc((jvel, jvel, jvel, jvel, jvel, jvel))
                        # 设置关节最大加速度
                        self.__robot.set_joint_maxacc((jacc, jacc, jacc, jacc, jacc, jacc))
                        self.__robot.move_joint(tuple(robot_joints), issync=False)
                        while True:
                            time.sleep(0.2)
                            if self.__robot.get_robot_state() != RobotStatus.Running:
                                break
                    elif motion_mode == MotionType.LMove:
                        lvel = self.__lvel * motion_vel_percent
                        lacc = self.__lacc * motion_acc_percent
                        # 获取机械臂末端最大线加速度(m/s)
                        self.__robot.set_end_max_line_velc(lvel)
                        # 设置机械臂末端最大线加速度(m/s)
                        self.__robot.set_end_max_line_acc(lacc)
                        self.__robot.move_line(tuple(robot_joints))
                else:
                    if motion_mode == MotionType.JMoveFirst:
                        jvel = self.__jvel * motion_vel_percent
                        jacc = self.__jacc * motion_acc_percent
                        # 设置关节最大加速度
                        self.__robot.set_joint_maxvelc((jvel, jvel, jvel, jvel, jvel, jvel))
                        # 设置关节最大加速度
                        self.__robot.set_joint_maxacc((jacc, jacc, jacc, jacc, jacc, jacc))
                        self.__robot.move_joint(tuple(robot_joints), issync=False)
                        while True:
                            time.sleep(0.2)
                            if self.__robot.get_robot_state() != RobotStatus.Running:
                                break
                    elif motion_mode == MotionType.LMoveFirst:
                        lvel = self.__lvel * motion_vel_percent
                        lacc = self.__lacc * motion_acc_percent
                        # 获取机械臂末端最大线加速度(m/s)
                        self.__robot.set_end_max_line_velc(lvel)
                        # 设置机械臂末端最大线加速度(m/s)
                        self.__robot.set_end_max_line_acc(lacc)
                        self.__robot.move_line(tuple(robot_joints))

                    # vehicle
                    if vehicle and self.__vehicle_enable:
                        if self.__vehicle_model == "SEER":
                            cur_lock = self.__seer.GetCurLock()
                            vehicle_available = True
                            if cur_lock["locked"]:
                                if cur_lock["type"] != CURRENT_LOCK_RDS_CORE:
                                    vehicle_available = False
                            if vehicle_available:
                                if self.__seer.GetLocation() != vehicle_location:
                                    self.__seer.MoveTo(vehicle_location)
                                    # 清除定位信息
                                    self.__clear_cur_location_offset()
                        else:
                            svel = self.__vehicle_vel * motion_vel_percent
                            sacc = self.__vehicle_acc * motion_acc_percent
                            self.__plc.servo_set_position(vehicle_location, svel, sacc)
            else:
                time.sleep(1)
            self.__set_pose(area, pose)
        except RobotError as err:
            logger.error(str(err))
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, str(err))
        except PLCError as err:
            logger.error(str(err))
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, str(err))

    def __action(self, action, set_value=None, grasp=0, access=False):
        """
            拆分设备动作，并执行

            :param action: 流程动作
            :param set_value: 设置的参数
            :param grasp: 是否抓取物体
            :param access: 是否外部输入
            :return:
        """
        try:
            # 支持空的Action, null或者空字符
            if action is None:
                return
            else:
                if isinstance(action, str):
                    if action.strip() == "":
                        return
            peripheral, action_type, value = action.split(COMMA)
            peripheral = peripheral.strip()
            action_type = action_type.strip()
            value = value.strip()
            if peripheral == ActionDeviceType.Gripper.name:
                return self.__gripper_action(action_type, value, grasp=grasp, access=access)
            else:
                if set_value is not None:
                    value = set_value
                return self.__peripheral_action(peripheral, action_type, value)
        except Exception as err:
            error_message = "Unrecognized process action"
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)

    def __gripper_action(self, action_type, value, grasp=0, access=False):
        """
            设备动作（抓手、外围设备控制）

            :param action_type: 动作类型
            :param value: 动作参数
            :param grasp: 是否抓取物体
            :param access: 是否等待返回，屏蔽力控检测
            :return:
        """
        action_type = GripperActionType.check(action_type)          # 检查类型
        cur_rotation = RotationType.check(self.__get_rotation())    # 获取当前转板位角度
        cur_grip_status = GripStatus.check(self.__get_grip())       # 获取当前抓手状态
        # 掉板检测（力控）
        if self.__grip_enable and grasp and not access:
            if self.__grip_model == "UserIO":
                if self.check_robot_io(RobotUserIoName.user_di_00, 1) \
                        and self.check_robot_io(RobotUserIoName.user_di_01, 1):
                    error_message = "Object Falling"
                    logger.error(error_message)
                    raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
            elif self.__grip_model == "DH485":
                if self.__grip.get_grip_status(self.__grip_timeout) == STATUS_GRIP_FALL:
                    error_message = "Object Falling"
                    logger.error(error_message)
                    raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Object Falling")
        # 打开抓手
        if action_type == GripperActionType.Open:
            # 竖板
            if cur_rotation == RotationType.Forward0 \
                    or cur_rotation == RotationType.Forward180 \
                    or cur_rotation == RotationType.VAdapting:
                if self.__grip_enable:
                    if self.__grip_model == "UserIO":
                        status = self.set_robot_io_and_check(RobotUserIoName.user_do_00, 0,
                                                             RobotUserIoName.user_do_01, 0,
                                                             RobotUserIoName.user_di_00, 1,
                                                             block=not access, timeout=self.__grip_timeout)
                        if not status:
                            error_message = "Open Gripper error: timed out"
                            logger.error(error_message)
                            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                    elif self.__grip_model == "DH485":
                        try:
                            status = self.__grip.set_position(int(self.__grip_position["VOpen"]),
                                                              block=not access, timeout=self.__grip_timeout)
                        except Exception as err:
                            error_message = "Open Gripper error: %s" % repr(err)
                            logger.error(error_message)
                            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                self.__set_grip(GripStatus.Empty)
                self.__set_offset_z(0.0)
            # 横板
            elif cur_rotation == RotationType.Forward90 \
                    or cur_rotation == RotationType.Forward270 \
                    or cur_rotation == RotationType.HAdapting:
                if self.__grip_enable:
                    if self.__grip_model == "UserIO":
                        status = self.set_robot_io_and_check(RobotUserIoName.user_do_00, 0,
                                                             RobotUserIoName.user_do_01, 0,
                                                             RobotUserIoName.user_di_00, 1,
                                                             block=not access, timeout=self.__grip_timeout)
                        if not status:
                            error_message = "Open Gripper error: timed out"
                            logger.error(error_message)
                            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                    elif self.__grip_model == "DH485":
                        try:
                            status = self.__grip.set_position(int(self.__grip_position["HOpen"]),
                                                              block=not access, timeout=self.__grip_timeout)
                        except Exception as err:
                            error_message = "Open Gripper error: %s" % repr(err)
                            logger.error(error_message)
                            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                self.__set_grip(GripStatus.Empty)
                self.__set_offset_z(0.0)
            else:
                error_message = "Can not execute gripper action in rotation type: %s" % cur_rotation.name
                logger.error(error_message)
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
        # 关闭抓手
        elif action_type == GripperActionType.Close:
            # 竖板
            if cur_rotation == RotationType.Forward0 \
                    or cur_rotation == RotationType.Forward180 \
                    or cur_rotation == RotationType.VAdapting:
                if self.__grip_enable:
                    if self.__grip_model == "UserIO":
                        status = self.set_robot_io_and_check(RobotUserIoName.user_do_00, 1,
                                                             RobotUserIoName.user_do_01, 0,
                                                             RobotUserIoName.user_di_00, 1,
                                                             block=not access, timeout=self.__grip_timeout)
                        if not status:
                            error_message = "Close Gripper error: timed out"
                            logger.error(error_message)
                            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                    elif self.__grip_model == "DH485":
                        try:
                            status = self.__grip.set_position(int(self.__grip_position["VClose"]),
                                                              block=not access, timeout=self.__grip_timeout)
                        except Exception as err:
                            # TODO 打开抓手
                            # self.__grip.set_position(int(self.__grip_position["VOpen"]))
                            # error_message = "Close Gripper error: %s" % repr(err)
                            # logger.error(error_message)
                            # raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                            pass
                self.__set_grip(GripStatus.InHand)
                # 横板
            elif cur_rotation == RotationType.Forward90 \
                    or cur_rotation == RotationType.Forward270 \
                    or cur_rotation == RotationType.HAdapting:
                if self.__grip_enable:
                    if self.__grip_model == "UserIO":
                        status = self.set_robot_io_and_check(RobotUserIoName.user_do_00, 0,
                                                             RobotUserIoName.user_do_01, 1,
                                                             RobotUserIoName.user_di_00, 1,
                                                             block=not access, timeout=self.__grip_timeout)
                        if not status:
                            error_message = "Close Gripper error: timed out"
                            logger.error(error_message)
                            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                    elif self.__grip_model == "DH485":
                        try:
                            status = self.__grip.set_position(int(self.__grip_position["HClose"]),
                                                              block=not access, timeout=self.__grip_timeout)
                        except Exception as err:
                            # TODO 打开抓手
                            # self.__grip.set_position(int(self.__grip_position["VOpen"]))
                            # error_message = "Close Gripper error: %s" % repr(err)
                            # logger.error(error_message)
                            # raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                            pass
                self.__set_grip(GripStatus.InHand)
            else:
                error_message = "Can not execute gripper action in rotation type: %s" % cur_rotation.name
                logger.error(error_message)
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
        # 位置控制
        elif action_type == GripperActionType.Position:
            if self.__grip_enable:
                if self.__grip_model == "DH485":
                    if value == "Home":
                        self.__grip.init_gripper(forced=True)
                        self.__grip.set_force(self.__grip_force)
                        self.__set_grip(GripStatus.Empty)
                        self.__set_offset_z(0.0)
                        return
                    try:
                        self.__grip.set_position(int(value), block=not access, timeout=self.__grip_timeout)
                        if grasp:
                            self.__set_grip(GripStatus.InHand)
                        else:
                            self.__set_grip(GripStatus.Empty)
                            self.__set_offset_z(0.0)
                    except Exception as err:
                        error_message = "Execute Position action failed with error: %s" % repr(err)
                        logger.error(error_message)
                        raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                else:
                    error_message = "Position action is not supported in %s model" % self.__grip_model
                    logger.error(error_message)
                    raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
        # 力控制
        elif action_type == GripperActionType.Force:
            if self.__grip_enable:
                if self.__grip_model == "DH485":
                    try:
                        self.__grip.set_force(int(value))
                    except Exception as err:
                        error_message = "Execute Force action failed with error: %s" % repr(err)
                        logger.error(error_message)
                        raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                else:
                    error_message = "Force action is not supported in %s model" % self.__grip_model
                    logger.error(error_message)
                    raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

    def __peripheral_action(self, peripheral, action_type, value):
        """
            外围设备动作控制

            :param peripheral: 外围设备名称
            :param action_type: 动作类型
            :param value: 输入参数
            :return:
        """
        if peripheral not in self.__peripheral_group.keys():
            error_message = "Unrecognized peripheral"
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
        peripheral_type = PeripheralType.check(self.__peripheral_group[peripheral]["type"])
        if peripheral_type == PeripheralType.Rotary:
            return self.__peripheral_rotation(peripheral, action_type, value)
        elif peripheral_type == PeripheralType.Scanner:
            return self.__peripheral_scan_code(peripheral, action_type, value)
        elif peripheral_type == PeripheralType.PlateSite:
            return self.__peripheral_plate_site_action(peripheral, action_type, value)
        elif peripheral_type == PeripheralType.Slider:
            return self.__peripheral_slider_action(peripheral, action_type, value)

    def __peripheral_rotation(self, peripheral, action_type, value):
        """
            旋转板位控制

            :param peripheral: 外围设备名称
            :param action_type: 动作类型
            :param value: 输入参数
            :return:
        """
        action_type = PeripheralRotaryActionType.check(action_type)
        model = self.__peripheral_interface[self.__peripheral_group[peripheral]["interface"]]["model"]
        interface = self.__peripherals[self.__peripheral_group[peripheral]["interface"]]
        if model == "Self-ModbusRTU":
            rotary_id = self.__peripheral_group[peripheral]["rotary_id"]
            timeout = self.__peripheral_group[peripheral]["timeout"]
            action_steps = self.__peripheral_group[peripheral]["steps"]
            if action_type == PeripheralRotaryActionType.Home:
                interface.home(rotary_id, timeout=timeout)
                self.__set_rotation(RotationType.Home.name)
            else:
                value = PeripheralRotaryValueType.check(value.name)
                if value.name != self.__get_rotation().name:
                    interface.steps(rotary_id, action_steps[value.name], timeout=timeout)
                    self.__set_rotation(value.name)
        elif model == "ModbusTCP-Match":
            timeout = self.__peripheral_group[peripheral]["timeout"]
            action_map = self.__peripheral_group[peripheral]["map"]
            if action_type == PeripheralRotaryActionType.Home:
                interface.home(int(action_map["Home"]))
                interface.wait_homing(int(action_map["HomeDone"]))
                self.__set_rotation(RotationType.Home.name)
            else:
                value = PeripheralRotaryValueType.check(value.name)
                if value.name != self.__get_rotation().name:
                    interface.steps(int(action_map[value.name]), None, timeout=timeout)
                    interface.wait_stepping(int(action_map["%sDone" % value.name]), timeout=timeout)
                    self.__set_rotation(value.name)
        else:
            error_message = "Can not recognize rotary model"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

    def __peripheral_scan_code(self, peripheral, action_type, value):
        """
            扫码控制

            :param peripheral: 外围设备名称
            :param action_type: 动作类型
            :param value: 输入参数
            :return:
        """
        action_type = PeripheralScannerActionType.check(action_type)
        interface = self.__peripherals[self.__peripheral_group[peripheral]["interface"]]
        if action_type == PeripheralScannerActionType.Scan:
            interface.scan()
        elif action_type == PeripheralScannerActionType.GetScan:
            scan_timeout = self.__peripheral_group[peripheral]["scan_timeout"]
            barcode = ""
            barcode = interface.get_scan(timeout=scan_timeout)
            interface.stop_scan()
            logger.info("Get Barcode: %s" % barcode)
            return {"barcode": barcode}
        elif action_type == PeripheralScannerActionType.StopScan:
            interface.stop_scan()

    def __peripheral_plate_site_action(self, peripheral, action_type, value):
        """
            带定位板位外围设备控制

            :param peripheral: 外围设备名称
            :param action_type: 动作类型
            :param value: 输入参数
            :return:
        """
        action_type = PeripheralPlateSiteActionType.check(action_type)
        interface = self.__peripherals[self.__peripheral_group[peripheral]["interface"]]
        plate_site_id = self.__peripheral_group[peripheral]["id"]
        timeout = self.__peripheral_group[peripheral]["timeout"]
        if action_type == PeripheralPlateSiteActionType.PlateLockHome:
            interface.home(self.__peripheral_group[peripheral]["id"], timeout=timeout)
        elif action_type == PeripheralPlateSiteActionType.PlateLock \
                or action_type == PeripheralPlateSiteActionType.PlateRelease:
            interface.steps(self.__peripheral_group[peripheral]["id"],
                            self.__peripheral_group[peripheral]["steps"][action_type.name], timeout=timeout)
        elif action_type == PeripheralPlateSiteActionType.PlateLocate:
            interface.steps(self.__peripheral_group[peripheral]["id"],
                            self.__peripheral_group[peripheral]["steps"][PeripheralPlateSiteActionType.PlateLock.name])
            interface.steps(self.__peripheral_group[peripheral]["id"],
                            self.__peripheral_group[peripheral]["steps"]
                            [PeripheralPlateSiteActionType.PlateRelease.name], timeout=timeout)

    def __peripheral_slider_action(self, peripheral, action_type, value):
        """
            带导轨板位外围设备控制

            :param peripheral: 外围设备名称
            :param action_type: 动作类型
            :param value: 输入参数
            :return:
        """
        action_type = PeripheralSliderActionType.check(action_type)                         # 检查类型
        interface = self.__peripherals[self.__peripheral_group[peripheral]["interface"]]    # 获取接口句柄
        slider_id = self.__peripheral_group[peripheral]["id"]                               # 获取导轨ID
        have_lock = self.__peripheral_group[peripheral]["have_lock"]                        # 是否有定位装置
        steps = self.__peripheral_group[peripheral]["steps"]                                # 步数字典
        timeout = self.__peripheral_group[peripheral]["timeout"]                            # 超时时间
        # 回零
        if action_type == PeripheralSliderActionType.SliderHome:
            # 导轨回零
            interface.home(slider_id, timeout=timeout)
            # 是否有定位装置
            if have_lock:
                lock_id = self.__peripheral_group[peripheral]["lock_id"]            # 定位装置ID
                lock_timeout = self.__peripheral_group[peripheral]["lock_timeout"]  # 定位装置动作超时时间
                if "lock_interface" in self.__peripheral_group[peripheral].keys():  # 判断是否有定位装置接口句柄
                    # 获取接口句柄
                    lock_interface = self.__peripherals[self.__peripheral_group[peripheral]["lock_interface"]]
                    # 定位装置回零
                    lock_interface.home(lock_id, timeout=lock_timeout)
                else:
                    # 定位装置回零
                    interface.home(lock_id, timeout=lock_timeout)
        # 输入输出
        elif action_type == PeripheralSliderActionType.SliderInput \
                or action_type == PeripheralSliderActionType.SliderOutput:
            # 是否有定位装置
            if have_lock:
                lock_id = self.__peripheral_group[peripheral]["lock_id"]            # 定位装置ID
                lock_timeout = self.__peripheral_group[peripheral]["lock_timeout"]  # 定位装置动作超时时间
                if "lock_interface" in self.__peripheral_group[peripheral].keys():  # 判断是否有定位装置接口句柄
                    # 获取接口句柄
                    lock_interface = self.__peripherals[self.__peripheral_group[peripheral]["lock_interface"]]
                    # 定位装置上锁
                    lock_interface.steps(lock_id, steps[PeripheralSliderActionType.SliderLock.name],
                                         timeout=lock_timeout)
                else:
                    # 定位装置上锁
                    interface.steps(lock_id, steps[PeripheralSliderActionType.SliderLock.name],
                                    timeout=lock_timeout)
            # 导轨输入输出
            interface.steps(slider_id, steps[action_type.name], timeout=timeout)
            # 是否有定位装置
            if have_lock:
                lock_id = self.__peripheral_group[peripheral]["lock_id"]            # 定位装置ID
                lock_timeout = self.__peripheral_group[peripheral]["lock_timeout"]  # 定位装置动作超时时间
                if "lock_interface" in self.__peripheral_group[peripheral].keys():  # 判断是否有定位装置接口句柄
                    # 获取接口句柄
                    lock_interface = self.__peripherals[self.__peripheral_group[peripheral]["lock_interface"]]
                    # 定位装置解锁
                    lock_interface.steps(lock_id, steps[PeripheralSliderActionType.SliderRelease.name],
                                         timeout=lock_timeout)
                else:
                    # 定位装置解锁
                    interface.steps(lock_id, steps[PeripheralSliderActionType.SliderRelease.name],
                                    timeout=lock_timeout)
        # 异步输入
        elif action_type == PeripheralSliderActionType.SliderInputAsync:
            # 是否有定位装置
            if have_lock:
                lock_id = self.__peripheral_group[peripheral]["lock_id"]            # 定位装置ID
                lock_timeout = self.__peripheral_group[peripheral]["lock_timeout"]  # 定位装置动作超时时间
                if "lock_interface" in self.__peripheral_group[peripheral].keys():  # 判断是否有定位装置接口句柄
                    # 获取接口句柄
                    lock_interface = self.__peripherals[self.__peripheral_group[peripheral]["lock_interface"]]
                    # 定位装置上锁
                    lock_interface.steps(lock_id, steps[PeripheralSliderActionType.SliderLock.name],
                                         timeout=lock_timeout)
                else:
                    # 定位装置上锁
                    interface.steps(lock_id, steps[PeripheralSliderActionType.SliderLock.name],
                                    timeout=lock_timeout)
            # 异步输入
            interface.steps(slider_id, steps[PeripheralSliderActionType.SliderInput.name],
                            timeout=timeout, block=False)
        # 异步输出
        elif action_type == PeripheralSliderActionType.SliderOutputAsync:
            # 是否有定位装置
            if have_lock:
                lock_id = self.__peripheral_group[peripheral]["lock_id"]            # 定位装置ID
                lock_timeout = self.__peripheral_group[peripheral]["lock_timeout"]  # 定位装置动作超时时间
                if "lock_interface" in self.__peripheral_group[peripheral].keys():  # 判断是否有定位装置接口句柄
                    # 获取接口句柄
                    lock_interface = self.__peripherals[self.__peripheral_group[peripheral]["lock_interface"]]
                    # 定位装置上锁
                    lock_interface.steps(lock_id, steps[PeripheralSliderActionType.SliderLock.name])
                else:
                    # 定位装置上锁
                    interface.steps(lock_id, steps[PeripheralSliderActionType.SliderLock.name],
                                    timeout=lock_timeout)
            # 异步输出
            interface.steps(slider_id, steps[PeripheralSliderActionType.SliderOutput.name],
                            timeout=timeout, block=False)
        # 等待异步输入输出
        elif action_type == PeripheralSliderActionType.WaitSliderInput \
                or action_type == PeripheralSliderActionType.WaitSliderOutput:
            # 等待异步输入输出
            interface.wait_stepping(slider_id, timeout=timeout)
            # 是否有定位装置
            if have_lock:
                lock_id = self.__peripheral_group[peripheral]["lock_id"]            # 定位装置ID
                lock_timeout = self.__peripheral_group[peripheral]["lock_timeout"]  # 定位装置动作超时时间
                if "lock_interface" in self.__peripheral_group[peripheral].keys():  # 判断是否有定位装置接口句柄
                    # 获取接口句柄
                    lock_interface = self.__peripherals[self.__peripheral_group[peripheral]["lock_interface"]]
                    # 定位装置解锁
                    lock_interface.steps(lock_id, steps[PeripheralSliderActionType.SliderRelease.name],
                                         timeout=lock_timeout)
                else:
                    # 定位装置解锁
                    interface.steps(lock_id, steps[PeripheralSliderActionType.SliderRelease.name],
                                    timeout=lock_timeout)
        # 定位装置回零
        elif action_type == PeripheralSliderActionType.SliderLockHome:
            # 是否有定位装置
            if have_lock:
                lock_id = self.__peripheral_group[peripheral]["lock_id"]            # 定位装置ID
                lock_timeout = self.__peripheral_group[peripheral]["lock_timeout"]  # 定位装置动作超时时间
                if "lock_interface" in self.__peripheral_group[peripheral].keys():  # 判断是否有定位装置接口句柄
                    # 获取接口句柄
                    lock_interface = self.__peripherals[self.__peripheral_group[peripheral]["lock_interface"]]
                    # 定位装置回零
                    lock_interface.home(lock_id, timeout=lock_timeout)
                else:
                    # 定位装置回零
                    interface.home(lock_id, timeout=lock_timeout)
        # 定位装置开关锁
        elif action_type == PeripheralSliderActionType.SliderLock \
                or action_type == PeripheralSliderActionType.SliderRelease:
            # 是否有定位装置
            if have_lock:
                lock_id = self.__peripheral_group[peripheral]["lock_id"]            # 定位装置ID
                lock_timeout = self.__peripheral_group[peripheral]["lock_timeout"]  # 定位装置动作超时时间
                if "lock_interface" in self.__peripheral_group[peripheral].keys():  # 判断是否有定位装置接口句柄
                    # 获取接口句柄
                    lock_interface = self.__peripherals[self.__peripheral_group[peripheral]["lock_interface"]]
                    # 定位装置回零
                    lock_interface.steps(lock_id, steps[action_type.name], timeout=lock_timeout)
                else:
                    # 定位装置回零
                    interface.steps(lock_id, steps[action_type.name], timeout=lock_timeout)
    # endregion

    ####################################################################################################################
    # region 工具
    def logs_record(self, log):
        self.clear_logs()
        if log is not None:
            record = log.record
            timestamp = record['time'].strftime(TIME_FORMAT)
            level = record['level'].name
            anchor = "%s:%s:%s" % (record['name'], record['function'], record['line'])
            message = record['message']
            self.__sql.commit("INSERT INTO t_logs SET Timestamp='%s', Level='%s', Anchor='%s', Message='%s';"
                              % (timestamp, level, anchor, pymysql.converters.escape_string(message)))

    def clear_logs(self):
        sql_time = self.__sql.fetch_one("SELECT MIN(Timestamp) AS timestamp FROM t_logs;")['timestamp']
        before_time = datetime.datetime.now() - datetime.timedelta(days=30)
        if before_time > sql_time:
            self.__sql.commit("DELETE FROM t_logs WHERE Timestamp < '%s'" % before_time)

    @staticmethod
    def aubo2normal(waypoint, model=PoseModelType.EULER):
        """
            aubo机械臂位姿转标准位姿

            :param waypoint: aubo机械臂路点信息
            :param model: 姿态描述类型
            :return:
        """
        value = {'joint': None, 'pose': None}
        if model == PoseModelType.ROTATION_MATRIX:
            value["joint"] = [math.degrees(joint) for joint in waypoint['joint']]
            rotation_matrix = OrientationMethod.quaternion_matrix([waypoint['ori'][1], waypoint['ori'][2],
                                                                   waypoint['ori'][3], waypoint['ori'][0]])
            rotation_matrix.append([0, 0, 0, 1])
            rotation_matrix[0].append(waypoint["pos"][0])
            rotation_matrix[1].append(waypoint["pos"][1])
            rotation_matrix[2].append(waypoint["pos"][2])
            value["pose"] = rotation_matrix
        elif model == PoseModelType.QUATERNION:
            value["joint"] = [math.degrees(joint) for joint in waypoint['joint']]
            pose = [waypoint['pos'][0], waypoint['pos'][1], waypoint['pos'][2], waypoint['ori']]
            value["pose"] = pose
        elif model == PoseModelType.EULER:
            value["joint"] = [math.degrees(joint) for joint in waypoint['joint']]
            rotation_matrix = OrientationMethod.quaternion_matrix([waypoint['ori'][1], waypoint['ori'][2],
                                                                   waypoint['ori'][3], waypoint['ori'][0]])
            euler = OrientationMethod.euler_from_matrix(rotation_matrix)
            pose = [waypoint['pos'][0], waypoint['pos'][1], waypoint['pos'][2], euler]
            value["pose"] = pose
        else:
            error_message = "Unrecognized pose model type"
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
        return value

    @staticmethod
    def normal2aubo(waypoint, model=PoseModelType.EULER):
        """
            标准位姿转aubo机械臂位姿

            :param waypoint: 标准位姿信息
            :param model: 姿态描述类型
            :return:
        """
        value = {'joint': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 'pos': [0.0, 0.0, 0.0], 'ori': [0.0, 0.0, 0.0, 0.0]}
        if model == PoseModelType.ROTATION_MATRIX:
            value["joint"] = [math.radians(joint) for joint in waypoint['joint']]
            value['pos'] = [waypoint['pose'][0][3], waypoint['pose'][1][3], waypoint['pose'][2][3]]
            matrix = [waypoint['pose'][0][:3], waypoint['pose'][1][:3], waypoint['pose'][2][:3]]
            quaternion = OrientationMethod.quaternion_from_matrix(matrix)
            value['ori'] = [quaternion[3], quaternion[0], quaternion[1], quaternion[2]]
        elif model == PoseModelType.QUATERNION:
            value["joint"] = [math.radians(joint) for joint in waypoint['joint']]
            value['pos'] = waypoint['pose'][:3]
            value['ori'] = waypoint['pose'][3]
        elif model == PoseModelType.EULER:
            value["joint"] = [math.radians(joint) for joint in waypoint['joint']]
            value['pos'] = waypoint['pose'][:3]
            matrix = OrientationMethod.euler_matrix(waypoint['pose'][3][0], waypoint['pose'][3][1],
                                                    waypoint['pose'][3][2])
            quaternion = OrientationMethod.quaternion_from_matrix(matrix)
            value['ori'] = [quaternion[3], quaternion[0], quaternion[1], quaternion[2]]
        else:
            error_message = "Unrecognized pose model type"
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
        return value
    # endregion

    ####################################################################################################################
    # region IO控制
    def set_robot_io_and_check(self, first_io, first_status, second_io, second_status, check_io, check_status,
                               block=True, timeout=3.0):
        """
            设置机械臂IO并检查返回

            :param first_io: IO1
            :param first_status: 设置的IO1状态
            :param second_io: IO2
            :param second_status: 设置的IO2状态
            :param check_io: 检查IO
            :param check_status: 检查IO状态
            :param block: 是否阻塞
            :param timeout: 超时时间
            :return:
        """
        try:
            self.__robot.set_board_io_status(RobotIOType.User_DO, first_io, first_status)
            self.__robot.set_board_io_status(RobotIOType.User_DO, second_io, second_status)
            if block:
                start = time.time()
                while True:
                    if time.time() - start > timeout:
                        return False
                    if self.__robot.get_board_io_status(RobotIOType.User_DI, check_io) == check_status:
                        return True
                    time.sleep(0.1)
            return True
        except RobotError as err:
            logger.error(repr(err))
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, repr(err))

    def check_robot_io(self, io, io_status):
        """
            检查io状态

            :param io: IO
            :param io_status: 检查的的IO状态
            :return:
        """
        try:
            if self.__robot.get_board_io_status(RobotIOType.User_DI, io) == io_status:
                return True
            else:
                return False
        except RobotError as err:
            logger.error(repr(err))
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, repr(err))

    def set_robot_io_pulse(self, in_type, in_name, frequency, out_type=None, out_name=None, max_time=3):
        """
            机械臂脉冲控制

            :param in_type: 输入类型
            :param in_name: 输入名称
            :param frequency: 频率
            :param out_type: 输出类型
            :param out_name: 输出名称
            :param max_time: 最大输出时间
            :return:
        """
        try:
            if self.__base_mode != Mode.OFFLINE.value:
                ratio = 0.1 * frequency
                interval = ((2 - ratio) / frequency) / 2.5
                for i in range(frequency):
                    self.__robot.set_board_io_status(in_type, in_name, 1)
                    time.sleep(interval)
                    self.__robot.set_board_io_status(in_type, in_name, 0)
                    time.sleep(interval)
                time.sleep(ratio * 2)
                if out_type is not None and out_name is not None:
                    start = time.time()
                    while time.time() - start < max_time:
                        status = self.__robot.get_board_io_status(out_type, out_name)
                        if status is not None:
                            if int(status) != 1:
                                break
                        time.sleep(0.01)
            else:
                time.sleep(2)
        except RobotError as err:
            logger.error(repr(err))
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, repr(err))
    # endregion

    ####################################################################################################################
    # region 定位逻辑相关
    def __get_cur_location_offset(self):
        """
            获取当前定位误差

            :return:
        """
        return {"IsLocating": self.__get_is_locating(),
                "Location": self.__get_location(),
                "LocationOffset": self.__get_location_offset()}

    def __set_cur_location_offset(self, location, location_offset):
        """
            设置当前定位误差

            :param location: 当前定位点
            :param location_offset: 当前定位误差
            :return:
        """
        self.__set_is_locating(1)
        self.__set_location(location)
        self.__set_location_offset(location_offset)

    def __clear_cur_location_offset(self):
        """
            清除当前定位误差

            :return:
        """
        self.__set_is_locating(0)
        self.__set_location("")
        self.__set_location_offset([0.0, 0.0, 0.0, 0.0])
    # endregion

    ####################################################################################################################
    # region t_cache交互
    # 更新缓存
    def __set_cache(self, cache):
        """
            更新缓存

            :param cache: 字典或字符串
            :return:
        """
        if isinstance(cache, dict):
            frame = ""
            for key in cache.keys():
                frame += "%s='%s'," % (key, cache[key])
            if frame != "" and frame[-1] == ",":
                frame = frame[:-1]
            self.__sql.commit("UPDATE t_cache SET %s;" % frame)
        else:
            error_message = "wrong key type"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

    def __get_cache(self, key):
        """
            获取缓存

            :param key: 缓存对应字段
            :return:
        """
        if isinstance(key, list):
            cache = self.__sql.fetch_one("SELECT * FROM t_cache")
            if cache is None:
                error_message = "Unable to fetch cache data in t_cache"
                logger.error(error_message)
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

            return {k: v for k, v in cache.items() if k in key}
        elif isinstance(key, str):
            cache = self.__sql.fetch_one("SELECT * FROM t_cache")
            if cache is None:
                error_message = "Unable to fetch cache data in t_cache"
                logger.error(error_message)
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
            return cache[key]
        else:
            error_message = "wrong key type"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

    # 区域及动作
    def __set_pose(self, area, pose):
        """
            设置当前区域与动作（t_cache Area字段、Pose字段）

            :param area: 区域名
            :param pose: 动作名
            :return:
        """
        self.__set_cache({"Area": area, "Pose": pose})

    def __get_area(self):
        """
            获取当前区域名（t_cache Area字段）

            :return:
        """
        return self.__get_cache("Area")

    def __get_pose(self):
        """
            设置当前区域名动作名（t_cache Pose字段）

            :return:
        """
        return self.__get_cache("Pose")

    # 流程类型
    def __set_process_type(self, process_type):
        """
            设置转板方向（t_cache ProcessType字段）

            :param process_type: 转板方向
            :return:
        """
        process_type = ProcessType.check(process_type)
        self.__set_cache({"ProcessType": process_type.name})

    def __get_process_type(self):
        """
            获取转板方向（t_cache ProcessType字段）

            :return:
        """
        return ProcessType.check(self.__get_cache("ProcessType"))

    # 转板状态
    def __set_rotation(self, rotation):
        """
            设置转板方向（t_cache Rotation字段）

            :param rotation: 转板方向
            :return:
        """
        rotation = RotationType.check(rotation)
        self.__set_cache({"Rotation": rotation.name})

    def __get_rotation(self):
        """
            获取转板方向（t_cache Rotation字段）

            :return:
        """
        return RotationType.check(self.__get_cache("Rotation"))

    # 可切换状态
    def __set_switch(self, switch):
        """
            获取可切换状态

            :param switch:
            :return:
        """
        self.__set_cache({"Switch": switch})

    def __get_switch(self):
        """
            设置可切换状态

            :return:
        """
        return int(self.__get_cache("Switch"))

    # 抓手状态
    def __set_grip(self, status):
        """
            设置抓手状态

            :param status:
            :return:
        """
        status = GripStatus.check(status)
        self.__set_cache({"Grip": status.name})

    def __get_grip(self):
        """
            获取抓手状态

            :return:
        """
        return GripStatus.check(self.__get_cache("Grip"))

    # 流程
    def __set_process_id(self, process_id):
        """
            设置流程id

            :param process_id:
            :return:
        """
        self.__set_cache({"ProcessId": process_id})

    def __get_process_id(self):
        """
            获取流程id

            :return:
        """
        return int(self.__get_cache("ProcessId"))

    # 抓取偏置
    def __set_offset_z(self, offset_z):
        """
            设置抓取偏置

            :param offset_z:
            :return:
        """
        self.__set_cache({"OffsetZ": offset_z})

    def __get_offset_z(self):
        """
            获取抓取偏置

            :return:
        """
        return float(self.__get_cache("OffsetZ"))

    # 末端工具
    def __set_eoat(self, eoat):
        """
            设置末端工具

            :param eoat:
            :return:
        """
        self.__set_cache({"EOAT": eoat})

    def __get_eoat(self):
        """
            获取末端工具

            :return:
        """
        return self.__get_cache("EOAT")

    # 定位状态
    def __set_is_locating(self, is_locating):
        """
            设置定位状态

            :param is_locating:
            :return:
        """
        self.__set_cache({"IsLocating": is_locating})

    def __get_is_locating(self):
        """
            获取定位状态

            :return:
        """
        return int(self.__get_cache("IsLocating"))

    # 定位点
    def __set_location(self, location):
        """
            设置定位点

            :param location:
            :return:
        """
        self.__set_cache({"Location": location})

    def __get_location(self):
        """
            获取定位点

            :return:
        """
        return self.__get_cache("Location")

    # 定位偏差
    def __set_location_offset(self, location_offset):
        """
            设置定位偏差

            :param location_offset:
            :return:
        """
        self.__set_cache({"LocationOffset": location_offset})

    def __get_location_offset(self):
        """
            获取定位偏差

            :return:
        """
        return eval(self.__get_cache("LocationOffset"))
    # endregion

    ####################################################################################################################
    # region 数据交互接口
    def FindAreas(self, name=None, description=None, rotation=None):
        """
            获取区域数据

            :param name：区域名 可以为空
            :param description：区域描述名 可以为空
            :param rotation：区域方向 可以为空
            :return 区域数据列
        """
        # 格式化name参数
        if name is not None:
            name = str(name).strip()
            name = "Name LIKE '%{name}%'".format(name=name)
        else:
            name = ""
        # 格式化description参数
        if description is not None:
            description = "Description LIKE '%{description}%'".format(description=str(description))
        else:
            description = ""
        # 格式化rotation参数
        if rotation is not None:
            rotation = RotationType.check(str(rotation).strip())
            rotation = "Rotation='{rotation}'".format(rotation=rotation.name)
        else:
            rotation = ""
        case = ""
        case = case + name
        case = (case + " AND " + description) if name is not "" and description is not "" else (case + description)
        case = (case + " AND " + rotation) if (name is not "" or description is not "") \
                                              and rotation is not "" else (case + rotation)
        if case is not "":
            case = " WHERE " + case
        return self.__sql.fetch_all("SELECT * FROM t_areas{case};".format(case=case))

    # 2023.02.15 nyz add
    def GetEOATs(self):
        """
            获取当前可用的末端工具名称列

            :return 末端工具名称列
        """
        return self.__sql.fetch_all("SELECT EOAT FROM t_areas GROUP BY EOAT")

    # 2023.02.25 nyz add
    def GetRealNameList(self):
        """
            获取当前RealName列表

            :return RealName列表
        """
        return self.__sql.fetch_all("SELECT RealName FROM t_areas GROUP BY RealName")

    # 2023.02.15 nyz add
    def UpdateArea(self, editAreaEOAT, areaForward, areaNameList, areaOffsetZ):
        """
            更新区域信息

            :param editAreaEOAT:末端工具
            :param areaForward:区域方向
            :param areaNameList:区域名称列
            :param areaOffsetZ:区域纵向便宜量
        """
        if isinstance(areaNameList, str):
            areaNameList = eval(areaNameList)
        # check
        areaForward = RotationType.check(areaForward.strip())
        if (areaForward == RotationType.Forward0 or areaForward == RotationType.Forward90 or \
            areaForward == RotationType.Forward180 or areaForward == RotationType.Forward270 or \
            areaForward == RotationType.Adapting):

            for areaName in areaNameList:
                sqltxt = "UPDATE t_areas SET Alias = '%s', Description = '%s', Rotation = '%s', EOAT = '%s', \
                    OffsetZ = %f WHERE Name = '%s' AND RealName = '%s' AND AreaName = '%s' " % \
                         (areaName['Alias'].strip(), areaName['Description'].strip(), areaForward, editAreaEOAT, areaOffsetZ,
                          areaName['Name'].strip(), areaName['RealName'].strip(), areaName['AreaName'].strip())
                self.__sql.commit(sqltxt)

            return True
        else:
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Unsupported forward type")

    # 2023.02.15 nyz add
    def DeleteArea(self, deleName):
        """
            删除区域

            :param deleName:区域名称
        """
        deleName = deleName.strip()
        sqlTxtList = []
        sqlTxtList.append("DELETE FROM t_areas WHERE AreaName='" + deleName + "'")
        sqlTxtList.append("DELETE FROM t_process WHERE Area='" + deleName + "'")
        sqlTxtList.append("DELETE FROM t_waypoints WHERE Area='" + deleName + "'")
        sqlTxtList.append("DELETE FROM t_link_process WHERE Link IN \
            (SELECT Link FROM t_links WHERE AreaFrom='%s' OR AreaTo='%s')" % (deleName, deleName))
        sqlTxtList.append("DELETE FROM t_links WHERE AreaFrom='" + deleName + "' OR AreaTo='" + deleName + "'")
        self.__sql.commit_many(sqlTxtList)
        return True

    # 2023.02.22 nyz add
    def GetAreasProcess(self, areaName, processType):
        """
            流程检索

            :param areaName:区域名称
            :param processType:流程类型
            :return 流程信息
        """
        return self.__sql.fetch_all("SELECT * FROM t_process WHERE Area='%s' AND ProcessType='%s';" %
                                    (areaName.strip(), processType.strip()))

    # 2023.02.22 nyz add
    def GetWaypoints(self, areaName, Pose):
        """
            路点检索

            :param areaName:区域名称
            :param Pose:Pose
            :return 路点信息
        """
        # 返回的路点信息格式
        value = {'joint': None, 'pose': None, 'location': None}
        # 获取数据库中的路点信息
        waypoint = self.__sql.fetch_one("SELECT * FROM t_waypoints WHERE Area='%s' AND Pose='%s';" %
                                        (areaName, Pose))
        if waypoint is not None:
            joints = eval(waypoint['Joints'])
            pos = eval(waypoint['Pos'])
            ori = eval(waypoint['Ori'])
            # 6关节 弧度转角度
            value["joint"] = [math.degrees(joint) for joint in joints]
            # 4原数转欧拉角 (以矩阵为中介)
            rotation_matrix = OrientationMethod.quaternion_matrix([ori[1], ori[2], ori[3], ori[0]])
            euler = OrientationMethod.euler_from_matrix(rotation_matrix)
            # 位置和欧拉角 打包成pose格式要求
            value["pose"] = [pos[0], pos[1], pos[2], euler]
            value["location"] = waypoint['Location']
            return value
        else:
            return value

    # 2023.02.23 nyz add
    def GetCacheAreaPose(self):
        """
            路点检索

            :return t_cache表中记录的area和pose信息
        """
        data = self.__sql.fetch_one("SELECT Area, Pose FROM t_cache")
        data["PoseList"] = \
            self.__sql.fetch_all("SELECT Pose FROM t_process WHERE Area='%s' GROUP BY Pose " % (data["Area"]))
        return data

    # 2023.02.23 nyz add
    def SaveCurrentWaypoint(self, areaName, pose, position):
        """
            路点保存

            :param areaName:区域名称
            :param pose:pose
            :param position:position
            :return 保存结果
        """
        maxid = self.__sql.fetch_one("SELECT MAX(PoseId) AS maxid FROM t_waypoints")
        if maxid["maxid"] == None:
            maxid["maxid"] = 0
        maxid["maxid"] += 1
        sqlTxtList = []
        sqlTxt = "DELETE FROM t_waypoints WHERE Area = '%s' AND Pose = '%s'" % (areaName, pose)
        sqlTxtList.append(sqlTxt)
        sqlTxt = "INSERT INTO t_waypoints SET PoseId=%d, Joints='%s', Pos='%s', Ori='%s', Location='%s', Area='%s', " \
                 "Pose='%s'" % (int(maxid["maxid"]), position['joint'], position['pos'], position['ori'], position['location'],
                                areaName, pose)
        sqlTxtList.append(sqlTxt)
        return self.__sql.commit_many(sqlTxtList)

    # 2023.02.23 nyz add
    def GetCurrentWaypoint(self):
        """
            路点转换

            :return 当前路点信息
        """
        position = self.get_current_position()
        # 返回的路点信息格式
        value = {'joint': None, 'pose': None, 'location': None}
        joints = position['joint']
        pos = position['pos']
        ori = position['ori']
        # 6关节 弧度转角度
        value["joint"] = [math.degrees(joint) for joint in joints]
        # 4原数转欧拉角 (以矩阵为中介)
        rotation_matrix = OrientationMethod.quaternion_matrix([ori[1], ori[2], ori[3], ori[0]])
        euler = OrientationMethod.euler_from_matrix(rotation_matrix)
        # 位置和欧拉角 打包成pose格式要求
        value["pose"] = [pos[0], pos[1], pos[2], euler]
        value["location"] = position['location']
        return value

    # 2023.02.25 nyz add
    def StackContinuation(self):
        """
            暂存架连番

            :return 操作结果
        """
        all_zcj = self.__sql.fetch_all("SELECT * FROM t_areas WHERE Name LIKE '%HX_Stack%' ORDER BY AreaName")
        index = 1
        sqlTxtList = []
        for zcj in all_zcj:
            zcj['Alias'] = "HX_Stack_" + str(index)
            sqlTxtList.append("UPDATE t_areas SET Alias = '" + zcj['Alias'] + "' WHERE AreaName = '" +
                              zcj['AreaName'] + "'")
            index = index + 1
        self.__sql.commit_many(sqlTxtList)
        return True

    # 2023.02.27 nyz add
    def GetLogData(self, startDate, endDate, level):
        """
            获取log信息

            :param startDate:   检索开始时间
            :param endDate: 检索结束时间
            :param level:   日志等级（DEBUG/INFO/WARNING/ERROR/CRITICAL）
            :return log信息
        """
        sqlTxt = "SELECT * FROM t_logs WHERE 1=1"
        if (startDate != "" and startDate != None):
            sqlTxt += " AND Timestamp >= '%s'" % (startDate)
        if (endDate != "" and endDate != None):
            sqlTxt += " AND Timestamp <= '%s'" % (endDate)
        if (level != "" and level != None):
            sqlTxt += " AND level = '%s'" % (level)
        sqlTxt += " ORDER BY Timestamp desc"
        return self.__sql.fetch_all(sqlTxt)

    # 2023.03.01 nyz add
    def updateProcess(self, areaName, processType, processList):
        """
            更新流程

            :param areaName:   区域名称
            :param processType: 流程类型
            :param processList:   流程数据List
            :return 执行结果
        """
        if isinstance(processList, str):
            processList = eval(processList)

        sqlTextList = []
        sqlText = "DELETE FROM t_process WHERE Area = '%s' AND ProcessType = '%s' " % (areaName, processType)
        sqlTextList.append(sqlText)
        for process in processList:
            sqlText = "INSERT INTO t_process (ProcessType, Area, ProcessId, Pose, MotionType, VelRate, " \
                      "AccRate, Switch, Action, Grasp, NextProcessId, IsOffset) VALUES ('%s', '%s', %d, '%s', '%s', " \
                      "%d, %d, %d, '%s', %d, %d, %d)" % (processType, areaName, process['ProcessId'], process['Pose'],
                        process['MotionType'], process['VelRate'], process['AccRate'], process['Switch'],
                        (process['ActionType'] + ',' + process['ActionPara'] + ',' + str(process['ActionVal'])),
                         process['Grasp'], process['NextProcessId'], process['IsOffset'])
            sqlTextList.append(sqlText)

        self.__sql.commit_many(sqlTextList)
        return True

    # 2023.03.02 nyz add
    def SaveWaypoint(self, areaName, Pose, waypoint):
        """
            保存路点信息

            :param areaName:   区域名称
            :param Pose: Pose
            :param waypoint:   路点数据
            :return 执行结果
        """

        if isinstance(waypoint, str):
            waypoint = eval(waypoint)

        print("#### waypoint: ", waypoint)
        # 数据转换 角度转弧度，欧拉转四元数
        value = {'joint': "", 'pos': "", 'ori': "", 'location': None}
        value["joint"] = [math.radians(joint) for joint in waypoint['joint']]
        value["pos"] = [waypoint["pose"][0], waypoint["pose"][1], waypoint["pose"][2]]
        rotation_matrix = OrientationMethod.euler_matrix(waypoint["pose"][3][0],
                                                        waypoint["pose"][3][1], waypoint["pose"][3][2])
        ori = OrientationMethod.quaternion_from_matrix(rotation_matrix)
        value["ori"] = ori
        value["location"] = waypoint['location']

        maxid = self.__sql.fetch_one("SELECT MAX(PoseId) AS maxid FROM t_waypoints")
        sqlTextList = []
        if maxid["maxid"] == None:
            maxid["maxid"] = 0
        maxid["maxid"] = maxid["maxid"] + 1
        sqlText = "DELETE FROM t_waypoints WHERE Area = '%s' AND Pose = '%s'" % (areaName, Pose)
        sqlTextList.append(sqlText)
        sqlText = "INSERT INTO t_waypoints (PoseId, Area, Pose, Description, Joints, Pos, Ori, Location) VALUES \
                    (%s, '%s', '%s', '%s', '%s', '%s', '%s', '%s')" % (
                maxid["maxid"], areaName, Pose, '', value['joint'], value['pos'], value['ori'], value['location'])
        sqlTextList.append(sqlText)
        self.__sql.commit_many(sqlTextList)
        return True

    # 2023.02.27 nyz add
    def CreateNewArea(self, nameList, eoat, pose, rotation, offsetZ, areaType):
        """
            新建区域信息

            :param nameList:区域名称列表
            :param eoat:末端工具
            :param pose:pose ['Base','Prepare','On']等
            :param rotation:区域方向
            :param offsetZ:区域纵向便宜量
            :param areaType:区域类型
            :param serial:区域序号
        """
        # check
        rotation = RotationType.check(rotation.strip())
        if (rotation != RotationType.Forward0 and rotation != RotationType.Forward90 and
                rotation != RotationType.Forward180 and rotation != RotationType.Forward270 and
                rotation != RotationType.Adapting):
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Unsupported forward type")
        try:
            if isinstance(nameList, str):
                nameList = eval(nameList)

            if isinstance(pose, str):
                pose = eval(pose)

            # 获取夹爪默认值
            actionOpen = ""
            actionClose = ""
            if rotation == RotationType.Forward0 or rotation == RotationType.Forward180: # 纵板
                actionOpen = "Gripper,Position," + str(int(self.__grip_position["VOpen"]))
                actionClose = "Gripper,Position," + str(int(self.__grip_position["VClose"]))
            elif rotation == RotationType.Forward90 or rotation == RotationType.Forward270: # 横板
                actionOpen = "Gripper,Position," + str(int(self.__grip_position["HOpen"]))
                actionClose = "Gripper,Position," + str(int(self.__grip_position["HClose"]))
            elif rotation == RotationType.Adapting:
                actionOpen = "Gripper,Open,"
                actionClose = "Gripper,Close"

            maxWaypointsPoseid = 0
            safePose = []
            areaID = self.getAreaMaxID()
            if areaType == "Stack":
                # 获取t_waypoints最大PoseId
                maxWaypointsPoseid = self.getWaypointsMaxPoseIdID()
                # 获取t_waypoints表中safe位的Pose
                safePose = self.getSafePose()

            sqlTxtList = []
            aType = "Normal"
            if areaType == "SAFE":
                aType = "Safe"
            if areaType == "ROTATION":
                aType = "Rotary"

            # region 遍历area 逐个区域创建
            for areaData in nameList:
                areaID += 1
                # region t_areas 表处理
                sqltxt = "DELETE FROM t_areas WHERE AreaName='%s'" % (areaData["areaName"])
                sqlTxtList.append(sqltxt)
                sqltxt = "INSERT INTO t_areas (AreaId, Type, Name, RealName, AreaName, Alias, Description, Rotation, " \
                         "Poses, EOAT, OffsetZ, Modify) VALUES ({}, '{}', '{}', '{}', '{}', '{}', '{}', '{}', '{}', " \
                         "'{}', {}, {})".format(areaID, aType, areaData["name"], areaData["realName"],
                                               areaData["areaName"], areaData["alias"], areaData["description"],
                                               rotation.name, str(pose).replace("'", "\\'"), eoat, offsetZ, 0)
                sqlTxtList.append(sqltxt)
                # endregion

                # region t_process 表处理
                sqltxt = "DELETE FROM t_process WHERE Area='%s'" % (areaData["areaName"])
                sqlTxtList.append(sqltxt)

                # region t_process Pick 流程处理
                prdid_pk = 0
                # Pick--Base
                sqltxt = self.editSqlTextProcess('Pick', areaData["areaName"], prdid_pk, 'Base', 'JMove', actionOpen, 0,
                    self.checkGraspValue(areaType, 0), self.getIsOffsetValue("Base", areaType))
                sqlTxtList.append(sqltxt)
                prdid_pk = prdid_pk + 1
                # Pick--Turn
                if "Turn" in pose:
                    sqltxt = self.editSqlTextProcess('Pick', areaData["areaName"], prdid_pk, 'Turn', 'JMove', actionOpen,
                        0, self.checkGraspValue(areaType, 0), self.getIsOffsetValue("Turn", areaType))
                    sqlTxtList.append(sqltxt)
                    prdid_pk = prdid_pk + 1
                # Pick--Out
                if "Out" in pose:
                    sqltxt = self.editSqlTextProcess('Pick', areaData["areaName"], prdid_pk, 'Out', 'LMove', actionOpen,
                        0, self.checkGraspValue(areaType, 0), self.getIsOffsetValue("Out", areaType))
                    sqlTxtList.append(sqltxt)
                    prdid_pk = prdid_pk + 1
                # Pick--Prepare
                sqltxt = self.editSqlTextProcess('Pick', areaData["areaName"], prdid_pk, 'Prepare', 'LMove', actionOpen,
                    0, self.checkGraspValue(areaType, 0), self.getIsOffsetValue("Prepare", areaType))
                sqlTxtList.append(sqltxt)
                prdid_pk = prdid_pk + 1
                # Pick--On
                if "On" in pose:
                    sqltxt = self.editSqlTextProcess('Pick', areaData["areaName"], prdid_pk, 'On', 'LMove',
                        actionClose, 0, self.checkGraspValue(areaType, 1), self.getIsOffsetValue("On", areaType))
                    sqlTxtList.append(sqltxt)
                    prdid_pk = prdid_pk + 1
                # Pick--OnPick
                elif "OnPick" in pose:
                    sqltxt = self.editSqlTextProcess('Pick', areaData["areaName"], prdid_pk, 'OnPick', 'LMove',
                        actionClose, 0, self.checkGraspValue(areaType, 1), self.getIsOffsetValue("OnPick", areaType))
                    sqlTxtList.append(sqltxt)
                    prdid_pk = prdid_pk + 1
                # Pick--Prepare2
                sqltxt = self.editSqlTextProcess('Pick', areaData["areaName"], prdid_pk, 'Prepare', 'LMove',
                    actionClose, 0, self.checkGraspValue(areaType, 1), self.getIsOffsetValue("Prepare", areaType))
                sqlTxtList.append(sqltxt)
                prdid_pk = prdid_pk + 1
                # Pick--Out2
                if "Out" in pose:
                    sqltxt = self.editSqlTextProcess('Pick', areaData["areaName"], prdid_pk, 'Out', 'LMove',
                        actionClose, 0, self.checkGraspValue(areaType, 1), self.getIsOffsetValue("Out", areaType))
                    sqlTxtList.append(sqltxt)
                    prdid_pk = prdid_pk + 1
                # Pick--Turn2
                if "Turn" in pose:
                    sqltxt = self.editSqlTextProcess('Pick', areaData["areaName"], prdid_pk, 'Turn', 'LMove',
                        actionClose, 0, self.checkGraspValue(areaType, 1), self.getIsOffsetValue("Turn", areaType))
                    sqlTxtList.append(sqltxt)
                    prdid_pk = prdid_pk + 1
                # Pick--Base2
                sqltxt = self.editSqlTextProcess('Pick', areaData["areaName"], prdid_pk, 'Base',
                         ('JMove' if "Turn" in pose else 'LMove'), actionClose, 1, self.checkGraspValue(areaType, 1),
                         self.getIsOffsetValue("Base", areaType))
                sqlTxtList.append(sqltxt)
                # endregion

                # region t_process Place 流程处理
                prdid_pk = 0
                # Place--Base
                sqltxt = self.editSqlTextProcess('Place', areaData["areaName"], prdid_pk, 'Base', 'JMove',
                                                 actionClose, 0, self.checkGraspValue(areaType, 1),
                                                 self.getIsOffsetValue("Base", areaType))
                sqlTxtList.append(sqltxt)
                prdid_pk = prdid_pk + 1
                # Place--Turn
                if "Turn" in pose:
                    sqltxt = self.editSqlTextProcess('Place', areaData["areaName"], prdid_pk, 'Turn', 'JMove',
                                                     actionClose, 0, self.checkGraspValue(areaType, 1),
                                                     self.getIsOffsetValue("Turn", areaType))
                    sqlTxtList.append(sqltxt)
                    prdid_pk = prdid_pk + 1
                # Place--Out
                if "Out" in pose:
                    sqltxt = self.editSqlTextProcess('Place', areaData["areaName"], prdid_pk, 'Turn', 'LMove',
                                                     actionClose, 0, self.checkGraspValue(areaType, 1),
                                                     self.getIsOffsetValue("Turn", areaType))
                    sqlTxtList.append(sqltxt)
                    prdid_pk = prdid_pk + 1
                # Place--Prepare
                sqltxt = self.editSqlTextProcess('Place', areaData["areaName"], prdid_pk, 'Prepare', 'LMove',
                                                 actionClose, 0, self.checkGraspValue(areaType, 1),
                                                 self.getIsOffsetValue("Prepare", areaType))
                sqlTxtList.append(sqltxt)
                prdid_pk = prdid_pk + 1
                # Place--On
                if "On" in pose:
                    sqltxt = self.editSqlTextProcess('Place', areaData["areaName"], prdid_pk, 'On', 'LMove',
                                                     actionOpen, 0, self.checkGraspValue(areaType, 0),
                                                     self.getIsOffsetValue("On", areaType))
                    sqlTxtList.append(sqltxt)
                    prdid_pk = prdid_pk + 1
                # Place--OnPlace
                elif "OnPlace" in pose:
                    sqltxt = self.editSqlTextProcess('Place', areaData["areaName"], prdid_pk, 'OnPlace', 'LMove',
                                                     actionOpen, 0, self.checkGraspValue(areaType, 0),
                                                     self.getIsOffsetValue("OnPlace", areaType))
                    sqlTxtList.append(sqltxt)
                    prdid_pk = prdid_pk + 1
                # Place--Prepare2
                sqltxt = self.editSqlTextProcess('Place', areaData["areaName"], prdid_pk, 'Prepare', 'LMove',
                                                 actionOpen, 0, self.checkGraspValue(areaType, 0),
                                                 self.getIsOffsetValue("Prepare", areaType))
                sqlTxtList.append(sqltxt)
                prdid_pk = prdid_pk + 1
                # Place--Out2
                if "Out" in pose:
                    sqltxt = self.editSqlTextProcess('Place', areaData["areaName"], prdid_pk, 'Out', 'LMove',
                                                     actionOpen, 0, self.checkGraspValue(areaType, 0),
                                                     self.getIsOffsetValue("Out", areaType))
                    sqlTxtList.append(sqltxt)
                    prdid_pk = prdid_pk + 1
                # Place--Turn2
                if "Turn" in pose:
                    sqltxt = self.editSqlTextProcess('Place', areaData["areaName"], prdid_pk, 'Turn', 'LMove',
                                                     actionOpen, 0, self.checkGraspValue(areaType, 0),
                                                     self.getIsOffsetValue("Turn", areaType))
                    sqlTxtList.append(sqltxt)
                    prdid_pk = prdid_pk + 1
                # Place--Base2
                sqltxt = self.editSqlTextProcess('Place', areaData["areaName"], prdid_pk, 'Base', ('JMove' if "Turn" in pose else 'LMove'),
                                                 actionOpen, 1, self.checkGraspValue(areaType, 0),
                                                 self.getIsOffsetValue("Base", areaType))
                sqlTxtList.append(sqltxt)
                # endregion

                # region t_process Work 流程处理
                if areaType == "ROTATION":
                    # region t_process Work--ROTATION
                    prdid_pk = 0
                    # Work--ROTATION--Base
                    sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Base', 'JMove',
                                                     actionClose, 0, self.checkGraspValue(areaType, 1),
                                                     self.getIsOffsetValue("Base", areaType))
                    sqlTxtList.append(sqltxt)
                    prdid_pk = prdid_pk + 1
                    # Work--ROTATION--Turn
                    if "Turn" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Turn', 'JMove',
                                                         actionClose, 0, self.checkGraspValue(areaType, 1),
                                                         self.getIsOffsetValue("Turn", areaType))
                        sqlTxtList.append(sqltxt)
                        prdid_pk = prdid_pk + 1
                    # Work--ROTATION--Out
                    if "Out" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Turn', 'LMove',
                                                         actionClose, 0, self.checkGraspValue(areaType, 1),
                                                         self.getIsOffsetValue("Turn", areaType))
                        sqlTxtList.append(sqltxt)
                        prdid_pk = prdid_pk + 1
                    # Work--ROTATION--Prepare
                    sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Prepare', 'LMove',
                                                     actionClose, 0, self.checkGraspValue(areaType, 1),
                                                     self.getIsOffsetValue("Prepare", areaType))
                    sqlTxtList.append(sqltxt)
                    prdid_pk = prdid_pk + 1
                    # Work--ROTATION--On
                    if "On" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'On', 'LMove',
                                                         actionOpen, 0, self.checkGraspValue(areaType, 0),
                                                         self.getIsOffsetValue("On", areaType))
                        sqlTxtList.append(sqltxt)
                        prdid_pk = prdid_pk + 1
                    # Work--ROTATION--OnPlace
                    elif "OnPlace" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'OnPlace', 'LMove',
                                                         actionOpen, 0, self.checkGraspValue(areaType, 0),
                                                         self.getIsOffsetValue("OnPlace", areaType))
                        sqlTxtList.append(sqltxt)
                        prdid_pk = prdid_pk + 1
                    # Work--ROTATION--Prepare2
                    sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Prepare', 'LMove',
                                                     "Rotary,Rotation,", 0, self.checkGraspValue(areaType, 0),
                                                     self.getIsOffsetValue("Prepare", areaType))
                    sqlTxtList.append(sqltxt)
                    prdid_pk = prdid_pk + 1
                    # Work--ROTATION--On2
                    if "On" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'On', 'LMove',
                                                         actionClose, 0, self.checkGraspValue(areaType, 1),
                                                         self.getIsOffsetValue("On", areaType))
                        sqlTxtList.append(sqltxt)
                        prdid_pk = prdid_pk + 1
                    # Work--ROTATION--OnPick
                    elif "OnPick" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'OnPick', 'LMove',
                                                         actionClose, 0, self.checkGraspValue(areaType, 1),
                                                         self.getIsOffsetValue("OnPick", areaType))
                        sqlTxtList.append(sqltxt)
                        prdid_pk = prdid_pk + 1
                    # Work--ROTATION--Prepare3
                    sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Prepare', 'LMove',
                                                     actionClose, 0, self.checkGraspValue(areaType, 1),
                                                     self.getIsOffsetValue("Prepare", areaType))
                    sqlTxtList.append(sqltxt)
                    prdid_pk = prdid_pk + 1
                    # Work--ROTATION--Out2
                    if "Out" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Out', 'LMove',
                                                         actionClose, 0, self.checkGraspValue(areaType, 1),
                                                         self.getIsOffsetValue("Out", areaType))
                        sqlTxtList.append(sqltxt)
                        prdid_pk = prdid_pk + 1
                    # Work--ROTATION--Turn2
                    if "Turn" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Turn', 'LMove',
                                                         actionClose, 0, self.checkGraspValue(areaType, 1),
                                                         self.getIsOffsetValue("Turn", areaType))
                        sqlTxtList.append(sqltxt)
                        prdid_pk = prdid_pk + 1
                    # Work--Scan--Base2
                    sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Base', ('JMove' if "Turn" in pose else 'LMove'),
                                                     actionClose, 1, self.checkGraspValue(areaType, 1),
                                                     self.getIsOffsetValue("Base", areaType))
                    sqlTxtList.append(sqltxt)
                    # endregion
                elif areaType == "Scan":
                    # region t_process Work--Scan
                    prdid_pk = 0
                    # Work--Scan--Base
                    sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Base', 'JMove',
                                                     actionClose, 0, self.checkGraspValue(areaType, 1),
                                                     self.getIsOffsetValue("Base", areaType))
                    sqlTxtList.append(sqltxt)
                    prdid_pk = prdid_pk + 1
                    # Work--Scan--Turn
                    if "Turn" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Turn', 'JMove',
                                                         actionClose, 0, self.checkGraspValue(areaType, 1),
                                                         self.getIsOffsetValue("Turn", areaType))
                        sqlTxtList.append(sqltxt)
                        prdid_pk = prdid_pk + 1
                    # Work--Scan--Out
                    if "Out" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Turn', 'LMove',
                                                         actionClose, 0, self.checkGraspValue(areaType, 1),
                                                         self.getIsOffsetValue("Turn", areaType))
                        sqlTxtList.append(sqltxt)
                        prdid_pk = prdid_pk + 1
                    # Work--Scan--Prepare
                    sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Prepare', 'LMove',
                                                     "Scanner,Scan,", 0, self.checkGraspValue(areaType, 1),
                                                     self.getIsOffsetValue("Prepare", areaType))
                    sqlTxtList.append(sqltxt)
                    prdid_pk = prdid_pk + 1
                    # Work--Scan--On
                    if "On" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'On', 'LMove',
                                                         "Scanner,GetScan,", 0, self.checkGraspValue(areaType, 1),
                                                         self.getIsOffsetValue("On", areaType))
                        sqlTxtList.append(sqltxt)
                        prdid_pk = prdid_pk + 1
                    # Work--Scan--OnPick
                    elif "OnPick" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'OnPick', 'LMove',
                                                         "Scanner,GetScan,", 0, self.checkGraspValue(areaType, 1),
                                                         self.getIsOffsetValue("OnPick", areaType))
                    # Work--Scan--OnPlace
                    elif "OnPlace" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'OnPlace', 'LMove',
                                                         "Scanner,GetScan,", 0, self.checkGraspValue(areaType, 1),
                                                         self.getIsOffsetValue("OnPlace", areaType))
                        sqlTxtList.append(sqltxt)
                        prdid_pk = prdid_pk + 1
                    # Work--Scan--Prepare2
                    sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Prepare', 'LMove',
                                                     actionClose, 0, self.checkGraspValue(areaType, 1),
                                                     self.getIsOffsetValue("Prepare", areaType))
                    sqlTxtList.append(sqltxt)
                    prdid_pk = prdid_pk + 1
                    # Work--Scan--Out2
                    if "Out" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Out', 'LMove',
                                                         actionClose, 0, self.checkGraspValue(areaType, 1),
                                                         self.getIsOffsetValue("Out", areaType))
                        sqlTxtList.append(sqltxt)
                        prdid_pk = prdid_pk + 1
                    # Work--Scan--Turn2
                    if "Turn" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Turn', 'LMove',
                                                         actionClose, 0, self.checkGraspValue(areaType, 1),
                                                         self.getIsOffsetValue("Turn", areaType))
                        sqlTxtList.append(sqltxt)
                        prdid_pk = prdid_pk + 1
                    # Work--Scan--Base2
                    sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Base', ('JMove' if "Turn" in pose else 'LMove'),
                                                     actionClose, 1, self.checkGraspValue(areaType, 1),
                                                     self.getIsOffsetValue("Base", areaType))
                    sqlTxtList.append(sqltxt)
                    # endregion
                else:
                    prdid_pk = 0
                    sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Base', 'JMove',
                                                     actionOpen, 1, self.checkGraspValue(areaType, 0),
                                                     self.getIsOffsetValue("Base", areaType))
                    sqlTxtList.append(sqltxt)
                # endregion

                # region t_process Safe 流程处理
                prdid_pk = 0
                # Safe--On
                if "On" in pose:
                    sqltxt = self.editSqlTextProcess('Safe', areaData["areaName"], prdid_pk, 'On', 'LMove',
                                                     actionOpen, 0, self.checkGraspValue(areaType, 0),
                                                     self.getIsOffsetValue("On", areaType))
                    sqlTxtList.append(sqltxt)
                    prdid_pk = prdid_pk + 1
                # Safe--OnPlace
                elif "OnPlace" in pose:
                    sqltxt = self.editSqlTextProcess('Safe', areaData["areaName"], prdid_pk, 'OnPlace', 'LMove',
                                                     actionOpen, 0, self.checkGraspValue(areaType, 0),
                                                     self.getIsOffsetValue("OnPlace", areaType))
                    sqlTxtList.append(sqltxt)
                    prdid_pk = prdid_pk + 1
                # Safe--Prepare
                sqltxt = self.editSqlTextProcess('Safe', areaData["areaName"], prdid_pk, 'Prepare', 'LMove',
                                                 actionOpen, 0, self.checkGraspValue(areaType, 0),
                                                 self.getIsOffsetValue("Prepare", areaType))
                sqlTxtList.append(sqltxt)
                prdid_pk = prdid_pk + 1
                # Safe--Out
                if "Out" in pose:
                    sqltxt = self.editSqlTextProcess('Safe', areaData["areaName"], prdid_pk, 'Out', 'LMove',
                                                     actionOpen, 0, self.checkGraspValue(areaType, 0),
                                                     self.getIsOffsetValue("Out", areaType))
                    sqlTxtList.append(sqltxt)
                    prdid_pk = prdid_pk + 1
                # Safe--Turn
                if "Turn" in pose:
                    sqltxt = self.editSqlTextProcess('Safe', areaData["areaName"], prdid_pk, 'Turn', 'LMove',
                                                     actionOpen, 0, self.checkGraspValue(areaType, 0),
                                                     self.getIsOffsetValue("Turn", areaType))
                    sqlTxtList.append(sqltxt)
                    prdid_pk = prdid_pk + 1
                # Safe--Base
                sqltxt = self.editSqlTextProcess('Safe', areaData["areaName"], prdid_pk, 'Base', ('JMove' if "Turn" in pose else 'LMove'),
                                                 actionOpen, 1, self.checkGraspValue(areaType, 0),
                                                 self.getIsOffsetValue("Base", areaType))
                sqlTxtList.append(sqltxt)
                # endregion
                # endregion

                # region t_waypoints 表处理
                sqltxt = "DELETE FROM t_waypoints WHERE Area='%s'" % (areaData["areaName"])
                sqlTxtList.append(sqltxt)
                if areaType == "Stack":
                    for p in pose:
                        maxWaypointsPoseid = maxWaypointsPoseid + 1
                        sqltxt = "INSERT INTO t_waypoints (PoseId, Area, Pose, Description, Joints, Pos, Ori, Location) " \
                                 "VALUES (%d, '%s', '%s', '', '%s', '%s', '%s', '%s')" % (maxWaypointsPoseid,
                                 areaData.AreaName, p, safePose[0], safePose[1], safePose[2], safePose[3])
                        sqlTxtList.append(sqltxt)
                # endregion
            # endregion

            # 数据操作提交
            self.__sql.commit_many(sqlTxtList)
            return True
        except ExecuteError as err:
            raise ExecuteError(err.message_code, err.message_text)

    # 2023.02.27 nyz add
    def getWaypointsMaxPoseIdID(self):
        """
            DatabaseNewArea方法专用：获取t_waypoints表中最大PoseId
        """
        maxid = self.__sql.fetch_one("SELECT MAX(PoseId) AS maxid FROM t_waypoints")
        retV = 0
        if maxid["maxid"] != None:
            retV = int(maxid["maxid"])
        return retV

    # 2023.02.27 nyz add
    def getAreaMaxID(self):
        """
            DatabaseNewArea方法专用：获取t_areas表中最大AreaId
        """
        maxid = self.__sql.fetch_one("SELECT MAX(AreaId) AS maxid FROM t_areas")
        retV = 0
        if maxid["maxid"] != None:
            retV = int(maxid["maxid"])
        return retV

    # 2023.02.27 nyz add
    def getSafePose(self):
        """
            DatabaseNewArea方法专用：获取safe位的pose信息
        """
        pose = []
        data = self.__sql.fetch_one("SELECT * FROM t_waypoints WHERE Area = 'SAFE' AND Pose = 'Base'")
        if data["Joints"] != None:
            pose.append(data["Joints"])
        if data["Pos"] != None:
            pose.append(data["Pos"])
        if data["Ori"] != None:
            pose.append(data["Ori"])
        if data["Location"] != None:
            pose.append(data["Location"])
        return pose

    # 2023.02.27 nyz add
    @staticmethod
    def editSqlTextProcess(processType, areaName, prdId, pose, motionType, action, switch, grasp, isOffset):
        """
            DatabaseNewArea方法专用：编辑t_process表的插入sql文

            :param processType:processType
            :param areaName:areaName
            :param prdId:流程ID
            :param pose:pose
            :param motionType:motionType
            :param action:action
            :param switch:switch
            :param grasp:grasp
            :param isOffset:isOffset
        """
        txt = "INSERT INTO t_process (ProcessType, Area, ProcessId, Pose,  MotionType, VelRate, AccRate," \
              "Switch, Action, NextProcessId, Grasp, IsOffset) VALUES ('%s', '%s', %d, '%s', '%s', 50, 50, %d," \
              "'%s', %d, %d, %d)" % (processType, areaName, prdId, pose, motionType, switch, action, (prdId + 1),
            grasp, isOffset)
        return txt

    # 2023.02.27 nyz add
    @staticmethod
    def getIsOffsetValue(poses, type):
        """
            DatabaseNewArea方法专用：设置t_process表中IsOffset的默认值

            :param poses:区域pose
            :param type:区域类型
        """
        if "SWITCH" == type:
            return 0
        else:
            if poses == "On" or poses == "OnPick" or poses == "OnPlace" or poses == "Out" or poses == "Prepare":
                return 1
            else:
                return 0

    # 2023.02.27 nyz add
    @staticmethod
    def checkGraspValue(type, value):
        """
            DatabaseNewArea方法专用：设置t_process表中IsOffset的默认值

            :param value:GraspValue传入值
            :param type:区域类型
        """
        if "ROTATION" == type or "Scan" == type:
            return 1
        elif "SWITCH" in type:
            return 0
        else:
            return value
    # endregion

    ####################################################################################################################
    # region 配置信息
    def GetConfiguration(self, detail=0):
        """
            获取配置文件信息

            :param detail: 获取详细配置
            :return:
        """
        if not isinstance(detail, int):
            error_message = "'detail' must be type of integer"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_PARAMS, error_message)

        configuration = dict()
        base_configuration = {}
        robot_configuration = {}
        vehicle_configuration = {}
        camera_configuration = {}
        scanner_configuration = {}
        gripper_configuration = {}
        peripheral_configuration = {}
        detail = 0
        if detail:
            pass
        else:
            base_configuration = {"name": self.__base_name, "model": self.__base_model, "serial": self.__base_serial}
            robot_configuration = {"model": self.__robot_model}
            if self.__vehicle_enable:
                vehicle_configuration = {"model": self.__vehicle_model}
            if self.__camera_enable:
                camera_configuration = {"model": self.__camera_model}
            if self.__grip_enable:
                gripper_configuration = {"model": self.__grip_model}

            peripheral_configuration = {}
            for peripheral in self.__peripheral_group.keys():
                peripheral_configuration[peripheral] = self.__peripheral_group[peripheral]

        configuration["base"] = base_configuration
        configuration["robot"] = robot_configuration
        configuration["vehicle"] = vehicle_configuration
        configuration["gripper"] = gripper_configuration
        if camera_configuration:
            configuration["camera"] = camera_configuration
        if peripheral_configuration:
            configuration["peripherals"] = peripheral_configuration
        return configuration

    @_initialized
    def SetConfiguration(self, config):
        """
            设置配置文件信息

            :param config: 配置文件字典
            :return:
        """
        return

    def GetRobotConfiguration(self, detail=0):
        """
            获取机械臂配置信息

            :param detail: 获取详细配置
            :return:
        """
        if not isinstance(detail, int):
            error_message = "'detail' must be type of integer"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_PARAMS, error_message)

        configuration = dict()
        detail = 0
        if detail:
            pass
        else:
            configuration["axis_number"] = self.__robot_axis_number
            configuration["lower"] = self.__robot_lower
            configuration["upper"] = self.__robot_upper
            configuration["payload"] = self.__robot_payload
            configuration["com"] = self.__robot_COM
            configuration["collision"] = self.__robot_collision
            configuration["joint_velocity"] = self.__jvel
            configuration["joint_acceleration"] = self.__jacc
            configuration["line_velocity"] = self.__lvel
            configuration["line_acceleration"] = self.__lacc
        return configuration

    @_initialized
    def SetRobotConfiguration(self, config):
        """
            设置机械臂配置信息

            :param config: 配置文件字典
            :return:
        """
        return

    def GetActionDeviceConfiguration(self):
        """
            获取动作设备的相关信息

            :return:
        """
        action_configuration = dict()
        # 抓手
        gripper_action_configuration = dict()
        for action in GripperActionType.names():
            gripper_action_configuration[action] = dict()
            if action == GripperActionType.Position.name:
                gripper_action_configuration[action] = \
                    {'upper': self.__grip_upper[GripperActionType.Position.name],
                     'lower': self.__grip_lower[GripperActionType.Position.name]}
            if action == GripperActionType.Force.name:
                gripper_action_configuration[action] = \
                    {'upper': self.__grip_upper[GripperActionType.Force.name],
                     'lower': self.__grip_lower[GripperActionType.Force.name]}
        action_configuration[ActionDeviceType.Gripper.name] = gripper_action_configuration
        # 外围设备
        for peripheral in self.__peripheral_group.keys():
            peripheral_type = PeripheralType.check(self.__peripheral_group[peripheral]["type"])
            if peripheral_type == PeripheralType.Rotary:
                rotary_action_configuration = dict()
                for action in PeripheralRotaryActionType.names():
                    rotary_action_configuration[action] = dict()
                    if action == PeripheralRotaryActionType.Rotation.name:
                        rotary_action_configuration[action] = PeripheralRotaryValueType.names()
                action_configuration[peripheral] = rotary_action_configuration
            elif peripheral_type == PeripheralType.Scanner:
                scanner_action_configuration = dict()
                for action in PeripheralScannerActionType.names():
                    scanner_action_configuration[action] = dict()
                action_configuration[peripheral] = scanner_action_configuration
            elif peripheral_type == PeripheralType.PlateSite:
                plate_site_action_configuration = dict()
                for action in PeripheralPlateSiteActionType.names():
                    plate_site_action_configuration[action] = dict()
                action_configuration[peripheral] = plate_site_action_configuration
            elif peripheral_type == PeripheralType.Slider:
                slider_action_configuration = dict()
                for action in PeripheralSliderActionType.names():
                    slider_action_configuration[action] = dict()
                action_configuration[peripheral] = slider_action_configuration
        return action_configuration
    # endregion

    ####################################################################################################################
    # region 外部控制接口
    @_initialized
    def SetJointsStepping(self, steps, velocity, acceleration, block=True):
        """
            关节步进

            :param steps: 关节步数
            :param velocity: 速度
            :param acceleration: 加速度
            :param block: 是否阻塞运行
            :return:
        """
        if not isinstance(steps, list):
            error_message = "'steps' must be type of string"
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
        if not isinstance(velocity, int) and not isinstance(velocity, float):
            error_message = "'velocity' must be type of number"
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
        if not isinstance(acceleration, int) and not isinstance(acceleration, float):
            error_message = "'acceleration' must be type of number"
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
        if velocity <= 0.0 or velocity > 100.0:
            error_message = "'velocity' is out of range"
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
        if acceleration <= 0.0 or acceleration > 100.0:
            error_message = "'acceleration' is out of range"
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
        motion_vel_percent = velocity / 100
        motion_acc_percent = acceleration / 100
        if self.__base_mode != Mode.OFFLINE.value:
            if "Aubo" in self.__robot_model:
                jvel = self.__jvel * motion_vel_percent
                jacc = self.__jacc * motion_acc_percent
                waypoint = self.__robot.get_current_waypoint()
                robot_joints = list(waypoint['joint'])
                if len(steps) != len(robot_joints):
                    error_message = "'steps' is not match number of axis"
                    logger.error(error_message)
                    raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
                joints = [math.radians(steps[i]) + robot_joints[i] for i in range(0, len(robot_joints))]
                for i in range(0, len(joints)):
                    if math.radians(self.__robot_lower[i]) > joints[i] \
                            or math.radians(self.__robot_upper[i]) < joints[i]:
                        error_message = "The %s joint Out of range" % (i + 1)
                        logger.error(error_message)
                        raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
                # 设置关节最大加速度
                self.__robot.set_joint_maxvelc((jvel, jvel, jvel, jvel, jvel, jvel))
                # 设置关节最大加速度
                self.__robot.set_joint_maxacc((jacc, jacc, jacc, jacc, jacc, jacc))
                self.__robot.move_joint(tuple(joints), issync=False)
                while True:
                    time.sleep(0.2)
                    if self.__robot.get_robot_state() != RobotStatus.Running:
                        break
            else:
                error_message = "Unrecognized robot model"
                logger.error(error_message)
                raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
        else:
            pass

    @_initialized
    def SetPoseStepping(self, steps, velocity, acceleration, block=True):
        """
            末端步进

            :param steps: 末端步数
            :param velocity: 速度
            :param acceleration: 加速度
            :param block: 是否阻塞运行
            :return:
        """
        if not isinstance(steps, list):
            error_message = "'steps' must be type of string"
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
        if not isinstance(velocity, int) and not isinstance(velocity, float):
            error_message = "'velocity' must be type of number"
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
        if not isinstance(acceleration, int) and not isinstance(acceleration, float):
            error_message = "'acceleration' must be type of number"
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
        if velocity <= 0.0 or velocity > 100.0:
            error_message = "'velocity' is out of range"
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
        if acceleration <= 0.0 or acceleration > 100.0:
            error_message = "'acceleration' is out of range"
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
        motion_vel_percent = velocity / 100
        motion_acc_percent = acceleration / 100
        if self.__base_mode != Mode.OFFLINE.value:
            if "Aubo" in self.__robot_model:
                jvel = self.__jvel * motion_vel_percent
                jacc = self.__jacc * motion_acc_percent
                robot_waypoint = self.__robot.get_current_waypoint()
                normal_waypoint = self.aubo2normal(robot_waypoint)
                if len(steps) != len(normal_waypoint) and len(steps) > 4:
                    error_message = "'steps' is not match normal waypoint"
                    logger.error(error_message)
                    raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
                if not isinstance(steps[3], list) and len(steps[3]) != 3:
                    error_message = "'steps' is not match normal waypoint"
                    logger.error(error_message)
                    raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
                normal_pose = normal_waypoint['pose']
                position = [steps[i] + normal_pose[i] for i in range(len(normal_pose[:3]))]
                orientation = [steps[3][i] + normal_pose[3][i] for i in range(len(normal_pose[3]))]
                orientation = OrientationFilter(orientation)
                pose = position
                pose.append(orientation)
                waypoint = dict()
                waypoint['joint'] = normal_waypoint['joint']
                waypoint['pose'] = pose
                waypoint = self.normal2aubo(waypoint)
                calc_waypoint = self.__robot.inverse_kin(tuple(waypoint['joint']),
                                                         tuple(waypoint['pos']), tuple(waypoint['ori']))
                for i in range(0, len(calc_waypoint['joint'])):
                    if math.radians(self.__robot_lower[i]) > calc_waypoint['joint'][i] \
                            or math.radians(self.__robot_upper[i]) < calc_waypoint['joint'][i]:
                        error_message = "The %s joint Out of range" % (i + 1)
                        logger.error(error_message)
                        raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
                # 设置关节最大加速度
                self.__robot.set_joint_maxvelc((jvel, jvel, jvel, jvel, jvel, jvel))
                # 设置关节最大加速度
                self.__robot.set_joint_maxacc((jacc, jacc, jacc, jacc, jacc, jacc))
                self.__robot.move_line(tuple(calc_waypoint['joint']))
            else:
                error_message = "Unrecognized robot model"
                logger.error(error_message)
                raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
        else:
            pass
    # endregion
