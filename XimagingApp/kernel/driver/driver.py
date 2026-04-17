# -*- coding: utf-8 -*-
import copy
import datetime
import numbers
import queue
import re
import importlib
import ast
import time
import numpy

# 2024.03.29 auto teaching by NYZ start
from RobotModule.peripherals.ximaging.sopa_pipette import SopaPipette
from .autoteaching import AutoTeaching
# 2024.03.29 auto teaching by NYZ end
# 2025.08.8 auto teaching by wj start
from RobotModule.peripherals.ximaging.Inkjet_e800t import InkjetE800t
from .autoteaching import AutoTeaching
# 2025.08.8 auto teaching by wj end
from .listener import StatusListener
from .cache import Cache
from .database import Database
from .coordinator import Coordinator
from .state import State

from RobotModule.robot import defines as robot_defines
from RobotModule.vehicle import defines as vehicle_defines
from RobotModule.gripper import defines as gripper_defines

from RobotModule.peripherals import defines as peripherals_defines
from RobotModule.peripherals.ximaging.barcode_scanner import ScanCode
from RobotModule.peripherals.ximaging.bewis_sensing import BWSensing
from RobotModule.peripherals.ximaging.check_class import Check
from RobotModule.peripherals.ximaging.peripheral import Peripheral
from RobotModule.peripherals.dhmec485.DHMEC485 import DHMEC485
from RobotModule.peripherals.dhrgi485.DHRGI485 import DHRGI485
from RobotModule.peripherals.jodellerg485 import JodellERG485
from RobotModule.peripherals.ximaging.sucker_stack import SuckerStack
from RobotModule.peripherals.dhrgitcp.DHRGITCP import DHRGITCP

from RobotModule.camera import defines as camera_defines
from RobotModule.camera.Realsense.realsense_localization import RealsenseLocalization
# from RobotModule.camera.Daheng.daheng_localization import DahengLocalization

from ..ext.statelight.statelight import StateLight
from ..statesmanager import StatusManager

from ..utils.defines import *
from ..utils.configureloader import ConfigureLoader
from ..utils.mysql import *
from ..utils.tools import *

from Utils.tools import GetUUID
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
            raise AssertError(XIMAGING_ERROR_FROZEN, error_message)

        _self = args[0]
        if _self.is_initialized != INITIALIZED:
            error_message = "Driver is not initialized"
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_INIT, error_message)

        if not _self.is_available:
            error_message = "Driver is unavailable currently"
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_UNAVAILABLE, error_message)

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
    # 设备
    @property
    def camera(self):
        if self.camera_model == "Daheng":
            # return self.daheng_localize
            error_message = "Daheng camera is not supported"
            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
        else:
            return self.realsense_localize

    # endregion

    ####################################################################################################################
    def __init__(self, parent):
        self.fao = parent

        self.init_error = None

        # 相关状态
        self.is_robot_connected = False
        self.is_vehicle_connected = False
        self.is_available = True
        self.is_initialized = NO_INITIALIZED

        self.is_vehicle_estop = False
        self.is_robot_estop = False
        self.is_estop = False
        self.is_software_estop = False
        self.action_queue = queue.Queue()

        try:
            # 事件记录
            self.events = dict()
            # 配置
            self.config_loader = ConfigureLoader("config.ini")

            # update by nyz 2024.2.6 state manager
            self.__status_manager = StatusManager()
            # update by nyz 2024.2.6 state manager end

            # 数据库
            self.sql = Mysql()

            # 下装移动工具
            self.vehicle = None

            # 视觉定位
            self.realsense_localize = RealsenseLocalization()
            # self.daheng_localize = DahengLocalization()

            # 外围设备
            self.peripherals = dict()

            # region 配置文件加载
            # 基础配置
            self.base_mode = int(self.config_loader.get_config("Base", "mode"))
            self.base_name = self.config_loader.get_config("Base", "name")
            self.base_model = self.config_loader.get_config("Base", "model")
            self.base_serial = self.config_loader.get_config("Base", "serial")
            self.base_host = self.config_loader.get_config("Base", "host")
            self.base_port = int(self.config_loader.get_config("Base", "port"))
            self.base_user = self.config_loader.get_config("Base", "user")
            self.base_password = self.config_loader.get_config("Base", "password")
            self.base_db = self.config_loader.get_config("Base", "db")
            self.base_charset = self.config_loader.get_config("Base", "charset")
            # socket接口
            self.socket_flag = 1
            if self.config_loader.check_config("Base", "socket"):
                self.socket_flag = int(self.config_loader.get_config("Base", "socket"))
            # modbusTCP接口
            self.modbus_tcp = 0
            if self.config_loader.check_config("Base", "modbus_tcp"):
                self.modbus_tcp = int(self.config_loader.get_config("Base", "modbus_tcp"))

            # 上装机器人配置
            # Modify by sjhuang 20230919 TODO 临时用于机器人数据加载
            self.robot_address = ast.literal_eval(self.config_loader.get_config("ROBOT", "address"))
            self.robot_config = self.robot_address
            modelList = self.config_loader.get_config("ROBOT", "model").split('_')
            self.robot_model = ""
            self.robot_detail = ""
            if len(modelList) == 2:
                self.robot_model = modelList[0]
                self.robot_detail = modelList[1]
            else:
                self.robot_model = modelList[0]
            self.robot_collision = int(self.config_loader.get_config("ROBOT", "collision"))
            self.robot_config["collision"] = self.robot_collision
            self.robot_payload = float(self.config_loader.get_config("ROBOT", "payload"))
            self.robot_config["payload"] = self.robot_payload
            self.robot_COM = ast.literal_eval(self.config_loader.get_config("ROBOT", "com"))
            self.robot_config["com"] = self.robot_COM
            self.jvel = float(self.config_loader.get_config("ROBOT", "jvel"))
            self.robot_config["jvel"] = self.jvel
            self.jacc = float(self.config_loader.get_config("ROBOT", "jacc"))
            self.robot_config["jacc"] = self.jacc
            self.lvel = float(self.config_loader.get_config("ROBOT", "lvel"))
            self.robot_config["lvel"] = self.lvel
            self.lacc = float(self.config_loader.get_config("ROBOT", "lacc"))
            self.robot_config["lacc"] = self.lacc
            # Modify by sjhuang 20230919 end
            # Modify by sjhuang 20240301
            self.inborn_gripper = None
            if self.config_loader.check_config("ROBOT", "inborn_gripper"):
                self.inborn_gripper = self.config_loader.get_config("ROBOT", "inborn_gripper")
            self.robot_config["inborn_gripper"] = self.inborn_gripper
            # Modify by sjhuang 20240301 end
            # Add by sjhuang 20241105
            self.inborn_scan_code = None
            if self.config_loader.check_config("ROBOT", "inborn_scan_code"):
                self.inborn_scan_code = self.config_loader.get_config("ROBOT", "inborn_scan_code")
            self.robot_config["inborn_scan_code"] = self.inborn_scan_code
            # Add by sjhuang 20241105 end
            # Add by sjhuang 20240428
            self.robot_config["robot_detail"] = self.robot_detail.lower()
            # Add by sjhuang 20240428 end
            # Add by nyz 20240826
            self.robot_advance = 0
            if self.config_loader.check_config("ROBOT", "advance"):
                self.robot_advance = ast.literal_eval(self.config_loader.get_config("ROBOT", "advance"))
            # Add by nyz 20240826 end
            # endregion

            # 机械臂
            # Modify by sjhuang 20230919
            # 动态模型加载
            model = None
            for module in robot_defines.SupportedModule.Modules:
                if module == self.robot_model.lower():
                    model = module
            # 检查动态模型加载情况
            if model is None:
                error_message = "Unrecognized robot model: %s" % self.robot_model
                raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
            # 动态引入
            try:
                package = "RobotModule.robot"
                module = importlib.import_module(".%s" % model, package=package)
                self.robot = module.load(self.robot_config)
            except ModuleNotFoundError as err:
                error_message = "Could not find %s package: %s" % (model, repr(err))
                raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
            except Exception as err:
                error_message = "Load %s package failed with error: %s" \
                                % (model, repr(err))
                raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
            # Modify by sjhuang 20230919 end

            # 2023.11.14 nyz add
            # Modify by sjhuang 20240507
            rmodel = self.robot_detail.lower()
            if rmodel.strip() == "":
                rmodel = self.robot_model.lower()
            self.robot_info = self.robot.get_robot_info(rmodel)
            logger.info("robot_info:{0}".format(self.robot_info))
            # Modify by sjhuang 20240507 end
            self.robot_axis_number = int(self.robot_info["axis_number"])
            self.robot_config["euler_degree_freedom"] = int(self.robot_info["euler_degree_freedom"])
            self.robot_config["axis_number"] = self.robot_axis_number
            self.robot_lower = ast.literal_eval(self.robot_info["lower"])
            self.robot_config["lower"] = self.robot_lower
            self.robot_upper = ast.literal_eval(self.robot_info["upper"])
            self.robot_config["upper"] = self.robot_upper
            self.work_radius = self.robot_info["work_radius"]
            self.robot_config["work_radius"] = self.robot_info["work_radius"]
            self.robot_config["axis_type"] = ast.literal_eval(self.robot_info["axis_type"])

            # 末端工具配置
            self.grip_enable = int(self.config_loader.get_config("GRIPPER", "enable"))
            self.grip_model = self.config_loader.get_config("GRIPPER", "model")
            self.grip_address = ast.literal_eval(self.config_loader.get_config("GRIPPER", "address"))
            self.grip_force_induction = int(self.config_loader.get_config("GRIPPER", "force_induction"))
            self.grip_force = float(self.config_loader.get_config("GRIPPER", "force"))
            self.grip_position = ast.literal_eval(self.config_loader.get_config("GRIPPER", "position"))
            self.grip_upper = ast.literal_eval(self.config_loader.get_config("GRIPPER", "upper"))
            self.grip_lower = ast.literal_eval(self.config_loader.get_config("GRIPPER", "lower"))
            self.grip_offset = None
            if self.config_loader.check_config("GRIPPER", "offset"):
                self.grip_offset = ast.literal_eval(self.config_loader.get_config("GRIPPER", "offset"))
            self.grip_rotate = None
            if self.config_loader.check_config("GRIPPER", "rotate"):
                self.grip_rotate = ast.literal_eval(self.config_loader.get_config("GRIPPER", "rotate"))
            # force_check 不读配置了
            self.force_check = self.grip_force_induction
            self.grip_mounting_matrix = None
            if self.grip_offset is not None and self.grip_rotate is not None:
                grip_rotate_matrix = OrientationMethod.euler_matrix(self.grip_rotate["rx"],
                                                                    self.grip_rotate["ry"],
                                                                    self.grip_rotate["rz"])
                grip_offset_matrix = [[1, 0, 0, self.grip_offset["x"]], [0, 1, 0, self.grip_offset["y"]],
                                      [0, 0, 1, self.grip_offset["z"]], [0, 0, 0, 1]]
                self.grip_mounting_matrix = numpy.dot(grip_rotate_matrix, grip_offset_matrix)
                print("grip_mounting_matrix : {0}".format(self.grip_mounting_matrix))

            # Modify by sjhuang 20240301
            self.grip_velocity = None
            if self.config_loader.check_config("GRIPPER", "velocity"):
                self.grip_velocity = float(self.config_loader.get_config("GRIPPER", "velocity"))
            # Modify by sjhuang 20240301 end

            # Modify by sjhuang 20240508
            self.grip_type = GripperType.Normal
            if self.config_loader.check_config("GRIPPER", "type"):
                self.grip_type = GripperType.check(self.config_loader.get_config("GRIPPER", "type"))
            # Modify by sjhuang 20240508 end

            # Modify by sjhuang 20240513
            self.grip_init_mode = None
            if self.config_loader.check_config("GRIPPER", "init_mode"):
                self.grip_init_mode = int(self.config_loader.get_config("GRIPPER", "init_mode"))

            self.grip_init_velocity = None
            if self.config_loader.check_config("GRIPPER", "init_velocity"):
                self.grip_init_velocity = float(self.config_loader.get_config("GRIPPER", "init_velocity"))

            self.grip_init_velocity_rotary = None
            if self.config_loader.check_config("GRIPPER", "init_velocity_rotary"):
                self.grip_init_velocity_rotary = float(self.config_loader.get_config("GRIPPER", "init_velocity_rotary"))

            self.grip_velocity_rotary = None
            if self.config_loader.check_config("GRIPPER", "velocity_rotary"):
                self.grip_velocity_rotary = float(self.config_loader.get_config("GRIPPER", "velocity_rotary"))

            self.grip_force_rotary = None
            if self.config_loader.check_config("GRIPPER", "force_rotary"):
                self.grip_force_rotary = float(self.config_loader.get_config("GRIPPER", "force_rotary"))
            # Modify by sjhuang 20240513 end

            # 末端工具配置
            # Modify by sjhuang 20231025
            # 特殊模型判定
            model = None
            for module in gripper_defines.SpecialModule.Modules:
                if module in self.grip_model.lower():
                    model = module

            if model is None:
                # 动态模型加载
                for module in gripper_defines.SupportedModule.Modules:
                    if module in self.grip_model.lower():
                        model = module
                        # 检查动态模型加载情况
                        if model is None:
                            error_message = "Unrecognized gripper model: %s" % self.grip_model
                            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
                        # 动态引入
                        try:
                            logger.info("Load %s gripper from RobotModule" % model)
                            package = "RobotModule.gripper"
                            module = importlib.import_module(".%s" % model, package=package)
                            if self.grip_model.lower() == 'robotio':
                                self.grip = module.load(self.grip_address, self.robot)
                            else:
                                self.grip = module.load(self.grip_address)
                            logger.info("Succeed in loading %s gripper" % model)
                            break
                        except ModuleNotFoundError as err:
                            error_message = "Could not find %s package: %s" % (model, repr(err))
                            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
                        except Exception as err:
                            error_message = "Load %s package failed with error: %s" \
                                            % (model, repr(err))
                            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
            if model == gripper_defines.SpecialModule.INBORN:
                logger.info("Load %s gripper from RobotModule" % model)
                if hasattr(self.robot, 'grip'):
                    self.grip = self.robot.grip
                else:
                    error_message = "Robot %s do not have inborn grip" % self.robot_model
                    raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
            # Modify by sjhuang 20231025 end
            # 下装移动工具 动态加载
            self.vehicle_enable = int(self.config_loader.get_config("VEHICLE", "enable"))
            self.vehicle_model = self.config_loader.get_config("VEHICLE", "model")
            self.vehicle_needed_to_locate = int(self.config_loader.get_config("VEHICLE", "needed_to_locate"))
            self.vehicle_address = ast.literal_eval(self.config_loader.get_config("VEHICLE", "address"))
            self.vehicle_vel = float(self.config_loader.get_config("VEHICLE", "vel"))
            self.vehicle_acc = float(self.config_loader.get_config("VEHICLE", "acc"))
            self.vehicle_auto_charge = dict()
            if self.config_loader.check_config("VEHICLE", "auto_charge"):
                self.vehicle_auto_charge = ast.literal_eval(self.config_loader.get_config("VEHICLE", "auto_charge"))

            self.vehicle = None
            vehicle_module = None
            if self.vehicle_enable:
                for module in vehicle_defines.SupportedVehicleModule.Modules:
                    if module in self.vehicle_model.lower():
                        vehicle_module = module
                # 检查动态模型加载情况
                if vehicle_module is None:
                    error_message = "Unrecognized vehicle model: %s" % self.vehicle_model
                    raise AssertError(XIMAGING_ERROR_ASSERT, error_message)

                # 动态引入
                try:
                    package = "RobotModule.vehicle"
                    vehicle = importlib.import_module(".%s" % vehicle_module, package=package)
                    self.vehicle = vehicle.load()
                except ModuleNotFoundError as err:
                    error_message = "Could not find %s package: %s" % (vehicle_module, repr(err))
                    raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
                except Exception as err:
                    error_message = "Load %s package failed with error: %s" \
                                    % (vehicle_module, repr(err))
                    raise AssertError(XIMAGING_ERROR_ASSERT, error_message)

            # 摄像头配置
            self.camera_enable = int(self.config_loader.get_config("CAMERA", "enable"))
            self.camera_model = self.config_loader.get_config("CAMERA", "model")
            # 2024.1.11 camera相关偏移配置及计算  nyz update
            if self.camera_enable:
                camera_offset = ast.literal_eval(self.config_loader.get_config("CAMERA", "offset"))
                camera_rotate = ast.literal_eval(self.config_loader.get_config("CAMERA", "rotate"))
                matrix_rotate = OrientationMethod.euler_matrix(camera_rotate["rx"],
                                                               camera_rotate["ry"],
                                                               camera_rotate["rz"])
                logger.info("camera_mounting matrix_rotate : {0}".format(matrix_rotate))
                matrix_offset = [[1, 0, 0, camera_offset["x"]],
                                 [0, 1, 0, camera_offset["y"]],
                                 [0, 0, 1, camera_offset["z"]],
                                 [0, 0, 0, 1]]
                self.camera_mounting_matrix = numpy.dot(matrix_rotate, matrix_offset)
                logger.info("camera_mounting_matrix = {0}".format(self.camera_mounting_matrix))
                self.camera_align_times = 10
                self.camera_r_range = 0.8
                self.camera_p_range = 0.4
                self.camera_sleep = 2
                if self.config_loader.check_config("CAMERA", "align"):
                    align = ast.literal_eval(self.config_loader.get_config("CAMERA", "align"))
                    self.camera_align_times = align["times"]
                    self.camera_r_range = align["r_range"]
                    self.camera_p_range = align["p_range"]
                    self.camera_sleep = align["sleep"]
            else:
                self.camera_mounting_matrix = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
            # 2024.1.11 camera相关偏移配置及计算  nyz update end

            self.ranging_address = None
            if self.camera_model == "Daheng":
                self.ranging_address = ast.literal_eval(self.config_loader.get_config("CAMERA", "ranging_address"))

            self.camera_uhubctl = None
            if self.camera_model == "Realsense":
                if self.config_loader.check_config("CAMERA", "uhubctl"):
                    self.camera_uhubctl = ast.literal_eval(self.config_loader.get_config("CAMERA", "uhubctl"))

            # 外围设备
            self.peripheral_interface = ast.literal_eval(self.config_loader.get_config("PERIPHERALS", "interfaces"))
            self.peripheral_group = ast.literal_eval(self.config_loader.get_config("PERIPHERALS", "group"))

            # 状态灯
            # Add by sjhuang 20240105
            self.statelight_address = None
            if self.config_loader.check_config("STATELIGHT", "address"):
                self.statelight_address = ast.literal_eval(self.config_loader.get_config("STATELIGHT", "address"))
            self.statelight = None
            # Add by sjhuang 20240105 end

            # 连接数据库
            self.sql.initialize(host=self.base_host,
                                port=self.base_port,
                                user=self.base_user,
                                password=self.base_password,
                                db=self.base_db,
                                charset=self.base_charset)
            self.sink = Sink()
            self.sink.register_callback(self.logs_record)
            self.cache = Cache(self.sql)
            self.coordinate = Coordinator(self.sql)
            self.database = Database(self)

            # Add by sjhuang 20240605
            # 检查日志，清除60天前日志
            sql_time = self.sql.fetch_one("SELECT MIN(Timestamp) AS timestamp FROM t_logs;")['timestamp']
            # 2023.07.10 sjhuang update
            if sql_time is not None:
                before_time = datetime.datetime.now() - datetime.timedelta(days=60)
                if before_time > sql_time:
                    self.sql.commit("DELETE FROM t_logs WHERE Timestamp < '%s'" % before_time)
            # Add by sjhuang 20240605 end

            # Add by sjhuang 20240718
            # 检查事件，清除30天前事件
            sql_time = self.sql.fetch_one("SELECT MIN(Timestamp) AS timestamp FROM t_events;")['timestamp']
            before_time = datetime.datetime.now() - datetime.timedelta(days=30)
            if sql_time is not None:
                if before_time > sql_time:
                    self.sql.commit("DELETE FROM t_events WHERE Timestamp < '%s'" % before_time)
            # Add by sjhuang 20240718 end

            # Add by sjhuang 20240105
            self.state = State()

            # Modify by sjhuang 20240528
            self.motion_keeping = None
            self.motion_keeping_timestamp = time.monotonic()
            self.motion_keeping_flag = False
            # Modify by sjhuang 20240528 end

            # 2024.03.29 auto teaching by NYZ start
            self.auto_teach = AutoTeaching()
            # 2024.03.29 auto teaching by NYZ end

            # 设备监控
            self.status_listener = StatusListener(self)
            self.status_listener.start_monitor()

            logger.info("Succeed to load")
        except BaseError as err:
            self.init_error = err
            print(self.init_error.message)
        except Exception as err:
            error_message = "Load failed with %s" % repr(err)
            print(error_message)
            self.init_error = AssertError(XIMAGING_ERROR_ASSERT, error_message)

    def initialize(self, homed, forced):
        """
            初始化

            :param homed: 是否回安全位
            :param forced: 是否强制初始化
            :return:
        """
        if self.init_error is not None:
            logger.error(self.init_error.message)
            raise self.init_error

        if not isinstance(homed, int):
            error_message = "'homed' must be type of integer"
            logger.error(error_message)
            raise ParamError(XIMAGING_ERROR_PARAMS, error_message)
        if not isinstance(forced, int):
            error_message = "'forced' must be type of integer"
            logger.error(error_message)
            raise ParamError(XIMAGING_ERROR_PARAMS, error_message)

        if self.is_initialized == NO_INITIALIZED or forced:
            self.is_initialized = INITIALIZING
            try:
                logger.info("Start to loading..")
                # Add by sjhuang 20240617
                # 清除事件
                self.events.clear()
                # Add by sjhuang 20240617 end

                # 仿真模式
                if self.base_mode == OFFLINE:
                    logger.info("Initializing in OFFLINE mode")
                    self.is_vehicle_connected = True
                    self.is_robot_connected = True
                else:
                    logger.info("Initializing in ONLINE mode")
                    # 连接循环
                    if self.vehicle_enable:
                        if not self.is_vehicle_connected:
                            try:
                                self.vehicle.initialize(self.vehicle_address, self.vehicle_model)
                                logger.info("Connect vehicle %s with address: %s"
                                            % (self.vehicle_model, self.vehicle_address))
                                self.is_vehicle_connected = True
                            except vehicle_defines.VehicleError as err:
                                error_message = "Connect vehicle %s failed with error: %s" \
                                                % (self.vehicle_model, err.message)
                                logger.error(error_message)
                                raise ExecuteError(XIMAGING_ERROR_INIT, error_message)
                    else:
                        self.is_vehicle_connected = True

                    if not self.is_robot_connected:
                        if self.vehicle_enable and self.is_vehicle_connected:
                            if self.get_vehicle_emergency():
                                error_message = "Wait for vehicle emergency stop reset"
                                logger.warning(error_message)
                                raise ExecuteError(XIMAGING_ERROR_INIT, error_message)
                            # 加载下装移动设备
                            self.load_vehicle()
                        try:
                            if not self.robot.connected:
                                logger.info("Connecting Robot")
                                self.robot.connect()
                            # 加载机器人
                            self.load_robot()
                            # 设置坐标系
                            if callable(getattr(self.robot, 'set_coordinate', None)):
                                coordinate = self.coordinate.get_coordinate("Base")
                                name = coordinate["Name"]
                                coord_type = CoordType.check(coordinate["CoordType"])
                                pos = ast.literal_eval(coordinate["Pos"])
                                ori = ast.literal_eval(coordinate["Ori"])
                                self.robot.set_coordinate({"name": name, "coord_type": coord_type,
                                                           "pos": pos, "ori": ori})
                                logger.info("Set coordinate")
                            # 初始化成功
                            self.is_robot_connected = True
                        except robot_defines.RobotError as err:
                            error_message = "Connect Robot failed with error: %s" % err.message
                            logger.error(error_message)
                            # 清理机械臂加载错误
                            self.robot.reset_event()
                            raise ExecuteError(XIMAGING_ERROR_INIT, error_message)
                    # 加载外围设备
                    self.load_peripherals()
                    # 加载抓手
                    self.load_grip()
                    # 加载标签定位
                    self.load_camera()
                # Add by sjhuang 20240105
                # 状态灯初始化
                if self.statelight_address is not None:
                    try:
                        self.statelight = StateLight(self.statelight_address, self.base_mode)
                        self.statelight.initialize()
                        self.state.set_state_light(self.statelight)
                    except BaseError as err:
                        logger.warning("Load default State Light failed, %s" % repr(err))
                    except Exception as err:
                        logger.warning("Load default State Light failed with unknow error %s" % repr(err))
                else:
                    if hasattr(self.robot, 'statelight'):
                        self.statelight = self.robot.statelight
                # Add by sjhuang 20240105 end
                # 到初始位
                if homed:
                    # 初始化机械臂
                    self.__robot_to_safe()
                    self.__vehicle_home()
                    logger.info("Go to SAFE area")
                    safe_area_data = self.sql.fetch_one("SELECT * FROM t_areas WHERE AreaName='%s'" % self.SAFE_AREA)
                    if safe_area_data is not None:
                        self.__exec_process(self.SAFE_AREA, ProcessType.Safe)
                        logger.info("Go to SAFE area successfully")
                    else:
                        logger.info("Unable to find SAFE Area")
                else:
                    # 检查机械臂校准状态
                    if hasattr(self.robot, 'is_calibrated'):
                        if not self.robot.is_calibrated:
                            event = {'type': robot_defines.RobotErrorType.RobotError_NotCalibration,
                                     'content': 'Robot %s is not calibration' % self.robot_model}
                            self.robot_callback(event)
                    # 检查下装移动工具回零状态
                    if self.vehicle_enable:
                        if hasattr(self.vehicle, 'is_homed') and not self.vehicle.is_homed:
                            event = {'type': vehicle_defines.VehicleErrorType.VehicleError_NotHomed,
                                     'content': 'Vehicle %s is not homed' % self.vehicle_model}
                            self.vehicle_callback(event)
            except BaseError as err:
                self.is_initialized = NO_INITIALIZED
                raise err
            except Exception as err:
                self.is_initialized = NO_INITIALIZED
                error_message = "Unknown error: %s" % repr(err)
                logger.error(error_message)
                raise ExecuteError(XIMAGING_ERROR_INIT, error_message)
            else:
                self.is_initialized = INITIALIZED
                logger.info("Succeed to initialization")

    def finalize(self):
        """
            结束

            :return:
        """
        if self.is_initialized == INITIALIZED:
            # 仿真模式
            if self.base_mode == OFFLINE:
                self.is_vehicle_connected = False
                self.is_robot_connected = False
                self.is_initialized = NO_INITIALIZED
                return

            # 断开抓手连接
            self.unload_grip()
            # 断开定位识别
            self.unload_camera()
            # 断开外围设备连接
            self.unload_peripherals()
            # 断开机械臂连接
            self.unload_robot()
            # 断开下装移动工具连接
            self.unload_vehicle()

            self.is_initialized = NO_INITIALIZED
        # 断开数据库连接
        self.sql.close()

    # region 加载设备与卸载设备
    def load_robot(self):
        """
            加载上装机械臂

            :return:
        """
        logger.info("Loading Robot")
        # Modify by sjhuang 20230919
        self.robot.robot_startup()
        # 设置机械臂末端最大加速度(m/s)
        self.robot.set_line_acc(self.jacc)
        # 获取机械臂末端最大线速度(m/s)
        self.robot.set_line_vel(self.jvel)
        # 设置关节最大加速度
        self.robot.set_joint_acc(self.jacc)
        # 设置关节最大速度
        self.robot.set_joint_vel(self.jvel)
        logger.info("Robot Setup velocity and acceleration")
        # 设置状态回调
        self.robot.enable_robot_event()
        self.robot.robot_register_callback(self.robot_callback)
        logger.info("Robot Startup")

    def unload_robot(self):
        """
            卸载机械臂

            :return:
        """
        try:
            if self.is_robot_connected:
                self.robot.disconnect()
                self.is_robot_connected = False
        except Exception as err:
            logger.info("Disconnect Robot failed with error: %s" % str(err))

    def load_vehicle(self):
        """
            加载下装移动工具

            :return:
        """
        logger.info("Loading Vehicle")
        # 清除当前定位信息
        self.__clear_cur_location_offset()
        # Add by sjhuang 20240617
        # 设置状态回调
        self.vehicle.enable_vehicle_event()
        self.vehicle.vehicle_register_callback(self.vehicle_callback)
        # Add by sjhuang 20240617 end
        logger.info("Vehicle Startup")

    def unload_vehicle(self):
        """
            卸载下装移动工具

            :return:
        """
        try:
            if self.is_vehicle_connected:
                if self.vehicle_enable:
                    self.vehicle.finalize()
                self.is_vehicle_connected = False
        except Exception as err:
            logger.info("Disconnect vehicle failed with error: %s" % str(err))

    def load_grip(self):
        """
            加载抓手

            :return:
        """
        try:
            logger.info("Loading EOAT")
            if self.grip_enable:
                # Initiaize
                self.grip.initialize(velocity=self.grip_init_velocity,
                                     velocity_rotary=self.grip_init_velocity_rotary)
                # Set gripper force
                self.grip.set_gripper_force(self.grip_force)
                if self.grip_type == GripperType.Rotary:
                    if self.grip_force_rotary is not None:
                        self.grip.set_rotary_force(self.grip_force_rotary)
                # Set gripper velocity
                if self.grip_velocity is not None:
                    self.grip.set_gripper_velocity(self.grip_velocity)
                if self.grip_type == GripperType.Rotary:
                    if self.grip_velocity_rotary is not None:
                        self.grip.set_rotary_velocity(self.grip_velocity_rotary)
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
        if self.grip_enable:
            self.grip.finalize()

    def switch_gripper(self, index):
        self.unload_grip()

        if index == 0:
            self.grip_enable = 0
            return
        #########################################
        gripper = "GRIPPER" + str(index)
        # 末端工具配置
        self.grip_enable = 1
        self.grip_model = self.config_loader.get_config(gripper, "model")
        self.grip_address = ast.literal_eval(self.config_loader.get_config(gripper, "address"))
        self.grip_force_induction = int(self.config_loader.get_config(gripper, "force_induction"))
        self.grip_force = float(self.config_loader.get_config(gripper, "force"))
        self.grip_position = ast.literal_eval(self.config_loader.get_config(gripper, "position"))
        self.grip_upper = ast.literal_eval(self.config_loader.get_config(gripper, "upper"))
        self.grip_lower = ast.literal_eval(self.config_loader.get_config(gripper, "lower"))
        self.grip_offset = None
        if self.config_loader.check_config(gripper, "offset"):
            self.grip_offset = ast.literal_eval(self.config_loader.get_config(gripper, "offset"))
        self.grip_rotate = None
        if self.config_loader.check_config(gripper, "rotate"):
            self.grip_rotate = ast.literal_eval(self.config_loader.get_config(gripper, "rotate"))
        self.grip_velocity = None
        if self.config_loader.check_config(gripper, "velocity"):
            self.grip_velocity = float(self.config_loader.get_config(gripper, "velocity"))
        self.grip_type = GripperType.Normal
        if self.config_loader.check_config(gripper, "type"):
            self.grip_type = GripperType.check(self.config_loader.get_config(gripper, "type"))
        self.grip_init_mode = None
        if self.config_loader.check_config(gripper, "init_mode"):
            self.grip_init_mode = int(self.config_loader.get_config(gripper, "init_mode"))
        self.grip_init_velocity = None
        if self.config_loader.check_config(gripper, "init_velocity"):
            self.grip_init_velocity = float(self.config_loader.get_config(gripper, "init_velocity"))
        self.grip_init_velocity_rotary = None
        if self.config_loader.check_config(gripper, "init_velocity_rotary"):
            self.grip_init_velocity_rotary = float(self.config_loader.get_config(gripper, "init_velocity_rotary"))
        self.grip_velocity_rotary = None
        if self.config_loader.check_config(gripper, "velocity_rotary"):
            self.grip_velocity_rotary = float(self.config_loader.get_config(gripper, "velocity_rotary"))
        self.grip_force_rotary = None
        if self.config_loader.check_config(gripper, "force_rotary"):
            self.grip_force_rotary = float(self.config_loader.get_config(gripper, "force_rotary"))

        # 特殊模型判定
        model = None
        for module in gripper_defines.SpecialModule.Modules:
            if module in self.grip_model.lower():
                model = module
        if model is None:
            # 动态模型加载
            for module in gripper_defines.SupportedModule.Modules:
                if module in self.grip_model.lower():
                    model = module
                    # 检查动态模型加载情况
                    if model is None:
                        error_message = "Unrecognized gripper model: %s" % self.grip_model
                        raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
                    # 动态引入
                    try:
                        logger.info("Load %s gripper from RobotModule" % model)
                        package = "RobotModule.gripper"
                        module = importlib.import_module(".%s" % model, package=package)
                        if self.grip_model.lower() == 'robotio':
                            self.grip = module.load(self.grip_address, self.robot)
                        else:
                            self.grip = module.load(self.grip_address)
                        logger.info("Succeed in loading %s gripper" % model)
                        break
                    except ModuleNotFoundError as err:
                        error_message = "Could not find %s package: %s" % (model, repr(err))
                        raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
                    except Exception as err:
                        error_message = "Load %s package failed with error: %s" \
                                        % (model, repr(err))
                        raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
        #########################################
        self.load_grip()

    def load_peripherals(self):
        """
            加载外围设备

            :return:
        """
        try:
            logger.info("Loading Peripherals")
            for name in self.peripheral_interface.keys():
                if name not in self.peripherals.keys():
                    interface_class = self.peripheral_interface[name]["class"]  # 实例类名称
                    enable = int(self.peripheral_interface[name]["enable"])  # 使能情况
                    model = self.peripheral_interface[name]["model"]  # 通讯模式
                    address = self.peripheral_interface[name]["address"]  # 通讯地址信息
                    logger.info("Loading Peripheral: %s with %s, %s, %s" % (interface_class, enable, model, address))
                    if interface_class == PeripheralClassType.Peripheral.name:
                        interface = Peripheral(self)
                        interface.initialize(model, address, enable)
                        # 设置状态回调
                        interface.enable_peripheral_event()
                        interface.peripheral_register_callback(name, self.peripherals_callback)
                        self.peripherals[name] = interface
                    if interface_class == PeripheralClassType.ScanCode.name:
                        interface = ScanCode()
                        if 'working_type' in self.peripheral_interface[name]:
                            working_type = int(self.peripheral_interface[name]["working_type"])  # 主被动扫码模式
                            interface.initialize(model, address, working_type=working_type, mode=enable)
                        else:
                            interface.initialize(model, address, mode=enable)
                        # 设置状态回调
                        interface.enable_peripheral_event()
                        interface.peripheral_register_callback(name, self.peripherals_callback)
                        self.peripherals[name] = interface
                    if interface_class == PeripheralClassType.SopaPipette.name:
                        interface = SopaPipette(address["port"], baudrate=int(address["baudrate"]))
                        interface.initialize(enable=enable)
                        self.peripherals[name] = interface
                    # 2025.08.8 auto teaching by wj start
                    if interface_class == PeripheralClassType.InkjetE800t.name:
                        interface = InkjetE800t(address["port"], baudrate=int(address["baudrate"]))
                        interface.initialize(enable=enable)
                        self.peripherals[name] = interface
                    # 2025.08.8 auto teaching by wj end
                    if interface_class == PeripheralClassType.SuckerStack.name:
                        count = None
                        opt_start = None
                        opt_end = None
                        if 'count' in self.peripheral_interface[name]:
                            count = int(self.peripheral_interface[name]["count"])
                        if 'opt_start' in self.peripheral_interface[name]:
                            opt_start = int(self.peripheral_interface[name]["opt_start"])
                        if 'opt_end' in self.peripheral_interface[name]:
                            opt_end = int(self.peripheral_interface[name]["opt_end"])
                        interface = SuckerStack(address, count)
                        interface.initialize(opt_start, opt_end)
                        interface.peripheral_register_callback(name, self.peripherals_callback)
                        self.peripherals[name] = interface
                        # if 'error_adr' in self.peripheral_interface[name]:
                        #     error_adr = int(self.peripheral_interface[name]["error_adr"])
                        # if 'reset_error' in self.peripheral_interface[name]:
                        #     reset_error = int(self.peripheral_interface[name]["reset_error"])
                        # interface.initialize(count, opt_start, opt_end, error_adr, reset_error)
                    if interface_class == PeripheralClassType.BWSensing.name:
                        interface = BWSensing()
                        interface.initialize(model, address, enable)
                        # 设置状态回调
                        interface.enable_peripheral_event()
                        interface.peripheral_register_callback(name, self.peripherals_callback)
                        self.peripherals[name] = interface
                    # 2024.07.08 check class by nyz add
                    if interface_class == PeripheralClassType.Check.name:
                        interface = Check()
                        interface.initialize(model, address)
                        # 设置状态回调
                        interface.enable_peripheral_event()
                        interface.peripheral_register_callback(name, self.peripherals_callback)
                        self.peripherals[name] = interface
                    # 2023.07.08 check class by nyz add end
                    if interface_class == PeripheralClassType.DHMCE.name:
                        interface = DHMEC485(0, address, None)
                        interface.initialize(enable=enable)
                        while True:
                            gripper_status = interface.get_gripper_initialize_status()
                            if gripper_status == 0x01:
                                break
                            time.sleep(0.1)
                        # 设置状态回调
                        interface.enable_peripheral_event()
                        interface.peripheral_register_callback(name, self.peripherals_callback)
                        self.peripherals[name] = interface
                    if interface_class == PeripheralClassType.DHRGI.name:
                        velocity = None
                        if 'init_velocity' in self.peripheral_interface[name]:
                            velocity = int(self.peripheral_interface[name]["init_velocity"])  # 抓手速度
                        velocity_rotary = None
                        if 'init_velocity_rotary' in self.peripheral_interface[name]:
                            velocity_rotary = int(self.peripheral_interface[name]["init_velocity_rotary"])  # 旋转速度
                        interface = DHRGI485(0, address, None)
                        interface.initialize(enable=enable, velocity=velocity, velocity_rotary=velocity_rotary)
                        # 设置状态回调
                        interface.enable_peripheral_event()
                        interface.peripheral_register_callback(name, self.peripherals_callback)
                        self.peripherals[name] = interface
                    if interface_class == PeripheralClassType.JodellERG.name:
                        velocity = None
                        if 'init_velocity' in self.peripheral_interface[name]:
                            velocity = int(self.peripheral_interface[name]["init_velocity"])  # 抓手速度
                        velocity_rotary = None
                        if 'init_velocity_rotary' in self.peripheral_interface[name]:
                            velocity_rotary = int(self.peripheral_interface[name]["init_velocity_rotary"])  # 旋转速度
                        interface = JodellERG485(0, address, None)
                        interface.initialize(enable=enable, velocity=velocity, velocity_rotary=velocity_rotary)
                        # 设置状态回调
                        interface.enable_peripheral_event()
                        interface.peripheral_register_callback(name, self.peripherals_callback)
                        self.peripherals[name] = interface
                    # Add by sjhuang 20241105
                    if interface_class == PeripheralClassType.InbornScanCode.name:
                        if 'working_type' in self.peripheral_interface[name]:
                            working_type = int(self.peripheral_interface[name]["working_type"])
                            if not working_type:    # 挂载在机械臂的扫码器不支持被动扫码模式
                                error_message = "Inborn scanner is not supported passive working type"
                                raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
                        if hasattr(self.robot, 'scan_code'):
                            interface = self.robot.scan_code
                            interface.initialize()
                        else:
                            error_message = "Robot %s do not have inborn scan code" % self.robot_model
                            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
                        # 设置状态回调
                        interface.enable_peripheral_event()
                        interface.peripheral_register_callback(name, self.peripherals_callback)
                        self.peripherals[name] = interface
                    # Add by sjhuang 20241105 end
                    # Add by sjhuang 20250326
                    if interface_class == PeripheralClassType.DHRGITCP.name:
                        velocity = None
                        if 'init_velocity' in self.peripheral_interface[name]:
                            velocity = int(self.peripheral_interface[name]["init_velocity"])  # 抓手速度
                        velocity_rotary = None
                        if 'init_velocity_rotary' in self.peripheral_interface[name]:
                            velocity_rotary = int(self.peripheral_interface[name]["init_velocity_rotary"])  # 旋转速度
                        interface = DHRGITCP(0, address, None)
                        interface.initialize(enable=enable, velocity=velocity, velocity_rotary=velocity_rotary)
                        # 设置状态回调
                        interface.enable_peripheral_event()
                        interface.peripheral_register_callback(name, self.peripherals_callback)
                        self.peripherals[name] = interface
                    # Add by sjhuang 20250326 end
            for peripheral in self.peripheral_group.keys():
                interface = self.peripherals[self.peripheral_group[peripheral]["interface"]]
                peripheral_type = PeripheralType.check(self.peripheral_group[peripheral]["type"])  # 检查类型
                # 转板位
                if peripheral_type == PeripheralType.Rotary:
                    self.__peripheral_rotation(peripheral, PeripheralRotaryActionType.Home, None)
                    self.__peripheral_rotation(peripheral, PeripheralRotaryActionType.RotationAsync,
                                               PeripheralRotaryValueType.Forward0)
                # 2024.07.08 check class by nyz add
                if peripheral_type == PeripheralType.Check:
                    interface.load_map_robot(self.peripheral_group[peripheral]["map"], self.robot)
                # 2023.07.08 check class by nyz add end
                # 扫码枪
                if peripheral_type == PeripheralType.Scanner:
                    pass
                if peripheral_type == PeripheralType.SopaPipette:
                    pass
                # 2025.08.8 auto teaching by wj start
                if peripheral_type == PeripheralType.InkjetE800t:
                    pass
                # 2025.08.8 auto teaching by wj end
                # 带定位装置板位
                if peripheral_type == PeripheralType.PlateSite:
                    interface.home(self.peripheral_group[peripheral]["id"])
                # 导轨板位
                if peripheral_type == PeripheralType.Slider:
                    interface.home(self.peripheral_group[peripheral]["id"])
                    have_lock = self.peripheral_group[peripheral]["have_lock"]
                    if have_lock:
                        if "lock_interface" in self.peripheral_group[peripheral].keys():
                            lock_interface = self.peripherals[self.peripheral_group[peripheral]["lock_interface"]]
                            lock_interface.home(self.peripheral_group[peripheral]["lock_id"])
                        else:
                            interface.home(self.peripheral_group[peripheral]["lock_id"])
                # 推杆移液枪
                if peripheral_type == PeripheralType.DHMCEPipette:
                    interface.set_gripper_velocity(int(self.peripheral_group[peripheral]["init_velocity"]))
                # 旋转夹爪
                if peripheral_type == PeripheralType.RGI:
                    interface.set_gripper_velocity(int(self.peripheral_group[peripheral]["velocity"]))
                    interface.set_rotary_velocity(int(self.peripheral_group[peripheral]["velocity_rotary"]))
                    interface.set_gripper_force(int(self.peripheral_group[peripheral]["force"]))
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
        for name in self.peripherals.keys():
            self.peripherals[name].finalize()
        self.peripherals.clear()

    def load_camera(self):
        """
            加载标签识别

            :return:
        """
        try:
            logger.info("Loading camera")
            if self.camera_model == "Realsense":
                if not self.camera.is_connected:
                    self.camera.initialize(self.camera_enable, self.sql, uhubctl=self.camera_uhubctl)
            if self.camera_model == "Daheng":
                if not self.camera.is_connected:
                    self.camera.initialize(self.camera_enable, self.ranging_address, self.sql)
            logger.info("Camera startup successfully")
        except Exception as err:
            error_message = "Camera startup error: %s" % repr(err)
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_INIT, error_message)

    def unload_camera(self):
        """
            卸载标签识别

            :return:
        """
        if self.camera_model == "Realsense":
            if self.camera.is_connected:
                self.camera.finalize()
        if self.camera_model == "Daheng":
            if self.camera.is_connected:
                self.camera.finalize()

    # endregion

    def __robot_to_safe(self, forced=False):
        """
            机械臂回安全位

            :param forced: 强制校准

            :return:
        """
        if forced or (hasattr(self.robot, 'is_calibrated') and not self.robot.is_calibrated):
            # 机械臂校准
            self.robot.calibrate()
            # 清除位置记录
            self.cache.set_process_type(ProcessType.Safe)
            self.cache.set_pose("SAFE", "Base")
            self.cache.set_switch(1)
            self.cache.set_process_id(0)
            self.cache.set_eoat("DEFAULT")
            # 清除事件
            for key in list(self.events.keys()):
                if self.events[key].code in robot_defines.RobotErrorType.SpecialError:
                    self.events.pop(key)
            time.sleep(0.5)
            # 检查机械臂校准状态
            if hasattr(self.robot, 'is_calibrated'):
                if not self.robot.is_calibrated:
                    event = {'type': robot_defines.RobotErrorType.RobotError_NotCalibration,
                             'content': 'Robot %s is not calibration' % self.robot_model}
                    self.robot_callback(event)
        else:
            logger.info("Robot returning to safe area")
            while True:
                self.__loop_check(inited=False)
                if self.cache.get_area() != self.SAFE_AREA:
                    if self.cache.get_switch():
                        break
                    else:
                        self.__exec_process(self.cache.get_area(), ProcessType.Safe, vehicle=False)
                else:
                    break
                time.sleep(0.01)
            logger.info("Robot return to safe area successfully")

    def __vehicle_home(self):
        """
            下装移动工具回安全位

            :return:
        """
        logger.info("Vehicle homing")
        if self.base_mode != OFFLINE and self.vehicle_enable:
            # 2023.01.19 nyz update
            # if self.vehicle_model == "SEER":
            #     if self.seer.GetReloc() != RELOC_STATUS_SUCCESS:
            #         error_message = "Vehicle is not relocated."
            #         logger.error(error_message)
            #         raise ExecuteError(XIMAGING_ERROR_INIT, error_message)
            #     else:
            #         logger.info("Vehicle is relocated.")
            # else:
            #     self.vehicle.servo_zero()
            self.vehicle.vehicle_home()
            for key in list(self.events.keys()):
                if self.events[key].code in vehicle_defines.VehicleErrorType.SpecialError:
                    self.events.pop(key)
            time.sleep(0.5)
            # 检查下装移动工具回零状态
            if hasattr(self.vehicle, 'is_homed') and not self.vehicle.is_homed:
                event = {'type': vehicle_defines.VehicleErrorType.VehicleError_NotHomed,
                         'content': 'Vehicle %s is not homed' % self.vehicle_model}
                self.vehicle_callback(event)
            # 2023.01.19 nyz update end
        else:
            time.sleep(1)
        logger.info("Vehicle homing successfully")

    ####################################################################################################################
    # region 条件检查
    def grip_status_check(self):
        self.__grip_status_check()

    def __grip_status_check(self):
        """
            抓手状态检查

            :return:
        """
        if self.cache.get_grip() == GripStatus.InHand:
            error_message = "Unable to execute this operation when gripper grabs an object"
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)

    def __link_check(self):
        """
            捷径检查

            :return:
        """
        # 获取当前工作区域
        area = self.cache.get_area()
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
        # Modify by sjhuang 20240603
        area_data = self.sql.fetch_all("SELECT * FROM t_areas WHERE EOAT='%s' AND AreaName='%s'"
                                       % (self.cache.get_eoat(), area))
        if area_data is not None:
            return area

        alias_data = self.sql.fetch_all("SELECT * FROM t_areas WHERE EOAT='%s' AND Alias='%s'"
                                        % (self.cache.get_eoat(), area))
        if alias_data is not None:
            for data in alias_data:
                if area == data["Alias"]:
                    return data["AreaName"]

        error_message = "Unrecognized area: %s" % area
        logger.error(error_message)
        raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
        # Modify by sjhuang 20240603 end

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
        area_data = self.sql.fetch_all("SELECT * FROM t_areas")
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
        try:
            if inited:
                if self.is_initialized != INITIALIZED:
                    error_message = "Driver is not initialized"
                    logger.error(error_message)
                    raise AssertError(XIMAGING_ERROR_INIT, error_message)
            if not self.is_robot_connected:
                error_message = "Robot is not connected"
                logger.error(error_message)
                raise AssertError(XIMAGING_ERROR_INIT, error_message)
            if not self.is_vehicle_connected:
                error_message = "Vehicle is not connected"
                logger.error(error_message)
                raise AssertError(XIMAGING_ERROR_INIT, error_message)
            if self.is_estop:
                error_message = "Emergency stop, wait for startup"
                logger.error(error_message)
                raise AssertError(XIMAGING_ERROR_ESTOP, error_message)
            if self.is_software_estop:
                error_message = "Software Emergency stop"
                logger.error(error_message)
                raise AssertError(XIMAGING_ERROR_ESTOP, error_message)

            # Check Robot event
            try:
                self.robot.check_event()
            except robot_defines.RobotError as err:
                logger.error(err.message)
                raise AssertError(XIMAGING_ERROR_EXECUTE, err.message)

            # Check Vehicle event
            if self.vehicle_enable:
                try:
                    self.vehicle.check_event()
                except vehicle_defines.VehicleError as err:
                    logger.error(err.message)
                    raise AssertError(XIMAGING_ERROR_EXECUTE, err.message)

            # Check Peripherals event
            for name in self.peripherals.keys():
                try:
                    interface = self.peripherals[name]
                    interface.check_event()
                except peripherals_defines.PeripheralError as err:
                    logger.error(err.message)
                    raise AssertError(XIMAGING_ERROR_EXECUTE, err.message)

            # Check event
            if self.events:
                error_message = "Something wrong in events"
                logger.error(error_message)
                raise AssertError(XIMAGING_ERROR_EXECUTE, error_message)
        except BaseError as err:
            self.emergency_stop()
            raise err
        except Exception as err:
            self.emergency_stop()
            raise AssertError(XIMAGING_ERROR_EXECUTE, "Something wrong in loop check: %s" % str(err))

    def __is_link(self, target=None):
        """
            检查该位置是否有捷径路线

            :return:
        """
        area = self.cache.get_area()
        pose = self.cache.get_pose()
        process_type = self.cache.get_process_type()
        process_id = self.cache.get_process_id()
        # 正向查询
        if target is not None:
            link_from_data = self.sql.fetch_one("SELECT * FROM t_links "
                                                "WHERE AreaFrom='%s' AND PoseFrom='%s' AND AreaTo='%s'"
                                                % (area, pose, target))
        else:
            link_from_data = self.sql.fetch_one("SELECT * FROM t_links "
                                                "WHERE AreaFrom='%s' AND PoseFrom='%s';" % (area, pose))
        if link_from_data is not None:
            process_data = self.sql.fetch_all("SELECT * FROM t_process "
                                              "WHERE Area='%s' AND Pose='%s' AND ProcessType='%s';"
                                              % (area, pose, process_type.name))
            if process_data is None:
                return False
            # 获取所有流程
            # Modify by sjhuang 20240603
            processes = dict()
            for index in range(len(process_data)):
                process = Process(process_data[index])
                processes[process.process_id] = process
            # 查询后半段有捷径的动作与当前流程的接续匹配
            max_process_id = max(list(processes.keys()))
            if processes[max_process_id].next_process_id == process_id:
                return True
            # Modify by sjhuang 20240603 end
        # 反向查询
        if target is not None:
            link_to_data = self.sql.fetch_one("SELECT * FROM t_links "
                                              "WHERE AreaTo='%s' AND PoseTo='%s' AND AreaFrom='%s'"
                                              % (area, pose, target))
        else:
            link_to_data = self.sql.fetch_one("SELECT * FROM t_links WHERE AreaTo='%s' AND PoseTo='%s';"
                                              % (area, pose))
        if link_to_data is not None:
            process_data = self.sql.fetch_all("SELECT * FROM t_process "
                                              "WHERE Area='%s' AND Pose='%s' AND ProcessType='%s';"
                                              % (area, pose, process_type.name))
            if process_data is None:
                return False
            # 获取所有流程
            # Modify by sjhuang 20240603
            processes = dict()
            for index in range(len(process_data)):
                process = Process(process_data[index])
                processes[process.process_id] = process
            # 查询后半段有捷径的动作与当前流程的接续匹配
            max_process_id = max(list(processes.keys()))
            if processes[max_process_id].next_process_id == process_id:
                return True
            # Modify by sjhuang 20240603 end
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
                if pose not in ast.literal_eval(areas[key_area]["Poses"]):
                    error_message = "Area %s is not support. missing key pose %s" % pose
                    logger.error(error_message)
                    raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

        key_poses = dict()
        for pose in poses:
            key_waypoints = dict()
            for key_area in key_areas:
                waypoint_data = self.sql.fetch_all(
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
        calc = []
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
            calc.append(source[i] * k0 + target[i] * k1)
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
        area_data = self.sql.fetch_all("SELECT * FROM t_areas %s" % area_sql)
        if area_data is None:
            return areas
        # for area in areas:
        for area in area_data:
            areas[area["AreaName"]] = area
        return areas

    def __get_area_type(self, area):
        """
            获取区域的类型

            :param area: 区域名称
            :return:
        """
        area_data = self.sql.fetch_one("SELECT * FROM t_areas WHERE AreaName='%s';" % area)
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
        area_data = self.sql.fetch_one("SELECT * FROM t_areas WHERE AreaName='%s';" % area)
        if area_data is None:
            error_message = "Unable to find area %s when getting area rotation" % area
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
        return RotationType.check(area_data["Rotation"])

    def __get_link(self, area):
        """
            获取捷径

            :param area: 捷径关联的工作区域

            :return:
        """
        # 正向查询
        link_from_data = self.sql.fetch_one("SELECT * FROM t_links "
                                            "WHERE AreaFrom='%s' AND PoseFrom='%s' AND AreaTo='%s'"
                                            % (self.cache.get_area(), self.cache.get_pose(), area))
        if link_from_data is not None:
            return link_from_data, LinkDirectionType.FORWARD
        # 反向查询
        link_to_data = self.sql.fetch_one("SELECT * FROM t_links WHERE AreaTo='%s' AND PoseTo='%s' AND AreaFrom='%s'"
                                          % (self.cache.get_area(), self.cache.get_pose(), area))
        if link_to_data is not None:
            return link_to_data, LinkDirectionType.REVERSE
        # 正反都无法查询到，则表示当前无捷径
        return None, None

    def __get_peripheral_rotary(self):
        """
            获取外围设备中的转板装置
        """
        for peripheral in self.peripheral_group.keys():
            peripheral_type = PeripheralType.check(self.peripheral_group[peripheral]["type"])
            if peripheral_type == PeripheralType.Rotary:
                return peripheral
        return None

    # 2023.11.21 nyz add
    def __get_area_kind(self, area):
        """
            区域类型获取
        """
        areas = self.sql.fetch_all("SELECT * FROM t_areas WHERE AreaName = '{0}'".format(area))
        if areas is None:
            error_message = "Unrecognized area: %s" % area
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
        else:
            return areas[0]["AreaType"]

    # 2023.11.21 nyz add end
    # endregion

    ####################################################################################################################
    # region 接口
    def get_robot_emergency(self):
        """
            获取机械臂急停状态
        """
        return self.robot.is_estop

    def get_vehicle_emergency(self):
        """
            获取下装移动工具急停状态
        """
        if self.vehicle_enable:
            return self.vehicle.read_emergency_stop()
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
        self.__to_safe(self.cache.get_area(), vel=vel, acc=acc, consumable=consumable)

    @_initialized
    def get_cache_info_by_modbus(self):
        return self.cache.get_cache_by_num()

    @_initialized
    def ready_to(self, target, vel=None, acc=None, consumable=None):
        """
            到目标位置安全位，一般为base位

            :param target: 目标位置
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型

            :return:
        """
        # 检查验证
        self.__link_check()  # 捷径区域检查，不在捷径区域才可执行
        target = self.__area_check(target)  # 动作区域检查
        # self.__grip_status_check()  # 抓手状态检查，抓着物体时无法执行
        vel, acc = self.__motion_input_check(vel, acc)
        consumable = self.__consumable_check(consumable)
        # 状态获取
        source = self.cache.get_area()
        link = None
        link_direction_type = LinkDirectionType.FORWARD
        next_process_type = ProcessType.Work

        while True:
            # 循环检查
            self.__loop_check()
            # 非捷径流程
            if self.cache.get_process_type() != ProcessType.Link:
                if not self.cache.get_switch():
                    self.__exec_process(source, ProcessType.Safe, vel=vel, acc=acc,
                                        consumable=consumable, action=False)
                    if self.cache.get_switch():
                        # 当前动作到目标工作区域是否有捷径
                        link, link_direction_type = self.__get_link(target)  # 获取当前关联的捷径路线
                        # 有捷径
                        if link is not None:
                            self.__exec_link_process(link, link_direction_type, target_process=ProcessType.Work,
                                                     vel=vel, acc=acc, consumable=consumable, action=False)
                            next_process_type = ProcessType.Work
                else:
                    # 当前动作到目标工作区域是否有捷径
                    link, link_direction_type = self.__get_link(target)  # 获取当前关联的捷径路线
                    # 有捷径
                    if link is not None:
                        self.__exec_link_process(link, link_direction_type, target_process=ProcessType.Work,
                                                 vel=vel, acc=acc, consumable=consumable, action=False)
                        next_process_type = ProcessType.Work
                    else:
                        # 朝向目标工作区域（屏蔽抓手动作，避免误掉板）
                        if self.cache.get_area() != target:
                            self.__exec_process(target, ProcessType.Work, vel=vel, acc=acc,
                                                consumable=consumable, action=False)
                        else:
                            break
            # 捷径流程
            if self.cache.get_process_type() == ProcessType.Link:
                # 判断捷径是否规范
                if link is not None:
                    # 走捷径流程
                    self.__exec_link_process(link, link_direction_type, target_process=next_process_type, vel=vel,
                                             acc=acc, consumable=consumable, action=False)
                    # 当走到捷径流程的目标工作区域
                    if link_direction_type == LinkDirectionType.FORWARD:
                        area_to = link["AreaTo"]
                        pose_to = link["PoseTo"]
                    else:
                        area_to = link["AreaFrom"]
                        pose_to = link["PoseFrom"]
                    if self.cache.get_area() == area_to and self.cache.get_pose() == pose_to:
                        # 回到目标工作区域流程中
                        self.__exec_link_process(link, link_direction_type,
                                                 target_process=next_process_type, end=True,
                                                 vel=vel, acc=acc, consumable=consumable, action=False)
                else:
                    error_message = "Illegal link"
                    logger.error(error_message)
                    raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
            time.sleep(0.01)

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
            if self.cache.get_area() != self.SAFE_AREA:
                if not self.cache.get_switch():
                    self.safe()

                if self.cache.get_eoat() != self.DEFAULT_EOAT:
                    self.switch_eoat(self.DEFAULT_EOAT)

                self.__exec_process(self.SAFE_AREA, ProcessType.Safe)
            if self.cache.get_area() == self.SAFE_AREA:
                if not self.cache.get_switch():
                    self.__exec_process(self.SAFE_AREA, ProcessType.Safe)
                else:
                    break
            time.sleep(0.01)

    # 2023.03.07 nyz add
    def __is_dynamically_area(self, area_type):
        if area_type == AreaKind.DYNAMICALLY or area_type == AreaKind.DYROTATION:
            return True
        else:
            return False

    def __is_tag_area(self, area_type):
        if area_type == AreaKind.APRILTAG or area_type == AreaKind.ROTATIONTAG:
            return True
        else:
            return False

    # 2023.03.07 nyz add end

    # 2024.03.26 nyz update
    @_initialized
    def go_to_base(self, area):
        """
            机器人转运

            :param area: 目标区域

            :return:
        """
        # TODO 功能上需要转移到ready_to指令
        area = self.__area_check(area, [SpecialArea.ROTATION.name])  # 动作区域检查
        if not self.cache.get_switch():
            raise ParamError(XIMAGING_ERROR_EXECUTE, "The robot is not in a Base position. Cannot execute new task.")

        process = self.__process(area, ProcessType.Work)
        self.__motion(process, ProcessType.Work, vel=None, acc=None, consumable=None)
        self.cache.set_switch(1)
        self.cache.set_process_id(0)
        return True

    # 2024.03.26 nyz update end

    @_initialized
    def robot_view_teach(self, tag):
        """
            视觉示教修正--标签位视觉修正 先视

            :return:
        """
        # check
        if not self.__check_tag_area(tag):
            raise ParamError(XIMAGING_ERROR_EXECUTE, "tag area name error.")
        areas = self.__check_tag_area_is_fixed(tag)
        # 清除缓存中记录的偏移
        self.clear_cur_location_offset()
        self.__exec_process(tag, ProcessType.Work)
        # 设置视觉修正特殊标记"ViewTeach", 在__exec_process中用以判断
        self.cache.set_location("ViewTeach")
        while not self.cache.get_switch():
            # 循环检查
            self.__loop_check()
            self.__exec_process(tag, ProcessType.Work)
        # 设置视觉修正特殊标记"HXCalculate"
        self.cache.set_location("HXCalculate")
        for area in areas:
            try:
                self.grip_action(GripperActionType.Open, "")
                self.execute(area['AreaName'], ProcessType.Pick)
                self.execute(area['AreaName'], ProcessType.Place)
                self.execute(area['AreaName'], ProcessType.Work)
                self.database.reset_waypoint_description(area['AreaName'])
            except Exception as err:
                self.database.reset_waypoint_description(area['AreaName'])
                raise ParamError(XIMAGING_ERROR_EXECUTE, err)
        self.database.UpdateViewTeachTag(tag)
        self.clear_cur_location_offset()
        return True

    @_initialized
    def transfer(self, source, target, vel=None, acc=None, consumable=None, wait=0, cover_type=CoverType.Normal,
                 covered=0):
        """
            机器人转运

            :param source: 起始抓取板位
            :param target: 目标放置板位
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :param wait: 是否在捷径点等待
            :param cover_type: 开关盖动作类型
            :param covered: 是否带盖

            :return:
        """
        # region 检查参数
        # source、target参数检查
        source = self.__area_check(source, [SpecialArea.ROTATION.name])  # 动作区域检查
        target = self.__area_check(target, [SpecialArea.ROTATION.name])  # 动作区域检查
        # 2023.11.21 nyz add
        source_type = self.__get_area_kind(source)
        target_type = self.__get_area_kind(target)
        if self.__is_tag_area(source_type) or self.__is_tag_area(target_type):
            error_message = "Can not transfer area type apriltag/rotationtag"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_PARAMS, error_message)
        # 2023.11.21 nyz add end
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
        # update by nyz 2024.2.22 state manager
        # TODO： 防止掉板
        # self.__grip_status_check()  # 抓手状态检查，不在抓取物体状态才可执行
        # update by nyz 2024.2.22 state manager end

        origin = self.__get_area_rotation(source)
        rotation = self.__get_area_rotation(target)
        # 判断当前板位方向，动作执行前判断需不需要转板，若需要先转到起始动作方向
        # TODO 灵活板位方向实现
        # Modify by sjhuang 20240926 新增旋转板位判断
        if origin != rotation and origin != RotationType.Adapting:
            rotary_peripheral = self.__get_peripheral_rotary()
            if rotary_peripheral is None:
                error_message = "Unable to find peripheral rotary"
                logger.error(error_message)
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
        if self.cache.get_rotation() != origin and origin != RotationType.Adapting:
            # Modify by sjhuang 20240717 旋转板位改为异步旋转，加快流程的并行动作
            rotary_peripheral = self.__get_peripheral_rotary()
            if rotary_peripheral is not None:
                self.__peripheral_rotation(self.__get_peripheral_rotary(),
                                           PeripheralRotaryActionType.RotationAsync, origin)
            else:
                # Add by sjhuang 20240926 无转板位时，若转运不同方向板材，当前板位方向直接改变
                value = PeripheralRotaryValueType.check(rotation)
                self.cache.set_rotation(value.name)
        # 从旋转板位抓取，将旋转板位转向与目标工作区域一致
        if self.__get_area_type(source) == AreaType.Rotary \
                and self.cache.get_rotation() != rotation and rotation != RotationType.Adapting:
            rotary_peripheral = self.__get_peripheral_rotary()
            if rotary_peripheral is None:
                error_message = "Unable to find peripheral rotary"
                logger.error(error_message)
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
            else:
                self.__peripheral_rotation(self.__get_peripheral_rotary(),
                                           PeripheralRotaryActionType.Rotation, rotation)

        to_source = False  # 是否到达source标志位
        is_picked = False  # 是否已进行Pick流程
        link = None
        link_direction_type = LinkDirectionType.FORWARD
        next_process_type = ProcessType.Safe

        # 2023.11.21 nyz update
        if self.__is_dynamically_area(source_type) or self.__is_dynamically_area(target_type):
            location = ""
            area = ""
            if self.__is_dynamically_area(source_type):
                location = self.__get_area_location(source)
                area = source
            elif self.__is_dynamically_area(target_type):
                location = self.__get_area_location(target)
                area = target

            tag_type = self.sql.fetch_one("SELECT AreaType FROM t_areas WHERE AreaName = '{0}'".format(area))
            if tag_type["AreaType"] == AreaKind.DYROTATION:
                self.clear_cur_location_offset()

            cur_location = self.get_cur_location_offset()
            area_tag = self.__get_tag_area_by_area(area)

            if cur_location["Location"] == "" or (cur_location["Location"] != location) \
                    or not (area_tag in self.get_cur_location_offset()["LocationOffset"]):

                self.__exec_process(area_tag, ProcessType.Work, vel=vel, acc=acc, consumable=consumable,
                                    cover_type=cover_type, covered=covered)
                # 需要读标签
                while cur_location["Location"] == "" or (
                        cur_location["Location"] != location) or not self.cache.get_switch():
                    # 循环检查
                    self.__loop_check()
                    # 当前不在捷径中
                    if self.cache.get_process_type() != ProcessType.Link:
                        # 当前动作到初始工作区域是否有捷径
                        link, link_direction_type = self.__get_link(source)  # 获取当前关联的捷径路线
                        # 有捷径
                        if link is not None:
                            self.__exec_link_process(link, link_direction_type,
                                                     target_process=ProcessType.Pick, vel=vel, acc=acc,
                                                     consumable=consumable,
                                                     cover_type=cover_type, covered=covered)
                            next_process_type = ProcessType.Pick
                        # 无捷径
                        else:
                            self.__exec_process(area_tag, ProcessType.Work, vel=vel, acc=acc, consumable=consumable,
                                                cover_type=cover_type, covered=covered)
                    # 捷径流程
                    if self.cache.get_process_type() == ProcessType.Link:
                        # 判断捷径是否规范
                        if link is not None:
                            # 走捷径流程
                            self.__exec_link_process(link, link_direction_type,
                                                     target_process=next_process_type, vel=vel, acc=acc,
                                                     consumable=consumable,
                                                     cover_type=cover_type, covered=covered)
                            # 当走到捷径流程的目标工作区域
                            if link_direction_type == LinkDirectionType.FORWARD:
                                area_to = link["AreaTo"]
                                pose_to = link["PoseTo"]
                            else:
                                area_to = link["AreaFrom"]
                                pose_to = link["PoseFrom"]
                            if self.cache.get_area() == area_to and self.cache.get_pose() == pose_to:
                                # 回到目标工作区域流程中
                                self.__exec_link_process(link, link_direction_type,
                                                         target_process=next_process_type, end=True,
                                                         vel=vel, acc=acc, consumable=consumable,
                                                         cover_type=cover_type,
                                                         covered=covered)
                        else:
                            error_message = "Illegal link"
                            logger.error(error_message)
                            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                    # 更新定位数据
                    cur_location = self.get_cur_location_offset()
                    time.sleep(0.01)
        # 2023.11.21 nyz update end

        while True:
            # 循环检查
            self.__loop_check()
            # 当前不在捷径中
            if self.cache.get_process_type() != ProcessType.Link:
                # 不在初始工作区域，需要从当前工作区域到初始工作区域，通过to_source判断是否已经到达初始位，用于鉴别转板动作。
                if self.cache.get_area() != source and not to_source:
                    # 当前动作到初始工作区域是否有捷径
                    link, link_direction_type = self.__get_link(source)  # 获取当前关联的捷径路线
                    # 有捷径
                    if link is not None:
                        self.__exec_link_process(link, link_direction_type, target_process=ProcessType.Pick,
                                                 vel=vel, acc=acc, consumable=consumable,
                                                 cover_type=cover_type, covered=covered)
                        next_process_type = ProcessType.Pick
                    # 无捷径
                    else:
                        # 当前是否在安全位
                        if not self.cache.get_switch():
                            # 从当前工作区域回安全位
                            self.__exec_process(self.cache.get_area(), ProcessType.Safe,
                                                vel=vel, acc=acc, consumable=consumable)
                        else:
                            # 当前在安全位，去向source区域
                            self.__exec_process(source, ProcessType.Pick, vel=vel, acc=acc, consumable=consumable,
                                                cover_type=cover_type, covered=covered)
                # 到达初始工作区域
                if self.cache.get_area() == source:
                    # 判断是否处在可链接捷径的动作上，必须满足执行过当前流程动作后（必须是流程的后半段），才可进入捷径流程
                    # Modify by sjhuang 20240603
                    if not is_picked:
                        # 该捷径功能依赖流程中的物品抓有设置，
                        # 类似扫码动作这种没有物品放置的情况，需对应设置好抓有状态，则捷径不需要满足抓取的后半段流程
                        grip_status = self.cache.get_grip()
                        if grip_status == GripStatus.InHand:
                            is_picked = True
                        # # 根据当前可切换状态判断上一个流程是否是wait结束，如果在最终位结束则捷径无意义
                        # if not self.cache.get_switch():
                        #     is_picked = True
                    if (self.__is_link(target) or self.__is_link(SpecialArea.ROTATION.name)) and is_picked:
                        if origin != rotation and rotation != RotationType.Adapting:
                            # 当前动作到旋转板位工作区域是否有捷径
                            link, link_direction_type = self.__get_link(SpecialArea.ROTATION.name)  # 获取当前关联的捷径路线
                            # 有捷径
                            if link is not None:
                                # 执行结束，到达初始工作区域
                                to_source = True
                                # 执行捷径流程
                                self.__exec_link_process(link, link_direction_type, target_process=ProcessType.Work,
                                                         vel=vel, acc=acc, consumable=consumable, cover_type=cover_type,
                                                         covered=covered)
                                next_process_type = ProcessType.Work
                                continue
                        else:
                            # 当前动作目标始工作区域是否有捷径
                            link, link_direction_type = self.__get_link(target)  # 获取当前关联的捷径路线
                            # 有捷径
                            if link is not None:
                                # 执行结束，到达初始工作区域
                                to_source = True
                                # 执行捷径流程
                                self.__exec_link_process(link, link_direction_type, target_process=ProcessType.Place,
                                                         vel=vel, acc=acc, consumable=consumable, cover_type=cover_type,
                                                         covered=covered)
                                next_process_type = ProcessType.Place
                                continue
                    # 执行初始工作区域抓动作流程
                    self.__exec_process(source, ProcessType.Pick, vel=vel, acc=acc, consumable=consumable,
                                        cover_type=cover_type, covered=covered)
                    # 完成初始工作区域动作
                    if self.cache.get_switch():
                        to_source = True
                        # 目标工作区域，需要转板
                        if origin != rotation and rotation != RotationType.Adapting:
                            # 转板
                            if self.__is_link(SpecialArea.ROTATION.name):
                                # 当前动作到旋转板位工作区域是否有捷径
                                link, link_direction_type = self.__get_link(SpecialArea.ROTATION.name)  # 获取当前关联的捷径路线
                                # 有捷径
                                if link is not None:
                                    # 执行结束，到达初始工作区域
                                    to_source = True
                                    # 执行捷径流程
                                    self.__exec_link_process(link, link_direction_type,
                                                             target_process=ProcessType.Work,
                                                             vel=vel, acc=acc, consumable=consumable,
                                                             cover_type=cover_type,
                                                             covered=covered)
                                    next_process_type = ProcessType.Work
                            else:
                                self.__exec_process(SpecialArea.ROTATION.name, ProcessType.Work,
                                                    vel=vel, acc=acc, consumable=consumable, cover_type=cover_type,
                                                    covered=covered)
                        else:
                            if self.__is_link(target):
                                # 当前动作目标始工作区域是否有捷径
                                link, link_direction_type = self.__get_link(target)  # 获取当前关联的捷径路线
                                # 有捷径
                                if link is not None:
                                    # 执行结束，到达初始工作区域
                                    to_source = True
                                    # 执行捷径流程
                                    self.__exec_link_process(link, link_direction_type,
                                                             target_process=ProcessType.Place,
                                                             vel=vel, acc=acc, consumable=consumable,
                                                             cover_type=cover_type,
                                                             covered=covered)
                                    next_process_type = ProcessType.Place
                            else:
                                self.__exec_process(target, ProcessType.Place, vel=vel, acc=acc, consumable=consumable,
                                                    cover_type=cover_type, covered=covered)
                    # Modify by sjhuang 20240603 end
                # 到达目标工作区域，执行目标工作区域相关流程
                if self.cache.get_area() == target and to_source:
                    # 非安全位等待
                    # Modify by sjhuang 20240603
                    if wait:
                        if not self.__is_link():
                            self.__exec_process(target, ProcessType.Place, vel=vel, acc=acc, consumable=consumable,
                                                cover_type=cover_type, covered=covered)
                            # 完成目标工作区域动作
                            if self.cache.get_switch():
                                break
                        else:
                            break
                    else:
                        self.__exec_process(target, ProcessType.Place, vel=vel, acc=acc, consumable=consumable,
                                            cover_type=cover_type, covered=covered)
                        # 完成目标工作区域动作
                        if self.cache.get_switch():
                            break
                    # Modify by sjhuang 20240603 end
                # 转板位转板动作
                if self.cache.get_area() == SpecialArea.ROTATION.name \
                        and source != SpecialArea.ROTATION.name \
                        and target != SpecialArea.ROTATION.name \
                        and to_source:
                    self.__exec_process(SpecialArea.ROTATION.name, ProcessType.Work,
                                        vel=vel, acc=acc, consumable=consumable,
                                        rotation=rotation, cover_type=cover_type, covered=covered)
                    # 当前动作到初始工作区域是否有捷径
                    link, link_direction_type = self.__get_link(target)  # 获取当前关联的捷径路线
                    # 有捷径 并已经转过方向了
                    # if link is not None:
                    if link is not None and self.cache.get_rotation() == rotation:
                        self.__exec_link_process(link, link_direction_type,
                                                 target_process=ProcessType.Place,
                                                 vel=vel, acc=acc, consumable=consumable,
                                                 cover_type=cover_type, covered=covered)
                        next_process_type = ProcessType.Place
                    # 无捷径
                    else:
                        # 完成转板动作
                        if self.cache.get_switch():
                            # 前往目标工作区域
                            self.__exec_process(target, ProcessType.Place, vel=vel, acc=acc, consumable=consumable,
                                                cover_type=cover_type, covered=covered)
            # 捷径流程
            if self.cache.get_process_type() == ProcessType.Link:
                # 判断捷径是否规范
                if link is not None:
                    # 走捷径流程
                    self.__exec_link_process(link, link_direction_type,
                                             target_process=next_process_type, vel=vel, acc=acc,
                                             consumable=consumable,
                                             cover_type=cover_type, covered=covered)
                    # 当走到捷径流程的目标工作区域
                    if link_direction_type == LinkDirectionType.FORWARD:
                        area_to = link["AreaTo"]
                        pose_to = link["PoseTo"]
                    else:
                        area_to = link["AreaFrom"]
                        pose_to = link["PoseFrom"]
                    if self.cache.get_area() == area_to and self.cache.get_pose() == pose_to:
                        # 回到目标工作区域流程中
                        self.__exec_link_process(link, link_direction_type,
                                                 target_process=next_process_type, end=True,
                                                 vel=vel, acc=acc, consumable=consumable, cover_type=cover_type,
                                                 covered=covered)
                else:
                    error_message = "Illegal link"
                    logger.error(error_message)
                    raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
            time.sleep(0.01)

    @_initialized
    def visual_guidance_task(self, area, task, consumable=None, wait=0, cover_type=CoverType.Normal, covered=0):
        if not self.cache.get_switch():
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "The robot is not at the base position. ")
        # 清除缓存中记录的偏移
        self.clear_cur_location_offset()
        # 获取area对应的标签区域
        area_tag = self.__get_tag_area_by_area(area)
        self.cache.set_location("HXTemp")
        self.__exec_process(area_tag, ProcessType.Work, consumable=consumable, covered=covered)
        # 读标签
        while not self.cache.get_switch():
            # 循环检查
            self.__loop_check()
            self.__exec_process(area_tag, ProcessType.Work, consumable=consumable, covered=covered)
        self.cache.set_location("HXTemp")
        time.sleep(0.01)
        if task.lower() == 'pick':
            self.execute(area, ProcessType.Pick, consumable=consumable, covered=covered)
        elif task.lower() == 'place':
            self.execute(area, ProcessType.Place, consumable=consumable, covered=covered)
        elif task.lower() == 'work':
            self.execute(area, ProcessType.Work, consumable=consumable, covered=covered)
        # 清除缓存中记录的偏移
        self.clear_cur_location_offset()


    # 2023.11.21 nyz add
    def __get_area_location(self, area):
        data = self.sql.fetch_all("SELECT Location FROM t_waypoints WHERE Area = '{0}' AND Pose = 'Base'".format(area))
        return data[0]["Location"]

    def __get_tag_area_by_area(self, area):
        data = self.sql.fetch_one("SELECT TagArea FROM t_areas WHERE AreaName = '{0}'".format(area))
        return data["TagArea"]

    def __get_area_tag_info(self, area):
        info = self.sql.fetch_one("SELECT AreaType, TagArea FROM t_areas WHERE AreaName = '{0}'".format(area))
        return info

    def __get_tag_waypoints(self, tag_area):
        wp = self.sql.fetch_one("SELECT Joints, Pos, Ori FROM t_waypoints "
                                "WHERE Area = '{0}' AND Pose = 'On'".format(tag_area))
        return wp

    def __check_tag_area(self, tag_area):
        try:
            data = self.sql.fetch_all("SELECT AreaType FROM t_areas WHERE AreaName = '{0}'".format(tag_area))
            if data[0]["AreaType"].lower() == AreaKind.APRILTAG.name.lower():
                return True
            else:
                return False
        except Exception as err:
            return False

    def __check_tag_area_is_fixed(self, tag_area):
        data = self.sql.fetch_all("SELECT AreaName FROM t_areas WHERE TagArea = '{0}' AND AreaType = 'fixed'".format(tag_area))
        if len(data) < 1:
            raise ParamError(XIMAGING_ERROR_EXECUTE, "This tag has no sub fixed area.")
        return data
    # 2023.11.21 nyz add end

    # 2023.07.06 nyz add
    @_initialized
    def uncover(self, uncover_area, store_lid_area, consumable, vel, acc, wait=0):
        """
            机器人开盖

            :param uncover_area: 开盖位置
            :param store_lid_area: 存盖位置
            :param consumable: 耗材ID
            :param vel: 速度
            :param acc: 加速度
            :param wait: 是否在捷径点等待

            :return:
        """
        self.transfer(uncover_area, store_lid_area, vel=vel, acc=acc, consumable=consumable, wait=wait,
                      cover_type=CoverType.Uncover, covered=0)

    @_initialized
    def cover(self, store_lid_area, cover_area, consumable, vel, acc, wait=0):
        """
            机器人关盖

            :param store_lid_area: 存盖位置
            :param cover_area: 合盖位置
            :param consumable: 耗材ID
            :param vel: 速度
            :param acc: 加速度
            :param wait: 是否在捷径点等待

            :return:
        """
        self.transfer(store_lid_area, cover_area, vel, acc, consumable=consumable, wait=wait,
                      cover_type=CoverType.Cover, covered=0)

    # 2023.07.06 nyz end

    @_initialized
    def execute(self, target, process_type, vel=None, acc=None, consumable=None, wait=0, covered=0):
        """
            执行目标工作区域的流程动作

            :param target: 目标工作区域
            :param process_type: 动作流程名
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :param wait: 是否在捷径点等待
            :param covered: 是否带盖

            :return:
        """
        # TODO 捷径逻辑在这部分没有验证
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
            # update by nyz 2024.2.22 state manager
            # TODO： 防止掉板
            # self.__grip_status_check()  # 抓手状态检查，不在抓取物体状态才可执行
            # update by nyz 2024.2.22 state manager end
            # 抓取目标板位为旋转板位，则旋转板位方向为当前板位方向
            if target == SpecialArea.ROTATION.name:
                rotation = self.cache.get_rotation()
            # 旋转到目标板位方向
            if rotation != self.cache.get_rotation() and rotation != RotationType.Adapting:
                # Modify by sjhuang 20240717 旋转板位改为异步旋转，加快流程的并行动作
                rotary_peripheral = self.__get_peripheral_rotary()
                if rotary_peripheral is None:
                    # Add by sjhuang 20240926 无转板位时，若抓取不同方向板材，当前板位方向直接改变
                    value = PeripheralRotaryValueType.check(rotation)
                    self.cache.set_rotation(value.name)
                else:
                    self.__peripheral_rotation(rotary_peripheral,
                                               PeripheralRotaryActionType.RotationAsync, rotation)
        elif target_process_type == ProcessType.Work:
            # 关于BARCODE_SCANNER的特殊处理, 该流程需要扫码，且扫码枪固连于机械臂末端
            if target == SpecialArea.BARCODE_SCANNER.name:
                for peripheral in self.peripheral_group.keys():
                    peripheral_type = self.peripheral_group[peripheral]["type"]
                    if PeripheralType.Scanner.name == peripheral_type:
                        standalone = self.peripheral_group[peripheral]["standalone"]
                        if not standalone:
                            interface = self.peripherals[self.peripheral_group[peripheral]["interface"]]
                            scan_timeout = self.peripheral_group[peripheral]["scan_timeout"]
                            barcode = interface.scan(block=True, timeout=scan_timeout)
                            return {"barcode": barcode}

        # Add by sjhuang 20240926 当需要转板时，无旋转板位，则提示无旋转板位错误
        if target_process_type == ProcessType.Work or target_process_type == ProcessType.Place:
            if rotation != self.cache.get_rotation() and rotation != RotationType.Adapting:
                rotary_peripheral = self.__get_peripheral_rotary()
                if rotary_peripheral is None:
                    error_message = "Unable to find peripheral rotary"
                    logger.error(error_message)
                    raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

        exec_result = None
        rotating = False
        link = None
        link_direction_type = LinkDirectionType.FORWARD
        next_process_type = target_process_type
        while True:
            # 循环检查
            self.__loop_check()
            # 当前不在捷径中
            if self.cache.get_process_type() != ProcessType.Link:
                # 抓流程
                if target_process_type == ProcessType.Pick:
                    # 当前区域与目标区域不匹配。
                    if self.cache.get_area() != target:
                        # 当前动作到目标区域是否有捷径
                        link, link_direction_type = self.__get_link(target)  # 获取当前关联的捷径路线
                        # 有捷径
                        if link is not None:
                            self.__exec_link_process(link, link_direction_type, target_process=target_process_type,
                                                     vel=vel, acc=acc, consumable=consumable, covered=covered)
                            next_process_type = target_process_type
                        # 无捷径
                        else:
                            # 当前是否在安全位
                            if not self.cache.get_switch():
                                # 从当前工作区域回安全位
                                self.__exec_process(self.cache.get_area(), ProcessType.Safe,
                                                    vel=vel, acc=acc, consumable=consumable)
                            else:
                                # 当前在安全位，去向target区域
                                self.__exec_process(target, target_process_type,
                                                    vel=vel, acc=acc, consumable=consumable, covered=covered)
                    else:
                        # 抓板目标若为转板位。不需要转板。直接抓取
                        self.__exec_process(target, target_process_type, vel=vel, acc=acc, consumable=consumable,
                                            covered=covered)
                        # 非安全位等待
                        if wait:
                            if self.__is_link():
                                break
                        if self.cache.get_switch():
                            break
                # 放流程或工作流程
                elif target_process_type == ProcessType.Place or target_process_type == ProcessType.Work:
                    # 当前位置不在目标区域
                    if self.cache.get_area() != target:
                        # 转板
                        if self.cache.get_area() == SpecialArea.ROTATION.name and rotating:
                            self.__exec_process(SpecialArea.ROTATION.name, ProcessType.Work,
                                                vel=vel, acc=acc, consumable=consumable,
                                                rotation=rotation, covered=covered)
                            # 当前动作到初始工作区域是否有捷径
                            link, link_direction_type = self.__get_link(target)  # 获取当前关联的捷径路线
                            # 有捷径 并已经转过方向了
                            if link is not None and self.cache.get_rotation() == rotation:
                                self.__exec_link_process(link, link_direction_type, target_process=target_process_type,
                                                         vel=vel, acc=acc, consumable=consumable, covered=covered)
                                next_process_type = target_process_type
                                rotating = False
                            # 无捷径
                            else:
                                # 完成转板动作
                                if self.cache.get_switch():
                                    # 前往目标工作区域
                                    self.__exec_process(target, target_process_type,
                                                        vel=vel, acc=acc, consumable=consumable, covered=covered)
                                    rotating = False
                        # 当前区域不在旋转板位区域
                        else:
                            # 当前板位方向与目标区域板位方向不同
                            if self.cache.get_grip() == GripStatus.InHand and \
                                    rotation != self.cache.get_rotation() and rotation != RotationType.Adapting:
                                # 当前动作到转板位区域是否有捷径
                                link, link_direction_type = self.__get_link(SpecialArea.ROTATION.name)  # 获取当前关联的捷径路线
                                # 有捷径
                                if link is not None:
                                    self.__exec_link_process(link, link_direction_type,
                                                             target_process=ProcessType.Work, vel=vel, acc=acc,
                                                             consumable=consumable, covered=covered)
                                    next_process_type = ProcessType.Work
                                    rotating = True
                                # 无捷径
                                else:
                                    # 当前是否在安全位
                                    if not self.cache.get_switch():
                                        # 从当前工作区域回安全位
                                        self.__exec_process(self.cache.get_area(), ProcessType.Safe,
                                                            vel=vel, acc=acc, consumable=consumable, action=False,
                                                            covered=covered)
                                    else:
                                        # 当前在安全位，去向转板位
                                        self.__exec_process(SpecialArea.ROTATION.name, ProcessType.Work,
                                                            vel=vel, acc=acc, consumable=consumable, covered=covered)
                                        rotating = True
                            else:
                                # 当前动作到转板位区域是否有捷径
                                link, link_direction_type = self.__get_link(target)  # 获取当前关联的捷径路线
                                # 有捷径
                                if link is not None:
                                    self.__exec_link_process(link, link_direction_type,
                                                             target_process=target_process_type, vel=vel, acc=acc,
                                                             consumable=consumable, covered=covered)
                                    next_process_type = target_process_type
                                # 无捷径
                                else:
                                    # 当前是否在安全位
                                    if not self.cache.get_switch():
                                        # 从当前工作区域回安全位
                                        self.__exec_process(self.cache.get_area(), ProcessType.Safe,
                                                            vel=vel, acc=acc, consumable=consumable, action=False)
                                    else:
                                        # 当前在安全位，去向转板位
                                        self.__exec_process(target, target_process_type,
                                                            vel=vel, acc=acc, consumable=consumable, covered=covered)
                    # 当前位置在目标区域
                    else:
                        # 当前板位方向与目标区域板位方向不同
                        if self.cache.get_grip() == GripStatus.InHand and \
                                rotation != self.cache.get_rotation() and rotation != RotationType.Adapting:
                            # 当前动作到转板位区域是否有捷径
                            link, link_direction_type = self.__get_link(SpecialArea.ROTATION.name)  # 获取当前关联的捷径路线
                            # 有捷径
                            if link is not None:
                                self.__exec_link_process(link, link_direction_type,
                                                         target_process=ProcessType.Work, vel=vel, acc=acc,
                                                         consumable=consumable, covered=covered)
                                next_process_type = ProcessType.Work
                                rotating = True
                            # 无捷径
                            else:
                                # 当前是否在安全位
                                if not self.cache.get_switch():
                                    # 从当前工作区域回安全位
                                    self.__exec_process(self.cache.get_area(), ProcessType.Safe,
                                                        vel=vel, acc=acc, consumable=consumable, action=False)
                                else:
                                    # 当前在安全位，去向转板位
                                    self.__exec_process(SpecialArea.ROTATION.name, ProcessType.Work,
                                                        vel=vel, acc=acc, consumable=consumable, covered=covered)
                                    rotating = True
                        else:
                            # 执行流程
                            result = self.__exec_process(target, target_process_type,
                                                         vel=vel, acc=acc, consumable=consumable, covered=covered)
                            if result is not None:
                                exec_result = result
                            # 非安全位等待
                            if wait:
                                if self.__is_link():
                                    return exec_result
                            if self.cache.get_switch():
                                return exec_result
            # 捷径流程
            if self.cache.get_process_type() == ProcessType.Link:
                # 判断捷径是否规范
                if link is not None:
                    # 走捷径流程
                    self.__exec_link_process(link, link_direction_type, target_process=next_process_type,
                                             vel=vel, acc=acc, consumable=consumable, covered=covered)
                    # 当走到捷径流程的目标工作区域
                    if link_direction_type == LinkDirectionType.FORWARD:
                        area_to = link["AreaTo"]
                        pose_to = link["PoseTo"]
                    else:
                        area_to = link["AreaFrom"]
                        pose_to = link["PoseFrom"]
                    if self.cache.get_area() == area_to and self.cache.get_pose() == pose_to:
                        # 回到目标工作区域流程中
                        self.__exec_link_process(link, link_direction_type,
                                                 target_process=next_process_type, end=True,
                                                 vel=vel, acc=acc, consumable=consumable, covered=covered)
                else:
                    error_message = "Illegal link"
                    logger.error(error_message)
                    raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
            time.sleep(0.01)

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
        if not self.cache.get_switch():
            error_message = "Unable to switch EOAT in non switchable pose"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
        # 无法切换到同一种工具
        if self.cache.get_eoat() == name:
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
            target = "SWITCH_" + self.cache.get_eoat()
            process_type = ProcessType.Place
        target_process_type = ProcessType.check(process_type)
        while True:
            # 循环检查
            self.__loop_check()
            # 工具抓取
            if target_process_type == ProcessType.Pick:
                self.cache.set_eoat(name)
                self.__exec_process(target, target_process_type, vel=vel, acc=acc)
                if self.cache.get_switch():
                    # self.cache.set_eoat(name)
                    break
            # 工具放回
            elif target_process_type == ProcessType.Place:
                self.__exec_process(target, target_process_type, vel=vel, acc=acc)
                if self.cache.get_switch():
                    self.cache.set_eoat(name)
                    break
            time.sleep(0.01)

    @_initialized
    def barcode_scan(self, target, barcode, vel=None, acc=None, consumable=None, wait=0, covered=0):
        """
            去指定位置扫码

            :param target: 扫码位置点
            :param barcode: 需要验证的板码
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :param wait: 是否在捷径点等待
            :param covered: 是否带盖

            :return:
        """
        result = self.execute(target, ProcessType.Work, vel, acc, consumable, wait=wait, covered=covered)
        if result is None:
            error_message = "Illegal barcode scan return"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
        logger.info("BarcodeScan get barcode: %s" % result["barcode"])
        if barcode != "":
            if result["barcode"] != barcode or result["barcode"] == "":
                result["matching"] = 0
                error_message = "Barcode mismatch, target barcode: %s, current barcode: %s" % (barcode, result["barcode"])
                logger.error(error_message)
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
            else:
                result["matching"] = 1
        else:
            if result["barcode"] == "":
                result["matching"] = 0
                error_message = "Barcode miss"
                logger.error(error_message)
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
            else:
                result["matching"] = 1
        return result

    @_initialized
    def barcode_scan_continue(self, target, barcode, vel=None, acc=None, consumable=None, wait=0, covered=0):
        """
            去指定位置扫码 扫码失败不报错

            :param target: 扫码位置点
            :param barcode: 需要验证的板码
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :param wait: 是否在捷径点等待
            :param covered: 是否带盖

            :return:
        """
        result = self.execute(target, ProcessType.Work, vel, acc, consumable, wait=wait, covered=covered)
        if result is None:
            print("barcode_scan_continue result is none.")
            result = {"barcode": "", "matching": 0}
            return result
        logger.info("BarcodeScan get barcode: %s" % result["barcode"])
        if barcode != "":
            if result["barcode"] != barcode or result["barcode"] == "":
                result["matching"] = 0
                return result
            else:
                result["matching"] = 1
        else:
            if result["barcode"] == "":
                result["matching"] = 0
                return result
            else:
                result["matching"] = 1
        return result

    @_initialized
    def barcode_scan_ex(self, source, target, scanner, barcode, error_target,
                        vel=None, acc=None, consumable=None, wait=0, covered=0):
        """
            抓取板，去指定位置扫码，后放置到目标位置
            (如果扫码器安装与机器人末端。即：self.inborn_scan_code不为空。
                当 source=scanner时，先扫码，再搬运
                当 target=scanner时，先搬运，再扫码
            注：此时的error_target将没有用处)

            :param source: 抓取板的工作区域
            :param target: 放置板的工作区域
            :param scanner: 扫码位置点
            :param barcode: 需要验证的板码
            :param error_target: 扫码不匹配后的工作区域（有实际动作）
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :param wait: 是否在捷径点等待
            :param covered: 是否带盖

            :return:
        """
        if source == scanner:
            if self.inborn_scan_code is None:
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, "scanner type is not supported")
            result = self.execute(scanner, ProcessType.Work, vel, acc, consumable, wait=1, covered=covered)
            logger.info("BarcodeScanEx get barcode: %s" % result["barcode"])
            if result is None:
                error_message = "Illegal barcode scan return"
                logger.error(error_message)
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
            if barcode != "":
                if result["barcode"] != barcode or result["barcode"] == "":
                    result["matching"] = 0
                    error_message = "Barcode mismatch, target barcode: %s, current barcode: %s" % (barcode, result["barcode"])
                    logger.error(error_message)
                    raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                else:
                    result["matching"] = 1
                    self.transfer(source, target, vel, acc, consumable, wait=wait, covered=covered)
            else:
                if result["barcode"] == "":
                    result["matching"] = 0
                    error_message = "Barcode mismatch, target barcode: %s, current barcode: %s" % (barcode, result["barcode"])
                    logger.error(error_message)
                    raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                else:
                    result["matching"] = 1
                    self.transfer(source, target, vel, acc, consumable, wait=wait, covered=covered)
            return result
        elif target == scanner:
            if self.inborn_scan_code is None:
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, "scanner type is not supported")
            self.transfer(source, target, vel, acc, consumable, wait=1, covered=covered)
            result = self.execute(scanner, ProcessType.Work, vel, acc, consumable, covered=covered)
            logger.info("BarcodeScanEx get barcode: %s" % result["barcode"])
            if result is None:
                error_message = "Illegal barcode scan return"
                logger.error(error_message)
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
            if barcode != "":
                if result["barcode"] != barcode or result["barcode"] == "":
                    result["matching"] = 0
                    error_message = "Barcode mismatch, target barcode: %s, current barcode: %s" % (barcode, result["barcode"])
                    logger.error(error_message)
                    raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                else:
                    result["matching"] = 1
                    self.execute(target, ProcessType.Place, vel, acc, consumable, wait=wait, covered=covered)
            else:
                if result["barcode"] == "":
                    result["matching"] = 0
                    error_message = "Barcode mismatch, target barcode: %s, current barcode: %s" % (barcode, result["barcode"])
                    logger.error(error_message)
                    raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                else:
                    result["matching"] = 1
                    self.execute(target, ProcessType.Place, vel, acc, consumable, wait=wait, covered=covered)
            return result
        else:
            self.execute(source, ProcessType.Pick, vel, acc, consumable, covered=covered)
            result = self.execute(scanner, ProcessType.Work, vel, acc, consumable, covered=covered)
            logger.info("BarcodeScanEx get barcode: %s" % result["barcode"])
            if result is None:
                error_message = "Illegal barcode scan return"
                logger.error(error_message)
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
            if barcode != "":
                if result["barcode"] != barcode or result["barcode"] == "":
                    result["matching"] = 0
                    self.execute(error_target, ProcessType.Place, vel, acc, consumable, covered=covered)
                    error_message = "Barcode mismatch, target barcode: %s, current barcode: %s" % (barcode, result["barcode"])
                    logger.error(error_message)
                    raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                else:
                    result["matching"] = 1
                    self.execute(target, ProcessType.Place, vel, acc, consumable, wait=wait, covered=covered)
            else:
                if result["barcode"] == "":
                    result["matching"] = 0
                    self.execute(error_target, ProcessType.Place, vel, acc, consumable, wait=wait, covered=covered)
                    error_message = "Barcode miss"
                    logger.error(error_message)
                    raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                else:
                    result["matching"] = 1
                    self.execute(target, ProcessType.Place, vel, acc, consumable, wait=wait, covered=covered)
            return result

    @_initialized
    def barcode_scan_ex_continue(self, source, target, scanner, barcode, error_target,
                                 vel=None, acc=None, consumable=None, wait=0, covered=0):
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
            :param wait: 是否在捷径点等待
            :param covered: 是否带盖

            :return:
        """
        if source == scanner:
            if self.inborn_scan_code is None:
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, "scanner type is not supported")
            result = self.execute(scanner, ProcessType.Work, vel, acc, consumable, wait=1, covered=covered)
            logger.info("BarcodeScanExContinue get barcode: %s" % result["barcode"])
            if result is None:
                result = {"barcode": "", "matching": 0}
                return result
            if barcode != "":
                if result["barcode"] != barcode or result["barcode"] == "":
                    result["matching"] = 0
                else:
                    result["matching"] = 1
                    self.transfer(source, target, vel, acc, consumable, wait=wait, covered=covered)
            else:
                if result["barcode"] == "":
                    result["matching"] = 0
                else:
                    result["matching"] = 1
                    self.transfer(source, target, vel, acc, consumable, wait=wait, covered=covered)
            return result
        elif target == scanner:
            if self.inborn_scan_code is None:
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, "scanner type is not supported")
            self.transfer(source, target, vel, acc, consumable, wait=1, covered=covered)
            result = self.execute(scanner, ProcessType.Work, vel, acc, consumable, covered=covered)
            logger.info("BarcodeScanEx get barcode: %s" % result["barcode"])
            if result is None:
                result = {"barcode": "", "matching": 0}
                return result
            if barcode != "":
                if result["barcode"] != barcode or result["barcode"] == "":
                    result["matching"] = 0
                else:
                    result["matching"] = 1
                    self.execute(target, ProcessType.Place, vel, acc, consumable, wait=wait, covered=covered)
            else:
                if result["barcode"] == "":
                    result["matching"] = 0
                else:
                    result["matching"] = 1
                    self.execute(target, ProcessType.Place, vel, acc, consumable, wait=wait, covered=covered)
            return result
        else:
            self.execute(source, ProcessType.Pick, vel, acc, consumable, covered=covered)
            result = self.execute(scanner, ProcessType.Work, vel, acc, consumable, covered=covered)
            logger.info("BarcodeScanExContinue get barcode: %s" % result["barcode"])
            if result is None:
                result["barcode"] = ""
                result["matching"] = 0
                self.execute(error_target, ProcessType.Place, vel, acc, consumable, wait=wait, covered=covered)
            if barcode != "":
                if result["barcode"] != barcode or result["barcode"] == "":
                    result["matching"] = 0
                    self.execute(error_target, ProcessType.Place, vel, acc, consumable, wait=wait, covered=covered)
                else:
                    result["matching"] = 1
                    self.execute(target, ProcessType.Place, vel, acc, consumable, wait=wait, covered=covered)
            else:
                if result["barcode"] == "":
                    result["matching"] = 0
                    self.execute(error_target, ProcessType.Place, vel, acc, consumable, wait=wait, covered=covered)
                else:
                    result["matching"] = 1
                    self.execute(target, ProcessType.Place, vel, acc, consumable, wait=wait, covered=covered)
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

        is_robot_error = False
        is_vehicle_error = False
        is_peripherals_error = []

        for key in list(self.events.keys()):
            if self.events[key].model == self.robot_model:
                is_robot_error = True
            if self.events[key].model == self.vehicle_model:
                is_vehicle_error = True
            if self.events[key].model in self.peripherals.keys():
                is_peripherals_error.append(self.events[key].model)

        # 重置机械臂事件
        try:
            if is_robot_error:
                # 重置机器人控制器内部错误事件
                self.robot.reset_event()
                # 重新加载机器人
                self.load_robot()
                # 清除相关事件
                for key in list(self.events.keys()):
                    if self.events[key].model == self.robot_model \
                            and self.events[key].code not in robot_defines.RobotErrorType.SpecialError:
                        self.events.pop(key)
                # 检查机械臂校准状态
                if hasattr(self.robot, 'is_calibrated'):
                    if not self.robot.is_calibrated:
                        event = {'type': robot_defines.RobotErrorType.RobotError_NotCalibration,
                                 'content': 'Robot %s is not calibration' % self.robot_model}
                        self.robot_callback(event)
        except Exception as err:
            logger.warning("Reset robot: %s with error: %s" % (self.robot_model, repr(err)))

        # 重置下装移动工具事件
        try:
            if self.vehicle_enable and is_vehicle_error:
                # 重置下装移动工具控制器内部错误事件
                self.vehicle.vehicle_reset()
                # 重新加载下装移动工具
                self.load_vehicle()
                # 清除相关事件
                for key in list(self.events.keys()):
                    if self.events[key].model == self.vehicle_model \
                            and self.events[key].code not in vehicle_defines.VehicleErrorType.SpecialError:
                        self.events.pop(key)
                # 检查下装移动工具回零状态
                if hasattr(self.vehicle, 'is_homed') and not self.vehicle.is_homed:
                    event = {'type': vehicle_defines.VehicleErrorType.VehicleError_NotHomed,
                             'content': 'Vehicle %s is not homed' % self.vehicle_model}
                    self.vehicle_callback(event)
        except Exception as err:
            logger.warning("Reset vehicle: %s with error: %s" % (self.vehicle_model, repr(err)))

        # 重置外围设备事件
        for name in is_peripherals_error:
            try:
                # 重置外围设备
                interface = self.peripherals[name]
                interface.peripheral_reset()
                # 复位外围设备，包含归零等动作
                for peripheral in self.peripheral_group.keys():
                    if name == self.peripheral_group[peripheral]["interface"]:
                        peripheral_type = PeripheralType.check(self.peripheral_group[peripheral]["type"])  # 检查类型
                        # 转板位
                        if peripheral_type == PeripheralType.Rotary:
                            self.__peripheral_rotation(peripheral, PeripheralRotaryActionType.Home, None)
                            self.__peripheral_rotation(peripheral, PeripheralRotaryActionType.RotationAsync,
                                                       PeripheralRotaryValueType.Forward0)
                        # 带定位装置板位
                        if peripheral_type == PeripheralType.PlateSite:
                            interface.home(self.peripheral_group[peripheral]["id"])
                        # 导轨板位
                        if peripheral_type == PeripheralType.Slider:
                            interface.home(self.peripheral_group[peripheral]["id"])
                            have_lock = self.peripheral_group[peripheral]["have_lock"]
                            if have_lock:
                                if "lock_interface" in self.peripheral_group[peripheral].keys():
                                    lock_interface_name = self.peripheral_group[peripheral]["lock_interface"]
                                    lock_interface = self.peripherals[lock_interface_name]
                                    lock_interface.home(self.peripheral_group[peripheral]["lock_id"])
                                else:
                                    interface.home(self.peripheral_group[peripheral]["lock_id"])
                # 清除相关事件
                for key in list(self.events.keys()):
                    if self.events[key].model == name \
                            and self.events[key].code not in peripherals_defines.PeripheralErrorType.SpecialError:
                        self.events.pop(key)
            except Exception as err:
                logger.warning("Reset perpheral interface: %s with error: %s" % (name, repr(err)))

        # 清除记录
        self.clear_cur_location_offset()
        if recover:
            self.safe()
        else:
            if clear:
                self.cache.set_process_type(ProcessType.Safe)
                self.cache.set_pose("SAFE", "Base")
                self.cache.set_switch(1)
                self.cache.set_process_id(0)
                self.cache.set_eoat("DEFAULT")

        if not self.events:
            self.state.Recover()
        # Add by sjhuang 20240522

        if self.is_software_estop:
            self.is_software_estop = False
        if self.is_estop:
            self.is_estop = False

    @_initialized
    def clear_jaka_zu3(self):
        self.robot.reset_event()
        self.cache.set_process_type(ProcessType.Safe)
        self.cache.set_pose("SAFE", "Base")
        self.cache.set_switch(1)
        self.cache.set_process_id(0)
        self.cache.set_eoat("DEFAULT")
        if not self.events:
            self.state.Recover()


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
        waypoint_data = self.sql.fetch_one("SELECT * FROM t_waypoints WHERE Area='%s' AND Pose='%s'" % (area, pose))
        if waypoint_data is None:
            # 插入数据库
            self.sql.commit("INSERT INTO t_waypoints SET Joints='%s', Pos='%s', Ori='%s', Area='%s', Pose='%s';"
                            % (value['joint'], value['pos'], value['ori'], area, pose))
        else:
            # 更新数据库
            self.sql.commit("UPDATE t_waypoints SET Joints='%s', Pos='%s', Ori='%s', Location='%s' "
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
            poses = ast.literal_eval(poses)
        if not isinstance(poses, list):
            error_message = "Unrecognized poses type"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
        # 检查计算类型
        _type = CalcType.check(calc_type)
        # 下装位置类型
        vehicle_position_type = None
        if self.vehicle_enable:
            vehicle_position_type = self.vehicle.get_vehicle_position_type()
        # 无深度板架
        if _type == CalcType.NO_DEEP_HOTEL:
            # 多列多层
            if area_row > 1 and area_col > 1 and area_deep == 1:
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
                    pos1 = copy.deepcopy(ast.literal_eval(way_point1["Pos"]))
                    pos2 = copy.deepcopy(ast.literal_eval(way_point2["Pos"]))
                    pos3 = copy.deepcopy(ast.literal_eval(way_point3["Pos"]))
                    pos4 = copy.deepcopy(ast.literal_eval(way_point4["Pos"]))
                    # Ori
                    ori1 = copy.deepcopy(ast.literal_eval(way_point1["Ori"]))
                    ori2 = copy.deepcopy(ast.literal_eval(way_point2["Ori"]))
                    ori3 = copy.deepcopy(ast.literal_eval(way_point3["Ori"]))
                    ori4 = copy.deepcopy(ast.literal_eval(way_point4["Ori"]))
                    # Vehicle
                    if vehicle_position_type == vehicle_defines.VehiclePositionType.NumberAxis:
                        location1 = copy.deepcopy(ast.literal_eval(way_point1["Location"]))
                        location2 = copy.deepcopy(ast.literal_eval(way_point2["Location"]))
                        location3 = copy.deepcopy(ast.literal_eval(way_point3["Location"]))
                        location4 = copy.deepcopy(ast.literal_eval(way_point4["Location"]))
                    else:
                        location1 = copy.deepcopy(way_point1["Location"])
                        location2 = copy.deepcopy(way_point2["Location"])
                        location3 = copy.deepcopy(way_point3["Location"])
                        location4 = copy.deepcopy(way_point4["Location"])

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
                        # 2023.01.19 nyz update
                        if self.vehicle_enable:
                            if vehicle_position_type == vehicle_defines.VehiclePositionType.NumberAxis:
                                row_location_min = location1 + (location3 - location1) * row / (area_row - 1)
                                row_location_max = location2 + (location4 - location2) * row / (area_row - 1)
                        for col in range(area_col):
                            # Pos
                            pos = [0.0, 0.0, 0.0]
                            for index in range(3):
                                pos[index] = row_pos_min[index] + \
                                             (row_pos_max[index] - row_pos_min[index]) * col / (area_col - 1)
                            ori = self.__calc_quaternions(row_ori_min, row_ori_max, col / (area_col - 1))
                            if self.vehicle_enable:
                                if vehicle_position_type == vehicle_defines.VehiclePositionType.NumberAxis:
                                    location = row_location_min + \
                                               (row_location_max - row_location_min) * col / (area_col - 1)
                                else:
                                    location = location1
                                    # 默认数值
                                    # if self.vehicle_model == "SEER":
                                    #     location = ""
                                    # else:
                                    #     location = 0.0
                            preview = ast.literal_eval(way_point1["Joints"])
                            if row < area_row / 2 and col < area_col / 2:
                                preview = ast.literal_eval(way_point1["Joints"])
                            elif row < area_row / 2 and col >= area_col / 2:
                                preview = ast.literal_eval(way_point2["Joints"])
                            elif row >= area_row / 2 and col < area_col / 2:
                                preview = ast.literal_eval(way_point3["Joints"])
                            elif row >= area_row / 2 and col >= area_col / 2:
                                preview = ast.literal_eval(way_point4["Joints"])
                            calc_waypoint = self.robot.inverse_kin(preview, pos, ori)
                            calc_area = "%s_R%dC%dD%d" % (area, row + 1, col + 1, 1)
                            self.sql.commit("UPDATE t_waypoints SET Joints='%s', Pos='%s', Ori='%s', Location='%s' "
                                            "WHERE Area='%s' AND Pose='%s';"
                                            % (calc_waypoint['joint'], pos, ori, location, calc_area, pose))
                        # 2023.01.19 nyz update end
            # 一列多层
            elif area_row > 1 and area_col == 1 and area_deep == 1:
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
                    pos1 = copy.deepcopy(ast.literal_eval(way_point1["Pos"]))
                    pos2 = copy.deepcopy(ast.literal_eval(way_point2["Pos"]))
                    # Ori
                    ori1 = copy.deepcopy(ast.literal_eval(way_point1["Ori"]))
                    ori2 = copy.deepcopy(ast.literal_eval(way_point2["Ori"]))
                    # Vehicle
                    if vehicle_position_type == vehicle_defines.VehiclePositionType.NumberAxis:
                        location1 = copy.deepcopy(ast.literal_eval(way_point1["Location"]))
                        location2 = copy.deepcopy(ast.literal_eval(way_point2["Location"]))
                    else:
                        location1 = copy.deepcopy(way_point1["Location"])
                        location2 = copy.deepcopy(way_point2["Location"])
                    for row in range(area_row):
                        pos = [0.0, 0.0, 0.0]
                        for index in range(3):
                            pos[index] = pos1[index] + (pos2[index] - pos1[index]) * row / (area_row - 1)
                        ori = self.__calc_quaternions(ori1, ori2, row / (area_row - 1))
                        # 2023.01.19 nyz update
                        if self.vehicle_enable:
                            if vehicle_position_type == vehicle_defines.VehiclePositionType.NumberAxis:
                                location = location1 + (location2 - location1) * row / (area_row - 1)
                            else:
                                location = location1
                        # if self.vehicle_enable:
                        #     location = location1 + (location2 - location1) * row / (area_row - 1)
                        # else:
                        #     if self.vehicle_model == "SEER":
                        #         location = ""
                        #     else:
                        #         location = 0.0
                        # 2023.01.19 nyz update end
                        preview = ast.literal_eval(way_point1["Joints"])
                        if row < area_row / 2:
                            preview = ast.literal_eval(way_point1["Joints"])
                        elif row >= area_row / 2:
                            preview = ast.literal_eval(way_point2["Joints"])
                        calc_waypoint = self.robot.inverse_kin(preview, pos, ori)
                        calc_area = "%s_R%dC%dD%d" % (area, row + 1, 1, 1)
                        self.sql.commit("UPDATE t_waypoints SET Joints='%s', Pos='%s', Ori='%s', Location='%s' "
                                        "WHERE Area='%s' AND Pose='%s';"
                                        % (calc_waypoint['joint'], pos, ori, location, calc_area, pose))
            # 多列一层
            elif area_row == 1 and area_col > 1 and area_deep == 1:
                pass
                # TODO
            # 多行多列
            elif area_row == 1 and area_col > 1 and area_deep > 1:
                # 生成关键名称
                area1 = "%s_R%dC%dD%d" % (area, 1, 1, 1)
                area2 = "%s_R%dC%dD%d" % (area, 1, 1, area_deep)
                area3 = "%s_R%dC%dD%d" % (area, 1, area_col, 1)
                area4 = "%s_R%dC%dD%d" % (area, 1, area_col, area_deep)
                key_areas = [area1, area2, area3, area4]
                key_poses = self.__get_key_poses(key_areas, areas, poses)
                for pose in key_poses.keys():
                    way_point1 = key_poses[pose][area1]
                    way_point2 = key_poses[pose][area2]
                    way_point3 = key_poses[pose][area3]
                    way_point4 = key_poses[pose][area4]
                    # Joints
                    # Pos
                    pos1 = copy.deepcopy(ast.literal_eval(way_point1["Pos"]))
                    pos2 = copy.deepcopy(ast.literal_eval(way_point2["Pos"]))
                    pos3 = copy.deepcopy(ast.literal_eval(way_point3["Pos"]))
                    pos4 = copy.deepcopy(ast.literal_eval(way_point4["Pos"]))
                    # Ori
                    ori1 = copy.deepcopy(ast.literal_eval(way_point1["Ori"]))
                    ori2 = copy.deepcopy(ast.literal_eval(way_point2["Ori"]))
                    ori3 = copy.deepcopy(ast.literal_eval(way_point3["Ori"]))
                    ori4 = copy.deepcopy(ast.literal_eval(way_point4["Ori"]))
                    # Vehicle
                    if vehicle_position_type == vehicle_defines.VehiclePositionType.NumberAxis:
                        location1 = copy.deepcopy(ast.literal_eval(way_point1["Location"]))
                        location2 = copy.deepcopy(ast.literal_eval(way_point2["Location"]))
                        location3 = copy.deepcopy(ast.literal_eval(way_point3["Location"]))
                        location4 = copy.deepcopy(ast.literal_eval(way_point4["Location"]))
                    else:
                        location1 = copy.deepcopy(way_point1["Location"])
                        location2 = copy.deepcopy(way_point2["Location"])
                        location3 = copy.deepcopy(way_point3["Location"])
                        location4 = copy.deepcopy(way_point4["Location"])
                    # 计算
                    pos = None
                    ori = None
                    location = None
                    col_location_min = None
                    col_location_max = None
                    for col in range(area_col):
                        col_pos_min = [0.0, 0.0, 0.0]
                        col_pos_max = [0.0, 0.0, 0.0]
                        for index in range(3):
                            col_pos_min[index] = pos1[index] + (pos3[index] - pos1[index]) * col / (area_col - 1)
                            col_pos_max[index] = pos2[index] + (pos4[index] - pos2[index]) * col / (area_col - 1)
                        col_ori_min = self.__calc_quaternions(ori1, ori3, col / (area_col - 1))
                        col_ori_max = self.__calc_quaternions(ori2, ori4, col / (area_col - 1))
                        # 2023.01.19 nyz update
                        if self.vehicle_enable:
                            if vehicle_position_type == vehicle_defines.VehiclePositionType.NumberAxis:
                                col_location_min = location1 + (location3 - location1) * col / (area_col - 1)
                                col_location_max = location2 + (location4 - location2) * col / (area_col - 1)
                        for deep in range(area_deep):
                            # Pos
                            pos = [0.0, 0.0, 0.0]
                            for index in range(3):
                                pos[index] = col_pos_min[index] + \
                                             (col_pos_max[index] - col_pos_min[index]) * deep / (area_deep - 1)
                            ori = self.__calc_quaternions(col_ori_min, col_ori_max, deep / (area_deep - 1))
                            if self.vehicle_enable:
                                if vehicle_position_type == vehicle_defines.VehiclePositionType.NumberAxis:
                                    location = col_location_min + \
                                               (col_location_max - col_location_min) * deep / (area_deep - 1)
                                else:
                                    location = location1
                                    # 默认数值
                                    # if self.vehicle_model == "SEER":
                                    #     location = ""
                                    # else:
                                    #     location = 0.0
                            preview = ast.literal_eval(way_point1["Joints"])
                            if col < area_col / 2 and deep < area_deep / 2:
                                preview = ast.literal_eval(way_point1["Joints"])
                            elif col < area_col / 2 and deep >= area_deep / 2:
                                preview = ast.literal_eval(way_point2["Joints"])
                            elif col >= area_col / 2 and deep < area_deep / 2:
                                preview = ast.literal_eval(way_point3["Joints"])
                            elif col >= area_col / 2 and deep >= area_deep / 2:
                                preview = ast.literal_eval(way_point4["Joints"])
                            calc_waypoint = self.robot.inverse_kin(preview, pos, ori)
                            calc_area = "%s_R%dC%dD%d" % (area, 1, col + 1, deep + 1)
                            self.sql.commit("UPDATE t_waypoints SET Joints='%s', Pos='%s', Ori='%s', Location='%s' "
                                            "WHERE Area='%s' AND Pose='%s';"
                                            % (calc_waypoint['joint'], pos, ori, location, calc_area, pose))
                        # 2023.01.19 nyz update end
            # 一行多列
            elif area_row == 1 and area_col > 1 and area_deep == 1:
                # 生成关键名称
                area1 = "%s_R%dC%dD%d" % (area, 1, 1, 1)
                area2 = "%s_R%dC%dD%d" % (area, 1, area_col, 1)
                key_areas = [area1, area2]
                key_poses = self.__get_key_poses(key_areas, areas, poses)
                # 计算
                pos = None
                ori = None
                location = None
                col_location_min = None
                col_location_max = None
                for pose in key_poses.keys():
                    way_point1 = key_poses[pose][area1]
                    way_point2 = key_poses[pose][area2]
                    # Joints
                    # Pos
                    pos1 = copy.deepcopy(ast.literal_eval(way_point1["Pos"]))
                    pos2 = copy.deepcopy(ast.literal_eval(way_point2["Pos"]))
                    # Ori
                    ori1 = copy.deepcopy(ast.literal_eval(way_point1["Ori"]))
                    ori2 = copy.deepcopy(ast.literal_eval(way_point2["Ori"]))
                    # Vehicle
                    location1 = copy.deepcopy(ast.literal_eval(way_point1["Location"]))
                    location2 = copy.deepcopy(ast.literal_eval(way_point2["Location"]))
                    for col in range(area_col):
                        pos = [0.0, 0.0, 0.0]
                        for index in range(3):
                            pos[index] = pos1[index] + (pos2[index] - pos1[index]) * col / (area_col - 1)
                        ori = self.__calc_quaternions(ori1, ori2, col / (area_col - 1))
                        # 2023.01.19 nyz update
                        if self.vehicle_enable:
                            if vehicle_position_type == vehicle_defines.VehiclePositionType.NumberAxis:
                                location = location1 + (location2 - location1) * col / (area_col - 1)
                            else:
                                location = location1
                        # if self.vehicle_enable:
                        #     location = location1 + (location2 - location1) * col / (area_col - 1)
                        # else:
                        #     if self.vehicle_model == "SEER":
                        #         location = ""
                        #     else:
                        #         location = 0.0
                        # 2023.01.19 nyz update end
                        preview = ast.literal_eval(way_point1["Joints"])
                        if col < area_col / 2:
                            preview = ast.literal_eval(way_point1["Joints"])
                        elif col >= area_col / 2:
                            preview = ast.literal_eval(way_point2["Joints"])
                        calc_waypoint = self.robot.inverse_kin(preview, pos, ori)
                        calc_area = "%s_R%dC%dD%d" % (area, 1, col + 1, 1)
                        self.sql.commit("UPDATE t_waypoints SET Joints='%s', Pos='%s', Ori='%s', Location='%s' "
                                        "WHERE Area='%s' AND Pose='%s';"
                                        % (calc_waypoint['joint'], pos, ori, location, calc_area, pose))
            # 多行一列
            elif area_row == 1 and area_col == 1 and area_deep > 1:
                pass
                # TODO
            else:
                error_message = "Area %s is not support" % area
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
            if self.base_mode != OFFLINE:
                robot_waypoint = self.robot.get_current_waypoint()
                value = copy.deepcopy(robot_waypoint)
                # 2023.01.19 nyz update
                if self.vehicle_enable:
                    vehicle_location = self.vehicle.get_vehicle_location()
                    value['location'] = copy.deepcopy(vehicle_location)
                else:
                    value['location'] = None
                # if self.vehicle_model == "SEER":
                #     if self.vehicle_enable:
                #         vehicle_location = self.vehicle.GetLocation()
                #         value['location'] = copy.deepcopy(vehicle_location)
                #     else:
                #         value['location'] = ""
                # else:
                #     if self.vehicle_enable:
                #         slide_position = self.vehicle.read_servo_position()
                #         value['location'] = copy.deepcopy(slide_position)
                #     else:
                #         value['location'] = 0.0
                # 2023.01.19 nyz update end
        except robot_defines.RobotError as err:
            logger.error(err.message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, err.message)
        except vehicle_defines.VehicleError as err:
            logger.error(err.message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, err.message)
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
        if self.camera_model == "Realsense" or self.camera_model == "Daheng":
            ret = self.camera.calibrate(location)
            if location == 'ViewTeach':
                return ret
            tag_type = self.sql.fetch_one("SELECT AreaType FROM t_areas WHERE AreaName='%s';" % location)
            if tag_type["AreaType"] == "rotationtag":
                current_pos = self.robot.get_current_waypoint()
                current_pos_matrix = numpy.array(OrientationMethod.quaternion_matrix(current_pos['ori']))
                current_pos_matrix[0][3] = current_pos["pos"][0]
                current_pos_matrix[1][3] = current_pos["pos"][1]
                current_pos_matrix[2][3] = current_pos["pos"][2]
                rotation_center_matrix = numpy.dot(current_pos_matrix, self.camera_mounting_matrix)
                ext = [rotation_center_matrix[0][3], rotation_center_matrix[1][3]]
                self.sql.commit("UPDATE t_location SET Extension='%s' WHERE Area = '%s';" % (str(ext), location))
            return ret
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
        if self.camera_model == "Realsense" or self.camera_model == "Daheng":
            return self.camera.get_offset(location)
        else:
            error_message = "Unsupported camera type"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

    @_initialized
    def set_cur_location_offset(self, location, name, location_offset):
        """
            设置当前定位偏差

            :param location: 当前定位点
            :param name: 标签名称
            :param location_offset: 当前定位偏差
            :return:
        """
        self.__set_cur_location_offset(location, name, location_offset)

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

    @_initialized
    def align_location(self, area):
        try:
            r_range = self.camera_r_range
            p_range = self.camera_p_range
            max_align_times = self.camera_align_times
            align_times = 0
            while True:
                time.sleep(self.camera_sleep)
                align_times += 1
                print("The %s times align" % align_times)
                offset = self.get_location_offset(area)
                print("offset x:{0}  y:{1}  rz:{2}".format(offset[0], offset[1], offset[2]))
                # 2024.1.11 camera相关偏移配置及计算  nyz update
                # 判断是否需要修正
                if abs(offset[2]) < r_range and abs(offset[0]) < p_range and abs(offset[1]) < p_range:
                    print("match range! offset x:{0}  y:{1}  rz:{2}".format(offset[0], offset[1], offset[2]))
                    break
                # 修正
                # 获取当前位置信息
                current_pos = self.robot.get_current_waypoint()
                current_pos_matrix = numpy.array(OrientationMethod.quaternion_matrix(current_pos['ori']))
                current_pos_matrix[0][3] = current_pos["pos"][0]
                current_pos_matrix[1][3] = current_pos["pos"][1]
                current_pos_matrix[2][3] = current_pos["pos"][2]
                # current_pos_matrix 是手矩阵
                print("当前位姿矩阵: %s" % current_pos_matrix)
                # 眼矩阵(已转图像坐标系)
                sys_now_pos_matrix = numpy.dot(current_pos_matrix, self.camera_mounting_matrix)
                # xyz偏差矩阵
                pos_offset_matrix = numpy.array([
                    [1.0, 0.0, 0.0, -(offset[0] * 0.8) / 1000],
                    [0.0, 1.0, 0.0, -(offset[1] * 0.8) / 1000],
                    [0.0, 0.0, 1.0, -(offset[3] * 0.8) / 1000],
                    [0.0, 0.0, 0.0, 1.0]
                ])
                # 修正目标矩阵
                target_xy_matrix = numpy.dot(sys_now_pos_matrix, pos_offset_matrix)
                # 姿态偏移 (目前只修正rz)
                rotate_loc = offset[2] * 0.8
                offset_rotate_matrix = numpy.array(OrientationMethod.euler_matrix(0.0, 0.0, rotate_loc))
                # 修正目标矩阵
                target_matrix = numpy.dot(target_xy_matrix, offset_rotate_matrix)
                # 转为机器人运动修正矩阵
                target_robot_matrix = numpy.dot(target_matrix, numpy.linalg.pinv(self.camera_mounting_matrix))
                print("机器人新姿态的矩阵: %s" % target_robot_matrix)
                new_target_qua = OrientationMethod.quaternion_from_matrix(target_robot_matrix[0:3, 0:3])
                new_target = copy.deepcopy(current_pos)
                ############ ↓ 英矽ngs agv上傲博机械臂 某些角度下逆解时1轴会转360度的bug 修正对应 ↓  ############
                current_j1 = new_target["joint"][0]
                ############ ↑ 英矽ngs agv上傲博机械臂 某些角度下逆解时1轴会转360度的bug 修正对应 ↑ ############
                new_target["ori"] = new_target_qua
                new_target["pos"] = [target_robot_matrix[0][3],
                                     target_robot_matrix[1][3],
                                     target_robot_matrix[2][3]]
                print("姿态偏移-计算后姿态: %s" % new_target)
                waypoints = self.robot.inverse_kin(new_target["joint"],
                                                   new_target["pos"],
                                                   new_target["ori"])
                print("位置偏移-逆解后姿态: %s" % waypoints)
                ############ ↓ 英矽ngs agv上傲博机械臂 某些角度下逆解时1轴会转360度的bug 修正对应 ↓ ############
                inverse_j1 = waypoints["joint"][0]
                if abs(current_j1 - inverse_j1) > math.pi:
                    logger.warning("发生逆解1关节反向")
                    # 发生逆解1关节反向了 需要转向
                    if inverse_j1 > 0:
                        waypoints["joint"][0] = waypoints["joint"][0] - (2 * math.pi)
                    else:
                        waypoints["joint"][0] = waypoints["joint"][0] + (2 * math.pi)
                    # forward check
                    waypoint_forward = self.robot.forward_kin(waypoints["joint"])
                    forward = robot2normal(waypoint_forward, self.robot_config["axis_type"])
                    if abs(forward["pose"][0] - waypoints["pos"][0]) > 0.001 or abs(forward["pose"][1] - waypoints["pos"][1]) > 0.001 \
                            or abs(forward["pose"][2] - waypoints["pos"][2]) > 0.001:
                        logger.warning("发生逆解1关节反向,修正处理失败")
                        raise ExecuteError(XIMAGING_ERROR_LOC_UNKNOWN, "发生逆解1关节反向, 修正处理失败")
                    logger.warning("转向后 waypoints: {0}".format(waypoints))
                ############ ↑ 英矽ngs agv上傲博机械臂 某些角度下逆解时1轴会转360度的bug 修正对应 ↑ ############
                jvel = self.jvel * 0.01
                jacc = self.jacc * 0.01
                # 设置关节最大加速度
                self.robot.set_joint_vel(jvel)
                # 设置关节最大加速度
                self.robot.set_joint_acc(jacc)
                self.robot.move_joint(waypoints["joint"], waypoints["pos"], waypoints["ori"], block=True)


                if align_times >= max_align_times:
                    logger.warning("Too much align times")
                    raise ExecuteError(XIMAGING_ERROR_LOC_ILLEGAL_LOCATION, "camera action error: Too much align times")
        except BaseError as err:
            raise err
        except Exception as err:
            raise ExecuteError(XIMAGING_ERROR_LOC_UNKNOWN, repr(err))

    @_initialized
    def track_align_location(self, area):
        try:
            r_range = self.camera_r_range
            p_range = self.camera_p_range
            max_align_times = 1000
            align_times = 0
            check_time = None
            while True:
                # time.sleep(self.camera_sleep)
                align_times += 1
                print("The %s times align" % align_times)
                try:
                    offset = self.get_location_offset(area)
                except Exception as err:
                    time.sleep(0.5)
                    continue
                print("offset x:{0}  y:{1}  rz:{2}".format(offset[0], offset[1], offset[2]))
                # 2024.1.11 camera相关偏移配置及计算  nyz update
                # 判断是否需要修正
                if abs(offset[2]) < r_range and abs(offset[0]) < p_range and abs(offset[1]) < p_range:
                    if check_time is None:
                        check_time = time.monotonic()
                    elif time.monotonic() > check_time + 3:
                        print("match range! offset x:{0}  y:{1}  rz:{2}".format(offset[0], offset[1], offset[2]))
                        break
                else:
                    check_time = None
                    align_times = 0
                # 修正
                # 获取当前位置信息
                current_pos = self.robot.get_current_waypoint()
                current_pos_matrix = numpy.array(OrientationMethod.quaternion_matrix(current_pos['ori']))
                current_pos_matrix[0][3] = current_pos["pos"][0]
                current_pos_matrix[1][3] = current_pos["pos"][1]
                current_pos_matrix[2][3] = current_pos["pos"][2]
                # current_pos_matrix 是手矩阵
                print("当前位姿矩阵: %s" % current_pos_matrix)
                # 眼矩阵(已转图像坐标系)
                sys_now_pos_matrix = numpy.dot(current_pos_matrix, self.camera_mounting_matrix)
                # xyz偏差矩阵
                pos_offset_matrix = numpy.array([
                    [1.0, 0.0, 0.0, -(offset[0] * 0.8) / 1000],
                    [0.0, 1.0, 0.0, -(offset[1] * 0.8) / 1000],
                    [0.0, 0.0, 1.0, -(offset[3] * 0.8) / 1000],
                    [0.0, 0.0, 0.0, 1.0]
                ])
                # 修正目标矩阵
                target_xy_matrix = numpy.dot(sys_now_pos_matrix, pos_offset_matrix)
                # 姿态偏移 (目前只修正rz)
                rotate_loc = offset[2] * 0.8
                offset_rotate_matrix = numpy.array(OrientationMethod.euler_matrix(0.0, 0.0, rotate_loc))
                # 修正目标矩阵
                target_matrix = numpy.dot(target_xy_matrix, offset_rotate_matrix)
                # 转为机器人运动修正矩阵
                target_robot_matrix = numpy.dot(target_matrix, numpy.linalg.pinv(self.camera_mounting_matrix))
                print("机器人新姿态的矩阵: %s" % target_robot_matrix)
                new_target_qua = OrientationMethod.quaternion_from_matrix(target_robot_matrix[0:3, 0:3])
                new_target = copy.deepcopy(current_pos)
                ############ ↓ 英矽ngs agv上傲博机械臂 某些角度下逆解时1轴会转360度的bug 修正对应 ↓  ############
                current_j1 = new_target["joint"][0]
                ############ ↑ 英矽ngs agv上傲博机械臂 某些角度下逆解时1轴会转360度的bug 修正对应 ↑ ############
                new_target["ori"] = new_target_qua
                new_target["pos"] = [target_robot_matrix[0][3],
                                     target_robot_matrix[1][3],
                                     target_robot_matrix[2][3]]
                print("姿态偏移-计算后姿态: %s" % new_target)
                waypoints = self.robot.inverse_kin(new_target["joint"],
                                                   new_target["pos"],
                                                   new_target["ori"])
                print("位置偏移-逆解后姿态: %s" % waypoints)
                ############ ↓ 英矽ngs agv上傲博机械臂 某些角度下逆解时1轴会转360度的bug 修正对应 ↓ ############
                inverse_j1 = waypoints["joint"][0]
                if abs(current_j1 - inverse_j1) > math.pi:
                    logger.warning("发生逆解1关节反向")
                    # 发生逆解1关节反向了 需要转向
                    if inverse_j1 > 0:
                        waypoints["joint"][0] = waypoints["joint"][0] - (2 * math.pi)
                    else:
                        waypoints["joint"][0] = waypoints["joint"][0] + (2 * math.pi)
                    # forward check
                    waypoint_forward = self.robot.forward_kin(waypoints["joint"])
                    forward = robot2normal(waypoint_forward, self.robot_config["axis_type"])
                    if abs(forward["pose"][0] - waypoints["pos"][0]) > 0.001 or abs(forward["pose"][1] - waypoints["pos"][1]) > 0.001 \
                            or abs(forward["pose"][2] - waypoints["pos"][2]) > 0.001:
                        logger.warning("发生逆解1关节反向,修正处理失败")
                        raise ExecuteError(XIMAGING_ERROR_LOC_UNKNOWN, "发生逆解1关节反向, 修正处理失败")
                    logger.warning("转向后 waypoints: {0}".format(waypoints))
                ############ ↑ 英矽ngs agv上傲博机械臂 某些角度下逆解时1轴会转360度的bug 修正对应 ↑ ############
                jvel = self.jvel * 0.5
                jacc = self.jacc * 0.2
                # 设置关节最大加速度
                self.robot.set_joint_vel(jvel)
                # 设置关节最大加速度
                self.robot.set_joint_acc(jacc)
                self.robot.move_joint(waypoints["joint"], waypoints["pos"], waypoints["ori"], block=True)

                if align_times >= max_align_times:
                    logger.warning("Too much align times")
                    raise ExecuteError(XIMAGING_ERROR_LOC_ILLEGAL_LOCATION, "camera action error: Too much align times")
        except BaseError as err:
            raise err
        except Exception as err:
            raise ExecuteError(XIMAGING_ERROR_LOC_UNKNOWN, repr(err))

    @_initialized
    def calc_pose_base_location_robot(self, current_pos, base_pos, target_pos):
        try:
            # 相机迭代逼近后的位姿矩阵
            current_pos_matrix = numpy.array(OrientationMethod.quaternion_matrix(current_pos['ori']))
            current_pos_matrix[0][3] = current_pos["pos"][0]
            current_pos_matrix[1][3] = current_pos["pos"][1]
            current_pos_matrix[2][3] = current_pos["pos"][2]
            # 标签示教时的位姿矩阵
            base_pos_matrix = numpy.array(OrientationMethod.quaternion_matrix(base_pos['ori']))
            base_pos_matrix[0][3] = base_pos["pos"][0]
            base_pos_matrix[1][3] = base_pos["pos"][1]
            base_pos_matrix[2][3] = base_pos["pos"][2]

            # 目标点示教时的位姿矩阵
            target_pos_matrix = numpy.array(OrientationMethod.quaternion_matrix(target_pos['ori']))
            target_pos_matrix[0][3] = target_pos["pos"][0]
            target_pos_matrix[1][3] = target_pos["pos"][1]
            target_pos_matrix[2][3] = target_pos["pos"][2]

            # 计算偏差矩阵
            # transfer_matrix = numpy.dot(numpy.linalg.inv(base_pos_matrix), current_pos_matrix)
            transfer_matrix = numpy.dot(base_pos_matrix, numpy.linalg.inv(current_pos_matrix))
            # 计算目标位置矩阵
            # calc_target_pos_matrix = numpy.dot(target_pos_matrix, transfer_matrix)
            calc_target_pos_matrix = numpy.dot(numpy.linalg.inv(transfer_matrix), target_pos_matrix)

            # 转换四元数
            calc_target_pos_qua = OrientationMethod.quaternion_from_matrix(calc_target_pos_matrix[0:3, 0:3])
            # 构建路点
            calc_target_pos = copy.deepcopy(target_pos)
            calc_target_pos["ori"] = calc_target_pos_qua
            calc_target_pos["pos"] = [calc_target_pos_matrix[0][3],
                                      calc_target_pos_matrix[1][3],
                                      calc_target_pos_matrix[2][3]]
            # 逆解算
            calc_target_pos = self.robot.inverse_kin(calc_target_pos["joint"],
                                                     calc_target_pos["pos"],
                                                     calc_target_pos["ori"])
            if calc_target_pos is None:
                raise ExecuteError(XIMAGING_ERROR_LOC_UNKNOWN, "Inverse kinematics failed in calc pose base location")
            return calc_target_pos
        except BaseError as err:
            raise err
        except Exception as err:
            raise ExecuteError(XIMAGING_ERROR_LOC_UNKNOWN, repr(err))

    @_initialized
    def calc_pose_correction(self, current_pos, base_pos, target_pos):
        try:
            # 相机迭代逼近后的位姿矩阵
            current_pos_matrix = numpy.array(OrientationMethod.quaternion_matrix(current_pos['ori']))
            current_pos_matrix[0][3] = current_pos["pos"][0]
            current_pos_matrix[1][3] = current_pos["pos"][1]
            current_pos_matrix[2][3] = current_pos["pos"][2]

            # 标签示教时的位姿矩阵
            base_pos_matrix = numpy.array(OrientationMethod.quaternion_matrix(base_pos['ori']))
            base_pos_matrix[0][3] = base_pos["pos"][0]
            base_pos_matrix[1][3] = base_pos["pos"][1]
            base_pos_matrix[2][3] = base_pos["pos"][2]

            # 目标点示教时的位姿矩阵
            target_pos_matrix = numpy.array(OrientationMethod.quaternion_matrix(target_pos['ori']))
            target_pos_matrix[0][3] = target_pos["pos"][0]
            target_pos_matrix[1][3] = target_pos["pos"][1]
            target_pos_matrix[2][3] = target_pos["pos"][2]

            # 计算 标签示教时位姿 到 目标板位示教位姿 的位移矩阵
            move_matrix = numpy.dot(numpy.linalg.inv(base_pos_matrix), target_pos_matrix)
            # 计算 目标板位新的位姿
            new_matrix = numpy.dot(current_pos_matrix, move_matrix)

            # 转换四元数
            calc_target_pos_qua = OrientationMethod.quaternion_from_matrix(new_matrix[0:3, 0:3])
            # 构建路点
            calc_target_pos = copy.deepcopy(target_pos)
            calc_target_pos["ori"] = calc_target_pos_qua
            calc_target_pos["pos"] = [new_matrix[0][3],
                                      new_matrix[1][3],
                                      new_matrix[2][3]]
            # 逆解算
            calc_target_pos = self.robot.inverse_kin(calc_target_pos["joint"],
                                                     calc_target_pos["pos"],
                                                     calc_target_pos["ori"])
            if calc_target_pos is None:
                raise ExecuteError(XIMAGING_ERROR_LOC_UNKNOWN, "Inverse kinematics failed in calc pose base location")
            return calc_target_pos

        except BaseError as err:
            raise err
        except Exception as err:
            raise ExecuteError(XIMAGING_ERROR_LOC_UNKNOWN, repr(err))

    @_initialized
    def calc_pose_base_location(self, current_pos, base_pos, target_pos):
        try:
            current_pos = normal2robot(current_pos, self.robot_config["axis_type"])
            base_pos = normal2robot(base_pos, self.robot_config["axis_type"])
            target_pos = normal2robot(target_pos, self.robot_config["axis_type"])
            # 当前位姿旋转矩阵
            current_pos_matrix = numpy.array(OrientationMethod.quaternion_matrix(current_pos['ori']))
            current_pos_matrix[0][3] = current_pos["pos"][0]
            current_pos_matrix[1][3] = current_pos["pos"][1]
            current_pos_matrix[2][3] = current_pos["pos"][2]
            # 拍照点旋转矩阵
            base_pos_matrix = numpy.array(OrientationMethod.quaternion_matrix(base_pos['ori']))
            base_pos_matrix[0][3] = base_pos["pos"][0]
            base_pos_matrix[1][3] = base_pos["pos"][1]
            base_pos_matrix[2][3] = base_pos["pos"][2]

            # 目标点旋转矩阵
            target_pos_matrix = numpy.array(OrientationMethod.quaternion_matrix(target_pos['ori']))
            target_pos_matrix[0][3] = target_pos["pos"][0]
            target_pos_matrix[1][3] = target_pos["pos"][1]
            target_pos_matrix[2][3] = target_pos["pos"][2]

            # 计算偏差矩阵
            # transfer_matrix = numpy.dot(numpy.linalg.inv(base_pos_matrix), current_pos_matrix)
            transfer_matrix = numpy.dot(base_pos_matrix, numpy.linalg.inv(current_pos_matrix))
            # 计算目标位置矩阵
            # calc_target_pos_matrix = numpy.dot(target_pos_matrix, transfer_matrix)
            calc_target_pos_matrix = numpy.dot(numpy.linalg.inv(transfer_matrix), target_pos_matrix)
            # 转换四元数
            calc_target_pos_qua = OrientationMethod.quaternion_from_matrix(calc_target_pos_matrix[0:3, 0:3])
            # 构建路点
            calc_target_pos = copy.deepcopy(target_pos)
            calc_target_pos["ori"] = calc_target_pos_qua
            calc_target_pos["pos"] = [calc_target_pos_matrix[0][3],
                                      calc_target_pos_matrix[1][3],
                                      calc_target_pos_matrix[2][3]]
            # 逆解算
            calc_target_pos = self.robot.inverse_kin(calc_target_pos["joint"],
                                                     calc_target_pos["pos"],
                                                     calc_target_pos["ori"])
            return robot2normal(calc_target_pos, self.robot_config["axis_type"])
        except BaseError as err:
            raise err
        except Exception as err:
            raise ExecuteError(XIMAGING_ERROR_LOC_UNKNOWN, repr(err))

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
        except vehicle_defines.VehicleError as err:
            logger.error(err.message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, err.message)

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
            if self.base_mode != OFFLINE and self.vehicle_enable:
                # TODO 根据下装移动工具的数据类型判断传入的参数类型是否正确
                # 2023.01.19 nyz update
                if acceleration > self.vehicle_acc:
                    acceleration = self.vehicle_acc
                self.vehicle.vehicle_goto_position(position, velocity, acceleration)
            else:
                time.sleep(1)
        except vehicle_defines.VehicleError as err:
            logger.error(err.message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, err.message)

    # 2023.12.21 nyz add
    @_initialized
    def vehicle_get_map_list(self):
        """
            下装移动工具获取地图列表信息
            :return: 地图列表信息
        """
        try:
            if self.base_mode != OFFLINE and self.vehicle_enable:
                # if self.vehicle_model == "SEER":
                if self.vehicle.get_vehicle_position_type() == vehicle_defines.VehiclePositionType.Map2D:
                    return self.vehicle.get_status_map()
                else:
                    raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Illegal vehicle model.")
            else:
                time.sleep(1)
        except vehicle_defines.VehicleError as err:
            logger.error(err.message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, err.message)

    @_initialized
    def vehicle_get_load_map(self, map_name):
        """
            下装移动工具获取地图信息

            :param map_name: 地图名称

            :return: 地图信息
        """
        try:
            if self.base_mode != OFFLINE and self.vehicle_enable:
                # if self.vehicle_model == "SEER":
                if self.vehicle.get_vehicle_position_type() == vehicle_defines.VehiclePositionType.Map2D:
                    return self.vehicle.get_map_data(map_name)
                else:
                    raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Illegal vehicle model.")
            else:
                time.sleep(1)
        except vehicle_defines.VehicleError as err:
            logger.error(err.message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, err.message)

    # 2023.12.21 nyz add end

    # 2023.04.26 nyz add
    @_initialized
    def vehicle_stop(self):
        """
            下装停止移动

            :return:
        """
        try:
            if self.base_mode != OFFLINE and self.vehicle_enable:
                # 2023.01.19 nyz update
                self.vehicle.vehicle_stop()
                # if self.vehicle_model == "SEER":
                #     pass
                # else:
                #     self.vehicle.servo_stop()
                # 2023.01.19 nyz update end
            else:
                time.sleep(1)
        except vehicle_defines.VehicleError as err:
            logger.error(err.message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, err.message)

    # 2023.04.26 nyz add end

    @_initialized
    def vehicle_reset(self):
        """
            重置下装移动工具错误

            :return:
        """
        try:
            if self.base_mode != OFFLINE and self.vehicle_enable:
                # 2023.01.19 nyz update
                self.vehicle.vehicle_reset()
                # if self.vehicle_model == "SEER":
                #     pass
                # else:
                #     self.vehicle.servo_reset()
                # 2023.01.19 nyz update end
            else:
                time.sleep(1)
        except vehicle_defines.VehicleError as err:
            logger.error(err.message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, err.message)

    @_initialized
    def get_vehicle_location(self):
        """
            获取当前下装移动工具位置信息

            :return:
        """
        if self.vehicle_enable:
            # 2023.01.19 nyz update
            vehicle_location = self.vehicle.get_vehicle_location()
            return copy.deepcopy(vehicle_location)
            # if self.vehicle_model == "SEER":
            #     vehicle_location = self.vehicle.GetLocation()
            #     return copy.deepcopy(vehicle_location)
            # else:
            #     slide_position = self.vehicle.read_servo_position()
            #     return copy.deepcopy(slide_position)
            # 2023.01.19 nyz update end
        else:
            error_message = "Vehicle is not enable"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

    @_initialized
    def get_vehicle_lock(self):
        """
            获取当前下装移动工具控制权信息

            :return:
        """
        try:
            if self.base_mode != OFFLINE and self.vehicle_enable:
                # 2023.01.19 nyz update
                cur_lock = self.vehicle.get_cur_lock()
                return copy.deepcopy(cur_lock)
                # if self.vehicle_model == "SEER":
                #     cur_lock = self.vehicle.get_cur_lock()
                #     return copy.deepcopy(cur_lock)
                # else:
                #     return {'create_on': '', 'locked': False, 'ret_code': 0}
                # 2023.01.19 nyz update end
            else:
                time.sleep(1)
        except vehicle_defines.VehicleError as err:
            logger.error(err.message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, err.message)

    @_initialized
    def get_vehicle_battery(self):
        """
            获取当前下装移动工具电池信息

            :return:
        """
        try:
            if self.base_mode != OFFLINE and self.vehicle_enable:
                # 2023.01.19 nyz update
                cur_lock = self.vehicle.get_battery()
                return copy.deepcopy(cur_lock)
                # if self.vehicle_model == "SEER":
                #     cur_lock = self.vehicle.get_battery()
                #     return copy.deepcopy(cur_lock)
                # else:
                #     return {'auto_charge': False, 'battery_cycle': 0, 'battery_level': 0.0,
                #             'battery_temp': 0.0, 'battery_user_data': '', 'charging': False,
                #             'create_on': '', 'current': 0.0, 'manual_charge': False,
                #             'max_charge_current': 0.0, 'max_charge_voltage': 0.0, 'ret_code': 0, 'voltage': 0.0}
                # 2023.01.19 nyz update end
            else:
                time.sleep(1)
        except vehicle_defines.VehicleError as err:
            logger.error(err.message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, err.message)

    # 2023.01.19 nyz update
    def vehicle_control_motion(self, vx=0, vy=0, vw=0):
        """
            下装持续的方向运动开始
        """
        vel_x = vx / 100
        vel_y = vy / 100
        vel_w = vw / 100
        if self.vehicle.is_support_direction_motion():
            return self.vehicle.vehicle_direction_motion_start(vel_x, vel_y, vel_w)
        else:
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "vehicle not Support direction motion.")

    def vehicle_control_keep(self):
        """
            下装持续的方向运动保持
        """
        if self.vehicle.is_support_direction_motion():
            return self.vehicle.vehicle_direction_motion_keep()

    def vehicle_control_stop(self):
        """
            下装持续的方向运动停止
        """
        if self.vehicle.is_support_direction_motion():
            return self.vehicle.vehicle_direction_motion_stop()

    # 2023.01.19 nyz update end
    # endregion

    # region 上装机械臂控制
    # 2023.04.11 nyz add
    @_initialized
    def set_joints_stepping(self, steps, velocity, acceleration, block=True):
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
        if self.base_mode != OFFLINE:
            jvel = self.jvel * motion_vel_percent
            jacc = self.jacc * motion_acc_percent
            waypoint = self.robot.get_current_waypoint()
            robot_joints = list(waypoint['joint'])
            if len(steps) != len(robot_joints):
                error_message = "'steps' is not match number of axis"
                logger.error(error_message)
                raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
            # Modify by sjhuang 20240527 输入角度步进强制转换为位置步进
            joint_steps = copy.deepcopy(steps)
            for i in range(len(self.robot_config["axis_type"])):
                if self.robot_config["axis_type"][i] == AxisType.REVOLUTE:
                    joint_steps[i] = math.radians(steps[i])
                elif self.robot_config["axis_type"][i] == AxisType.PRISMATIC:  # TODO 目前输入角度步进强制转换为位置步进
                    joint_steps[i] = (steps[i] / 1000)
                else:
                    joint_steps[i] = (steps[i] / 1000)
            # Modify by sjhuang 20240527 end
            # Update by sjhuang 20240527 增加范围限制
            joints = copy.deepcopy(robot_joints)
            for i in range(len(robot_joints)):
                joints[i] = joint_steps[i] + robot_joints[i]
                if self.robot_config["axis_type"][i] == AxisType.REVOLUTE:
                    if joints[i] > self.robot_upper[i]:
                        joints[i] = self.robot_upper[i] - 0.5
                    if joints[i] < self.robot_lower[i]:
                        joints[i] = self.robot_lower[i] + 0.5
                elif self.robot_config["axis_type"][i] == AxisType.PRISMATIC:
                    if joints[i] > self.robot_upper[i]:
                        joints[i] = self.robot_upper[i] - 0.0005
                    if joints[i] < self.robot_lower[i]:
                        joints[i] = self.robot_lower[i] + 0.0005
            # 设置需要运动的关节, 由于获取的当前角度进行运动，可能导致其他轴出现累计位移
            joint_index = copy.deepcopy(steps)
            for i in range(len(joint_index)):
                if abs(steps[i]) != 0:
                    joint_index[i] = 1
                else:
                    joint_index[i] = 0
            # Update by sjhuang 20240527 end
            # 设置关节最大加速度
            self.robot.set_joint_vel(jvel)
            # 设置关节最大加速度
            self.robot.set_joint_acc(jacc)
            self.robot.move_joint(joints, waypoint['pos'], waypoint['ori'],
                                  block=False, index=joint_index, stepping=True)

    @_initialized
    def set_pose_stepping(self, steps, velocity, acceleration, block=True):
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
        if self.base_mode != OFFLINE:
            # TODO 步进运动功能需下沉到每个机器人中实现，不一定所有的机器人都遵循姿态movej和位置movel
            moveL_flg = False
            if steps[0] == 0 and steps[1] == 0 and steps[2] == 0:
                moveL_flg = False
            else:
                moveL_flg = True
            waypoint = {'joint': [0.0 for _ in range(self.robot_config["axis_number"])], 'pose': steps}
            waypoint = normal2robot(waypoint, self.robot_config["axis_type"])
            stepping_waypoint = self.robot.get_stepping_value(waypoint)
            if not moveL_flg:
                jvel = self.jvel * motion_vel_percent
                jacc = self.jacc * motion_acc_percent
                # 设置关节最大加速度
                self.robot.set_joint_vel(jvel)
                # 设置关节最大加速度
                self.robot.set_joint_acc(jacc)
                self.robot.move_joint(stepping_waypoint['joint'],
                                      stepping_waypoint['pos'],
                                      stepping_waypoint['ori'], block=False, stepping=True)
            else:
                lvel = self.lvel * motion_vel_percent
                lacc = self.lacc * motion_acc_percent
                self.robot.set_line_vel(lvel)
                self.robot.set_line_acc(lacc)
                self.robot.move_line(stepping_waypoint['joint'],
                                     stepping_waypoint['pos'],
                                     stepping_waypoint['ori'], block=False, stepping=True)

    def set_pose_tuning(self, directions, vel, acc):
        """
            设置机械臂示教运动

            :param directions: 运动方向
            :param vel: 速度
            :param acc: 加速度
            :return:
        """
        try:
            waypoint = self.robot.get_max_value(directions, float(self.work_radius), vel)
            if waypoint is None:
                error_message = "Can not get max value in current waypoint"
                logger.error(error_message)
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
            motion_vel_percent = vel / 100
            motion_acc_percent = acc / 100
            lvel = self.lvel * motion_vel_percent
            lacc = self.lacc * motion_acc_percent
            if directions in ("z+", "z-", "x+", "x-", "y+", "y-"):
                self.motion_start_movel(waypoint['joint'], waypoint['pos'], waypoint['ori'], lvel, lacc)
                return True
            elif directions in ("rz+", "rz-", "rx+", "rx-", "ry+", "ry-"):
                self.motion_start_move_rotate(waypoint['joint'], waypoint['pos'], waypoint['ori'], lvel, lacc)
                return True
            else:
                error_message = "Directions error in set pose tuning"
                logger.error(error_message)
                raise AssertError(XIMAGING_ERROR_PARAMS, error_message)
        except robot_defines.RobotError as err:
            logger.error(err.message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, err.message)

    def keep_pose_tuning(self):
        self.keep_motion()

    def stop_pose_tuning(self):
        self.stop_motion()

    def set_joints_tuning(self, directions, vel, acc):
        """
            设置机械臂单关节示教运动

            :param directions: 关节调整方向
            :param vel: 关节速度
            :param acc: 关节加速度
            :return:
        """
        try:
            wp = self.robot.get_current_waypoint()
            for index, item in enumerate(directions):
                if item != 0:
                    target = 0.0
                    # 2023.11.14 nyz add
                    if self.robot_config["axis_type"][index] == AxisType.REVOLUTE:
                        if item > 0:
                            target = math.radians(self.robot_upper[index] - 2.0)
                        elif item < 0:
                            target = math.radians(self.robot_lower[index] + 2.0)
                    elif self.robot_config["axis_type"][index] == AxisType.PRISMATIC:
                        if item > 0:
                            target = self.robot_upper[index] - 0.0005
                        elif item < 0:
                            target = self.robot_lower[index] + 0.0005
                    wp['joint'][index] = target
            motion_vel_percent = vel / 100
            motion_acc_percent = acc / 100
            jvel = self.jvel * motion_vel_percent
            jacc = self.jacc * motion_acc_percent
            robot_joints = wp['joint']
            pos = wp['pos']
            ori = wp['ori']
            self.motion_start_movej(robot_joints, pos, ori, jvel, jacc, index=directions)
            return True
        except robot_defines.RobotError as err:
            logger.error(err.message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, err.message)

    def keep_joints_tuning_alive(self):
        self.keep_motion()

    def stop_joints_tuning_alive(self):
        self.stop_motion()

    def set_motion(self, waypoint, motion, vel, acc):
        """
            设置机械臂示教运动

            :param waypoint: 路点信息
            :param motion: 运动模式
            :param vel: 速度
            :param acc: 加速度
            :return:
        """
        if isinstance(waypoint, str):
            waypoint = ast.literal_eval(waypoint)

        try:
            waypoint = normal2robot(waypoint, self.robot_config["axis_type"])
            motion_mode = MotionType.check(motion)
            motion_vel_percent = vel / 100
            motion_acc_percent = acc / 100
            if self.base_mode != OFFLINE:
                if motion_mode == MotionType.JMove:
                    robot_joints = waypoint['joint']
                    robot_pos = waypoint['pos']
                    robot_ori = waypoint['ori']
                    jvel = self.jvel * motion_vel_percent
                    jacc = self.jacc * motion_acc_percent
                    self.motion_start_movej(robot_joints, robot_pos, robot_ori, jvel, jacc)
                elif motion_mode == MotionType.LMove:
                    # now_wp = self.robot.get_current_waypoint()
                    waypoint_kin = self.robot.inverse_kin(waypoint['joint'],
                                                          waypoint['pos'], waypoint['ori'])
                    lvel = self.lvel * motion_vel_percent
                    lacc = self.lacc * motion_acc_percent
                    self.motion_start_movel(waypoint_kin['joint'], waypoint['pos'], waypoint['ori'], lvel, lacc)
            else:
                logger.info("base_mode is offline")
            return True
        except robot_defines.RobotError as err:
            logger.error(err.message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, err.message)

    def motion_start_movel(self, joints, pos, ori, lvel, lacc):
        # 获取机械臂末端最大线速度(m/s)
        self.robot.set_line_vel(lvel)
        # 设置机械臂末端最大加速度(m/s)
        self.robot.set_line_acc(lacc)
        # 开始示教运动
        self.robot.teach_motion_start("MoveL", joints, pos, ori)
        # 开始Keep线程
        # Modify by sjhuang 20240528
        if self.motion_keeping is not None:
            self.stop_motion()
        self.motion_keeping = threading.Thread(target=self.keep_motion_check)
        self.motion_keeping.daemon = True
        self.motion_keeping_timestamp = time.monotonic()
        self.motion_keeping.start()
        # Modify by sjhuang 20240528 end

    def motion_start_movej(self, joints, pos, ori, jvel, jacc, index=None):
        # 设置关节最大速度
        self.robot.set_joint_vel(jvel)
        # 设置关节最大加速度
        self.robot.set_joint_acc(jacc)
        # 开始示教运动
        self.robot.teach_motion_start("MoveJ", joints, pos, ori, index=index)
        # 开始Keep线程
        # Modify by sjhuang 20240528
        if self.motion_keeping is not None:
            self.stop_motion()
        self.motion_keeping = threading.Thread(target=self.keep_motion_check)
        self.motion_keeping.daemon = True
        self.motion_keeping_timestamp = time.monotonic()
        self.motion_keeping.start()
        # Modify by sjhuang 20240528 end

    def motion_start_move_rotate(self, joints, pos, ori, jvel, jacc, index=None):
        # 设置关节最大速度
        self.robot.set_joint_vel(jvel)
        # 设置关节最大加速度
        self.robot.set_joint_acc(jacc)
        # 开始示教运动
        self.robot.teach_motion_start("MoveRotate", joints, pos, ori)
        # 开始Keep线程
        # Modify by sjhuang 20240528
        if self.motion_keeping is not None:
            self.stop_motion()
        self.motion_keeping = threading.Thread(target=self.keep_motion_check)
        self.motion_keeping.daemon = True
        self.motion_keeping_timestamp = time.monotonic()
        self.motion_keeping.start()
        # Modify by sjhuang 20240528 end

    def keep_motion_check(self):
        """
            检查机械臂示教运动是否要超时停止

            :param 无
            :return True
        """
        self.motion_keeping_flag = True
        while self.motion_keeping_flag:
            # 超时500毫秒没有收到keep，停止机械臂
            now = time.monotonic()  # datetime.datetime.now()
            if now > self.motion_keeping_timestamp:
                dtime = now - self.motion_keeping_timestamp
                if dtime > 0.5:
                    break
            time.sleep(0.1)
        # Stop robot motion
        self.robot.stop_motion()

    def keep_motion(self):
        """
            保持机械臂示教运动

            :param 无
            :return True
        """
        self.motion_keeping_timestamp = time.monotonic()
        return True

    def stop_motion(self):
        """
            停止机械臂示教运动

            :param 无
            :return True
        """
        # Stop robot motion
        try:
            self.robot.stop_motion()
        except robot_defines.RobotError as err:
            logger.warning(err.message)
        self.motion_keeping_flag = True
        if self.motion_keeping is not None:
            self.motion_keeping.join(0.1)
        self.motion_keeping = None

    # 2023.04.11 nyz add end

    @_initialized
    def robot_shutdown(self):
        """
            机械臂关机
            :return:
        """
        try:
            if self.base_mode != OFFLINE:
                self.robot.robot_shutdown()
                return True
            else:
                time.sleep(1)
        except robot_defines.RobotError as err:
            logger.error(err.message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, err.message)

    @_initialized
    def robot_stop(self):
        """
            机械臂停止
            :return:
        """
        try:
            if self.base_mode != OFFLINE:
                self.robot.robot_stop()
            else:
                time.sleep(1)
        except robot_defines.RobotError as err:
            logger.error(err.message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, err.message)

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
            waypoint = ast.literal_eval(waypoint)

        try:
            waypoint = normal2robot(waypoint, self.robot_config["axis_type"])
            motion_mode = MotionType.check(motion)
            motion_vel_percent = vel / 100
            motion_acc_percent = acc / 100
            if self.base_mode != OFFLINE:
                if motion_mode == MotionType.Adapting:
                    if self.cache.get_switch():
                        motion_mode = MotionType.JMove
                    else:
                        motion_mode = MotionType.LMove

                if motion_mode == MotionType.JMove:
                    robot_joints = waypoint['joint']
                    jvel = self.jvel * motion_vel_percent
                    jacc = self.jacc * motion_acc_percent
                    # 设置关节最大加速度
                    self.robot.set_joint_vel(jvel)
                    # 设置关节最大加速度
                    self.robot.set_joint_acc(jacc)
                    self.robot.move_joint(robot_joints, waypoint['pos'], waypoint['ori'])
                elif motion_mode == MotionType.LMove:
                    kin = self.robot.inverse_kin(waypoint['joint'], waypoint['pos'], waypoint['ori'])
                    robot_joints = kin['joint']
                    lvel = self.lvel * motion_vel_percent
                    lacc = self.lacc * motion_acc_percent
                    # 获取机械臂末端最大线加速度(m/s)
                    self.robot.set_line_vel(lvel)
                    # 设置机械臂末端最大线加速度(m/s)
                    self.robot.set_line_acc(lacc)
                    self.robot.move_line(robot_joints, waypoint['pos'], waypoint['ori'])
            else:
                time.sleep(1)
        except robot_defines.RobotError as err:
            logger.error(err.message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, err.message)

    @_initialized
    def forward(self, waypoint):
        """
            机械臂正解

            :param waypoint:
            :return:
        """
        if isinstance(waypoint, str):
            waypoint = ast.literal_eval(waypoint)
        if "joint" not in waypoint:
            error_message = "key 'joint' not in waypoint"
            logger.error(error_message)
            raise ParamError(XIMAGING_ERROR_PARAMS, error_message)
        waypoint = normal2robot(waypoint, self.robot_config["axis_type"])
        waypoint_forward = self.robot.forward_kin(waypoint['joint'])
        return robot2normal(waypoint_forward, self.robot_config["axis_type"])

    @_initialized
    def inverse(self, waypoint):
        """
            机械臂逆解

            :param waypoint: 机械臂点位

            :return:
        """
        if isinstance(waypoint, str):
            waypoint = ast.literal_eval(waypoint)
        if "pose" not in waypoint:
            error_message = "key 'pose' not in waypoint"
            logger.error(error_message)
            raise ParamError(XIMAGING_ERROR_PARAMS, error_message)
        waypoint = normal2robot(waypoint, self.robot_config["axis_type"])
        waypoint_inverse = self.robot.inverse_kin(waypoint["joint"],
                                                  waypoint["pos"],
                                                  waypoint["ori"])
        return robot2normal(waypoint_inverse, self.robot_config["axis_type"])

    @_initialized
    def robot_calibrate(self, forced=False):
        """
            机械臂校准

            :param forced: 强制校准

            :return:
        """
        try:
            self.__robot_to_safe(forced=forced)
        except robot_defines.RobotError as err:
            logger.error(err.message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, err.message)

    @_initialized
    def robot_release(self):
        """
            机械臂关节解锁（开启示教模式）

            :return:
        """
        try:
            if hasattr(self.robot, 'release'):
                return self.robot.release()
            else:
                raise AssertError(XIMAGING_ERROR_ASSERT, "'Release' is not supported in Robot: %s" % self.robot_model)
        except BaseError as err:
            raise err
        except Exception as err:
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Release failed with error: %s" % repr(err))

    @_initialized
    def robot_hold(self):
        """
            机械臂关节上锁（关闭示教模式）

            :return:
        """
        try:
            if hasattr(self.robot, 'hold'):
                return self.robot.hold()
            else:
                raise AssertError(XIMAGING_ERROR_ASSERT, "'Hold' is not supported in Robot: %s" % self.robot_model)
        except BaseError as err:
            raise err
        except Exception as err:
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Hold failed with error: %s" % repr(err))

    @_initialized
    def robot_teaching_identify(self):
        """
            拖拽示教模型参数自整定

            :return:
        """
        try:
            if hasattr(self.robot, 'teaching_identify'):
                return self.robot.teaching_identify()
            else:
                raise AssertError(XIMAGING_ERROR_ASSERT,
                                  "'Teaching Identify' is not supported in Robot: %s" % self.robot_model)
        except BaseError as err:
            raise err
        except Exception as err:
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Teaching Identify failed with error: %s" % repr(err))

    @_initialized
    def robot_collision_identify(self):
        """
            碰撞模型参数自整定

            :return:
        """
        try:
            if hasattr(self.robot, 'collision_identify'):
                return self.robot.collision_identify()
            else:
                raise AssertError(XIMAGING_ERROR_ASSERT,
                                  "'Collision Identify' is not supported in Robot: %s" % self.robot_model)
        except BaseError as err:
            raise err
        except Exception as err:
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Collision Identify failed with error: %s" % repr(err))

    # endregion

    # region 外围设备
    # 2023.03.13 nyz add
    @_initialized
    def grip_action(self, action_type, value, grasp=0, access=False, check_flag=1):
        """
            抓手动作控制

            :param action_type: 抓手动作名称
            :param value: 抓手动作参数
            :param grasp: 是否抓取物体
            :param access: 是否不检查
            :param check_flag: 是否检测夹爪执行结果状态 1检测(默认)  0不检测
            :return:
        """
        return self.__gripper_action(action_type, value, grasp=grasp, access=access, check_flag=check_flag)

    @_initialized
    def peripheral_action(self, peripheral, action, value):
        """
            外围设备动作

            :param peripheral: 外围设备名称
            :param action: 动作名称
            :param value: 动作参数
            :return:
        """
        return self.__peripheral_action(peripheral, action, value)

    # endregion

    # region 其他
    @_initialized
    def get_consumable(self, consumable):
        """
            获取耗材数据

            :param consumable: 耗材类型
            :return:
        """
        consumable_data = self.sql.fetch_one("SELECT * FROM t_consumable WHERE id='%s'" % consumable)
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
        # 2023.01.19 nyz update
        # poses_data = self.sql.fetch_all("SELECT * FROM t_waypoints")
        areas_data = self.sql.fetch_all("SELECT * FROM t_areas WHERE AreaType != 'apriltag' ")
        areas = list()
        for data in areas_data:
            # poses = list()
            # for pose in poses_data:
            #     if pose["Area"] == data["AreaName"]:
            #         poses.append({"pose": pose["Pose"], "description": pose["Description"]})
            areas.append({"name": data["AreaName"],
                          "zone": data["RealName"],
                          "alias": data["Alias"],
                          "EOAT": data["EOAT"],
                          "description": data["Description"],
                          "rotation": data["Rotation"]})
            # "poses": poses})
        return {"equipment_id": "", "areas": areas}

    # 2024.05.22 sjhuang add
    @_initialized
    def set_light(self, r, g, b, w=0x00):
        if self.statelight is not None:
            self.statelight.set_rgb(r, g, b, w)

    @_initialized
    def emergency_stop(self):
        self.is_software_estop = True
        try:
            self.vehicle_stop()
        except BaseError:
            pass

        try:
            self.robot_stop()
        except BaseError:
            pass

        logger.warning("Software emergency stop")

    # 2024.05.22 sjhuang add end
    # endregion
    # endregion

    ####################################################################################################################
    # region 流程相关
    def __exec_process(self, area, process_type, vel=None, acc=None, consumable=None, rotation=None,
                       vehicle=True, action=True, force_check=True, cover_type=CoverType.Normal, covered=0):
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
            :param cover_type: 是否开关盖动作
            :return:
        """
        result = None
        force_check = self.force_check
        process = self.__process(area, process_type)
        advance = False
        if OtherActionType.Inaction.name in process.action and self.robot_advance == 1:
            advance = True
        motion_block = True
        if PeripheralInkjetE800tActionType.PRINT_TXT.name in process.action:
            motion_block = False
        self.__motion(process, process_type, vel=vel, acc=acc, consumable=consumable, vehicle=vehicle,
                      cover_type=cover_type, covered=covered, advance=advance, block=motion_block)
        location = self.cache.get_location()
        if action and (location != 'HXCalculate'):
            try:
                result = self.__action(process.action, set_value=rotation, grasp=process.grasp,
                                       consumable=consumable, cover_type=cover_type)
            except ExecuteError as err:
                if "Gripper error" in err.message_text \
                        or "Object Falling" in err.message_text:
                    if force_check:
                        self.__to_safe(process.area)
                        raise err
                if "camera action error" in err.message_text:
                    self.__to_safe(process.area)
                    self.home()
                    self.clear_cur_location_offset()
                    self.cache.set_process_type(ProcessType.Safe)
                    self.cache.set_pose("SAFE", "Base")
                    self.cache.set_switch(1)
                    self.cache.set_process_id(0)
                    self.cache.set_eoat("DEFAULT")
                    raise err
                else:
                    raise err
        if result is not None and type(result) is dict:
            if "set_next_process_id" in result:
                if result["set_next_process_id"]:
                    return
        if location == 'ViewTeach' and CameraActionType.PoseCorrect.name in process.action:
            # 把当前位姿临时保存在'ViewTeach'中，不可直接更新标签位得数据
            wp = self.database.GetCurrentWaypoint()
            self.database.SaveWaypoint('ViewTeach', process.pose, wp)
        self.cache.set_process_type(process.process_type)
        self.cache.set_switch(process.switch)
        self.cache.set_process_id(process.next_process_id)
        return result

    def __exec_link_process(self, link, link_direction_type, target_process=ProcessType.Safe, end=False,
                            vel=None, acc=None, consumable=None, rotation=None, action=True, force_check=True,
                            cover_type=CoverType.Normal, covered=0):
        """
            执行捷径流程

            :param link: 捷径名称
            :param link_direction_type: 捷径方向
            :param target_process: 目标工作区域流程，用于恢复到正常流程中
            :param end: 捷径终点
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :param cover_type: 是否开关盖动作

            :return:
        """
        result = None
        force_check = self.force_check
        process = self.__link_process(link, link_direction_type, target_process, end)
        advance = False
        if process.action is None:
            if self.robot_advance == 1:
                advance = True
        else:
            if OtherActionType.Inaction.name in process.action and self.robot_advance == 1:
                advance = True
        self.__motion(process, process.process_type, vel=vel, acc=acc, consumable=consumable, cover_type=cover_type,
                      covered=covered, advance=advance)
        if action:
            try:
                result = self.__action(process.action, set_value=rotation, grasp=process.grasp,
                                       consumable=consumable, cover_type=cover_type)
            except ExecuteError as err:
                if "Gripper error" in err.message_text or "Object Falling" in err.message_text:
                    if force_check:
                        # update by nyz 2023.07.13
                        process = self.__process(process.area, ProcessType.Safe)
                        peripheral, action_type, value = process.action.split(COMMA)
                        peripheral = peripheral.strip()
                        action_type = action_type.strip()
                        value = value.strip()
                        if peripheral == ActionDeviceType.Gripper.name:
                            self.__gripper_action(action_type, value)
                        # update by nyz 2023.07.13 end
                        self.ready_to(process.area)
                        raise err
                else:
                    raise err
        self.cache.set_process_type(process.process_type)
        self.cache.set_switch(process.switch)
        self.cache.set_process_id(process.next_process_id)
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
        if not self.cache.get_switch():
            while True:
                # 循环检查
                self.__loop_check()
                self.__exec_process(area, ProcessType.Safe, vel=vel, acc=acc, consumable=consumable)
                if self.cache.get_switch():
                    break
                time.sleep(0.01)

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
        process_data = self.sql.fetch_all("SELECT * FROM t_process WHERE Area='%s' AND ProcessType='%s'"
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
        # 获取当前缓存
        current_area = self.cache.get_area()
        current_pose = self.cache.get_pose()
        current_process_id = self.cache.get_process_id()
        current_process_type = self.cache.get_process_type()
        # 安全回位流程
        if process_type == ProcessType.Safe:
            current_switch = self.cache.get_switch()
            # 当前区域与目标区域不匹配
            if current_area != area:
                # 当前区域非安全位，先回安全位
                if not current_switch:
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
                    if current_pose == processes[process_id].pose \
                            and current_process_id != processes[process_id].next_process_id:
                        logger.info(str(processes[process_id]))
                        target_process = processes[process_id]
                        break
                    elif current_pose == processes[process_id].pose \
                            and current_process_id == processes[process_id].next_process_id:
                        pid = current_process_id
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
            if current_area != area and current_process_type != process_type:
                # 从目标区域的最小值开始，第一个流程点
                process_id = min(list(processes.keys()))
                logger.info(str(processes[process_id]))
                return processes[process_id]
            # 当前区域与目标区域不匹配 TODO 由于某个BUG注释掉该代码。目前放开
            if current_area != area:
                print(current_area, area, current_process_type, process_type)
                # 从目标区域的最小值开始，第一个流程点
                process_id = min(list(processes.keys()))
                logger.info(str(processes[process_id]))
                return processes[process_id]
            # 当前区域与目标区域匹配，但流程不匹配 (当流程中存在另外一个流程无法查询到的点位时，从流程的第一个动作开始执行)
            # TODO 需要讨论是否有必要从相同的动作接续？
            elif current_area == area and current_process_type != process_type:
                print(current_area, area, current_process_type, process_type)
                # 查找目标区域流程中匹配动作的第一个位置开始执行
                target_processes = dict()
                for process in processes:
                    if current_pose == processes[process].pose:
                        target_processes[processes[process].process_id] = processes[process]
                if not target_processes:
                    if not self.cache.get_switch():
                        raise ExecuteError(XIMAGING_ERROR_EXECUTE, "current processes error")
                    # 获取当前的流程数据
                    current_process_data = self.sql.fetch_all("SELECT * FROM t_process WHERE Area='%s' AND ProcessType='%s'"
                                                              % (current_area, current_process_type.name))
                    if current_process_data is None:
                        error_message = "Can not find %s process in %s" % (current_process_type.name, current_area)
                        logger.error(error_message)
                        raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                    # 整理
                    current_processes = dict()
                    for c_index in range(len(current_process_data)):
                        c_process = Process(current_process_data[c_index])
                        current_processes[c_process.process_id] = c_process

                    next_current_process = current_processes[current_process_id]
                    print("current_area: {0}; current_process_type: {1}; current_process_id: {2}".format
                          (current_area, current_process_type, current_process_id))
                    return next_current_process
                    # process_id = min(list(processes.keys()))
                    # logger.info(str(processes[process_id]))
                    # return processes[process_id]
                else:
                    min_process_id = min(list(target_processes.keys()))
                    logger.info(str(target_processes[min_process_id]))
                    return target_processes[min_process_id]
            # 根据process_id执行
            else:
                pid = current_process_id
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
            link_process_data = self.sql.fetch_all("SELECT * FROM t_link_process WHERE Link='%s';" % link_name)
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
            if self.cache.get_area() == area_from and self.cache.get_pose() == pose_from \
                    and self.cache.get_process_type() != ProcessType.Link:
                # 不在捷径流程中，前往捷径流程起始点
                logger.info(str(link_processes[target_link_process_id]))
                return link_processes[target_link_process_id].to_process()
            else:
                # 在捷径流程中，按照process_id执行
                pid = self.cache.get_process_id()
                logger.info(str(link_processes[pid]))
                return link_processes[pid].to_process()
        else:
            # 终止捷径流程，恢复到正常流程中
            area = area_to
            target_process = ProcessType.check(target_process)
            process_data = self.sql.fetch_all("SELECT * FROM t_process WHERE Area='%s' AND ProcessType='%s'"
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
        process_data = self.sql.fetch_all(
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

    def __motion(self, process, motion_type, vel, acc, consumable, vehicle=True, cover_type=CoverType.Normal,
                 covered=0, advance=False, block=True):
        """
            执行流程动作

            :param process: 流程信息
            :param motion_type: 流程类型
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :param vehicle: 是否控制下装移动工具
            :param cover_type: 是否开关盖动作
            :param covered: 是否带着盖子 默认不带盖
            :return:
        """
        process_id = process.process_id
        area = process.area
        motion = process.motion
        pose = process.pose
        is_offset = process.is_offset
        motion_type = ProcessType.check(motion_type)
        waypoint_data = self.sql.fetch_one("SELECT * FROM t_waypoints WHERE Area='%s' AND Pose='%s'" % (area, pose))
        if waypoint_data is None:
            error_message = "Can not find waypoint %s in %s" % (pose, area)
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

        offset_grip = 0.0
        offset = self.cache.get_offset_z()
        # if area not in SpecialArea.names():
        if area != "LINK":
            area_data = self.sql.fetch_one("SELECT * FROM t_areas WHERE AreaName='%s'" % area)
            if area_data is None:
                error_message = "Can not find area %s" % area
                logger.error(error_message)
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

            if consumable is not None:
                consumable_data = self.sql.fetch_one("SELECT * FROM t_consumable WHERE id='%s'" % consumable)
                if consumable_data is None:
                    error_message = "Can not find consumable %s" % consumable
                    logger.error(error_message)
                    raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                if motion_type == ProcessType.Pick or motion_type == ProcessType.Work:
                    offset_bottom = consumable_data["offset_bottom"]
                    if covered == 1:
                        offset_bottom = consumable_data["offset_covered"]
                    # 内部凸起的点位，耗材内底边着陆
                    if (area_data["UplandZ"] != 0) and (consumable_data["offset_inside_z"] < area_data["UplandZ"]):
                        offset_grip = (offset_bottom - area_data["OffsetZ"]) \
                                      + (area_data["TeachPlateInsideZ"] - consumable_data["offset_inside_z"])
                        offset = offset_bottom
                    # 内部凸起的点位，但耗材底边着陆
                    elif (area_data["UplandZ"] != 0) and (consumable_data["offset_inside_z"] >= area_data["UplandZ"]):
                        offset_grip = (offset_bottom - area_data["OffsetZ"]) \
                                      - (area_data["UplandZ"] - area_data["TeachPlateInsideZ"])
                        offset = offset_bottom
                    # 正常平面点位
                    else:
                        offset_grip = offset_bottom - area_data["OffsetZ"]
                        offset = offset_bottom

                    # 开盖、关盖 动作
                    if cover_type == CoverType.Uncover:
                        uncover_z = consumable_data["offset_uncover_z"]
                        offset_grip = (uncover_z - offset_bottom) + offset_grip
                    elif cover_type == CoverType.Cover:
                        lid_bottom = consumable_data["offset_lid_bottom"]
                        offset_grip = (lid_bottom - offset_bottom) + offset_grip
                        # offset = (lid_bottom - offset_bottom)

                elif motion_type == ProcessType.Place:
                    offset_bottom = self.cache.get_offset_z()
                    # 内部凸起的点位，耗材内底边着陆
                    if (area_data["UplandZ"] != 0) and (consumable_data["offset_inside_z"] < area_data["UplandZ"]):
                        offset_grip = (offset_bottom - area_data["OffsetZ"]) \
                                      + (area_data["TeachPlateInsideZ"] - consumable_data["offset_inside_z"])
                    # 内部凸起的点位，但耗材底边着陆
                    elif (area_data["UplandZ"] != 0) and (consumable_data["offset_inside_z"] >= area_data["UplandZ"]):
                        offset_grip = (offset_bottom - area_data["OffsetZ"]) \
                                      - (area_data["UplandZ"] - area_data["TeachPlateInsideZ"])
                    # 正常平面点位
                    else:
                        offset_grip = offset_bottom - area_data["OffsetZ"]
                    # 开盖、关盖 动作
                    if cover_type == CoverType.Uncover:
                        lid_bottom = consumable_data["offset_lid_bottom"]
                        offset_grip = (lid_bottom - offset_bottom) + offset_grip
                    elif cover_type == CoverType.Cover:
                        uncover_z = consumable_data["offset_uncover_z"]
                        offset_grip = (uncover_z - offset_bottom) + offset_grip

                else:
                    offset_bottom = self.cache.get_offset_z()
                    if (area_data["UplandZ"] != 0) and (consumable_data["offset_inside_z"] < area_data["UplandZ"]):
                        offset_grip = (offset_bottom - area_data["OffsetZ"]) \
                                      + (area_data["TeachPlateInsideZ"] - consumable_data["offset_inside_z"])
                    else:
                        offset_grip = offset_bottom - area_data["OffsetZ"]
            else:
                if motion_type == ProcessType.Pick or motion_type == ProcessType.Work:
                    self.cache.set_offset_z(area_data["OffsetZ"])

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
            if vehicle and self.vehicle_enable:
                # 2023.01.19 nyz update
                # if self.vehicle_model == "SEER":
                if self.vehicle.get_vehicle_position_type() == vehicle_defines.VehiclePositionType.Map2D:
                    vehicle_location = str(position["Location"])
                else:
                    vehicle_location = float(position["Location"])
                # 2023.01.19 nyz update end
            # 2023.11.21 nyz add
            tag_info = self.__get_area_tag_info(area)
            location = self.cache.get_location()
            if location == 'HXCalculate':
                offset_grip = 0.0
            # Modify by sjhuang 修复LINK流程tag_info为None的情况
            if (tag_info is not None and tag_info["AreaType"] == AreaKind.DYNAMICALLY and is_offset) \
                    or (is_offset and (location == 'HXTemp' or location == 'HXCalculate')):
            # if (not (tag_info["TagArea"] is None or tag_info["TagArea"] == '')) and is_offset:
                cur_location_offset = self.get_cur_location_offset()["LocationOffset"][tag_info["TagArea"]]
                base_pos = self.__get_tag_waypoints(tag_info["TagArea"])
                # 格式转换
                cur_location_offset_robot = normal2robot(cur_location_offset, self.robot_config["axis_type"])
                base_pos_robot = {'joint': ast.literal_eval(base_pos["Joints"]),
                                  'pos': ast.literal_eval(base_pos["Pos"]),
                                  'ori': ast.literal_eval(base_pos["Ori"])}
                position_robot = {'joint': ast.literal_eval(position["Joints"]),
                                  'pos': ast.literal_eval(position["Pos"]),
                                  'ori': ast.literal_eval(position["Ori"])}
                # position = self.calc_pose_base_location_robot(cur_location_offset_robot, base_pos_robot, position_robot)
                if location == 'HXCalculate':
                    position = self.calc_pose_correction(cur_location_offset_robot, base_pos_robot, position_robot)
                else:
                    position = self.calc_pose_base_location_robot(cur_location_offset_robot, base_pos_robot, position_robot)
                robot_joints = position["joint"]
                robot_pos = position["pos"]
                robot_ori = position["ori"]

            elif tag_info is not None and tag_info["AreaType"] == AreaKind.DYROTATION and is_offset:
                # 角度旋转偏差
                cur_angle_offset = self.get_cur_location_offset()["LocationOffset"]["{0}".format(tag_info["TagArea"])]
                print("角度旋转偏差: {0}".format(cur_angle_offset))

                # 取得离心机的管数
                print("cur_angle_offset {0}".format(cur_angle_offset))
                index_self = int(area.split("_")[1])
                areas = self.sql.fetch_all("SELECT * FROM t_areas WHERE AreaType = 'dyrotation' AND TagArea ='%s'"
                                           % tag_info["TagArea"])
                cnt = len(areas)
                space_angle = 360 / cnt
                if abs(cur_angle_offset) > (space_angle / 2):
                    if cur_angle_offset < 0:
                        cur_angle_offset += 360
                    add_num = ((cur_angle_offset - (space_angle / 2)) // space_angle) + 1
                    new_index = int((index_self + add_num) % cnt)
                    if new_index == 0:
                        new_index = cnt
                    new_area = area.split("_")[0] + "_" + '{:0>2}'.format(new_index)
                    print("new_area : {0}".format(new_area))
                    position = self.sql.fetch_one("SELECT * FROM t_waypoints WHERE Area='%s' AND Pose='%s'"
                                                  % (new_area, pose))
                    if cur_angle_offset >= 360:
                        cur_angle_offset -= 360
                    cur_angle_offset -= space_angle * add_num
                    print("cur_angle_offset 2 {0}".format(cur_angle_offset))

                # 旋转中心坐标
                location_data = self.sql.fetch_one("SELECT Extension FROM t_location WHERE Area='%s';"
                                                   % tag_info["TagArea"])
                start_wp = dict()
                start_wp['joints'] = eval(position["Joints"])
                start_wp['pos'] = eval(position["Pos"])
                start_wp['ori'] = eval(position["Ori"])
                offset_z = 0
                if offset_grip != 0.0:
                    offset_z = offset_grip / 1000
                robot_new_wp = self.__calc_rotation_pos(eval(location_data["Extension"]),
                                                        cur_angle_offset, start_wp, offset_z)
                print("计算后的位姿：{0}".format(robot_new_wp))
                # 逆解算
                calc_new_pos = self.robot.inverse_kin(ast.literal_eval(position["Joints"]),
                                                      robot_new_wp["pos"],
                                                      robot_new_wp["ori"])
                robot_joints = calc_new_pos["joint"]
                robot_pos = calc_new_pos["pos"]
                robot_ori = calc_new_pos["ori"]
            else:
                # 2023.11.21 nyz add end
                robot_joints = ast.literal_eval(position["Joints"])
                robot_pos = ast.literal_eval(position["Pos"])
                robot_ori = ast.literal_eval(position["Ori"])

            if area != "LINK":
                print("offsetGrip: " + str(offset_grip))
                if self.base_mode != OFFLINE:
                    if is_offset:
                        if offset_grip != 0.0:
                            if tag_info["AreaType"] != AreaKind.DYROTATION:
                                robot_pos[2] = robot_pos[2] + offset_grip / 1000
                                inverse = self.robot.inverse_kin(robot_joints, robot_pos, robot_ori)
                                if inverse is None:
                                    error_message = "Can not inverse waypoint %s in %s" % (pose, area)
                                    logger.error(error_message)
                                    raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                                else:
                                    robot_joints = inverse['joint']
                                    self.cache.set_offset_z(offset)
                            else:  # AreaKind.DYROTATION 手动离心机的offset_grip偏移在__calc_rotation_pos中计算
                                pass
                        else:
                            self.cache.set_offset_z(offset)
                    else:
                        self.cache.set_offset_z(offset)
                else:
                    time.sleep(0.01)

            if self.base_mode != OFFLINE:
                if location == 'HXCalculate':
                    # 计算保存 robot_joints, robot_pos, robot_ori
                    self.database.UpdateWaypoint(area, pose, robot_joints, robot_pos, robot_ori)
                else:
                    # robot
                    if motion_mode == MotionType.Adapting:
                        if self.cache.get_switch():
                            motion_mode = MotionType.JMove
                        else:
                            motion_mode = MotionType.LMove

                    if "First" not in motion_mode.name:
                        # vehicle
                        if vehicle and self.vehicle_enable:
                            # 2023.01.19 nyz update
                            svel = self.vehicle_vel * motion_vel_percent
                            sacc = self.vehicle_acc * motion_acc_percent
                            self.vehicle.vehicle_goto_position(vehicle_location, svel, sacc)
                        if motion_mode == MotionType.JMove:
                            jvel = self.jvel * motion_vel_percent
                            jacc = self.jacc * motion_acc_percent
                            # 设置关节最大加速度
                            self.robot.set_joint_vel(jvel)
                            # 设置关节最大加速度
                            self.robot.set_joint_acc(jacc)
                            self.robot.move_joint(robot_joints, robot_pos, robot_ori, block=block, advance=advance)
                        elif motion_mode == MotionType.LMove:
                            lvel = self.lvel * motion_vel_percent
                            lacc = self.lacc * motion_acc_percent
                            # 获取机械臂末端最大线加速度(m/s)
                            self.robot.set_line_vel(lvel)
                            # 设置机械臂末端最大线加速度(m/s)
                            self.robot.set_line_acc(lacc)
                            self.robot.move_line(robot_joints, robot_pos, robot_ori, block=block, advance=advance)
                    else:
                        if motion_mode == MotionType.JMoveFirst:
                            jvel = self.jvel * motion_vel_percent
                            jacc = self.jacc * motion_acc_percent
                            # 设置关节最大加速度
                            self.robot.set_joint_vel(jvel)
                            # 设置关节最大加速度
                            self.robot.set_joint_acc(jacc)
                            self.robot.move_joint(robot_joints, robot_pos, robot_ori, block=block, advance=advance)
                        elif motion_mode == MotionType.LMoveFirst:
                            lvel = self.lvel * motion_vel_percent
                            lacc = self.lacc * motion_acc_percent
                            # 获取机械臂末端最大线加速度(m/s)
                            self.robot.set_line_vel(lvel)
                            # 设置机械臂末端最大线加速度(m/s)
                            self.robot.set_line_acc(lacc)
                            self.robot.move_line(robot_joints, robot_pos, robot_ori, block=block, advance=advance)

                        # vehicle
                        if vehicle and self.vehicle_enable:
                            # 2023.01.19 nyz update
                            svel = self.vehicle_vel * motion_vel_percent
                            sacc = self.vehicle_acc * motion_acc_percent
                            self.vehicle.vehicle_goto_position(vehicle_location, svel, sacc)
            else:
                time.sleep(0.01)
            self.cache.set_pose(area, pose)
        except robot_defines.RobotError as err:
            logger.error(err.message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, err.message)
        except vehicle_defines.VehicleError as err:
            logger.error(err.message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, err.message)

    def clear_action_queue(self):
        while not self.action_queue.empty():
            data = self.action_queue.get()

    def __action(self, action, set_value=None, grasp=0, access=False, consumable=None, cover_type=CoverType.Normal):
        """
            拆分设备动作，并执行

            :param action: 流程动作
            :param set_value: 设置的参数
            :param grasp: 是否抓取物体
            :param access: 是否外部输入
            :param consumable: 耗材类型
            :param cover_type: 是否开关盖动作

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
            try:
                if action_type == "?":
                    data = self.action_queue.get()
                    action_type, value = data.split(COMMA)
                elif value == "?":
                    value = self.action_queue.get()
            except Exception as err:
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, "action data format is abnormal.")
            value = value.strip()
            if peripheral == ActionDeviceType.Gripper.name:
                return self.__gripper_action(action_type, value,
                                             grasp=grasp, access=access,
                                             consumable=consumable, cover_type=cover_type)
            elif peripheral == ActionDeviceType.Other.name:
                if action_type == OtherActionType.Wait.name:
                    time.sleep(int(value))
                # 2024.05.09 fast by NYZ start
                elif action_type == OtherActionType.Inaction.name:
                    return
                # 2024.05.09 fast by NYZ end
                elif action_type == OtherActionType.SwitchGripper.name:
                    self.switch_gripper(int(value))
                # 2024.06.28 update by NYZ start
                elif action_type == OtherActionType.PickBacteria.name:
                    value = json.loads(self.cache.get_location_offset(), strict=False)["point_list"]
                    if isinstance(value, list):
                        now_area = self.cache.get_area()
                        now_pose = self.cache.get_pose()
                        pw_bottle_mouth = self.sql.fetch_one("SELECT * FROM t_waypoints WHERE Area='%s' AND Pose='%s'" % (now_area, now_pose))
                        process_id = self.cache.get_process_id()
                        process_type = self.cache.get_process_type()
                        next_process_id = self.sql.fetch_one("SELECT NextProcessId FROM t_process WHERE Area='%s' AND ProcessType='%s' AND ProcessId=%d"
                                                             % (now_area, process_type.name, process_id))
                        next_pose = self.sql.fetch_one("SELECT Pose FROM t_process WHERE Area='%s' AND ProcessType='%s' AND ProcessId=%d"
                                                       % (now_area, process_type.name, int(next_process_id["NextProcessId"])))
                        pw_bottle_bottom = self.sql.fetch_one("SELECT * FROM t_waypoints WHERE Area='%s' AND Pose='%s'" % (now_area, next_pose["Pose"]))

                        time.sleep(2)
                        for i in range(len(value)):
                            position_target1 = value[i][0]
                            # matrix_target1 = self.get_new_matrix_pick_bacteria_rz(pw_bottle_mouth, pw_bottle_bottom, position_target1)
                            matrix_target1 = self.get_new_matrix_pick_bacteria(pw_bottle_mouth, pw_bottle_bottom, position_target1)
                            ori_new1 = OrientationMethod.quaternion_from_matrix(matrix_target1)
                            new_waypoint1 = self.robot.inverse_kin(eval(pw_bottle_mouth["Joints"]), [matrix_target1[0][3], matrix_target1[1][3], matrix_target1[2][3]], ori_new1)
                            if new_waypoint1 is None:
                                raise ExecuteError(XIMAGING_ERROR_EXECUTE, "target inverse error.")
                            self.robot.move_line(new_waypoint1["joint"], new_waypoint1["pos"], new_waypoint1["ori"], block=True)
                            time.sleep(2)

                            position_target2 = value[i][1]
                            # matrix_target2 = self.get_new_matrix_pick_bacteria_rz(pw_bottle_mouth, pw_bottle_bottom, position_target2)
                            matrix_target2 = self.get_new_matrix_pick_bacteria(pw_bottle_mouth, pw_bottle_bottom, position_target2)
                            ori_new2 = OrientationMethod.quaternion_from_matrix(matrix_target2)
                            new_waypoint2 = self.robot.inverse_kin(new_waypoint1["joint"], [matrix_target2[0][3], matrix_target2[1][3], matrix_target2[2][3]], ori_new2)
                            if new_waypoint2 is None:
                                raise ExecuteError(XIMAGING_ERROR_EXECUTE, "target inverse error.")
                            self.robot.move_line(new_waypoint2["joint"], new_waypoint2["pos"], new_waypoint2["ori"], block=True)
                            time.sleep(2)

                            position_target3 = value[i][2]
                            # matrix_target3 = self.get_new_matrix_pick_bacteria_rz(pw_bottle_mouth, pw_bottle_bottom, position_target3)
                            matrix_target3 = self.get_new_matrix_pick_bacteria(pw_bottle_mouth, pw_bottle_bottom, position_target3)
                            ori_new3 = OrientationMethod.quaternion_from_matrix(matrix_target3)
                            new_waypoint3 = self.robot.inverse_kin(new_waypoint2["joint"], [matrix_target3[0][3], matrix_target3[1][3], matrix_target3[2][3]], ori_new3)
                            if new_waypoint3 is None:
                                raise ExecuteError(XIMAGING_ERROR_EXECUTE, "target inverse error.")
                            self.robot.move_line(new_waypoint3["joint"], new_waypoint3["pos"], new_waypoint3["ori"], block=True)
                            time.sleep(2)

                            position_target4 = value[i][3]
                            # matrix_target4 = self.get_new_matrix_pick_bacteria_rz(pw_bottle_mouth, pw_bottle_bottom, position_target4)
                            matrix_target4 = self.get_new_matrix_pick_bacteria(pw_bottle_mouth, pw_bottle_bottom, position_target4)
                            ori_new4 = OrientationMethod.quaternion_from_matrix(matrix_target4)
                            new_waypoint3 = self.robot.inverse_kin(new_waypoint2["joint"], [matrix_target4[0][3], matrix_target4[1][3], matrix_target4[2][3]], ori_new4)
                            if new_waypoint3 is None:
                                raise ExecuteError(XIMAGING_ERROR_EXECUTE, "target inverse error.")
                            self.robot.move_line(new_waypoint3["joint"], new_waypoint3["pos"], new_waypoint3["ori"], block=True)
                            time.sleep(2)

                        next2_process_id = self.sql.fetch_one("SELECT NextProcessId FROM t_process WHERE Area='%s' AND ProcessType='%s' AND ProcessId=%d"
                                                              % (now_area, process_type.name, next_process_id["NextProcessId"]))
                        self.cache.set_process_id(next2_process_id["NextProcessId"])
                        return {"set_next_process_id": True}
                    else:
                        raise AssertError(XIMAGING_ERROR_PARAMS, "Parameter 'point_list' error.")
                # 2024.06.28 update by NYZ end
            # 2023.11.21 nyz add
            elif peripheral == ActionDeviceType.Camera.name:
                try:
                    return self.__peripheral_camera_action(action_type, value)
                except Exception as err:
                    error_message = "camera action error. %s" % repr(err)
                    raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
            # 2023.11.21 nyz add end
            else:
                if set_value is not None:
                    value = set_value
                return self.__peripheral_action(peripheral, action_type, value)
        except BaseError as err:
            raise err
        except Exception as err:
            error_message = "Unknown process action error: %s" % repr(err)
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
        finally:
            if grasp == 0:
                self.cache.set_grip(GripStatus.Empty)
            else:
                self.cache.set_grip(GripStatus.InHand)

    # endregion

    ####################################################################################################################
    # region 抓手动作及外围设备动作相关
    def __gripper_action(self, action_type, value,
                         grasp=0, access=False,
                         consumable=None, cover_type=CoverType.Normal, check_flag=1):
        """
            设备动作（抓手、外围设备控制）

            :param action_type: 动作类型
            :param value: 动作参数
            :param grasp: 是否抓取物体
            :param access: 是否等待返回
            :param consumable: 耗材类型
            :param cover_type: 是否开关盖动作

            :return:
        """
        if self.grip_enable:
            time_out = 10
            action_type = GripperActionType.check(action_type)  # 检查类型
            cur_rotation = RotationType.check(self.cache.get_rotation())  # 获取当前转板位角度
            # cur_grip_status = GripStatus.check(self.cache.get_grip())  # 获取当前抓手状态
            logger.info("Gripper action: %s, Value: %s, Grasp: %s" % (action_type, value, grasp))
            if action_type == GripperActionType.Open \
                    or action_type == GripperActionType.Close \
                    or action_type == GripperActionType.Position:
                # 根据传输的耗材信息及开关盖信息调整抓手值
                if cover_type != CoverType.Normal:
                    if grasp == 1 and consumable is not None:
                        consumable_data = self.sql.fetch_one("SELECT * FROM t_consumable WHERE id='%s'" % consumable)
                        if consumable_data is not None and consumable_data["cover_squeexe"]:
                            sp = consumable_data["cover_squeexe"].split(COMMA)
                            if len(sp) == 2:
                                if re.search(r'^0$|^[1-9]\d*$|^0\.\d+$|^[1-9]\d*\.\d+$', sp[0]) \
                                        and re.search(r'^0$|^[1-9]\d*$|^0\.\d+$|^[1-9]\d*\.\d+$', sp[1]):
                                    index = 0
                                    # 数据库格式为（X,Y）默认X表示纵板抓取值（0/180），Y表示横板抓取值（90/270）。
                                    if cur_rotation == RotationType.Forward90 or cur_rotation == RotationType.Forward270:
                                        index = 1
                                    value = sp[index]
                                    logger.info("Gripper action: %s, Modify value: %s, Grasp: %s with cover"
                                                % (action_type, value, grasp))
                else:
                    # 根据耗材调整抓手张合度
                    if grasp == 1 and consumable is not None:
                        consumable_data = self.sql.fetch_one("SELECT * FROM t_consumable WHERE id='%s'" % consumable)
                        if consumable_data is not None and consumable_data["squeeze"]:
                            sp = consumable_data["squeeze"].split(COMMA)
                            if len(sp) == 2:
                                if re.search(r'^0$|^[1-9]\d*$|^0\.\d+$|^[1-9]\d*\.\d+$', sp[0]) \
                                        and re.search(r'^0$|^[1-9]\d*$|^0\.\d+$|^[1-9]\d*\.\d+$', sp[1]):
                                    index = 0
                                    # 数据库格式为（X，Y）默认X表示纵板抓取值（0/180），Y表示横板抓取值（90/270）。
                                    if cur_rotation == RotationType.Forward90 or cur_rotation == RotationType.Forward270:
                                        index = 1
                                    value = sp[index]
                                    logger.info("Gripper action: %s, Modify value: %s, Grasp: %s with consumable"
                                                % (action_type, value, grasp))

            # 掉板检测（力控）
            # 开关盖过程不响应抓手力控
            grip_force_induction = self.grip_force_induction
            if cover_type != CoverType.Normal:
                grip_force_induction = 0

            if self.grip_enable and grasp and not access and grip_force_induction != 0:
                # FIXME 过程中打开掉板检测，需要验证稳定性
                if self.grip.get_gripper_status() == gripper_defines.STATUS_GRIP_FALL:
                    error_message = "Gripper error: Object Falling"
                    logger.error(error_message)
                    raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
            # 打开抓手
            if action_type == GripperActionType.Open:
                # 竖板
                if cur_rotation == RotationType.Forward0 \
                        or cur_rotation == RotationType.Forward180 \
                        or cur_rotation == RotationType.VAdapting:
                    if self.grip_enable:
                        try:
                            time_st = time.time()
                            self.grip.set_gripper_position(int(self.grip_position["VOpen"]), block=not access)
                            # 判断是否成功打开
                            # TODO 抓手张开受阻时的动作逻辑!!!此问题会引发碰撞
                            if check_flag:
                                finish_flag = False
                                position = None
                                while time.time() - time_st < time_out:
                                    position = self.grip.get_gripper_position()
                                    if abs(position - int(self.grip_position["VOpen"])) > 10:
                                        time.sleep(0.1)
                                    else:
                                        finish_flag = True
                                        break
                                if not finish_flag:
                                    raise ExecuteError(XIMAGING_ERROR_EXECUTE,
                                                       "gripper open obstruction with position: %s"
                                                       % position)
                        except BaseError as err:
                            raise err
                        except Exception as err:
                            error_message = "Gripper error: %s" % str(err)
                            logger.error(error_message)
                            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                    self.cache.set_grip(GripStatus.Empty)
                    self.cache.set_offset_z(0.0)
                # 横板
                elif cur_rotation == RotationType.Forward90 \
                        or cur_rotation == RotationType.Forward270 \
                        or cur_rotation == RotationType.HAdapting:
                    if self.grip_enable:
                        try:
                            time_st = time.time()
                            self.grip.set_gripper_position(int(self.grip_position["HOpen"]), block=not access)
                            # 判断是否成功打开
                            # TODO 抓手张开受阻时的动作逻辑!!!此问题会引发碰撞
                            if check_flag:
                                finish_flag = False
                                position = None
                                while time.time() - time_st < time_out:
                                    position = self.grip.get_gripper_position()
                                    if abs(position - int(self.grip_position["HOpen"])) > 10:
                                        time.sleep(0.1)
                                    else:
                                        finish_flag = True
                                        break
                                if not finish_flag and check_flag:
                                    raise ExecuteError(XIMAGING_ERROR_EXECUTE,
                                                       "gripper open obstruction with position: %s"
                                                       % position)
                        except BaseError as err:
                            raise err
                        except Exception as err:
                            error_message = "Gripper error: %s" % str(err)
                            logger.error(error_message)
                            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                    self.cache.set_grip(GripStatus.Empty)
                    self.cache.set_offset_z(0.0)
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
                    if self.grip_enable:
                        position = self.grip.get_gripper_position()
                        try:
                            self.grip.set_gripper_position(int(self.grip_position["VClose"]), block=not access)
                            if grip_force_induction != 0 and grasp != 0 \
                                    and self.cache.get_eoat() == self.DEFAULT_EOAT and check_flag:
                                status = self.grip.get_gripper_status()
                                # 增加抓手状态的二次校验
                                if self.force_check == 1:
                                    if status == gripper_defines.STATUS_GRIP_NO_CATCH \
                                            or status == gripper_defines.STATUS_GRIP_FALL:
                                        time.sleep(1.0)
                                        status = self.grip.get_gripper_status()
                                        if status == gripper_defines.STATUS_GRIP_NO_CATCH:
                                            raise Exception("Grip catch nothing")
                                        if status == gripper_defines.STATUS_GRIP_FALL:
                                            raise Exception("Dropped from the gripper")
                        except BaseError as err:
                            raise err
                        except Exception as err:
                            # TODO 抓手报错后需打开抓手，若报错则恢复到抓取前的位置
                            self.grip.set_gripper_position(int(position))
                            error_message = "Gripper error: %s" % str(err)
                            logger.error(error_message)
                            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                    self.cache.set_grip(GripStatus.InHand)
                # 横板
                elif cur_rotation == RotationType.Forward90 \
                        or cur_rotation == RotationType.Forward270 \
                        or cur_rotation == RotationType.HAdapting:
                    if self.grip_enable:
                        position = self.grip.get_gripper_position()
                        try:
                            self.grip.set_gripper_position(int(self.grip_position["HClose"]), block=not access)
                            if grip_force_induction != 0 and grasp != 0 \
                                    and self.cache.get_eoat() == self.DEFAULT_EOAT and check_flag:
                                status = self.grip.get_gripper_status()
                                # 增加抓手状态的二次校验
                                if self.force_check == 1:
                                    if status == gripper_defines.STATUS_GRIP_NO_CATCH \
                                            or status == gripper_defines.STATUS_GRIP_FALL:
                                        time.sleep(1.0)
                                        status = self.grip.get_gripper_status()
                                        if status == gripper_defines.STATUS_GRIP_NO_CATCH:
                                            raise Exception("Grip catch nothing")
                                        if status == gripper_defines.STATUS_GRIP_FALL:
                                            raise Exception("Dropped from the gripper")
                        except Exception as err:
                            # TODO 抓手报错后需打开抓手，若报错则恢复到抓取前的位置
                            self.grip.set_gripper_position(float(position))
                            error_message = "Gripper error: %s" % str(err)
                            logger.error(error_message)
                            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                    self.cache.set_grip(GripStatus.InHand)
                else:
                    error_message = "Can not execute gripper action in rotation type: %s" % cur_rotation.name
                    logger.error(error_message)
                    raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
            # 位置控制
            elif action_type == GripperActionType.Position:
                if self.grip_enable:
                    if value == "Home":
                        # Initiaize
                        self.grip.initialize(velocity=self.grip_init_velocity,
                                             velocity_rotary=self.grip_init_velocity_rotary)
                        # Set gripper force
                        self.grip.set_gripper_force(self.grip_force)
                        if self.grip_type == GripperType.Rotary:
                            if self.grip_force_rotary is not None:
                                self.grip.set_rotary_force(self.grip_force_rotary)
                        # Set gripper velocity
                        if self.grip_velocity is not None:
                            self.grip.set_gripper_velocity(self.grip_velocity)
                        if self.grip_type == GripperType.Rotary:
                            if self.grip_velocity_rotary is not None:
                                self.grip.set_rotary_velocity(self.grip_velocity_rotary)
                        self.__gripper_action(GripperActionType.Open, value=None)
                        self.cache.set_grip(GripStatus.Empty)
                        self.cache.set_offset_z(0.0)
                    else:
                        position = self.grip.get_gripper_position()
                        try:
                            # update by nyz 2023.07.12
                            # self.grip.set_gripper_position(int(value), block=not access, timeout=self.grip_timeout)
                            time_st = time.time()
                            self.grip.set_gripper_position(float(value), block=not access)
                            if grip_force_induction != 0 and grasp != 0 \
                                    and self.cache.get_eoat() == self.DEFAULT_EOAT and check_flag:
                                status = self.grip.get_gripper_status()
                                # 增加抓手状态的二次校验
                                if self.force_check == 1:
                                    if status == gripper_defines.STATUS_GRIP_NO_CATCH \
                                            or status == gripper_defines.STATUS_GRIP_FALL:
                                        time.sleep(1.0)
                                        status = self.grip.get_gripper_status()
                                        if status == gripper_defines.STATUS_GRIP_NO_CATCH:
                                            raise Exception("Grip catch nothing")
                                        if status == gripper_defines.STATUS_GRIP_FALL:
                                            raise Exception("Dropped from the gripper")
                            if grasp:
                                self.cache.set_grip(GripStatus.InHand)
                            else:
                                # 判断是否成功打开
                                # TODO 抓手张开受阻时的动作逻辑!!!此问题会引发碰撞
                                if self.cache.get_eoat() == self.DEFAULT_EOAT and check_flag:
                                    finish_flag = False
                                    position = None
                                    while time.time() - time_st < time_out:
                                        position = self.grip.get_gripper_position()
                                        if abs(position - float(value)) > 10:
                                            time.sleep(0.1)
                                        else:
                                            finish_flag = True
                                            break
                                    if not finish_flag:
                                        raise ExecuteError(XIMAGING_ERROR_EXECUTE,
                                                           "gripper open obstruction with position: %s"
                                                           % position)
                                elif self.cache.get_eoat() != self.DEFAULT_EOAT:
                                    time.sleep(0.5)
                                self.cache.set_grip(GripStatus.Empty)
                                self.cache.set_offset_z(0.0)
                        except BaseError as err:
                            raise err
                        except Exception as err:
                            # TODO 抓手报错后需打开抓手，若报错则恢复到抓取前的位置
                            self.grip.set_gripper_position(float(position))
                            error_message = "Gripper error: %s" % str(err)
                            logger.error(error_message)
                            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
            # 力控制
            elif action_type == GripperActionType.Force:
                if self.grip_enable:
                    try:
                        self.grip.set_gripper_force(float(value))
                    except Exception as err:
                        error_message = "Execute force action failed with error: %s" % repr(err)
                        logger.error(error_message)
                        raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
            # Add by sjhuang 20240621
            # 速度控制
            elif action_type == GripperActionType.Velocity:
                if self.grip_enable:
                    try:
                        self.grip.set_gripper_velocity(float(value))
                    except Exception as err:
                        error_message = "Execute velocity action failed with error: %s" % repr(err)
                        logger.error(error_message)
                        raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
            # Add by sjhuang 20240508
            # 旋转位置控制
            elif action_type == GripperActionType.Rotary:
                if self.grip_enable:
                    if self.grip_type != GripperType.Rotary:
                        error_message = "'Rotary' is not supported in Gripper type %s" % self.grip_type.name
                        logger.error(error_message)
                        raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

                    try:
                        self.grip.set_rotary_position(float(value))
                    except Exception as err:
                        error_message = "Execute rotary action failed with error: %s" % repr(err)
                        logger.error(error_message)
                        raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
            # 关盖
            elif action_type == GripperActionType.Encap:
                if self.grip_enable:
                    if self.grip_type != GripperType.Rotary:
                        error_message = "'Encap' is not supported in Gripper type %s" % self.grip_type.name
                        logger.error(error_message)
                        raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

                    # Encap
                    try:
                        position = float(value) * 3600
                        self.grip.set_rotary_position(position)
                    except Exception as err:
                        error_message = "Execute rotary action failed with error: %s" % repr(err)
                        logger.error(error_message)
                        raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                    # Reset Position
                    try:
                        self.grip.reset_rotary_position()
                    except Exception as err:
                        error_message = "Execute reset rotary position failed with error: %s" % repr(err)
                        logger.error(error_message)
                        raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
            # 开盖
            elif action_type == GripperActionType.Decap:
                if self.grip_enable:
                    if self.grip_type != GripperType.Rotary:
                        error_message = "'Decap' is not supported in Gripper type %s" % self.grip_type.name
                        logger.error(error_message)
                        raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

                    # Decap
                    try:
                        position = float(value) * 3600
                        self.grip.set_rotary_position(position)
                    except Exception as err:
                        error_message = "Execute rotary action failed with error: %s" % repr(err)
                        logger.error(error_message)
                        raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
                    # Reset Position
                    try:
                        self.grip.reset_rotary_position()
                    except Exception as err:
                        error_message = "Execute reset rotary position failed with error: %s" % repr(err)
                        logger.error(error_message)
                        raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
            # Add by sjhuang 20240508 end
            # Add by sjhuang 20240621
            # 旋转速度控制
            elif action_type == GripperActionType.RotaryVelocity:
                if self.grip_enable:
                    if self.grip_type != GripperType.Rotary:
                        error_message = "'Rotary' is not supported in Gripper type %s" % self.grip_type.name
                        logger.error(error_message)
                        raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

                    try:
                        self.grip.set_rotary_velocity(float(value))
                    except Exception as err:
                        error_message = "Execute rotary velocity action failed with error: %s" % repr(err)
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
        if peripheral not in self.peripheral_group.keys():
            error_message = "Unrecognized peripheral"
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
        peripheral_type = PeripheralType.check(self.peripheral_group[peripheral]["type"])
        if peripheral_type == PeripheralType.Rotary:
            return self.__peripheral_rotation(peripheral, action_type, value)
        elif peripheral_type == PeripheralType.Scanner:
            return self.__peripheral_scan_code(peripheral, action_type, value)
        elif peripheral_type == PeripheralType.SopaPipette:
            return self.__peripheral_sopa_pipette_action(peripheral, action_type, value)
        # 2025.08.8 auto teaching by wj start
        elif peripheral_type == PeripheralType.InkjetE800t:
            return self.__peripheral_InkjetE800t_action(peripheral, action_type, value)
        # 2025.08.8 auto teaching by wj end
        elif peripheral_type == PeripheralType.PlateSite:
            return self.__peripheral_plate_site_action(peripheral, action_type, value)
        elif peripheral_type == PeripheralType.Slider:
            return self.__peripheral_slider_action(peripheral, action_type, value)
        elif peripheral_type == PeripheralType.DHMCEPipette:
            return self.__peripheral_dhmcepipette_action(peripheral, action_type, value)
        elif peripheral_type == PeripheralType.Switch:
            return self.__peripheral_set_switch(action_type, value)
        elif peripheral_type == PeripheralType.Check:
            return self.__peripheral_check(action_type, value)
        elif peripheral_type == PeripheralType.RGI:
            return self.__peripheral_rgi_action(peripheral, action_type, value)
        elif peripheral_type == PeripheralType.SuckerStack:
            return self.__peripheral_sucker_action(peripheral, action_type, value)

    # 2024.07.08 check class by nyz add
    def __peripheral_check(self, check_name, check_value):
        interface = self.peripherals[self.peripheral_group["Check"]["interface"]]
        return interface.do_check(check_name, check_value)

    # 2023.07.08 check class by nyz add end

    def __peripheral_set_switch(self, io_name, io_value):
        self.robot.set_io_status(io_name, int(io_value))

    # 2023.11.21 nyz add
    def __peripheral_camera_action(self, action_type, area):
        tag_type = self.sql.fetch_one("SELECT AreaType FROM t_areas WHERE AreaName = '{0}'".format(area))
        if action_type == CameraActionType.PoseCorrect:
            if tag_type["AreaType"] == AreaKind.APRILTAG:
                if self.cache.get_location() == "HXTemp":
                    self.track_align_location(area)
                    current_pose = self.get_current_pose()
                else:
                    self.align_location(area)
                    current_pose = self.get_current_pose()
                    if self.cache.get_location() == 'ViewTeach':
                        self.calibrate_location('ViewTeach')
                self.set_cur_location_offset(self.__get_area_location(area), area, current_pose)
            elif tag_type["AreaType"] == AreaKind.ROTATIONTAG:
                angle = self.__angle_difference(area)
                self.set_cur_location_offset(self.__get_area_location(area), area, angle)

    def __angle_difference(self, area):
        try:
            time.sleep(0.5)
            offset = self.get_location_offset(area)
            return offset[2]
        except BaseError as err:
            raise err
        except Exception as err:
            raise ExecuteError(XIMAGING_ERROR_LOC_UNKNOWN, repr(err))

    # 2023.11.21 nyz add end

    def __peripheral_rotation(self, peripheral, action_type, value):
        """
            旋转板位控制

            :param peripheral: 外围设备名称
            :param action_type: 动作类型
            :param value: 输入参数
            :return:
        """
        action_type = PeripheralRotaryActionType.check(action_type)
        model = self.peripheral_interface[self.peripheral_group[peripheral]["interface"]]["model"]
        interface = self.peripherals[self.peripheral_group[peripheral]["interface"]]
        # if model == "Self-ModbusRTU":
        if model == "Self-ModbusRTU" or model == "Omni-Rotary":
            # 2024.03.21 nyz update end
            rotary_id = self.peripheral_group[peripheral]["rotary_id"]
            timeout = self.peripheral_group[peripheral]["timeout"]
            action_steps = self.peripheral_group[peripheral]["steps"]
            if action_type == PeripheralRotaryActionType.Home:
                interface.home(rotary_id, timeout=timeout)
                self.cache.set_rotation(RotationType.Home.name)
            elif action_type == PeripheralRotaryActionType.RotationAsync:
                value = PeripheralRotaryValueType.check(value)
                if value.name != self.cache.get_rotation().name:
                    interface.steps(rotary_id, action_steps[value.name], timeout=timeout, block=False)
                    self.cache.set_rotation(value.name)
            else:
                value = PeripheralRotaryValueType.check(value)
                if value.name != self.cache.get_rotation().name:
                    interface.steps(rotary_id, action_steps[value.name], timeout=timeout)
                    self.cache.set_rotation(value.name)
        # 2024.03.21 nyz update
        elif model == "ModbusTCP-Match":
            timeout = self.peripheral_group[peripheral]["timeout"]
            action_map = self.peripheral_group[peripheral]["map"]
            if action_type == PeripheralRotaryActionType.Home:
                interface.home(int(action_map["Home"]))
                interface.wait_homing(int(action_map["HomeDone"]))
                self.cache.set_rotation(RotationType.Home.name)
            elif action_type == PeripheralRotaryActionType.RotationAsync:
                value = PeripheralRotaryValueType.check(value)
                if value.name != self.cache.get_rotation().name:
                    interface.steps(int(action_map[value.name]), None, timeout=timeout)
                    # interface.wait_stepping(int(action_map["%sDone" % value.name]), timeout=timeout)
                    self.cache.set_rotation(value.name)
            else:
                value = PeripheralRotaryValueType.check(value)
                if value.name != self.cache.get_rotation().name:
                    interface.steps(int(action_map[value.name]), None, timeout=timeout)
                    interface.wait_stepping(int(action_map["%sDone" % value.name]), timeout=timeout)
                    self.cache.set_rotation(value.name)
        # 2023.05.04 nyz add
        elif model == "ModbusTCP-Standard":
            timeout = self.peripheral_group[peripheral]["timeout"]
            action_map = self.peripheral_group[peripheral]["map"]
            if action_type == PeripheralRotaryActionType.Home:
                interface.home(int(action_map["Home"]))
                interface.wait_homing(int(action_map["HomeDone"]))
                self.cache.set_rotation(RotationType.Home.name)
            elif action_type == PeripheralRotaryActionType.RotationAsync:
                value = PeripheralRotaryValueType.check(value)
                if value.name != self.cache.get_rotation().name:
                    interface.set_steps(int(action_map["RotationSet"]), int(action_map[value.name]))
                    interface.steps(int(action_map["Rotation"]), None, timeout=timeout)
                    # interface.wait_stepping(int(action_map["RotationDone"]), timeout=timeout)
                    self.cache.set_rotation(value.name)
            else:
                value = PeripheralRotaryValueType.check(value)
                if value.name != self.cache.get_rotation().name:
                    interface.set_steps(int(action_map["RotationSet"]), int(action_map[value.name]))
                    interface.steps(int(action_map["Rotation"]), None, timeout=timeout)
                    interface.wait_stepping(int(action_map["RotationDone"]), timeout=timeout)
                    self.cache.set_rotation(value.name)
        # 2023.05.04 nyz add end
        elif model == "ModbusTCP-Action":
            timeout = self.peripheral_group[peripheral]["timeout"]
            action_map = self.peripheral_group[peripheral]["map"]
            if action_type == PeripheralRotaryActionType.Home:
                interface.home(action_map)
                interface.wait_homing(int(action_map["HomeDone"]))
                self.cache.set_rotation(RotationType.Home.name)
            elif action_type == PeripheralRotaryActionType.RotationAsync:
                value = PeripheralRotaryValueType.check(value)
                if value.name != self.cache.get_rotation().name:
                    interface.steps(int(action_map["Action"]), int(action_map[value.name]), timeout=timeout)
                    # interface.wait_stepping(int(action_map["%sDone" % value.name]), timeout=timeout)
                    self.cache.set_rotation(value.name)
            else:
                value = PeripheralRotaryValueType.check(value)
                if value.name != self.cache.get_rotation().name:
                    interface.steps(int(action_map["Action"]), int(action_map[value.name]), timeout=timeout)
                    interface.wait_stepping(int(action_map["ActionDone"]), timeout=timeout)
                    self.cache.set_rotation(value.name)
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
        interface = self.peripherals[self.peripheral_group[peripheral]["interface"]]
        if action_type == PeripheralScannerActionType.Scan:
            interface.scan()
        elif action_type == PeripheralScannerActionType.GetScan:
            scan_timeout = self.peripheral_group[peripheral]["scan_timeout"]
            barcode = interface.get_scan(timeout=scan_timeout)
            interface.stop_scan()
            logger.info("Get Barcode: %s" % barcode)
            return {"barcode": barcode}
        elif action_type == PeripheralScannerActionType.StopScan:
            interface.stop_scan()

    def __peripheral_sopa_pipette_action(self, peripheral, action_type, value):
        """
            扫码控制

            :param peripheral: 外围设备名称
            :param action_type: 动作类型
            :param value: 输入参数
            :return:
        """
        action_type = PeripheralSopaPipetteActionType.check(action_type)
        interface = self.peripherals[self.peripheral_group[peripheral]["interface"]]
        if action_type == PeripheralSopaPipetteActionType.EjectTip:
            interface.eject_tip()
        elif action_type == PeripheralSopaPipetteActionType.Home:
            interface.initialize()
        else:
            try:
                if not isinstance(value, int):
                    value = int(value)
            except Exception as err:
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Sopa pipette action value format is abnormal")
            if action_type == PeripheralSopaPipetteActionType.AbsAspirate:
                interface.abs_aspirate(value)
            elif action_type == PeripheralSopaPipetteActionType.RelAspirate:
                interface.rel_aspirate(value)
            elif action_type == PeripheralSopaPipetteActionType.RelDrainage:
                interface.rel_drainage(value)
            else:
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Sopa pipette action type is abnormal")

    # 2025.08.8 auto teaching by wj start
    def __peripheral_InkjetE800t_action(self, peripheral, action_type, value):
        """
            喷墨设备E800t控制

            :param peripheral: 外围设备名称
            :param action_type: 动作类型（PeripheralInkjetE800tActionType枚举）
            :param value: 输入参数（主要用于打印内容，可选）
            :return: 操作结果（如设备状态或布尔值）
        """
        action_type = PeripheralInkjetE800tActionType.check(action_type)
        interface = self.peripherals[self.peripheral_group[peripheral]["interface"]]

        if action_type == PeripheralInkjetE800tActionType.OPEN_PRINT:
            ret = interface.open_print()
        elif action_type == PeripheralInkjetE800tActionType.CLOSE_PRINT:
            ret = interface.close_print()
        elif action_type == PeripheralInkjetE800tActionType.CLEAN_OPEN_INK:
            ret = interface.clean_open_ink()
        elif action_type == PeripheralInkjetE800tActionType.CLEAN_CLOSE_INK:
            ret = interface.clean_close_ink()
        elif action_type == PeripheralInkjetE800tActionType.CLOSE_INK:
            ret = interface.close_ink()
        elif action_type == PeripheralInkjetE800tActionType.OPEN_INK:
            ret = interface.open_ink()
        elif action_type == PeripheralInkjetE800tActionType.PRINT_TXT:
            ret = interface.print_txt(value)
        return ret
    # 2025.08.8 auto teaching by wj end

    def __peripheral_plate_site_action(self, peripheral, action_type, value):
        """
            带定位板位外围设备控制

            :param peripheral: 外围设备名称
            :param action_type: 动作类型
            :param value: 输入参数
            :return:
        """
        action_type = PeripheralPlateSiteActionType.check(action_type)
        interface = self.peripherals[self.peripheral_group[peripheral]["interface"]]
        plate_site_id = self.peripheral_group[peripheral]["id"]
        timeout = self.peripheral_group[peripheral]["timeout"]
        if action_type == PeripheralPlateSiteActionType.PlateLockHome:
            interface.home(plate_site_id, timeout=timeout)
        elif action_type == PeripheralPlateSiteActionType.PlateLock \
                or action_type == PeripheralPlateSiteActionType.PlateRelease:
            interface.steps(plate_site_id,
                            self.peripheral_group[peripheral]["steps"][action_type.name], timeout=timeout)
        elif action_type == PeripheralPlateSiteActionType.PlateLocate:
            interface.steps(plate_site_id,
                            self.peripheral_group[peripheral]["steps"][PeripheralPlateSiteActionType.PlateLock.name])
            interface.steps(plate_site_id,
                            self.peripheral_group[peripheral]["steps"]
                            [PeripheralPlateSiteActionType.PlateRelease.name], timeout=timeout)

    def __peripheral_slider_action(self, peripheral, action_type, value):
        """
            带导轨板位外围设备控制

            :param peripheral: 外围设备名称
            :param action_type: 动作类型
            :param value: 输入参数
            :return:
        """
        action_type = PeripheralSliderActionType.check(action_type)  # 检查类型
        interface = self.peripherals[self.peripheral_group[peripheral]["interface"]]  # 获取接口句柄
        slider_id = self.peripheral_group[peripheral]["id"]  # 获取导轨ID
        have_lock = self.peripheral_group[peripheral]["have_lock"]  # 是否有定位装置
        steps = self.peripheral_group[peripheral]["steps"]  # 步数字典
        timeout = self.peripheral_group[peripheral]["timeout"]  # 超时时间
        # 回零
        if action_type == PeripheralSliderActionType.SliderHome:
            # 导轨回零
            interface.home(slider_id, timeout=timeout)
            # 是否有定位装置
            if have_lock:
                lock_id = self.peripheral_group[peripheral]["lock_id"]  # 定位装置ID
                lock_timeout = self.peripheral_group[peripheral]["lock_timeout"]  # 定位装置动作超时时间
                if "lock_interface" in self.peripheral_group[peripheral].keys():  # 判断是否有定位装置接口句柄
                    # 获取接口句柄
                    lock_interface = self.peripherals[self.peripheral_group[peripheral]["lock_interface"]]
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
                lock_id = self.peripheral_group[peripheral]["lock_id"]  # 定位装置ID
                lock_timeout = self.peripheral_group[peripheral]["lock_timeout"]  # 定位装置动作超时时间
                if "lock_interface" in self.peripheral_group[peripheral].keys():  # 判断是否有定位装置接口句柄
                    # 获取接口句柄
                    lock_interface = self.peripherals[self.peripheral_group[peripheral]["lock_interface"]]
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
                lock_id = self.peripheral_group[peripheral]["lock_id"]  # 定位装置ID
                lock_timeout = self.peripheral_group[peripheral]["lock_timeout"]  # 定位装置动作超时时间
                if "lock_interface" in self.peripheral_group[peripheral].keys():  # 判断是否有定位装置接口句柄
                    # 获取接口句柄
                    lock_interface = self.peripherals[self.peripheral_group[peripheral]["lock_interface"]]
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
                lock_id = self.peripheral_group[peripheral]["lock_id"]  # 定位装置ID
                lock_timeout = self.peripheral_group[peripheral]["lock_timeout"]  # 定位装置动作超时时间
                if "lock_interface" in self.peripheral_group[peripheral].keys():  # 判断是否有定位装置接口句柄
                    # 获取接口句柄
                    lock_interface = self.peripherals[self.peripheral_group[peripheral]["lock_interface"]]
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
                lock_id = self.peripheral_group[peripheral]["lock_id"]  # 定位装置ID
                lock_timeout = self.peripheral_group[peripheral]["lock_timeout"]  # 定位装置动作超时时间
                if "lock_interface" in self.peripheral_group[peripheral].keys():  # 判断是否有定位装置接口句柄
                    # 获取接口句柄
                    lock_interface = self.peripherals[self.peripheral_group[peripheral]["lock_interface"]]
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
                lock_id = self.peripheral_group[peripheral]["lock_id"]  # 定位装置ID
                lock_timeout = self.peripheral_group[peripheral]["lock_timeout"]  # 定位装置动作超时时间
                if "lock_interface" in self.peripheral_group[peripheral].keys():  # 判断是否有定位装置接口句柄
                    # 获取接口句柄
                    lock_interface = self.peripherals[self.peripheral_group[peripheral]["lock_interface"]]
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
                lock_id = self.peripheral_group[peripheral]["lock_id"]  # 定位装置ID
                lock_timeout = self.peripheral_group[peripheral]["lock_timeout"]  # 定位装置动作超时时间
                if "lock_interface" in self.peripheral_group[peripheral].keys():  # 判断是否有定位装置接口句柄
                    # 获取接口句柄
                    lock_interface = self.peripherals[self.peripheral_group[peripheral]["lock_interface"]]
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
                lock_id = self.peripheral_group[peripheral]["lock_id"]  # 定位装置ID
                lock_timeout = self.peripheral_group[peripheral]["lock_timeout"]  # 定位装置动作超时时间
                if "lock_interface" in self.peripheral_group[peripheral].keys():  # 判断是否有定位装置接口句柄
                    # 获取接口句柄
                    lock_interface = self.peripherals[self.peripheral_group[peripheral]["lock_interface"]]
                    # 定位装置回零
                    lock_interface.steps(lock_id, steps[action_type.name], timeout=lock_timeout)
                else:
                    # 定位装置回零
                    interface.steps(lock_id, steps[action_type.name], timeout=lock_timeout)

    def __peripheral_dhmcepipette_action(self, peripheral, action_type, value):
        """
            大寰推杆移液枪

            :param peripheral: 外围设备名称
            :param action_type: 动作类型
            :param value: 输入参数
            :return:
        """
        action_type = PeripheralDHMCEPipetteType.check(action_type)
        interface = self.peripherals[self.peripheral_group[peripheral]["interface"]]
        timeout = self.peripheral_group[peripheral]["timeout"]
        if action_type == PeripheralDHMCEPipetteType.Home:
            enable = int(self.peripheral_interface[self.peripheral_group[peripheral]["interface"]]["enable"])
            interface.initialize(enable=enable)
            while True:
                gripper_status = interface.get_gripper_initialize_status()
                if gripper_status == 0x01:
                    break
                time.sleep(0.1)
        elif action_type == PeripheralDHMCEPipetteType.Hold \
                or action_type == PeripheralDHMCEPipetteType.Empty \
                or action_type == PeripheralDHMCEPipetteType.Drain:
            interface.set_gripper_position(int(self.peripheral_group[peripheral]["steps"][action_type.name]))
        elif action_type == PeripheralDHMCEPipetteType.Pipette:
            interface.set_gripper_position(int(self.peripheral_group[peripheral]["steps"]
                                               [PeripheralDHMCEPipetteType.Empty.name]))
            interface.set_gripper_position(int(value))
        elif action_type == PeripheralDHMCEPipetteType.Position:
            interface.set_gripper_position(int(value))

    def __peripheral_rgi_action(self, peripheral, action_type, value):
        """
            RGI旋转抓手

            :param peripheral: 外围设备名称
            :param action_type: 动作类型
            :param value: 输入参数

            :return:
        """
        action_type = PeripheralRGIType.check(action_type)
        interface = self.peripherals[self.peripheral_group[peripheral]["interface"]]
        timeout = self.peripheral_group[peripheral]["timeout"]
        if action_type == PeripheralRGIType.Home:
            enable = int(self.peripheral_interface[self.peripheral_group[peripheral]["interface"]]["enable"])
            velocity = None
            if 'init_velocity' in self.peripheral_interface[self.peripheral_group[peripheral]["interface"]]:
                velocity = int(self.peripheral_interface[self.peripheral_group[peripheral]["interface"]]
                               ["init_velocity"])  # 抓手速度
            velocity_rotary = None
            if 'init_velocity_rotary' in self.peripheral_interface[self.peripheral_group[peripheral]["interface"]]:
                velocity_rotary = int(self.peripheral_interface[self.peripheral_group[peripheral]["interface"]]
                                      ["init_velocity_rotary"])  # 旋转速度
            interface.initialize(enable=enable, velocity=velocity, velocity_rotary=velocity_rotary)
        elif action_type == PeripheralRGIType.Open \
                or action_type == PeripheralRGIType.Close:
            interface.set_gripper_position(int(self.peripheral_group[peripheral]["steps"][action_type.name]))
        elif action_type == PeripheralRGIType.Position:
            interface.set_gripper_position(int(value))
        elif action_type == PeripheralRGIType.Force:
            interface.set_gripper_force(int(value))
        elif action_type == PeripheralRGIType.Velocity:
            interface.set_gripper_velocity(int(value))
        elif action_type == PeripheralRGIType.Rotary:
            interface.set_rotary_position(int(value))
        # elif action_type == PeripheralRGIType.Encap:
        #     pass
        # elif action_type == PeripheralRGIType.Decap:
        #     pass
        elif action_type == PeripheralRGIType.RotaryVelocity:
            interface.set_rotary_velocity(int(value))
        elif action_type == PeripheralRGIType.RotaryReset:
            interface.reset_rotary_position()
        # 2024.10.08 update by NYZ start
        elif action_type == PeripheralRGIType.Screw:
            # 旋拧开关盖动作
            screw_para = value.split("|")
            if len(screw_para) != 6:
                raise ExecuteError(XIMAGING_ERROR_PARAMS, "screw params error!")
            else:
                rotary_v = int(screw_para[0].replace("|", ""))
                rotary_time = float(screw_para[1].replace("|", ""))
                rotary = float(screw_para[2].replace("|", "")) * 360
                epacing = float(screw_para[3].replace("|", ""))
                gripper_opt = int(screw_para[4].replace("|", ""))
                dhrgi_opt = int(screw_para[5].replace("|", ""))
                print("转速:{0}  旋转耗时:{1}  旋转角度:{2}  单圈高度:{3}".format(rotary_v, rotary_time, rotary, epacing))
                print("旋拧后 本体电爪:{0}  旋拧后 旋拧爪具:{1} 0关1开".format(gripper_opt, dhrgi_opt))
                self.grip.set_gripper_position(0)
                wp = self.get_waypoint_robot_end_offset_z(abs(float(screw_para[2].replace("|", ""))) * epacing / 1000.0)
                if wp is None:
                    raise ExecuteError(XIMAGING_ERROR_PARAMS, "robot inverse_kin error!")
                interface.set_gripper_position(0)
                interface.set_rotary_velocity(rotary_v)
                move_v = abs(float(screw_para[2].replace("|", ""))) * epacing / 1000.0 / rotary_time
                self.robot.set_line_vel(abs(move_v))

                interface.set_rotary_position(rotary, block=False)
                self.robot.move_line(wp['joint'],
                                     wp['pos'],
                                     wp['ori'])
                time.sleep(1.0)
                if gripper_opt == 0:
                    self.__gripper_action(GripperActionType.Close, value=None)
                else:
                    self.__gripper_action(GripperActionType.Open, value=None)

                if dhrgi_opt == 0:
                    interface.set_gripper_position(int(self.peripheral_group[peripheral]["steps"]["Close"]))
                else:
                    interface.set_gripper_position(int(self.peripheral_group[peripheral]["steps"]["Open"]))
        # 2024.10.08 update by NYZ end

    # endregion

    def __peripheral_sucker_action(self, peripheral, sucker_index, value):
        """
            自研吸盘架

            :param sucker_index: 吸盘序号
            :param value: 1：吸  0：放开

            :return:
        """
        interface = self.peripherals[self.peripheral_group[peripheral]["interface"]]
        sucker_index = int(sucker_index)
        value = int(value)
        if value == 1:
            interface.suck(sucker_index)
        elif value == 0:
            interface.blow(sucker_index)
        else:
            raise ExecuteError(XIMAGING_ERROR_PARAMS, "sucker action value error!")

    ####################################################################################################################
    # region 配置信息
    def get_configuration(self, detail=0):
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
            base_configuration = {"name": self.base_name, "model": self.base_model, "serial": self.base_serial}
            robot_configuration = {"model": self.robot_model.lower()}
            if self.vehicle_enable:
                vehicle_configuration = {"model": self.vehicle_model}
            if self.camera_enable:
                camera_configuration = {"model": self.camera_model}
            # if self.grip_enable:
            # 2024.03.21 nyz update
            gripper_configuration = {"enable": bool(self.grip_enable),
                                     "grip_model": self.grip_model,
                                     "grip_type": self.grip_type.name,  # Add by sjhuang 20240508
                                     "grip_address": self.grip_address,
                                     "grip_force_induction": self.grip_force_induction,
                                     "grip_force": self.grip_force,
                                     "grip_position": self.grip_position,
                                     "grip_velocity": self.grip_velocity,
                                     "grip_upper": self.grip_upper["Position"],
                                     "grip_lower": self.grip_lower["Position"],
                                     "force_upper": self.grip_upper["Force"],  # Add by sjhuang 20240508
                                     "force_lower": self.grip_lower["Force"],  # Add by sjhuang 20240508
                                     }
            # Add by sjhuang 20240508
            if self.grip_type == GripperType.Rotary:
                gripper_configuration["rotary_upper"] = self.grip_upper["Rotary"]
                gripper_configuration["rotary_lower"] = self.grip_lower["Rotary"]
                gripper_configuration["grip_velocity_rotary"] = self.grip_velocity_rotary
                gripper_configuration["grip_force_rotary"] = self.grip_force_rotary
            if self.grip_model == gripper_defines.SpecialModule.INBORN:
                gripper_configuration["inborn_gripper"] = self.inborn_gripper
            # 2024.03.21 nyz update end
            peripheral_configuration = {}
            if hasattr(self, 'peripheral_group'):
                for peripheral in self.peripheral_group.keys():
                    peripheral_configuration[peripheral] = self.peripheral_group[peripheral]
                    if self.peripheral_interface[peripheral_configuration[peripheral]["interface"]]["enable"] == 1:
                        peripheral_configuration[peripheral]["enable"] = "1"
                    else:
                        peripheral_configuration[peripheral]["enable"] = "0"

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
    def set_configuration(self, configuration):
        """
            设置配置文件信息

            :param configuration: 配置文件字典
            :return:
        """
        if isinstance(configuration, str):
            configuration = ast.literal_eval(configuration)

        if not isinstance(configuration, dict):
            error_message = "'configuration' must be type of dict"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_PARAMS, error_message)

        if 'base' in configuration.keys():
            base_configuration = configuration['base']
            if 'name' in base_configuration.keys():
                self.base_name = base_configuration['name']
                self.config_loader.set_config("Base", "name", self.base_name)
            if 'model' in base_configuration.keys():
                self.base_model = base_configuration['model']
                self.config_loader.set_config("Base", "model", self.base_model)
            if 'serial' in base_configuration.keys():
                self.base_serial = base_configuration['serial']
                self.config_loader.set_config("Base", "serial", self.base_serial)

        # TODO 其他基本信息配置未完善

    def get_robot_configuration(self, detail=0):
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
            configuration["axis_number"] = self.robot_axis_number
            configuration["axis_type"] = self.robot_config["axis_type"]
            configuration["work_radius"] = self.robot_config["work_radius"]
            configuration["lower"] = self.robot_lower
            configuration["upper"] = self.robot_upper
            configuration["payload"] = self.robot_payload
            configuration["com"] = self.robot_COM
            configuration["collision"] = self.robot_collision
            configuration["joint_velocity"] = self.jvel
            configuration["joint_acceleration"] = self.jacc
            configuration["line_velocity"] = self.lvel
            configuration["line_acceleration"] = self.lacc
            configuration["euler_degree_freedom"] = self.robot_config["euler_degree_freedom"]
        return configuration

    @_initialized
    def set_robot_configuration(self, config):
        """
            设置机械臂配置信息

            :param config: 配置文件字典
            :return:
        """
        return

    def get_action_device_configuration(self):
        """
            获取动作设备的相关信息

            :return:
        """
        action_configuration = dict()
        # 抓手
        gripper_action_configuration = dict()
        gripper_action_configuration['model'] = self.grip_model
        gripper_action_configuration['type'] = self.grip_type.name
        for action in GripperActionType.names():
            if self.grip_type != GripperType.Rotary and (action == GripperActionType.Rotary.name
                                                         or action == GripperActionType.Decap.name
                                                         or action == GripperActionType.Encap.name):
                continue
            gripper_action_configuration[action] = dict()
            if action == GripperActionType.Position.name:
                gripper_action_configuration[action] = \
                    {'upper': self.grip_upper[GripperActionType.Position.name],
                     'lower': self.grip_lower[GripperActionType.Position.name]}
            if action == GripperActionType.Force.name:
                gripper_action_configuration[action] = \
                    {'upper': self.grip_upper[GripperActionType.Force.name],
                     'lower': self.grip_lower[GripperActionType.Force.name]}
            if action == GripperActionType.Rotary.name:
                gripper_action_configuration[action] = \
                    {'upper': self.grip_upper[GripperActionType.Rotary.name],
                     'lower': self.grip_lower[GripperActionType.Rotary.name]}
        action_configuration[ActionDeviceType.Gripper.name] = gripper_action_configuration
        # 外围设备
        for peripheral in self.peripheral_group.keys():
            peripheral_type = PeripheralType.check(self.peripheral_group[peripheral]["type"])
            if peripheral_type == PeripheralType.Rotary:
                rotary_action_configuration = dict()
                rotary_action_configuration['type'] = peripheral_type
                for action in PeripheralRotaryActionType.names():
                    rotary_action_configuration[action] = dict()
                    if action == PeripheralRotaryActionType.Rotation.name:
                        rotary_action_configuration[action] = PeripheralRotaryValueType.names()
                    elif action == PeripheralRotaryActionType.RotationAsync.name:
                        rotary_action_configuration[action] = PeripheralRotaryValueType.names()
                action_configuration[peripheral] = rotary_action_configuration
            elif peripheral_type == PeripheralType.Scanner:
                scanner_action_configuration = dict()
                scanner_action_configuration['type'] = peripheral_type
                for action in PeripheralScannerActionType.names():
                    scanner_action_configuration[action] = dict()
                action_configuration[peripheral] = scanner_action_configuration
            elif peripheral_type == PeripheralType.PlateSite:
                plate_site_action_configuration = dict()
                plate_site_action_configuration['type'] = peripheral_type
                for action in PeripheralPlateSiteActionType.names():
                    plate_site_action_configuration[action] = dict()
                action_configuration[peripheral] = plate_site_action_configuration
            elif peripheral_type == PeripheralType.Slider:
                slider_action_configuration = dict()
                slider_action_configuration['type'] = peripheral_type
                for action in PeripheralSliderActionType.names():
                    slider_action_configuration[action] = dict()
                action_configuration[peripheral] = slider_action_configuration
            elif peripheral_type == PeripheralType.DHMCEPipette:
                dhmcepipette_action_configuration = dict()
                dhmcepipette_action_configuration['type'] = peripheral_type
                for action in PeripheralDHMCEPipetteType.names():
                    dhmcepipette_action_configuration[action] = dict()
                action_configuration[peripheral] = dhmcepipette_action_configuration
            elif peripheral_type == PeripheralType.RGI:
                dhrgi_action_configuration = dict()
                dhrgi_action_configuration['type'] = peripheral_type
                for action in PeripheralRGIType.names():
                    dhrgi_action_configuration[action] = dict()
                    if action == PeripheralRGIType.Position.name \
                            or action == PeripheralRGIType.Force.name \
                            or action == PeripheralRGIType.Velocity.name \
                            or action == PeripheralRGIType.Rotary.name \
                            or action == PeripheralRGIType.RotaryVelocity.name:
                        dhrgi_action_configuration[action]["upper"] = \
                            self.peripheral_group[peripheral]["upper"][action]
                        dhrgi_action_configuration[action]["lower"] = \
                            self.peripheral_group[peripheral]["lower"][action]
                action_configuration[peripheral] = dhrgi_action_configuration
            elif peripheral_type == PeripheralType.SuckerStack:
                sucker_stack_configuration = dict()
                sucker_stack_configuration['type'] = peripheral_type
                upper = int(self.peripheral_group[peripheral]["upper"]["index"])
                lower = int(self.peripheral_group[peripheral]["lower"]["index"])
                sucker_stack_configuration['index_upper'] = upper
                sucker_stack_configuration['index_lower'] = lower
                action_configuration[peripheral] = sucker_stack_configuration
                # add by nyz 2023.11.7
            elif peripheral_type == PeripheralType.Switch:
                io_action_configuration = dict()
                io_action_configuration['type'] = peripheral_type
                for action in PeripheralIOName.names():
                    io_action_configuration[action] = dict()
                action_configuration[peripheral] = io_action_configuration
            # 2024.07.08 check class by nyz add
            elif peripheral_type == PeripheralType.Check:
                # TODO 需要检视一下直接返回map的作用
                action_configuration[peripheral] = self.peripheral_group[peripheral]["map"]
            # 2023.07.08 check class by nyz add end
            elif peripheral_type == PeripheralType.SopaPipette:
                action_configuration[peripheral] = "SopaPipette"
            # 2025.08.8 auto teaching by wj start
            elif peripheral_type == PeripheralType.InkjetE800t:
                action_configuration[peripheral] = "InkjetE800t"
            # 2025.08.8 auto teaching by wj end
        return action_configuration

    # endregion

    ####################################################################################################################
    # region 回调相关
    def robot_callback(self, event):
        """
            机械臂事件

            :param event: 事件

            :return:
        """
        if event is not None:
            event_type = event['type']
            event_content = event['content']
            # 记录事件
            event_obj = Event(datetime.datetime.now().strftime(TIME_FORMAT), self.robot_model,
                              ERROR, event_type, event_content)
            self.sql.commit("INSERT INTO t_events SET "
                            "Timestamp='%s', Model='%s', Level='%s', Code='%s', Message='%s';"
                            % (event_obj.timestamp, event_obj.model, event_obj.level,
                               event_obj.code, pymysql.converters.escape_string(event_obj.message)))
            logger.info("event_obj :{0}".format(str(event_obj)))
            self.events[GetUUID()] = event_obj
            # Add by sjhuang 20240105
            self.state.Error(None)
            logger.info("set event over")

    # Add sjhuang 20240617
    def vehicle_callback(self, event):
        """
            下装移动设备事件

            :param event: 事件

            :return:
        """
        if event is not None:
            event_type = event['type']
            event_content = event['content']
            # 记录事件
            event_obj = Event(datetime.datetime.now().strftime(TIME_FORMAT), self.vehicle_model,
                              ERROR, event_type, event_content)
            self.sql.commit("INSERT INTO t_events SET "
                            "Timestamp='%s', Model='%s', Level='%s', Code='%s', Message='%s';"
                            % (event_obj.timestamp, event_obj.model, event_obj.level,
                               event_obj.code, pymysql.converters.escape_string(event_obj.message)))
            logger.info("event_obj :{0}".format(str(event_obj)))
            self.events[GetUUID()] = event_obj
            # Add by sjhuang 20240105
            self.state.Error(None)
            logger.info("set event over")

    # Add sjhuang 20240617 end

    # Add sjhuang 20240718
    def peripherals_callback(self, event):
        """
            外围设备事件

            :param event: 事件

            :return:
        """
        if event is not None:
            event_type = event['type']
            event_model = event['model']
            event_content = event['content']
            # 记录事件
            event_obj = Event(datetime.datetime.now().strftime(TIME_FORMAT), event_model,
                              ERROR, event_type, event_content)
            self.sql.commit("INSERT INTO t_events SET "
                            "Timestamp='%s', Model='%s', Level='%s', Code='%s', Message='%s';"
                            % (event_obj.timestamp, event_obj.model, event_obj.level,
                               event_obj.code, pymysql.converters.escape_string(event_obj.message)))
            logger.info("event_obj :{0}".format(str(event_obj)))
            self.events[GetUUID()] = event_obj
            self.state.Error(None)
            logger.info("set event over")

    # Add sjhuang 20240718 end

    def logs_record(self, log):
        """
            日志记录事件

            :param log: 日志内容
            :return:
        """
        if log is not None:
            # 记录日志
            record = log.record
            timestamp = record['time'].strftime(TIME_FORMAT)
            level = record['level'].name
            anchor = "%s:%s:%s" % (record['name'], record['function'], record['line'])
            message = record['message']
            self.sql.commit("INSERT INTO t_logs SET Timestamp='%s', Level='%s', Anchor='%s', Message='%s';"
                            % (timestamp, level, anchor, pymysql.converters.escape_string(message)))

    # endregion

    ####################################################################################################################
    # region 摄像头及定位逻辑相关功能接口
    def __get_cur_location_offset(self):
        """
            获取当前定位误差

            :return:
        """
        return {"IsLocating": self.cache.get_is_locating(),
                "Location": self.cache.get_location(),
                "LocationOffset": json.loads(self.cache.get_location_offset(), strict=False), }

    def __set_cur_location_offset(self, location, name, location_offset):
        """
            设置当前定位误差

            :param location: 当前定位点
            :param name: 标签名称
            :param location_offset: 当前定位误差

            :return:
        """
        self.cache.set_is_locating(1)
        self.cache.set_location(location)
        offset = json.loads(self.cache.get_location_offset(), strict=False)
        offset[name] = location_offset
        self.cache.set_location_offset(json.dumps(offset, ensure_ascii=False))

    def __clear_cur_location_offset(self):
        """
            清除当前定位误差

            :return:
        """
        self.cache.set_is_locating(0)
        self.cache.set_location("")
        self.cache.set_location_offset(json.dumps({}, ensure_ascii=False))

    # 2023.11.21 nyz add
    def get_camera_jpg(self):
        return self.camera.get_camera_jpg()

    def get_camera_offset(self):
        return self.camera.get_location()

    # 2023.11.21 nyz add end

    # 2024.1.11 camera相关偏移配置及计算  nyz update
    def move_camera_to_robot_offset(self, vel, acc):
        camera_offset = self.camera.get_location()
        if abs(camera_offset[0]) >= 0 or abs(camera_offset[1]) >= 0:
            current_pos = self.robot.get_current_waypoint()
            print("位置偏移-当前姿态: %s" % current_pos)
            current_pos_matrix = numpy.array(OrientationMethod.quaternion_matrix(current_pos['ori']))
            current_pos_matrix[0][3] = current_pos["pos"][0]
            current_pos_matrix[1][3] = current_pos["pos"][1]
            current_pos_matrix[2][3] = current_pos["pos"][2]
            # current_pos_matrix 是手矩阵
            print("位置偏移-当前姿态矩阵: %s" % current_pos_matrix)
            # 眼矩阵(已转图像坐标系)
            sys_now_pos_matrix = numpy.dot(current_pos_matrix, self.camera_mounting_matrix)
            print("眼矩阵-当前姿态: %s" % sys_now_pos_matrix)
            # xyz偏差矩阵
            pos_offset_matrix = numpy.array([
                [1.0, 0.0, 0.0, -(camera_offset[0] / 1000)],
                [0.0, 1.0, 0.0, -(camera_offset[1] / 1000)],
                [0.0, 0.0, 1.0, 0],
                [0.0, 0.0, 0.0, 1.0]
            ])
            print("xyz偏差矩阵: %s" % pos_offset_matrix)
            # 修正目标矩阵
            target_matrix = numpy.dot(sys_now_pos_matrix, pos_offset_matrix)
            print("修正目标矩阵: %s" % target_matrix)
            # 转为机器人运动修正矩阵
            target_robot_matrix = numpy.dot(target_matrix, numpy.linalg.pinv(self.camera_mounting_matrix))
            print("位置偏移-位置目标: %s" % target_robot_matrix)
            new_target_qua = OrientationMethod.quaternion_from_matrix(target_robot_matrix[0:3, 0:3])
            new_target = copy.deepcopy(current_pos)
            new_target["ori"] = new_target_qua
            new_target["pos"] = [target_robot_matrix[0][3],
                                 target_robot_matrix[1][3],
                                 target_robot_matrix[2][3]]
            print("位置偏移-计算后姿态: %s" % new_target)
            waypoints = self.robot.inverse_kin(new_target["joint"],
                                               new_target["pos"],
                                               new_target["ori"])
            if waypoints is None:
                return False
            print("位置偏移-逆解后姿态: %s" % waypoints)
            lvel = self.lvel * (vel / 100)
            lacc = self.lacc * (acc / 100)
            self.robot.set_line_vel(lvel)
            self.robot.set_line_acc(lacc)
            # self.robot.move_line(waypoints["joint"], waypoints["pos"], waypoints["ori"])
            self.robot.move_joint(waypoints["joint"], waypoints["pos"], waypoints["ori"])
            return True

    # 2024.1.11 camera相关偏移配置及计算  nyz update end

    # 2024.10.08 update by NYZ start
    def get_waypoint_robot_end_offset_z(self, end_offset_z):
        """
            计算工具末端坐标系下 z方向的偏移后 对应机械臂的新位姿

            :param end_offset_z: z方向的偏移量
            :return:
        """
        end_offset_z *= -1.0
        current_pos = self.robot.get_current_waypoint()
        current_pos_matrix = numpy.array(OrientationMethod.quaternion_matrix(current_pos['ori']))
        current_pos_matrix[0][3] = current_pos["pos"][0]
        current_pos_matrix[1][3] = current_pos["pos"][1]
        current_pos_matrix[2][3] = current_pos["pos"][2]
        if self.grip_mounting_matrix is None:
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Please set the gripper offset in config file.")
        end_matrix = copy.deepcopy(self.grip_mounting_matrix)
        end_matrix[2][3] = end_matrix[2][3] + end_offset_z

        current_end_matrix = numpy.dot(current_pos_matrix, end_matrix)
        new_robot_matrix = numpy.dot(current_end_matrix, numpy.linalg.inv(self.grip_mounting_matrix))
        robot_new_wp = dict()
        robot_new_wp["ori"] = current_pos['ori']
        robot_new_wp['joint'] = current_pos['joint']
        robot_new_wp["pos"] = [new_robot_matrix[0][3], new_robot_matrix[1][3], new_robot_matrix[2][3]]

        waypoint_kin = self.robot.inverse_kin(robot_new_wp['joint'],
                                              robot_new_wp['pos'], robot_new_wp['ori'])
        return waypoint_kin

    # 2024.10.08 update by NYZ end

    # endregion

    ####################################################################################################################
    # region 外部控制接口
    @_initialized
    def get_pose(self, area, pose):
        """
            获取当前示教位置

            :param area: 工作区域
            :param pose: 对应动作
            :return:
        """
        waypoint_data = self.sql.fetch_one(
            "SELECT * FROM t_waypoints WHERE Area='%s' AND Pose='%s'" % (area, pose))
        if waypoint_data is None:
            error_message = "Can not find waypoint %s in %s" % (pose, area)
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
        waypoint = dict()
        waypoint["joint"] = ast.literal_eval(waypoint_data["Joints"])
        waypoint["pos"] = ast.literal_eval(waypoint_data["Pos"])
        waypoint["ori"] = ast.literal_eval(waypoint_data["Ori"])
        return robot2normal(waypoint, self.robot_config["axis_type"])

    @_initialized
    def get_current_pose(self, model=PoseModelType.EULER):
        """
            获取当前机械臂位姿

            :param model: 位姿格式 (目前支持旋转矩阵、四元数、欧拉角)
            :return:
        """
        model = PoseModelType.check(model)
        if self.base_mode != OFFLINE:
            robot_waypoint = self.robot.get_current_waypoint()
            waypoint = copy.deepcopy(robot_waypoint)
        else:
            waypoint = {'joint': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 'ori': [0.0, 0.0, 0.0, 0.0],
                        'pos': [0.0, 0.0, 0.0]}
        return robot2normal(waypoint, self.robot_config["axis_type"], model=model)

    # 2023.12.11 sjhuang add
    @_initialized
    def set_robot_coordinate_by_name(self, name):
        """
            设置当前坐标系

            :param name: 坐标系名称

            :return:
        """
        try:
            coordinate = self.coordinate.get_coordinate(name)
            if coordinate is None:
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Coordinate '%s' is not supported" % name)
            name = coordinate["Name"]
            coord_type = CoordType.check(coordinate["CoordType"])
            pos = ast.literal_eval(coordinate["Pos"])
            ori = ast.literal_eval(coordinate["Ori"])
            return self.robot.set_coordinate({"name": name, "coord_type": coord_type, "pos": pos, "ori": ori})
        except BaseError as err:
            raise err
        except Exception as err:
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Set Coordinate failed with error: %s" % repr(err))

    @_initialized
    def get_robot_coordinate(self):
        """
            获取当前坐标系
            :return:
        """
        try:
            return self.robot.get_coordinate()
        except BaseError as err:
            raise err
        except Exception as err:
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Get Coordinate failed with error: %s" % repr(err))

    # endregion

    ####################################################################################################################
    # region 机器人状态管理接口
    # update by nyz 2024.2.6 state manager
    def set_robot_status(self, states):
        try:
            self.__status_manager.set_robot_status(states)
            return True
        except Exception as err:
            return False

    def read_robot_status(self):
        return self.__status_manager.read_robot_status()

    def set_charge_flag(self, flag):
        self.__status_manager.set_charge_flag(flag)

    def get_charge_flag(self):
        return self.__status_manager.get_charge_flag()

    def get_status_start_time(self):
        return self.__status_manager.get_status_start_time()

    # update by nyz 2024.2.6 state manager end
    # endregion

    def get_robot_torque_sensor_data(self):
        if hasattr(self.robot, "get_torque_sensor_data"):
            return self.robot.get_torque_sensor_data()
        else:
            return {}

    ####################################################################################################################
    # region 自动示教相关接口
    # 2024.03.29 auto teaching by NYZ start
    def auto_robot_teach(self, forward_type, camera_height, teach_height, move_type, speed):
        if speed > 5:
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "The speed cannot exceed 5%")
        # camera_height，teach_height 单位米
        try_times = 0
        while try_times < 5:
            # 移动到示教板上方 camera_height 处
            # 修正示教板上方机器人位置 到中间并末端Z轴与示教板法线一致
            time.sleep(1)
            pose_data = self.find_board_get_pose_matrix(forward_type, camera_height)
            self.robot_move(pose_data["new_waypoints"], move_type, speed, speed)
            try_times += 1
            # self.setMotion(pose_data["new_waypoints"], move_type, 5, 5)
            time.sleep(0.01)
        time.sleep(1)
        teach_data = self.p2_board_get_pose_matrix(forward_type, teach_height)
        self.robot_move(teach_data["new_waypoints"], "LMove", speed, speed)
        return True

    def find_board_get_pose_matrix(self, forward_type, camera_height=0.08):
        pose_data = {}
        image = self.camera.get_image()
        intrinsics_matrix, distCoeffs = self.camera.get_camera_intrin()
        pose_matrix = self.auto_teach.get_board_pose_matrix(image, intrinsics_matrix, distCoeffs, forward_type)
        if pose_matrix is None:
            pose_data["success"] = False
            pose_data["message"] = "can not find aruco board."
            pose_data["new_waypoints"] = ""
            pose_data['jpg'] = "temp_file/board_pose.jpg"
        else:
            pose_data['jpg'] = "temp_file/board_pose.jpg"
            # 计算标定板在机器人基座标系下的位姿矩阵(board_world_matrix)
            current_pos = self.robot.get_current_waypoint()
            current_pos_matrix = numpy.array(OrientationMethod.quaternion_matrix(current_pos['ori']))
            current_pos_matrix[0][3] = current_pos["pos"][0]
            current_pos_matrix[1][3] = current_pos["pos"][1]
            current_pos_matrix[2][3] = current_pos["pos"][2]
            # 相机坐标系 转到 标定板坐标系
            camera_2_board_matrix = OrientationMethod.euler_matrix(0, 0, 180)
            board_world_matrix = numpy.dot(numpy.dot(numpy.dot(current_pos_matrix, self.camera_mounting_matrix),
                                                     camera_2_board_matrix), pose_matrix)
            print("board_world_matrix : {0}".format(board_world_matrix))

            # 初步示教：垂直法线提高 camera_teach(m)
            up_offset_matrix = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, -camera_height], [0, 0, 0, 1]]
            p1_world_matrix = numpy.dot(board_world_matrix, up_offset_matrix)
            print("p1_world_matrix : {0}".format(p1_world_matrix))
            # 初步示教：相机对准法线(不用实际的指尖去对准法线,方便近距离拍照)
            new_robot_matrix = numpy.dot(p1_world_matrix, numpy.linalg.pinv(self.camera_mounting_matrix))
            print("new_robot_matrix : {0}".format(new_robot_matrix))

            # 计算夹爪末端中心运行到标定板中心时的逆解位姿
            # new_robot_matrix = numpy.dot(board_world_matrix, numpy.linalg.pinv(self.grip_mounting_matrix))
            # print("new_robot_matrix : {0}".format(new_robot_matrix))
            # 做逆解 并转成waypoints数据格式
            new_robot_qua = OrientationMethod.quaternion_from_matrix(new_robot_matrix[0:3, 0:3])
            new_robot = copy.deepcopy(current_pos)
            new_robot["ori"] = new_robot_qua
            new_robot["pos"] = [new_robot_matrix[0][3],
                                new_robot_matrix[1][3],
                                new_robot_matrix[2][3]]

            new_waypoints = self.robot.inverse_kin(new_robot["joint"],
                                                   new_robot["pos"],
                                                   new_robot["ori"])
            if new_waypoints is None:
                pose_data["message"] = "robot is unable to reach the target."
                pose_data["new_waypoints"] = ""
                pose_data["success"] = False
            else:
                pose_data["message"] = "success"
                pose_data["new_waypoints"] = robot2normal(new_waypoints, self.robot_config["axis_type"])
                pose_data["success"] = True
            print("new_waypoints : {0}".format(pose_data["new_waypoints"]))
        return pose_data

    def p2_board_get_pose_matrix(self, forward_type, teach_height=0.01):
        pose_data = {}
        image = self.camera.get_image()
        intrinsics_matrix, distCoeffs = self.camera.get_camera_intrin()
        pose_matrix = self.auto_teach.get_board_pose_matrix(image, intrinsics_matrix, distCoeffs, forward_type)
        if pose_matrix is None:
            pose_data["success"] = False
            pose_data["message"] = "can not find aruco board."
            pose_data["new_waypoints"] = ""
            pose_data['jpg'] = "temp_file/board_pose.jpg"
        else:
            pose_data['jpg'] = "temp_file/board_pose.jpg"
            # 计算标定板在机器人基座标系下的位姿矩阵(board_world_matrix)
            current_pos = self.robot.get_current_waypoint()
            current_pos_matrix = numpy.array(OrientationMethod.quaternion_matrix(current_pos['ori']))
            current_pos_matrix[0][3] = current_pos["pos"][0]
            current_pos_matrix[1][3] = current_pos["pos"][1]
            current_pos_matrix[2][3] = current_pos["pos"][2]
            # 相机坐标系 转到 标定板坐标系
            camera_2_board_matrix = OrientationMethod.euler_matrix(0, 0, 180)
            board_world_matrix = numpy.dot(numpy.dot(numpy.dot(current_pos_matrix, self.camera_mounting_matrix),
                                                     camera_2_board_matrix), pose_matrix)
            print("board_world_matrix : {0}".format(board_world_matrix))
            # P2示教：垂直法线提高 teach_height(cm)
            up_offset_matrix = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, -teach_height], [0, 0, 0, 1]]
            p2_world_matrix = numpy.dot(board_world_matrix, up_offset_matrix)
            print("p2_world_matrix : {0}".format(p2_world_matrix))
            # 计算夹爪末端中心运行到标定板中心时的逆解位姿
            new_robot_matrix = numpy.dot(p2_world_matrix, numpy.linalg.pinv(self.grip_mounting_matrix))
            print("new_robot_matrix : {0}".format(new_robot_matrix))
            # 做逆解 并转成waypoints数据格式
            new_robot_qua = OrientationMethod.quaternion_from_matrix(new_robot_matrix[0:3, 0:3])
            new_robot = copy.deepcopy(current_pos)
            new_robot["ori"] = new_robot_qua
            new_robot["pos"] = [new_robot_matrix[0][3],
                                new_robot_matrix[1][3],
                                new_robot_matrix[2][3]]
            # new_robot_matrix[2][3] + 0.01]

            new_waypoints = self.robot.inverse_kin(new_robot["joint"],
                                                   new_robot["pos"],
                                                   new_robot["ori"])
            if new_waypoints is None:
                pose_data["message"] = "robot is unable to reach the target."
                pose_data["new_waypoints"] = ""
                pose_data["success"] = False
            else:
                pose_data["message"] = "success"
                pose_data["new_waypoints"] = robot2normal(new_waypoints, self.robot_config["axis_type"])
                pose_data["success"] = True
            print("new_waypoints : {0}".format(pose_data["new_waypoints"]))
        return pose_data

    # 2024.03.29 auto teaching by NYZ end
    # endregion

    ####################################################################################################################
    # region 临时功能接口及测试接口
    # 手动离心机用：
    # 中心垂直旋转计算
    def __calc_rotation_pos(self, center_xy, angle, startWP, offset_z):
        if self.grip_mounting_matrix is None:
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "grip_mounting_matrix is none!")

        centerWP = {'pos': [center_xy[0], center_xy[1], startWP["pos"][2]],
                    'ori': [0, 0.9550613401625684, -0.29640822614576495, 0]}
        rotation_rz = OrientationMethod.euler_matrix(0, 0, angle)
        # 起始变换矩阵
        startWP_matrix = numpy.array(OrientationMethod.quaternion_matrix(startWP['ori']))
        startWP_matrix[0][3] = startWP['pos'][0]
        startWP_matrix[1][3] = startWP['pos'][1]
        startWP_matrix[2][3] = startWP['pos'][2]
        # 工具安装后末端矩阵
        end_matrix = numpy.dot(startWP_matrix, self.grip_mounting_matrix)
        # 机器人末端位姿 to 旋转轴中心垂直位姿
        centerWP['pos'][2] = end_matrix[2][3]
        center_euler = OrientationMethod.euler_from_matrix(OrientationMethod.quaternion_matrix(centerWP['ori']))
        start_euler = OrientationMethod.euler_from_matrix(end_matrix[0:3, 0:3])
        center_euler[2] = start_euler[2]
        center_matrix = OrientationMethod.euler_matrix(center_euler[0], center_euler[1], center_euler[2])
        center_matrix[0][3] = centerWP['pos'][0]
        center_matrix[1][3] = centerWP['pos'][1]
        center_matrix[2][3] = centerWP['pos'][2]
        azEnd_2_center_right = numpy.dot(numpy.linalg.pinv(end_matrix), center_matrix)  # azEnd_2_center_right
        end_matrix = numpy.dot(end_matrix, azEnd_2_center_right)
        # offset_z
        if offset_z != 0:
            # 垂直旋转离心机场景下 机械臂末端Z轴方向都是和基座标的Z轴反向的 所以简单操作 取负值
            offset_z_matrix = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, -offset_z], [0, 0, 0, 1]]
            end_matrix = numpy.dot(end_matrix, offset_z_matrix)
        # 旋转
        end_matrix = numpy.dot(end_matrix, rotation_rz)
        # 转后机器人位姿解算
        az_center_matrix = numpy.dot(self.grip_mounting_matrix, azEnd_2_center_right)
        robot_new_matrix = numpy.dot(end_matrix, numpy.linalg.pinv(az_center_matrix))
        robot_new_wp = dict()
        robot_new_wp["ori"] = OrientationMethod.quaternion_from_matrix(robot_new_matrix[0:3, 0:3])
        robot_new_wp["pos"] = [robot_new_matrix[0][3], robot_new_matrix[1][3], robot_new_matrix[2][3]]
        print("__calc_rotation_pos robot_new_wp : {0}".format(robot_new_wp))
        return robot_new_wp

    # 挑菌用：
    # 2024.06.28 update by NYZ start
    def get_current_end_pos(self):
        """
            获取末端Pos坐标（x, y, z）

            :return 当前路点信息
        """
        position = self.get_current_position()
        matrix_current = OrientationMethod.quaternion_matrix(position["ori"])
        matrix_current[0][3] = position["pos"][0]
        matrix_current[1][3] = position["pos"][1]
        matrix_current[2][3] = position["pos"][2]
        matrix_end = numpy.dot(matrix_current, self.grip_mounting_matrix)

        pos = [matrix_end[0][3], matrix_end[1][3], matrix_end[2][3]]
        return pos

    # 2024.06.28 update by NYZ end

    # 获取两单位向量间的旋转矩阵
    # def get_transformation_matrix_by_vector(self, vec1, vec2):
    #     c = numpy.dot(vec1, vec2)
    #     n_vector = numpy.cross(vec1, vec2)
    #     s = numpy.linalg.norm(n_vector)
    #     n_vector_invert = numpy.array((
    #         [0, -n_vector[2], n_vector[1]],
    #         [n_vector[2], 0, -n_vector[0]],
    #         [-n_vector[1], n_vector[0], 0]
    #     ))
    #     I = numpy.eye(3)
    #     r_w2c = I + n_vector_invert + numpy.dot(n_vector_invert, n_vector_invert) / (1 + c)
    #     return r_w2c

    def get_transformation_matrix_by_vector(self, vec1, vec2):
        """
        计算从vec1到vec2的旋转矩阵
        :param vec1: 第一个单位向量
        :param vec2: 第二个单位向量
        :return: 旋转矩阵
        """
        # 计算向量点积（即它们的内积）
        dot_product = numpy.dot(vec1, vec2)

        # 防止出现极端情况，如完全相同的向量
        if dot_product > 1:
            dot_product = 1
        elif dot_product < -1:
            dot_product = -1

        # 计算交叉向量
        cross_product = numpy.cross(vec1, vec2)

        # 创建旋转矩阵
        rotation_matrix = numpy.array([
            [dot_product, -cross_product[2], cross_product[1]],
            [cross_product[2], dot_product, -cross_product[0]],
            [-cross_product[1], cross_product[0], dot_product]
        ])

        return rotation_matrix

    # 向量归一化
    def vector_unit(self, vec):
        return vec / numpy.linalg.norm(vec)

    # 计算投影在xy平面上的两单位向量的夹角
    def angle_between_vectors(self, vector_unit_a, vector_unit_b):
        # 计算向量积
        cross_product = numpy.cross(vector_unit_a, vector_unit_b)
        # 计算向量的模
        norm_cross_product = numpy.linalg.norm(cross_product)
        # 计算向量点积
        dot_product = numpy.dot(vector_unit_a, vector_unit_b)
        # 防止因为浮点数误差导致的除以0错误
        if dot_product > 1:
            dot_product = 1
        elif dot_product < -1:
            dot_product = -1
        # 计算旋转角度
        angle = numpy.arccos(dot_product)
        # 判断旋转方向
        if cross_product[2] > 0:
            # 逆时针旋转
            pass
        else:
            # 顺时针旋转
            angle = angle * -1
        return angle

    # 挑菌用：
    # 根据瓶口和瓶底的路点(pw_mouth, pw_bottom 位姿 "Pos" "Ori")，和菌落目标点的位置(position_target [x,y,z]). 只做基坐标下rz变化
    # 计算并返回目标点的机器人位姿矩阵
    def get_new_matrix_pick_bacteria_rz(self, pw_mouth, pw_bottom, position_target):
        # 瓶口位姿 转 瓶口矩阵
        matrix_mouth = OrientationMethod.quaternion_matrix(eval(pw_mouth["Ori"]))
        matrix_mouth[0][3] = eval(pw_mouth["Pos"])[0]
        matrix_mouth[1][3] = eval(pw_mouth["Pos"])[1]
        matrix_mouth[2][3] = eval(pw_mouth["Pos"])[2]
        # 转成 瓶口工具末端矩阵
        matrix_tool_mouth = numpy.dot(matrix_mouth, self.grip_mounting_matrix)

        euler_mouth = OrientationMethod.euler_from_matrix(matrix_tool_mouth)
        # 瓶口 工具末端 位置
        p_tool_mouth = numpy.array([matrix_tool_mouth[0][3], matrix_tool_mouth[1][3], matrix_tool_mouth[2][3]])

        # 瓶底位姿 转 瓶底矩阵
        matrix_bottom = OrientationMethod.quaternion_matrix(eval(pw_bottom["Ori"]))
        matrix_bottom[0][3] = eval(pw_bottom["Pos"])[0]
        matrix_bottom[1][3] = eval(pw_bottom["Pos"])[1]
        matrix_bottom[2][3] = eval(pw_bottom["Pos"])[2]
        # 转成 瓶底工具末端矩阵
        matrix_tool_bottom = numpy.dot(matrix_bottom, self.grip_mounting_matrix)
        # 瓶底 工具末端 位置
        p_tool_bottom = numpy.array([matrix_tool_bottom[0][3], matrix_tool_bottom[1][3], matrix_tool_bottom[2][3]])

        # 工具末端 瓶口到瓶底的向量 （映射到xy平面）
        vector_tool_mouth2bottom = numpy.array([p_tool_bottom[0] - p_tool_mouth[0],
                                                p_tool_bottom[1] - p_tool_mouth[1], 0])
        # 工具末端 瓶口到瓶底的 单位向量
        vector_unit_tool_mouth2bottom = self.vector_unit(vector_tool_mouth2bottom)

        # 工具末端 瓶口到目标点的向量 （映射到xy平面）
        vector_tool_mouth2target = numpy.array([position_target[0] - p_tool_mouth[0],
                                                position_target[1] - p_tool_mouth[1], 0])
        # 工具末端 瓶口到目标点的 单位向量
        vector_unit_tool_mouth2target = self.vector_unit(vector_tool_mouth2target)

        # 计算rz变化角
        angle_rz = numpy.degrees(self.angle_between_vectors(vector_unit_tool_mouth2bottom, vector_unit_tool_mouth2target))

        #############################
        # vector_unit_tool_mouth2bottom_2 = self.vector_unit(numpy.array([0, 0, p_tool_bottom[2] - p_tool_mouth[2]]))
        # vector_unit_tool_mouth2target_2 = self.vector_unit(numpy.array([0, 0, position_target[2] - p_tool_mouth[2]]))
        # angle_rxy = numpy.degrees(self.angle_between_vectors(vector_unit_tool_mouth2bottom_2, vector_unit_tool_mouth2target_2))
        #############################

        new_tool_euler = OrientationMethod.euler_from_matrix(matrix_tool_mouth)
        new_tool_euler[2] = new_tool_euler[2] + angle_rz
        #############################
        # new_tool_euler[1] = new_tool_euler[1]+ angle_rxy
        #############################
        new_matrix_tool_target = numpy.array(OrientationMethod.euler_matrix(new_tool_euler[0], new_tool_euler[1], new_tool_euler[2]))
        new_matrix_tool_target[0, 3] = position_target[0]
        new_matrix_tool_target[1, 3] = position_target[1]
        new_matrix_tool_target[2, 3] = position_target[2]

        # 转成机器人末端
        new_matrix_robot_target = numpy.dot(new_matrix_tool_target, numpy.linalg.pinv(self.grip_mounting_matrix))
        return new_matrix_robot_target

    # 根据瓶口和瓶底的路点(pw_mouth, pw_bottom 位姿 "Pos" "Ori")，和菌落目标点的位置(position_target [x,y,z])
    # 计算并返回目标点的机器人位姿矩阵
    def get_new_matrix_pick_bacteria(self, pw_mouth, pw_bottom, position_target):
        # 瓶口位姿 转 瓶口矩阵
        matrix_mouth = OrientationMethod.quaternion_matrix(eval(pw_mouth["Ori"]))
        matrix_mouth[0][3] = eval(pw_mouth["Pos"])[0]
        matrix_mouth[1][3] = eval(pw_mouth["Pos"])[1]
        matrix_mouth[2][3] = eval(pw_mouth["Pos"])[2]
        # 转成 瓶口工具末端矩阵
        matrix_tool_mouth = numpy.dot(matrix_mouth, self.grip_mounting_matrix)
        # 瓶口 工具末端 位置
        p_tool_mouth = numpy.array([matrix_tool_mouth[0][3], matrix_tool_mouth[1][3], matrix_tool_mouth[2][3]])

        # 瓶底位姿 转 瓶底矩阵
        matrix_bottom = OrientationMethod.quaternion_matrix(eval(pw_bottom["Ori"]))
        matrix_bottom[0][3] = eval(pw_bottom["Pos"])[0]
        matrix_bottom[1][3] = eval(pw_bottom["Pos"])[1]
        matrix_bottom[2][3] = eval(pw_bottom["Pos"])[2]
        # 转成 瓶底工具末端矩阵
        matrix_tool_bottom = numpy.dot(matrix_bottom, self.grip_mounting_matrix)
        # 瓶底 工具末端 位置
        p_tool_bottom = numpy.array([matrix_tool_bottom[0][3], matrix_tool_bottom[1][3], matrix_tool_bottom[2][3]])

        # 工具末端 瓶口到瓶底的 单位向量
        vector_unit_tool_mouth2bottom = self.vector_unit(numpy.array([p_tool_bottom[0] - p_tool_mouth[0],
                                                                      p_tool_bottom[1] - p_tool_mouth[1],
                                                                      p_tool_bottom[2] - p_tool_mouth[2]]))

        # 工具末端 瓶口到目标点的 单位向量
        vector_unit_tool_mouth2target = self.vector_unit(numpy.array([position_target[0] - p_tool_mouth[0],
                                                                      position_target[1] - p_tool_mouth[1],
                                                                      position_target[2] - p_tool_mouth[2]]))

        # 计算两向量间的变化矩阵
        matrix_2vector = self.get_transformation_matrix_by_vector(vector_unit_tool_mouth2bottom,
                                                                  vector_unit_tool_mouth2target)
        matrix_2vector = numpy.pad(matrix_2vector, (0, 1), constant_values=0)
        matrix_2vector[3][3] = 1

        # 计算目标点的矩阵 (使用瓶口的矩阵计算姿态)
        new_matrix_tool_target = numpy.dot(matrix_2vector, matrix_tool_mouth)
        new_matrix_tool_target[0][3] = position_target[0]
        new_matrix_tool_target[1][3] = position_target[1]
        new_matrix_tool_target[2][3] = position_target[2]

        # 转成机器人末端
        new_matrix_robot_target = numpy.dot(new_matrix_tool_target, numpy.linalg.pinv(self.grip_mounting_matrix))
        return new_matrix_robot_target

    # 2024.06.28 update by NYZ start
    def set_bacteria_point_list(self, value):
        value.replace("'", '"')
        self.cache.set_location_offset(value)
    # 2024.06.28 update by NYZ end


