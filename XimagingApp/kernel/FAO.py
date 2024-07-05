# -*- coding: utf-8 -*-
import json
import time
import threading
from queue import Queue

from .statesmanager import StatusManager
from .utils.defines import *
from .driver.driver import RobotDriver
from .ext.script.script_exec import ScriptExec
from .ext.app_manager.app_manager import AppManager


class PostTrySyncAreas(object):
    def __init__(self):
        self.message_id = ""
        self.equipment_id = ""
        self.message_type = "data"
        self.method = "TrySyncAreas"
        self.data = {
            "equipment_id": "",
            "areas": []
        }
        self.timestamp = ""

    def dumps(self):
        return json.dumps({"message_id": self.message_id, "message_type": self.message_type,
                           "method": self.method, "equipment_id": self.equipment_id,
                           "data": self.data, "timestamp": self.timestamp})


class FAOSingleton(type):
    _instances = {}

    def __call__(cls, *args, **kwargs):
        if cls not in cls._instances:
            cls._instances[cls] = super(FAOSingleton, cls).__call__(*args, **kwargs)
        return cls._instances[cls]


# update by nyz 2024.2.6 state manager
status_manager = StatusManager()
# update by nyz 2024.2.6 state manager end


def _checking_equip_status(func):
    """
        设备状态变更修饰器
    """

    def _wrapped_func(*args, **kwargs):
        _self = args[0]
        if "equip_status" not in kwargs:
            _equip_status = None
        else:
            _equip_status = kwargs["equip_status"]

        if _equip_status is not None:
            status_manager.set_robot_status(EQUIP_STATUS_BUSY)
            _self.equip_status = EQUIP_STATUS_BUSY
            _equip_status(_self.equip_status)
        else:
            status_manager.set_robot_status(EQUIP_STATUS_TEACHING_BUSY)

        try:
            ans = func(*args, **kwargs)
            return ans
        except BaseError as err:
            raise FAOError(err.message_code, err.message_text, err.troubleshoot)
        except Exception as err:
            raise FAOError(XIMAGING_ERROR_UNKNOWN, "'%s' raise an unexpected error: %s" % (func.__name__, repr(err)),
                           TS_IGNORE_OR_RETRY_OR_ABORT)
        finally:
            if _equip_status is not None:
                status_manager.set_robot_status(EQUIP_STATUS_READY)
            else:
                status_manager.set_robot_status(EQUIP_STATUS_TEACHING_READY)

    return _wrapped_func


class FAO(metaclass=FAOSingleton):
    ####################################################################################################################
    #                                            TODO !!!!!! 添加接口请补充
    ####################################################################################################################
    block_function = ["initialize", "finalize", "ResetRobot",
                      "Home", "Transfer", "Perform", "Pick", "Place", "Move",
                      "BarcodeScan", "BarcodeScanEx", "Scan", "SwitchEOAT", "Uncover", "Cover", "GetMethods", "move_circular_8",
                      "ReturnToSafe", "GripAction", "PeripheralAction",
                      "VehicleHome", "VehicleSetPosition", "VehicleReset",
                      "ExecScript", "ExecScriptByName", "StopScript", "SaveScript", "DeleteScript",
                      "ScriptGripAction", "ScriptRotation", "ScriptGetCurLocation", "ScriptGetCurLock",
                      "ScriptMoveTo", "ScriptCalibrateLocation", "ScriptGetLocationOffset",
                      "ScriptSetCurLocationOffset", "ScriptGetCurLocationOffset", "ScriptTeach", "ScriptGetPose",
                      "ScriptGetCurrentPose", "ScriptMove", "ScriptForward", "ScriptInverse", "ScriptResetRobot",
                      "ScriptGetConsumable",
                      ]

    def __init__(self):
        self.__equip_status = EQUIP_STATUS_READY
        self.__workflow_id = ""
        self.__driver = RobotDriver()

        # 2023.10.13 sjhuang add
        self.__app_manager = AppManager(self)
        self.__app_manager.initialize()
        self.__app_manager.start()

        # 2024.04.15 nyz add
        self.blockly_queue = Queue()
        self.blockly_pause_script = False
        self.blockly_stop_script = False
        # 2024.04.15 nyz update end

    ####################################################################################################################
    #                                                  Biosen                                                          #
    ####################################################################################################################
    def status_recover(self):
        pass

    @property
    def is_initialized(self):
        return self.__driver.is_initialized

    @property
    def equip_status(self):
        return self.__equip_status

    @equip_status.setter
    def equip_status(self, status):
        # 2023.07.10 sjhuang add
        self.__equip_status = status

    @property
    def workflow_id(self):
        return self.__workflow_id

    @workflow_id.setter
    def workflow_id(self, wid):
        self.__workflow_id = wid

    # 2023.07.21 nyz add
    def GetMethods(self, response=None, equip_status=None):
        return {"methods": [
            {
                "method_name": "initialize",
                "method_des": "机器人初始化.",
                "method_parameters": [
                    {
                        "name": "homed",
                        "value": "0",
                        "type": "int",  # 参数类型:"int/string"
                        "selected": 0,  # 0:非必填 1:必填
                        "description": "是否到全局安全位"
                    },
                    {
                        "name": "forced",
                        "value": "0",
                        "type": "int",  # 参数类型:"int/string"
                        "selected": 0,  # 0:非必填 1:必填
                        "description": "是否强制初始化"
                    },
                ],
            },
            {
                "method_name": "ResetRobot",
                "method_des": "重置机器人错误",
                "method_parameters": [
                    {
                        "name": "recover",
                        "value": "0",
                        "type": "int",  # 参数类型:"int/string"
                        "selected": 1,  # 0:非必填 1:必填
                        "description": "是否自动回安全位"
                    },
                    {
                        "name": "clear",
                        "value": "0",
                        "type": "int",  # 参数类型:"int/string"
                        "selected": 1,  # 0:非必填 1:必填
                        "description": "是否清除当前点位姿态记录"
                    },
                ],
            },
            {
                "method_name": "Home",
                "method_des": "机器人复位，根据SAFE流程使机器人回安全位",
                "method_parameters": [],
            },
            {
                "method_name": "Transfer",
                "method_des": "机器人转运",
                "method_parameters": [
                    {
                        "name": "source",
                        "value": "",
                        "type": "string",  # 参数类型:"int/string"
                        "selected": 1,  # 0:非必填 1:必填
                        "description": "起始抓取板位"
                    },
                    {
                        "name": "target",
                        "value": "",
                        "type": "string",  # 参数类型:"int/string"
                        "selected": 1,  # 0:非必填 1:必填
                        "description": "目标放置板位"
                    },
                    {
                        "name": "consumable",
                        "value": "1",
                        "type": "int",  # 参数类型:"int/string"
                        "selected": 1,  # 0:非必填 1:必填
                        "description": "被搬运的耗材类型，影响抓板位置"
                    },
                    {
                        "name": "wait",
                        "value": "0",
                        "type": "int",  # 参数类型:"int/string"
                        "selected": 0,  # 0:非必填 1:必填
                        "description": "是否在捷径点等待 0不等待 1等待 默认0"
                    },
                    {
                        "name": "covered",
                        "value": "0",
                        "type": "int",  # 参数类型:"int/string"
                        "selected": 0,  # 0:非必填 1:必填
                        "description": "是否带盖 0不带盖 1带盖 默认0"
                    }
                ],
            },
            {
                "method_name": "Perform",
                "method_des": "执行区域work流程",
                "method_parameters": [
                    {
                        "name": "target",
                        "value": "",
                        "type": "string",  # 参数类型:"int/string"
                        "selected": 1,  # 0:非必填 1:必填
                        "description": "目标放置板位"
                    },
                    {
                        "name": "consumable",
                        "value": "1",
                        "type": "int",  # 参数类型:"int/string"
                        "selected": 0,  # 0:非必填 1:必填
                        "description": "耗材类型"
                    },
                    {
                        "name": "covered",
                        "value": "0",
                        "type": "int",  # 参数类型:"int/string"
                        "selected": 0,  # 0:非必填 1:必填
                        "description": "是否带盖 0不带该 1带盖 默认0"
                    }
                ],
            },
            {
                "method_name": "Pick",
                "method_des": "执行区域work流程",
                "method_parameters": [
                    {
                        "name": "target",
                        "value": "",
                        "type": "string",  # 参数类型:"int/string"
                        "selected": 1,  # 0:非必填 1:必填
                        "description": "目标放置板位"
                    },
                    {
                        "name": "consumable",
                        "value": "1",
                        "type": "int",  # 参数类型:"int/string"
                        "selected": 0,  # 0:非必填 1:必填
                        "description": "耗材类型"
                    },
                    {
                        "name": "wait",
                        "value": "0",
                        "type": "int",  # 参数类型:"int/string"
                        "selected": 0,  # 0:非必填 1:必填
                        "description": "是否在捷径点等待 0不等待 1等待 默认0"
                    },
                    {
                        "name": "covered",
                        "value": "0",
                        "type": "int",  # 参数类型:"int/string"
                        "selected": 0,  # 0:非必填 1:必填
                        "description": "是否带盖 0不带该 1带盖 默认0"
                    }
                ],
            },
            {
                "method_name": "Place",
                "method_des": "拿取耗材",
                "method_parameters": [
                    {
                        "name": "target",
                        "value": "",
                        "type": "string",  # 参数类型:"int/string"
                        "selected": 1,  # 0:非必填 1:必填
                        "description": "目标拿取板位"
                    },
                    {
                        "name": "consumable",
                        "value": "1",
                        "type": "int",  # 参数类型:"int/string"
                        "selected": 1,  # 0:非必填 1:必填
                        "description": "耗材类型"
                    },
                    {
                        "name": "wait",
                        "value": "0",
                        "type": "int",  # 参数类型:"int/string"
                        "selected": 0,  # 0:非必填 1:必填
                        "description": "是否在捷径点等待 0不等待 1等待 默认0"
                    },
                    {
                        "name": "covered",
                        "value": "0",
                        "type": "int",  # 参数类型:"int/string"
                        "selected": 0,  # 0:非必填 1:必填
                        "description": "是否带盖 0不带该 1带盖 默认0"
                    }
                ],
            },
            {
                "method_name": "barcode_scan_ex",
                "method_des": "抓取板，去指定位置扫码，后放置到目标位置",
                "method_parameters": [
                    {
                        "name": "source",
                        "value": "",
                        "type": "string",  # 参数类型:"int/string"
                        "selected": 1,  # 0:非必填 1:必填
                        "description": "抓取板的工作区域"
                    },
                    {
                        "name": "target",
                        "value": "",
                        "type": "string",  # 参数类型:"int/string"
                        "selected": 1,  # 0:非必填 1:必填
                        "description": "放置板的工作区域"
                    },
                    {
                        "name": "scanner",
                        "value": "",
                        "type": "string",  # 参数类型:"int/string"
                        "selected": 1,  # 0:非必填 1:必填
                        "description": "扫码位置点"
                    },
                    {
                        "name": "barcode",
                        "value": "",
                        "type": "string",  # 参数类型:"int/string"
                        "selected": 1,  # 0:非必填 1:必填
                        "description": "需要验证的条码"
                    },
                    {
                        "name": "error_target",
                        "value": "",
                        "type": "string",  # 参数类型:"int/string"
                        "selected": 1,  # 0:非必填 1:必填
                        "description": "扫码不匹配后的工作区域（有实际动作）"
                    },
                    {
                        "name": "consumable",
                        "value": "1",
                        "type": "int",  # 参数类型:"int/string"
                        "selected": 0,  # 0:非必填 1:必填
                        "description": "耗材类型"
                    }
                ],
            },
            {
                "method_name": "SwitchEOAT",
                "method_des": "切换末端工具",
                "method_parameters": [
                    {
                        "name": "name",
                        "value": "",
                        "type": "string",  # 参数类型:"int/string"
                        "selected": 1,  # 0:非必填 1:必填
                        "description": "工具名称"
                    }
                ],
            },
            {
                "method_name": "Uncover",
                "method_des": "机器人开盖",
                "method_parameters": [
                    {
                        "name": "uncover_area",
                        "value": "",
                        "type": "string",  # 参数类型:"int/string"
                        "selected": 1,  # 0:非必填 1:必填
                        "description": "开盖位置"
                    },
                    {
                        "name": "store_lid_area",
                        "value": "",
                        "type": "string",  # 参数类型:"int/string"
                        "selected": 1,  # 0:非必填 1:必填
                        "description": "存盖位置"
                    },
                    {
                        "name": "consumable",
                        "value": "1",
                        "type": "int",  # 参数类型:"int/string"
                        "selected": 1,  # 0:非必填 1:必填
                        "description": "耗材ID"
                    },
                    {
                        "name": "wait",
                        "value": "0",
                        "type": "int",  # 参数类型:"int/string"
                        "selected": 0,  # 0:非必填 1:必填
                        "description": "是否在捷径点等待 0不等待 1等待 默认0"
                    }
                ],
            },
            {
                "method_name": "Cover",
                "method_des": "机器人关盖",
                "method_parameters": [
                    {
                        "name": "store_lid_area",
                        "value": "",
                        "type": "string",  # 参数类型:"int/string"
                        "selected": 1,  # 0:非必填 1:必填
                        "description": "存盖位置"
                    },
                    {
                        "name": "cover_area",
                        "value": "",
                        "type": "string",  # 参数类型:"int/string"
                        "selected": 1,  # 0:非必填 1:必填
                        "description": "合盖位置"
                    },
                    {
                        "name": "consumable",
                        "value": "1",
                        "type": "int",  # 参数类型:"int/string"
                        "selected": 1,  # 0:非必填 1:必填
                        "description": "耗材ID"
                    },
                    {
                        "name": "wait",
                        "value": "0",
                        "type": "int",  # 参数类型:"int/string"
                        "selected": 0,  # 0:非必填 1:必填
                        "description": "是否在捷径点等待 0不等待 1等待 默认0"
                    }
                ],
            },
            {
                "method_name": "ReturnToSafe",
                "method_des": "到目标位置安全位",
                "method_parameters": [
                    {
                        "name": "target",
                        "value": "",
                        "type": "string",  # 参数类型:"int/string"
                        "selected": 1,  # 0:非必填 1:必填
                        "description": "目标位置"
                    },
                    {
                        "name": "consumable",
                        "value": "1",
                        "type": "int",  # 参数类型:"int/string"
                        "selected": 0,  # 0:非必填 1:必填
                        "description": "耗材类型"
                    }
                ],
            },
            {
                "method_name": "GripAction",
                "method_des": "抓手动作控制",
                "method_parameters": [
                    {
                        "name": "action_type",
                        "value": "Open",
                        "type": "string",  # 参数类型:"int/string"
                        "selected": 1,  # 0:非必填 1:必填
                        "description": "抓手动作名称, Open/Close/Position"
                    },
                    {
                        "name": "value",
                        "value": "1000",
                        "type": "int",  # 参数类型:"int/string"
                        "selected": 1,  # 0:非必填 1:必填
                        "description": "抓手动作参数, 如果action_type为Open/Close时，该值无效"
                    }
                ],
            },
            {
                "method_name": "TrySyncAreas",
                "method_des": "同步机器人点位",
                "method_parameters": [],
            },
        ]}

    def initialize(self, homed=0, forced=0, response=None, equip_status=None):
        self.__driver.initialize(homed, forced)

    @_checking_equip_status
    def finalize(self):
        self.__driver.finalize()

    # update by nyz 2024.2.22 state manager
    def set_states(self, states):
        status_manager.set_robot_status(states)

    def get_status_txt(self):
        return status_manager.get_status_txt()
    # update by nyz 2024.2.22 state manager end

    def Reset(self, response=None, equip_status=None):
        # 防止状态刷新异常
        time.sleep(0.5)
        self.__equip_status = EQUIP_STATUS_READY
        if equip_status is not None:
            equip_status(self.__equip_status)

    def ResetRobot(self, recover, clear, response=None, equip_status=None):
        self.__driver.reset_event(recover, clear)

    def Loose(self, response=None, equip_status=None):
        status_manager.set_robot_status(EQUIP_STATUS_READY)
        self.__equip_status = EQUIP_STATUS_READY

    @_checking_equip_status
    def Home(self, response=None, equip_status=None):
        self.__driver.home()

    @_checking_equip_status
    def Transfer(self, source, target, vel=None, acc=None, consumable=None, wait=0, covered=0, response=None,
                 equip_status=None):
        self.__driver.transfer(source, target, vel, acc, consumable, wait, cover_type=CoverType.Normal, covered=covered)

    @_checking_equip_status
    def Pick(self, target, vel=None, acc=None, consumable=None, wait=0, covered=0, response=None, equip_status=None):
        self.__driver.execute(target, ProcessType.Pick, vel, acc, consumable, wait, covered=covered)

    @_checking_equip_status
    def Place(self, target, vel=None, acc=None, consumable=None, wait=0, covered=0, response=None, equip_status=None):
        self.__driver.execute(target, ProcessType.Place, vel, acc, consumable, wait, covered=covered)

    @_checking_equip_status
    def Perform(self, target, vel=None, acc=None, consumable=None, wait=0, covered=0, response=None, equip_status=None):
        result = self.__driver.execute(target, ProcessType.Work, vel, acc, consumable, wait, covered=covered)
        return {"result": result}

    # 2024.06.28 update by NYZ start
    @_checking_equip_status
    def PickBacteria(self, target, point_list, vel=None, acc=None, response=None, equip_status=None):
        # {"point_list":[[[1,2,3], [4,5,6], [7,8,9]], [[1, 1, 1], [2, 2, 2], [3, 3, 3]], ...... ]}
        self.__driver.set_bacteria_point_list(point_list)
        result = self.__driver.execute(target, ProcessType.Work, vel, acc)
        return {"result": result}

    # 2024.06.28 update by NYZ end

    @_checking_equip_status
    def BarcodeScan(self, target, barcode, error_target, vel=None, acc=None, consumable=None, covered=0, response=None,
                    equip_status=None):
        result = self.__driver.barcode_scan(target, barcode, error_target,
                                            vel=vel, acc=acc, consumable=consumable, covered=covered)
        return {"result": result}

    @_checking_equip_status
    def BarcodeScanEx(self, source, target, scanner, barcode, error_target,
                      vel=None, acc=None, consumable=None, covered=0, response=None, equip_status=None):
        result = self.__driver.barcode_scan_ex(source, target, scanner, barcode, error_target,
                                               vel=vel, acc=acc, consumable=consumable, covered=covered)
        return {"result": result}

    @_checking_equip_status
    def Scan(self, target, vel=None, acc=None, consumable=None, response=None, equip_status=None):
        result = self.__driver.execute(target, ProcessType.Work, vel, acc, consumable, wait=0, covered=0)
        if result["barcode"] == "":
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Blank Barcode")
        return {"result": result}

    @_checking_equip_status
    def SwitchEOAT(self, name, vel=None, acc=None, response=None, equip_status=None):
        self.__driver.switch_eoat(name, vel, acc)

    @_checking_equip_status
    def ReadyTo(self, target, vel=None, acc=None, consumable=None, response=None, equip_status=None):
        self.__driver.ready_to(target, vel, acc, consumable)

    @_checking_equip_status
    def GripAction(self, action_type, value='', grasp=0, access=False, response=None, equip_status=None):
        return self.__driver.grip_action(action_type, value, grasp, access)

    @_checking_equip_status
    def PeripheralAction(self, peripheral, action, value, response=None, equip_status=None):
        return self.__driver.peripheral_action(peripheral, action, value)

    @_checking_equip_status
    def Teach(self, area, pose, response=None, equip_status=None):
        self.__driver.teach(area, pose)

    @_checking_equip_status
    def TeachArray(self, area, calc_type, poses, response=None, equip_status=None):
        self.__driver.teach_array(area, calc_type, poses)

    @_checking_equip_status
    def GetCurrentPosition(self, response=None, equip_status=None):
        position = self.__driver.get_current_position()
        return {"position": position}

    @_checking_equip_status
    def VehicleHome(self, response=None, equip_status=None):
        self.__driver.vehicle_home()

    @_checking_equip_status
    def VehicleSetPosition(self, position, velocity, acceleration, response=None, equip_status=None):
        self.__driver.vehicle_set_position(position, velocity, acceleration)

    @_checking_equip_status
    def VehicleReset(self, response=None, equip_status=None):
        self.__driver.vehicle_reset()

    # 2023.11.21 nyz add
    @_checking_equip_status
    def CalibrateLocation(self, area, response=None, equip_status=None):
        return self.__driver.calibrate_location(area)

    def getCameraJpg(self, response=None, equip_status=None):
        self.__driver.get_camera_jpg()

    def getCameraOffset(self, response=None, equip_status=None):
        return self.__driver.get_camera_offset()

    # 2023.11.21 nyz add end

    # 2023.04.26 nyz add
    @_checking_equip_status
    def VehicleStop(self, response=None, equip_status=None):
        self.__driver.vehicle_stop()

    # 2023.04.26 nyz add end

    # 2023.07.06 nyz add
    @_checking_equip_status
    def Uncover(self, uncover_area, store_lid_area, consumable, vel=None, acc=None, wait=0, response=None, equip_status=None):
        self.__driver.uncover(uncover_area, store_lid_area, consumable, vel, acc, wait)

    @_checking_equip_status
    def Cover(self, store_lid_area, cover_area, consumable, vel=None, acc=None, wait=0, response=None, equip_status=None):
        self.__driver.cover(store_lid_area, cover_area, consumable, vel, acc, wait)

    # 2023.07.06 nyz end

    # add by NYZ 机器人末端圆弧运动 2024.06.19
    # @_checking_equip_status
    # def move_circular_8(self, area_name, vel, acc, cnt=1, mode=0, response=None, equip_status=None):
    #     self.__driver.move_circular_8(area_name, vel, acc, cnt, mode)
    # add end

    @_checking_equip_status
    def GoToBase(self, area):
        return self.__driver.go_to_base(area)
    # 2024.03.26 nyz update

    # 2024.03.26 nyz update end

    def TrySyncAreas(self, response=None, equip_status=None):
        areas = self.__driver.sync_areas()
        if response is not None:
            post_try_sync_areas = PostTrySyncAreas()
            post_try_sync_areas.data = areas
            response(data=post_try_sync_areas)
        return areas

    # 2024.05.22 sjhuang add
    def EmergencyStop(self, response=None, equip_status=None):
        return self.__driver.emergency_stop()

    # 2023.12.21 nyz add
    def vehicle_get_map_list(self, response=None, equip_status=None):
        return self.__driver.vehicle_get_map_list()

    def vehicle_get_load_map(self, map, response=None, equip_status=None):
        return self.__driver.vehicle_get_load_map(map)

    @_checking_equip_status
    def vehicle_control_motion(self, vx=0, vy=0, vw=0):
        return self.__driver.vehicle_control_motion(vx, vy, vw)

    def vehicle_control_keep(self):
        return self.__driver.vehicle_control_keep()

    def vehicle_control_stop(self):
        return self.__driver.vehicle_control_stop()

    # 2023.12.21 nyz add end

    ####################################################################################################################
    #                                               RobotControl                                                       #
    ####################################################################################################################
    # region 机械臂控制
    @_checking_equip_status
    def SetRobotIO(self, io_type, io_name, io_value):
        # TODO
        # return self.__driver.set_io_status(io_type, io_name, io_value)
        return

    @_checking_equip_status
    def RobotControlInverse(self, waypoint, response=None, equip_status=None):
        return self.__driver.inverse(waypoint)

    @_checking_equip_status
    def RobotControlForward(self, waypoint, response=None, equip_status=None):
        return self.__driver.forward(waypoint)

    @_checking_equip_status
    def RobotControlSetJointsStepping(self, steps, vel, acc, response=None, equip_status=None):
        return self.__driver.set_joints_stepping(steps, vel, acc)

    @_checking_equip_status
    def RobotControlSetPoseStepping(self, steps, vel, acc, response=None, equip_status=None):
        return self.__driver.set_pose_stepping(steps, vel, acc)

    # 2023.04.11 nyz add
    @_checking_equip_status
    def RobotControlSetMotion(self, waypoint, motion, vel, acc, response=None, equip_status=None):
        return self.__driver.set_motion(waypoint, motion, vel, acc)

    def RobotControlKeepMotionAlive(self, response=None, equip_status=None):
        return self.__driver.keep_motion()

    def RobotControlStopMotion(self, response=None, equip_status=None):
        return self.__driver.stop_motion()

    @_checking_equip_status
    def RobotControlSetPoseTuning(self, directions, vel, acc, response=None, equip_status=None):
        return self.__driver.set_pose_tuning(directions, vel, acc)

    def RobotControlKeepPoseTuningAlive(self, response=None, equip_status=None):
        return self.__driver.keep_pose_tuning()

    def RobotControlStopPoseTuning(self, response=None, equip_status=None):
        return self.__driver.stop_pose_tuning()

    @_checking_equip_status
    def RobotControlSetJointsTuning(self, directions, vel, acc, response=None, equip_status=None):
        return self.__driver.set_joints_tuning(directions, vel, acc)

    def RobotControlKeepJointsTuningAlive(self, response=None, equip_status=None):
        return self.__driver.keep_joints_tuning_alive()

    def RobotControlStopJointsTuning(self, response=None, equip_status=None):
        return self.__driver.stop_joints_tuning_alive()

    # 2023.04.11 nyz add end

    @_checking_equip_status
    def RobotControlShutdown(self, response=None, equip_status=None):
        return self.__driver.robot_shutdown()

    # 2024.06.28 update by NYZ start
    def GetCurrentEndPos(self):
        return self.__driver.GetCurrentEndPos()
    # 2024.06.28 update by NYZ end


    # 自动调水平接口
    # @_checking_equip_status
    # def RobotControlAdjustPoseLevel(self, source_rx, source_ry, target_rx, target_ry, response=None, equip_status=None):
    #     return self.__driver.adjustPoseLevel(source_rx, source_ry, target_rx, target_ry)
    #
    # @_checking_equip_status
    # def RobotControlAutoAdjustPoseLevel(self, target_rx, target_ry, response=None, equip_status=None):
    #     return self.__driver.autoAdjustPoseLevel(target_rx, target_ry)
    #
    # @_checking_equip_status
    # def RobotControlGetRxRy(self):
    #     return self.__driver.getRxRy()
    #
    # @_checking_equip_status
    # def RobotControlSetRelativeZero(self):
    #     return self.__driver.setRelativeZero()
    #
    # @_checking_equip_status
    # def RobotControlSetAbsoluteZero(self):
    #     return self.__driver.setAbsoluteZero()
    #
    # @_checking_equip_status
    # def RobotControlToRxRyZero(self):
    #     return self.__driver.toRxRyZero()

    @_checking_equip_status
    def RobotControlSetRobotCoordinateByName(self, name, response=None, equip_status=None):
        return self.__driver.set_robot_coordinate_by_name(name)

    # 2024.1.11 camera相关偏移配置及计算  nyz update
    @_checking_equip_status
    def MoveCameraToRobotOffset(self, vel, acc, response=None, equip_status=None):
        return self.__driver.move_camera_to_robot_offset(vel, acc)

    # 2024.1.11 camera相关偏移配置及计算  nyz update end

    # 2024.03.29 auto teaching by NYZ start
    @_checking_equip_status
    def auto_teach(self, forward_type, camera_height, teach_height, move_type, speed, response=None, equip_status=None):
        return self.__driver.auto_robot_teach(forward_type, camera_height, teach_height, move_type, speed)

    @_checking_equip_status
    def FindBoardGetPose(self, forward_type, camera_height=0.08, response=None, equip_status=None):
        return self.__driver.find_board_get_pose_matrix(forward_type, camera_height)

    @_checking_equip_status
    def P2BoardGetPose(self, response=None, equip_status=None):
        return self.__driver.p2_board_get_pose_matrix()
    # 2024.03.29 auto teaching by NYZ end

    # 2024.04.15 nyz add
    def saveProgramXmlTxt(self, programName, xmlTxt, response=None, equip_status=None):
        script_exec = ScriptExec()
        return script_exec.saveProgramXmlTxt(programName, xmlTxt)

    def getAllProgramName(self, response=None, equip_status=None):
        script_exec = ScriptExec()
        return script_exec.getAllProgramName()

    def showProgramByName(self, programName, response=None, equip_status=None):
        script_exec = ScriptExec()
        return script_exec.showProgramByName(programName)

    def deleteProgram(self, programName, response=None, equip_status=None):
        script_exec = ScriptExec()
        return script_exec.deleteProgram(programName)
    # 2024.04.15 nyz update end

    # endregion

    ####################################################################################################################
    #                                              Configuration                                                       #
    ####################################################################################################################
    # region 配置
    # 2023.01.30 sjhunag add
    def ConfigurationGetConfigurations(self, detail, response=None, equip_status=None):
        return self.__driver.GetConfiguration(detail)

    # 2023.02.21 sjhunag add
    def ConfigurationSetConfigurations(self, config, response=None, equip_status=None):
        return self.__driver.SetConfiguration(config)

    # 2023.02.21 sjhunag add
    def ConfigurationGetRobotConfigurations(self, detail, response=None, equip_status=None):
        return self.__driver.GetRobotConfiguration(detail)

    # 2023.02.21 sjhunag add
    def ConfigurationSetRobotConfigurations(self, config, response=None, equip_status=None):
        return self.__driver.SetRobotConfiguration(config)

    # 2023.02.21 sjhunag add
    def ConfigurationGetActionDeviceConfiguration(self, response=None, equip_status=None):
        return self.__driver.GetActionDeviceConfiguration()

    # endregion

    ####################################################################################################################
    #                                                 Database                                                         #
    ####################################################################################################################
    # region 数据库
    # 2023.02.09 sjhunag add
    def DatabaseFindAreas(self, name, description, rotation, response=None, equip_status=None):
        return self.__driver.database.FindAreas(name, description, rotation)

    # 2023.02.15 nyz add
    def DatabaseGetEOATs(self, response=None, equip_status=None):
        return self.__driver.database.GetEOATs()

    # 2023.02.15 nyz add
    @_checking_equip_status
    def DatabaseUpdateArea(self, editAreaEOAT, areaForward, areaNameList, areaOffsetZ, response=None,
                           equip_status=None):
        return self.__driver.database.UpdateArea(editAreaEOAT, areaForward, areaNameList, areaOffsetZ)

    # 2023.02.15 nyz add
    @_checking_equip_status
    def DatabaseDeleteArea(self, deleName, response=None, equip_status=None):
        return self.__driver.database.DeleteArea(deleName)

    # 2023.02.22 nyz add
    def DatabaseGetAreasProcess(self, areaName, processType, response=None, equip_status=None):
        return self.__driver.database.GetAreasProcess(areaName, processType)

    # 2023.03.07 nyz add
    def DatabaseGetLinksProcess(self, link, response=None, equip_status=None):
        return self.__driver.database.GetLinksProcess(link)

    # 2023.03.07 nyz add
    def DatabaseGetAllLinkPose(self, response=None, equip_status=None):
        return self.__driver.database.DatabaseGetAllLinkPose()

    # 2023.02.22 nyz add
    def DatabaseGetWaypoints(self, areaName, Pose, response=None, equip_status=None):
        return self.__driver.database.GetWaypoints(areaName, Pose)

    # 2023.02.23 nyz add
    def DatabaseGetCacheAreaPose(self, response=None, equip_status=None):
        return self.__driver.database.GetCacheAreaPose()

    # 2023.02.23 nyz add
    def DatabaseGetCurrentWaypoint(self, response=None, equip_status=None):
        return self.__driver.database.GetCurrentWaypoint()

    # 2023.02.25 nyz add
    @_checking_equip_status
    def DatabaseStackContinuation(self, response=None, equip_status=None):
        return self.__driver.database.StackContinuation()

    # 2023.02.25 nyz add
    def DatabaseGetRealNameList(self, response=None, equip_status=None):
        return self.__driver.database.GetRealNameList()

    # 2023.02.27 nyz add
    def DatabaseGetLogData(self, startDate, endDate, level, response=None, equip_status=None):
        return self.__driver.database.GetLogData(startDate, endDate, level)

    # 2023.02.27 nyz add
    @_checking_equip_status
    def DatabaseNewArea(self, nameList, eoat, pose, rotation, offsetZ, uplandZ, teachPlateInsideZ, area_type, tag_area,
                        atype, response=None, equip_status=None):
        return self.__driver.database.CreateNewArea(nameList, eoat, pose, rotation, offsetZ, uplandZ, teachPlateInsideZ,
                                                    area_type, tag_area, atype)

    def DatabaseGetAllTagArea(self, response=None, equip_status=None):
        return self.__driver.database.get_all_tag_area()

    # 2023.03.01 nyz add
    @_checking_equip_status
    def DatabaseUpdateProcess(self, areaName, processType, processList, response=None, equip_status=None):
        return self.__driver.database.updateProcess(areaName, processType, processList)

    # 2023.03.02 nyz add
    @_checking_equip_status
    def DatabaseSaveWaypoint(self, areaName, Pose, waypoint, response=None, equip_status=None):
        return self.__driver.database.SaveWaypoint(areaName, Pose, waypoint)

    # 2023.03.06 nyz add
    def DatabaseFindLinksData(self, areaName1, areaName2, response=None, equip_status=None):
        return self.__driver.database.FindLinksData(areaName1, areaName2)

    # 2023.03.06 nyz add
    def DatabaseGetAreaPose(self, area_name, response=None, equip_status=None):
        return self.__driver.database.GetAreaPose(area_name)

    # 2024.06.04 nyz add
    def DatabaseGetPoseByRealName(self, real_name, response=None, equip_status=None):
        return self.__driver.database.get_pose_by_realname(real_name)

    def DatabaseSaveInsideLink(self, real_name, pose, response=None, equip_status=None):
        return self.__driver.database.save_inside_link(real_name, pose)

    def DatabaseSaveGroupLink(self, from_real_name, from_pose, to_real_name, to_pose, response=None, equip_status=None):
        return self.__driver.database.save_group_link(from_real_name, from_pose, to_real_name, to_pose)

    def group_links_delete(self, from_real_name, to_real_name, response=None, equip_status=None):
        return self.__driver.database.delete_group_links(from_real_name, to_real_name)

    # 2023.03.08 nyz add
    @_checking_equip_status
    def DatabaseSaveNewLink(self, linkName, areaFrom, areaTo, poseFrom, poseTo, response=None, equip_status=None):
        return self.__driver.database.SaveNewLink(linkName, areaFrom, areaTo, poseFrom, poseTo)

    # 2023.03.10 nyz add
    def DatabaseDeleteLink(self, linkName, response=None, equip_status=None):
        return self.__driver.database.DeleteLink(linkName)

    # 2023.03.11 nyz add
    @_checking_equip_status
    def DatabaseUpdateLinkProcess(self, link, processList, response=None, equip_status=None):
        return self.__driver.database.UpdateLinkProcess(link, processList)

    @_checking_equip_status
    def DatabaseSaveGroupProcess(self, link, processList, response=None, equip_status=None):
        return self.__driver.database.update_group_link_process(link, processList)

    # 2023.04.07 nyz add
    def DatabaseCheckProcess(self, area, response=None, equip_status=None):
        return self.__driver.database.CheckProcess(area)

    # 2023.11.01 nyz add
    def DatabaseGetConsumableData(self, response=None, equip_status=None):
        return self.__driver.database.GetConsumableData()

    @_checking_equip_status
    def DatabaseSaveConsumableData(self, cid, consumable_type, name, wells, offset_inside_z,
                                   offset_uncover_z, offset_lid_bottom, offset_bottom,
                                   offset_covered, cover_squeexe, squeeze, unsqueeze,
                                   unsqueezeresponse=None, equip_status=None):
        return self.__driver.database.SaveConsumable(cid, consumable_type, name, wells, offset_inside_z,
                                                     offset_uncover_z, offset_lid_bottom, offset_bottom,
                                                     offset_covered, cover_squeexe, squeeze, unsqueeze)

    @_checking_equip_status
    def DatabaseUpdateConsumableData(self, cid, consumable_type, name, wells, offset_inside_z,
                                     offset_uncover_z, offset_lid_bottom, offset_bottom,
                                     offset_covered, cover_squeexe, squeeze, unsqueeze,
                                     unsqueezeresponse=None, equip_status=None):
        return self.__driver.database.UpdateConsumable(cid, consumable_type, name, wells, offset_inside_z,
                                                       offset_uncover_z, offset_lid_bottom, offset_bottom,
                                                       offset_covered, cover_squeexe, squeeze, unsqueeze)

    @_checking_equip_status
    def DatabaseDeleteConsumableData(self, cid, unsqueezeresponse=None, equip_status=None):
        return self.__driver.database.DeleteConsumable(cid)

    # endregion

    ####################################################################################################################
    #                                                PeripheralControl                                                 #
    ####################################################################################################################
    # region actionControl API
    @_checking_equip_status
    def PeripheralControl(self, peripheral, actionType, value, response=None, equip_status=None):
        return self.__driver.peripheral_control(peripheral, actionType, value)

    @_checking_equip_status
    def GripControl(self, actionType, value, response=None, equip_status=None):
        return self.__driver.grip_action(actionType, value)

    # # 2023.07.10 sjhuang add
    # # 规范命名的接口
    # @_checking_equip_status
    # def ActionPeripheralAction(self, peripheral, actionType, value, response=None, equip_status=None):
    #     return self.__driver.peripheral_action(peripheral, actionType, value)
    #
    # # 2023.07.10 sjhuang add
    # # 规范命名的接口
    # @_checking_equip_status
    # def ActionGripAction(self, actionType, value, response=None, equip_status=None):
    #     return self.__driver.grip_action(actionType, value)
    # endregion

    ####################################################################################################################
    #                                                  Script                                                          #
    ####################################################################################################################
    # region 脚本接口
    # 2022.11.10 add
    @_checking_equip_status
    def ExecScript(self, contents, arguments, response=None, equip_status=None):
        self.blockly_queue.empty()
        self.blockly_stop_script = False
        self.blockly_pause_script = False
        script_exec = ScriptExec()
        return script_exec.Exec(self, contents, arguments)

    @_checking_equip_status
    def ExecScriptByName(self, name, arguments, response=None, equip_status=None):
        self.blockly_queue.empty()
        self.blockly_stop_script = False
        self.blockly_pause_script = False
        script_exec = ScriptExec()
        return script_exec.ExecByName(self, name, arguments)

    @_checking_equip_status
    def StopScript(self, response=None, equip_status=None):
        self.blockly_queue.empty()
        self.blockly_stop_script = True
        self.blockly_pause_script = False
        script_exec = ScriptExec()
        script_exec.Stop()

    @_checking_equip_status
    def SaveScript(self, name, contents, response=None, equip_status=None):
        script_exec = ScriptExec()
        script_exec.project.script.save(name, contents)

    # 2024.04.15 nyz add
    # blockly 前台脚本条用执行方法
    def blockly_exec(self, block_id, method, parameters):
        self.blockly_queue.empty()
        time.sleep(0.1)
        try:
            while self.blockly_pause_script:
                time.sleep(1)
            if self.blockly_stop_script:
                return
            self.blockly_queue.put(block_id + "___" + method + " " + parameters + " start")
            parameters_dict = json.loads(parameters, strict=False)
            func = getattr(self, method)
            _ret = func(**parameters_dict)
            self.blockly_queue.put(block_id + "___" + method + " " + parameters + " finish")
        except BaseError as err:
            self.blockly_queue.put(block_id + "___" + method + " " + parameters + " error:" + repr(err))
            raise err
        except Exception as err:
            self.blockly_queue.put(block_id + "___" + method + " " + parameters + " error:" + repr(err))
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Get Coordinate failed with error: %s" % repr(err))

    def get_execute_state(self):
        try:
            msg = self.blockly_queue.get_nowait()
            return msg
        except Exception as err:
            return ""

    def pause_script(self, pause):
        self.blockly_pause_script = pause
        return True
    # 2024.04.15 nyz update end

    @_checking_equip_status
    def DeleteScript(self, name, response=None, equip_status=None):
        script_exec = ScriptExec()
        script_exec.project.script.delete(name)

    def GetScript(self, name, response=None, equip_status=None):
        script_exec = ScriptExec()
        return script_exec.project.script.get(name)

    def GetScriptList(self, response=None, equip_status=None):
        script_exec = ScriptExec()
        return script_exec.project.script.list()

    def GetScriptStatus(self, response=None, equip_status=None):
        script_exec = ScriptExec()
        return script_exec.GetStatus()

    # endregion

    ####################################################################################################################
    #                                                Script API                                                        #
    ####################################################################################################################
    # region API
    @_checking_equip_status
    def ScriptGripAction(self, action_type, value='', grasp=0, access=False, response=None, equip_status=None):
        return self.__driver.grip_action(action_type, value, grasp, access)

    @_checking_equip_status
    def ScriptPeripheralAction(self, peripheral, action, value, response=None, equip_status=None):
        return self.__driver.peripheral_action(peripheral, action, value)

    def ScriptGetCurLocation(self, response=None, equip_status=None):
        return self.__driver.get_vehicle_location()

    @_checking_equip_status
    def ScriptGetCurLock(self, response=None, equip_status=None):
        return self.__driver.get_vehicle_lock()

    def ScriptGetBattery(self, response=None, equip_status=None):
        return self.__driver.get_vehicle_battery()

    @_checking_equip_status
    def ScriptMoveTo(self, location, vel=None, acc=None, response=None, equip_status=None):
        return self.__driver.move_to(location, vel, acc)

    @_checking_equip_status
    def ScriptCalibrateLocation(self, area, response=None, equip_status=None):
        return self.__driver.calibrate_location(area)

    @_checking_equip_status
    def ScriptGetLocationOffset(self, area, response=None, equip_status=None):
        return self.__driver.get_location_offset(area)

    @_checking_equip_status
    def ScriptSetCurLocationOffset(self, location, name, location_offset, response=None, equip_status=None):
        return self.__driver.set_cur_location_offset(location, name, location_offset)

    @_checking_equip_status
    def ScriptGetCurLocationOffset(self, response=None, equip_status=None):
        return self.__driver.get_cur_location_offset()

    @_checking_equip_status
    def ScriptClearCurLocationOffset(self, response=None, equip_status=None):
        return self.__driver.clear_cur_location_offset()

    # Add by sjhuang 20230920
    @_checking_equip_status
    def ScriptAlignLocation(self, area):
        return self.__driver.align_location(area)

    @_checking_equip_status
    def ScriptCalcPoseBaseLocation(self, current_pos, base_pos, target_pos):
        return self.__driver.calc_pose_base_location(current_pos, base_pos, target_pos)

    # Add by sjhuang 20230920 end

    @_checking_equip_status
    def ScriptTeach(self, pose, response=None, equip_status=None):
        return self.__driver.teach(SpecialArea.SCRIPT.name, pose)

    @_checking_equip_status
    def ScriptGetPose(self, area, pose, response=None, equip_status=None):
        return self.__driver.get_pose(area, pose)

    @_checking_equip_status
    def ScriptGetCurrentPose(self, model=PoseModelType.EULER, response=None, equip_status=None):
        return self.__driver.get_current_pose(model)

    @_checking_equip_status
    def ScriptMove(self, waypoint, motion, vel, acc, response=None, equip_status=None):
        return self.__driver.robot_move(waypoint, motion, vel, acc)

    @_checking_equip_status
    def ScriptForward(self, waypoint, response=None, equip_status=None):
        return self.__driver.forward(waypoint)

    @_checking_equip_status
    def ScriptInverse(self, waypoint, response=None, equip_status=None):
        return self.__driver.inverse(waypoint)

    @_checking_equip_status
    def ScriptResetRobot(self, recover, clear, response=None, equip_status=None):
        return self.__driver.reset_event(recover, clear)

    @_checking_equip_status
    def ScriptGetConsumable(self, consumable, response=None, equip_status=None):
        return self.__driver.get_consumable(consumable)

    # endregion

    ####################################################################################################################
    #                                                App Manager                                                       #
    ####################################################################################################################
    # 2023.10.16 sjhuang add
    @_checking_equip_status
    def AppStart(self, name, response=None, equip_status=None):
        try:
            self.__app_manager.start(name)
        except Exception as err:
            raise AppError(XIMAGING_ERROR_APP_EXEC, repr(err))

    @_checking_equip_status
    def AppRestart(self, name, response=None, equip_status=None):
        try:
            self.__app_manager.restart(name)
        except Exception as err:
            raise AppError(XIMAGING_ERROR_APP_EXEC, repr(err))

    @_checking_equip_status
    def AppStop(self, name, response=None, equip_status=None):
        try:
            self.__app_manager.stop(name)
        except Exception as err:
            raise AppError(XIMAGING_ERROR_APP_EXEC, repr(err))

    def AppState(self, name, response=None, equip_status=None):
        return self.__app_manager.get_app_state(name)

    def AppError(self, name, response=None, equip_status=None):
        return self.__app_manager.get_app_error(name)

    def AppGetList(self, response=None, equip_status=None):
        return self.__app_manager.app_names

    @_checking_equip_status
    def AppEmitSignal(self, name, func, args, response=None, equip_status=None):
        try:
            return self.__app_manager.emit_signal(name, func, args)
        except Exception as err:
            raise AppError(XIMAGING_ERROR_APP_EXEC, repr(err))

    # 2023.10.16 sjhuang end

    ####################################################################################################################
    #                                                  Access                                                          #
    ####################################################################################################################
    # 2023.07.10 sjhuang adjust
    # 实时数据
    @property
    def current_pose(self):
        return self.__driver.status_listener.simulator.current_pose

    # 推送
    @property
    def events(self):
        return self.__driver.events

    # 相关接口
    @staticmethod
    def GetEnum(key=None):
        return GetEnumDict(key)
    # 2023.07.10 sjhuang adjust

    ####################################################################################################################
    #                                                   Other                                                          #
    ####################################################################################################################
    def SetLight(self, r, g, b, w=0x00, response=None, equip_status=None):
        return self.__driver.set_light(r, g, b, w)
