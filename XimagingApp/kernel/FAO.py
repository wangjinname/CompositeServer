# -*- coding: utf-8 -*-
import inspect
import numbers
import time
import re
import ast
import functools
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

    @functools.wraps(func)
    def _wrapped_func(*args, **kwargs):
        _self = args[0]
        if "equip_status" not in kwargs:
            _equip_status = None
        else:
            _equip_status = kwargs["equip_status"]

        if _equip_status is not None:
            print("状态变更修饰器 func: {0} set_robot_status BUSY".format(func.__name__))
            status_manager.set_robot_status(EQUIP_STATUS_BUSY)
            status_manager.set_charge_flag(False)
            _self.equip_status = EQUIP_STATUS_BUSY
            _equip_status(_self.equip_status)
        else:
            print("状态变更修饰器 func: {0} set_robot_status TEACHING_BUSY".format(func.__name__))
            status_manager.set_robot_status(EQUIP_STATUS_TEACHING_BUSY)

        try:
            ans = func(*args, **kwargs)
            return ans
        except BaseError as err:
            if not _self.GetCacheSwitch():
                print("状态变更修饰器 except set_robot_status ERROR")
                status_manager.set_robot_status(EQUIP_STATUS_ERROR)
            raise FAOError(err.message_code, err.message_text, err.troubleshoot)
        except Exception as err:
            if not _self.GetCacheSwitch():
                print("状态变更修饰器 except set_robot_status ERROR")
                status_manager.set_robot_status(EQUIP_STATUS_ERROR)
            raise FAOError(XIMAGING_ERROR_UNKNOWN, "'%s' raise an unexpected error: %s" % (func.__name__, repr(err)))
        finally:
            if _equip_status is not None:
                print("状态变更修饰器 finally set_robot_status READY")
                status_manager.set_robot_status(EQUIP_STATUS_READY)
                status_manager.set_charge_flag(True)
            else:
                print("状态变更修饰器 finally set_robot_status TEACHING_READY")
                status_manager.set_robot_status(EQUIP_STATUS_TEACHING_READY)

    return _wrapped_func


def _type_hints_checking(func):
    """
        类型检查修饰器
    """

    @functools.wraps(func)
    def _wrapped_func(*args, **kwargs):
        try:
            func_args = inspect.getcallargs(func, *args, **kwargs)
            format_args = func_args
            func_params = inspect.signature(func).parameters
            for param_name, param in func_params.items():
                if param.annotation != inspect.Parameter.empty:
                    if func_args[param_name] != param.default:
                        if param.annotation == str:
                            if not isinstance(func_args[param_name], str):
                                format_args[param_name] = str(func_args[param_name])
                        elif param.annotation == int:
                            if isinstance(format_args[param_name], str):
                                format_args[param_name] = int(format_args[param_name])
                            if not isinstance(format_args[param_name], int):
                                raise ParamError(XIMAGING_ERROR_PARAMS,
                                                 "Value: %s of param '%s' in function '%s' "
                                                 "must be type of integer or string"
                                                 % (func_args[param_name], param_name, func.__name__))
                        elif param.annotation == float:
                            if isinstance(format_args[param_name], str):
                                format_args[param_name] = float(format_args[param_name])
                            if not isinstance(format_args[param_name], numbers.Number):
                                raise ParamError(XIMAGING_ERROR_PARAMS,
                                                 "Value: %s of param '%s' in function '%s' "
                                                 "must be type of number or string"
                                                 % (func_args[param_name], param_name, func.__name__))
                        elif param.annotation == list:
                            if isinstance(format_args[param_name], str):
                                format_args[param_name] = ast.literal_eval(format_args[param_name])
                            if not isinstance(format_args[param_name], list):
                                raise ParamError(XIMAGING_ERROR_PARAMS,
                                                 "Value: %s of param '%s' in function '%s' "
                                                 "must be type of list or string"
                                                 % (func_args[param_name], param_name, func.__name__))
                        elif param.annotation == dict:
                            if isinstance(format_args[param_name], str):
                                format_args[param_name] = ast.literal_eval(format_args[param_name])
                            if not isinstance(format_args[param_name], dict):
                                raise ParamError(XIMAGING_ERROR_PARAMS,
                                                 "Value: %s of param '%s' in function '%s'"
                                                 "must be type of dict or string"
                                                 % (func_args[param_name], param_name, func.__name__))
                        else:
                            raise ParamError(XIMAGING_ERROR_PARAMS,
                                             "Value: %s of param '%s' in function '%s' is unsupported type"
                                             % (func_args[param_name], param_name, func.__name__))
            return func(**format_args)
        except BaseError as err:
            raise err
        except Exception as err:
            raise ExecuteError(XIMAGING_ERROR_EXECUTE,
                               "Access '%s' in FAO failed with error: %s" % (func.__name__, repr(err)))

    return _wrapped_func


class FAO(metaclass=FAOSingleton):
    ####################################################################################################################
    #                                            TODO !!!!!! 添加接口请补充
    ####################################################################################################################
    interfaces = ["Initialize",  # "Finalize",
                  "ResetRobot", 'RobotEquipInitialize', 'Home', 'Transfer', 'Pick', 'Place',
                  'Perform', 'ReadyTo', 'GoToBase', 'Uncover', 'Cover',
                  "SuckForTransfer", "BlowForTransfer", "SuckForTransfer_Mid", "BlowForTransfer_Mid",
                  'BarcodeScan', 'BarcodeScanContinue', 'BarcodeScanEx', 'BarcodeScanExContinue', 'Scan',
                  'SwitchEOAT', 'Teach', 'TeachArray',
                  'GetCurrentPosition',
                  'TrySyncAreas', 'EmergencyStop',
                  'GripAction', 'PeripheralAction',
                  'VehicleHome', 'VehicleSetPosition', 'VehicleReset', 'VehicleStop',
                  'VehicleGetMapList', 'VehicleGetLoadMap',
                  # 'VehicleControlMotion', 'VehicleControlKeep', 'VehicleControlStop',
                  # 'CalibrateLocation', 'GetCameraJPG', 'GetCameraOffset',
                  # 'RobotControlSetRobotIO'，
                  'RobotControlInverse', 'RobotControlForward',
                  # 'RobotControlSetJointsStepping', 'RobotControlSetPoseStepping',
                  # 'RobotControlSetMotion', 'RobotControlKeepMotionAlive', 'RobotControlStopMotion',
                  # 'RobotControlSetPoseTuning', 'RobotControlKeepPoseTuningAlive', 'RobotControlStopPoseTuning',
                  # 'RobotControlSetJointsTuning', 'RobotControlKeepJointsTuningAlive', 'RobotControlStopJointsTuning',
                  'RobotControlShutdown', 'RobotControlCalibrate',
                  'RobotControlRelease', 'RobotControlHold',
                  'RobotControlTeachingIdentify', 'RobotControlCollisionIdentify',
                  'RobotControlSetRobotCoordinateByName', 'VisualGuidanceTask',
                  # 'ConfigurationGetConfigurations', 'ConfigurationSetConfigurations',
                  # 'ConfigurationGetRobotConfigurations', 'ConfigurationSetRobotConfigurations',
                  # 'ConfigurationGetActionDeviceConfiguration',
                  'ExecScript', 'ExecScriptByName', 'StopScript',
                  'SaveScript', 'DeleteScript', 'GetScript', 'GetScriptList', 'GetScriptStatus',
                  # 'BlocklySaveProgramXMLTXT', 'BlocklyGetAllProgramName',
                  # 'BlocklyShowProgramByName', 'BlocklyDeleteProgram',
                  'AppStart', 'AppRestart', 'AppStop', 'AppState', 'AppError', 'AppGetList', 'AppEmitSignal',
                  'GetEnum', 'SetLight', 'GetStatusTXT', 'SopaPipetteSuck', 'SopaPipetteDrain', 'SopaPipetteEjectTip',
                  'InkjetE800t_PRINT',"InkjetE800t_CLEAN_OPEN_INK","InkjetE800t_CLEAN_CLOSE_INK"
                  ]

    block_function = ["Initialize", "Finalize", "ResetRobot", 'RobotEquipInitialize',
                      "Home", "Transfer", "Perform", "Pick", "Place", "Move", 'VisualGuidanceTask',
                      "SuckForTransfer", "BlowForTransfer", "SuckForTransfer_Mid", "BlowForTransfer_Mid",
                      "BarcodeScan", 'BarcodeScanContinue', "BarcodeScanEx", "BarcodeScanExContinue", "Scan",
                      "SwitchEOAT", "Uncover", "Cover", "GetMethods",
                      "ReturnToSafe", "GripAction", "PeripheralAction",
                      "VehicleHome", "VehicleSetPosition", "VehicleReset",
                      "ExecScript", "ExecScriptByName", "StopScript", "SaveScript", "DeleteScript",
                      "ScriptGripAction", "ScriptRotation", "ScriptGetCurLocation", "ScriptGetCurLock",
                      "ScriptCalibrateLocation", "ScriptGetLocationOffset",
                      "ScriptSetCurLocationOffset", "ScriptGetCurLocationOffset", "ScriptTeach", "ScriptGetPose",
                      "ScriptGetCurrentPose", "ScriptMove", "ScriptForward", "ScriptInverse", "ScriptResetRobot",
                      "ScriptGetConsumable",
                      "SopaPipetteSuck", "SopaPipetteDrain", "SopaPipetteEjectTip",
					  "InkjetE800t_PRINT","InkjetE800t_CLEAN_OPEN_INK","InkjetE800t_CLEAN_CLOSE_INK"
                      ]

    def __init__(self):
        self.__equip_status = EQUIP_STATUS_READY
        self.__actual_device_status = ACTUAL_DEVICE_STATUS_WARNING
        self.__workflow_id = ""
        self.__driver = RobotDriver(self)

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

    # 2023.07.10 sjhuang adjust

    # 2024.08.26 nyz add
    def GetCacheSwitch(self):
        return self.__driver.cache.get_switch()

    def get_robot_info(self):
        return self.__driver.robot_info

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
    def actual_device_status(self):
        return self.__actual_device_status

    @actual_device_status.setter
    def actual_device_status(self, status):
        self.__actual_device_status = status

    @property
    def workflow_id(self):
        return self.__workflow_id

    @workflow_id.setter
    def workflow_id(self, wid):
        self.__workflow_id = wid

    # 2023.07.21 nyz add
    def GetMethods(self, response=None, equip_status=None):
        """
            获取方法（方法同步）

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        methods = list()
        for interface in self.interfaces:
            if hasattr(self, interface):
                func = getattr(self, interface)
                params = dict()
                func_params = inspect.signature(func).parameters
                for name, param in func_params.items():
                    params[name] = param

                interface_docs = func.__doc__
                if interface_docs is not None:
                    docs = dict()
                    walking = 'title'
                    docs[walking] = ''
                    func_docs = interface_docs.split('\n')
                    for line in func_docs:
                        line = line.strip()
                        if line.startswith(':param'):
                            pattern = r":param (.*?):"
                            result = re.findall(pattern, line)
                            if result:
                                param_name = result[0]
                                if param_name in params.keys():
                                    walking = param_name
                                    content = line.replace(':param %s:' % param_name, '')
                                    content = content.strip()
                                    if walking not in docs.keys():
                                        docs[walking] = content
                                    else:
                                        docs[walking] += content
                        elif line.startswith(':return'):
                            # TODO 返回值相关内容，暂不解析
                            pass
                        else:
                            if walking not in docs.keys():
                                docs[walking] = line
                            else:
                                docs[walking] += line

                    method = dict()
                    method['method_name'] = interface
                    method['method_des'] = docs['title']
                    method_parameters = list()
                    for key in params.keys():
                        param = params[key]
                        method_parameter = dict()
                        if param.annotation != inspect.Parameter.empty:
                            method_parameter['name'] = key
                            # TODO 若中控增加更多类型，该部分需拓展
                            method_parameter['type'] = 'int' if param.annotation == int else 'string'
                            method_parameter['selected'] = 0 if param.default != inspect.Parameter.empty else 1
                            method_parameter['description'] = docs[key] if key in docs.keys() else ''
                            if param.annotation == int:
                                method_parameter[
                                    'value'] = param.default if param.default != inspect.Parameter.empty else '0'
                            else:
                                method_parameter[
                                    'value'] = param.default if param.default != inspect.Parameter.empty else ''
                            method_parameters.append(method_parameter)
                    method['method_parameters'] = method_parameters
                    methods.append(method)
        return {'methods': methods}

    def Reset(self, response=None, equip_status=None):
        """
            重置设备状态 equip_status

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        # 防止状态刷新异常
        time.sleep(0.5)
        self.__equip_status = EQUIP_STATUS_READY
        if equip_status is not None:
            equip_status(self.__equip_status)

    ####################################################################################################################
    #                                                 Status                                                           #
    ####################################################################################################################
    # update by nyz 2024.2.22 state manager
    def SetStates(self, states):
        status_manager.set_robot_status(states)

    @_type_hints_checking
    def GetStatusTXT(self, response=None, equip_status=None):
        """
            获取当前工作状态的文字描述

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return status_manager.get_status_txt()

    # update by nyz 2024.2.22 state manager end

    def Loose(self):
        status = status_manager.read_robot_status()
        if status == EQUIP_STATUS_TEACHING_READY or status == EQUIP_STATUS_READY:
            print("Loose 权限释放 set_robot_status READY")
            status_manager.set_robot_status(EQUIP_STATUS_READY)
            self.__equip_status = EQUIP_STATUS_READY

    ####################################################################################################################
    #                                                Interface                                                         #
    ####################################################################################################################
    # TODO 对外释放的接口需在interfaces内进行添加
    # TODO 请标准的填写类型参数及对应的注释，以防方法同步时出现信息缺失
    # TODO 对外接口需检验参数合理性并进行可行性转换
    # region 通用功能性接口
    @_type_hints_checking
    def Initialize(self, homed: int = 0, forced: int = 0,
                   response=None, equip_status=None, **kwargs):
        """
            机器人初始化，用于第一次上电启动时，对机器人及机器人各个部件进行加载与连接

            :param homed: 是否自动回位或校准，初始化后该参数不再产生作用，请勿做为普通自动回位或校准方法使用
            :param forced: 强制开始重新初始化，可搭配homed参数再进行自动回位或校准
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.__driver.initialize(homed, forced)
        self.__actual_device_status = ACTUAL_DEVICE_STATUS_CONNECT

    @_checking_equip_status
    @_type_hints_checking
    def Finalize(self, response=None, equip_status=None, **kwargs):
        """
            机器人反初始化，执行该方法后，对机器人及机器人各个部件进行卸载或断连

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.__driver.finalize()

    @_type_hints_checking
    def ResetRobot(self, recover: int = 0, clear: int = 1,
                   response=None, equip_status=None, **kwargs):
        """
            重置机器人事件，自动修复机器人相关问题

            :param recover: 是否自动回安全位
            :param clear: 是否清除状态记录，若位置记录进行清除，需手动将机械臂移动到安全位
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.__driver.reset_event(recover, clear)
        status_manager.set_charge_flag(True)
        if equip_status is None:
            status_manager.force_set_robot_status(EQUIP_STATUS_TEACHING_READY)
        else:
            status_manager.force_set_robot_status(EQUIP_STATUS_READY)

    @_type_hints_checking
    def ClearJakaZu3(self, response=None, equip_status=None, **kwargs):
        """
            清除jaka机器人异常信息 !!! just for 挑菌项目的那台jakazu3 !!!

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.__driver.clear_jaka_zu3()
        status_manager.set_charge_flag(True)
        if equip_status is None:
            status_manager.force_set_robot_status(EQUIP_STATUS_TEACHING_READY)
        else:
            status_manager.force_set_robot_status(EQUIP_STATUS_READY)

    @_checking_equip_status
    @_type_hints_checking
    def Home(self, response=None, equip_status=None, **kwargs):
        """
            回到机器人该区域的安全位

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.__driver.home()

    @_checking_equip_status
    @_type_hints_checking
    def Transfer(self, source: str, target: str,
                 vel: float = None, acc: float = None, consumable: int = None,
                 wait: int = 0, covered: int = 0,
                 response=None, equip_status=None, **kwargs):
        """
            机器人转运，包含起始区域抓取动作与目标区域放置动作

            :param source: 起始抓取区域
            :param target: 目标放置区域
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :param wait: 是否在捷径点等待
            :param covered: 是否带盖
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.__driver.transfer(source, target, vel, acc, consumable, wait, covered=covered)

    @_checking_equip_status
    @_type_hints_checking
    def VisualGuidanceTask(self, area: str, task: str, response=None, equip_status=None, **kwargs):
        """
            机器人执行视觉跟随任务

            :param area: 任务区域
            :param task: 任务类型
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.__driver.visual_guidance_task(area, task)

    @_checking_equip_status
    @_type_hints_checking
    def Pick(self, target: str,
             vel: float = None, acc: float = None, consumable: int = None,
             wait: int = 0, covered: int = 0,
             response=None, equip_status=None, **kwargs):
        """
            机器人执行目标区域抓取流程

            :param target: 目标抓取区域
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :param wait: 是否在捷径点等待
            :param covered: 是否带盖
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.__driver.grip_status_check()
        self.__driver.execute(target, ProcessType.Pick, vel, acc, consumable, wait, covered=covered)

    @_checking_equip_status
    @_type_hints_checking
    def Place(self, target: str,
              vel: float = None, acc: float = None, consumable: int = None,
              wait: int = 0, covered: int = 0,
              response=None, equip_status=None, **kwargs):
        """
            机器人执行目标区域放置流程

            :param target: 目标放置区域
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :param wait: 是否在捷径点等待
            :param covered: 是否带盖
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.__driver.execute(target, ProcessType.Place, vel, acc, consumable, wait, covered=covered)

    @_checking_equip_status
    @_type_hints_checking
    def Perform(self, target: str,
                vel: float = None, acc: float = None, consumable: int = None,
                wait: int = 0, covered: int = 0,
                response=None, equip_status=None, **kwargs):
        """
            机器人执行目标区域工作流程

            :param target: 目标放置区域
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :param wait: 是否在捷径点等待
            :param covered: 是否带盖
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        result = self.__driver.execute(target, ProcessType.Work, vel, acc, consumable, wait, covered=covered)
        return {"result": result}

    @_checking_equip_status
    @_type_hints_checking
    def ReadyTo(self, target: str,
                vel: float = None, acc: float = None, consumable: int = None,
                response=None, equip_status=None, **kwargs):
        """
            机器人移动到目标区域准备

            :param target: 目标区域
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.__driver.ready_to(target, vel, acc, consumable)

    # 2024.03.26 nyz update
    # FIXME 该功能由ReadyTo替代
    @_checking_equip_status
    @_type_hints_checking
    def GoToBase(self, area,
                 vel: float = None, acc: float = None, consumable: int = None,
                 response=None, equip_status=None, **kwargs):
        """
            机器人移动到目标区域准备, 该功能由ReadyTo替代

            :param area: 目标区域
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.ReadyTo(area,
                            vel=vel, acc=acc, consumable=consumable,
                            response=response, equip_status=equip_status)

    # 2024.03.26 nyz update end

    # 2023.07.06 nyz add
    @_checking_equip_status
    @_type_hints_checking
    def Uncover(self, uncover_area: str, store_lid_area: str,
                vel: float = None, acc: float = None, consumable: int = None,
                wait: int = 0,
                response=None, equip_status=None, **kwargs):
        """
            开盖，抓取需要开盖区域的盖子，后将盖子放置到储存盖子的区域

            :param uncover_area: 需要开盖的区域
            :param store_lid_area: 储存盖子的区域
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :param wait: 是否在捷径点等待
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.__driver.uncover(uncover_area, store_lid_area, consumable, vel, acc, wait)

    @_checking_equip_status
    @_type_hints_checking
    def Cover(self, store_lid_area, cover_area,
              vel: float = None, acc: float = None, consumable: int = None,
              wait: int = 0,
              response=None, equip_status=None, **kwargs):
        """
            关盖，抓取储存盖子的区域的盖子

            :param store_lid_area: 储存盖子的区域
            :param cover_area: 需要关盖的区域
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :param wait: 是否在捷径点等待
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.__driver.cover(store_lid_area, cover_area, consumable, vel, acc, wait)

    # 2023.07.06 nyz end

    @_checking_equip_status
    @_type_hints_checking
    def SuckForTransfer(self, source: str, sucker: str, target: str, vel: float = None, acc: float = None,
                        consumable: int = None, wait: int = 0,
                        response=None, equip_status=None, **kwargs):
        """
            在起始区域抓取，在吸盘区域进行吸操作(去盖)，后放置到目标区域，再放置到目标区域

            :param source: 起始抓取区域
            :param sucker: 吸盘区域
            :param target: 目标放置区域
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :param wait: 是否在捷径点等待
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.__driver.execute(source, ProcessType.Pick, vel=vel, acc=acc, consumable=consumable, wait=wait, covered=1)
        self.__driver.execute(sucker, ProcessType.Place, vel=vel, acc=acc, consumable=consumable, wait=wait, covered=1)
        self.__driver.execute(target, ProcessType.Place, vel=vel, acc=acc, consumable=consumable, wait=wait, covered=1)

    @_checking_equip_status
    @_type_hints_checking
    def BlowForTransfer(self, source: str, sucker: str, target: str, vel: float = None, acc: float = None,
                        consumable: int = None, wait: int = 0,
                        response=None, equip_status=None, **kwargs):
        """
            在起始区域抓取，在吸盘区域进行吸操作(去盖)，后放置到目标区域，再放置到目标区域

            :param source: 起始抓取区域
            :param sucker: 吸盘区域
            :param target: 目标放置区域
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :param wait: 是否在捷径点等待
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.__driver.execute(source, ProcessType.Pick, vel=vel, acc=acc, consumable=consumable, wait=wait, covered=1)
        self.__driver.execute(sucker, ProcessType.Pick, vel=vel, acc=acc, consumable=consumable, wait=wait, covered=1)
        self.__driver.execute(target, ProcessType.Place, vel=vel, acc=acc, consumable=consumable, wait=wait, covered=1)

    @_checking_equip_status
    @_type_hints_checking
    def SuckForTransfer_Mid(self, source: str, sucker: str, mid_station: str, target: str, vel: float = None, acc: float = None,
                            consumable: int = None, wait: int = 0,
                            response=None, equip_status=None, **kwargs):
        """
            在起始区域抓取，在吸盘区域进行吸操作(去盖)，后放置到目标区域，再放置到目标区域

            :param source: 起始抓取区域
            :param sucker: 吸盘区域
            :param mid_station: 中转区域
            :param target: 目标放置区域
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :param wait: 是否在捷径点等待
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.__driver.transfer(source, sucker, vel=vel, acc=acc, consumable=consumable, wait=1, covered=1)
        self.__driver.execute(mid_station, ProcessType.Place, vel=vel, acc=acc, consumable=consumable, wait=1, covered=1)
        self.__driver.transfer(mid_station, target, vel=vel, acc=acc, consumable=consumable, wait=wait, covered=0)

    @_checking_equip_status
    @_type_hints_checking
    def BlowForTransfer_Mid(self, source: str, sucker: str, mid_station: str, target: str, vel: float = None, acc: float = None,
                            consumable: int = None, wait: int = 0,
                            response=None, equip_status=None, **kwargs):
        """
            在起始区域抓取，在吸盘区域进行吸操作(去盖)，后放置到目标区域，再放置到目标区域

            :param source: 起始抓取区域
            :param sucker: 吸盘区域
            :param mid_station: 中转区域
            :param target: 目标放置区域
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :param wait: 是否在捷径点等待
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.__driver.transfer(source, mid_station, vel=vel, acc=acc, consumable=consumable, wait=1, covered=0)
        self.__driver.execute(mid_station, ProcessType.Pick, vel=vel, acc=acc, consumable=consumable, wait=1, covered=1)
        self.__driver.execute(sucker, ProcessType.Pick, vel=vel, acc=acc, consumable=consumable, wait=wait, covered=1)
        self.__driver.execute(target, ProcessType.Place, vel=vel, acc=acc, consumable=consumable, wait=wait, covered=1)

    @_checking_equip_status
    @_type_hints_checking
    def BarcodeScan(self, target: str, barcode: str = "",
                    vel: float = None, acc: float = None, consumable: int = None,
                    wait: int = 0, covered: int = 0,
                    response=None, equip_status=None, **kwargs):
        """
            在目标扫码区域进行扫码，进行条码匹配（barcode为空时，不做匹配），该方法需搭配Pick和Place指令。
            未读到条码或条码不匹配时报错。

            :param target: 目标扫码区域
            :param barcode: 需要匹配的条码
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :param wait: 是否在捷径点等待
            :param covered: 是否带盖
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        result = self.__driver.barcode_scan(target, barcode,
                                            vel=vel, acc=acc, consumable=consumable,
                                            wait=wait, covered=covered)
        return {"result": result}

    @_checking_equip_status
    @_type_hints_checking
    def BarcodeScanContinue(self, target: str, barcode: str = "",
                            vel: float = None, acc: float = None, consumable: int = None,
                            wait: int = 0, covered: int = 0,
                            response=None, equip_status=None, **kwargs):
        """
            在目标扫码区域进行扫码，进行条码匹配（barcode为空时，不做匹配），该方法需搭配Pick和Place指令。
            未读到条码或条码不匹配时不会报错。

            :param target: 目标扫码区域
            :param barcode: 需要匹配的条码
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :param wait: 是否在捷径点等待
            :param covered: 是否带盖
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        result = self.__driver.barcode_scan_continue(target, barcode,
                                                     vel=vel, acc=acc, consumable=consumable,
                                                     wait=wait, covered=covered)
        return {"result": result}

    @_checking_equip_status
    @_type_hints_checking
    def BarcodeScanEx(self, source: str, target: str, scanner: str, error_target: str, barcode: str = "",
                      vel: float = None, acc: float = None, consumable: int = None,
                      wait: int = 0, covered: int = 0,
                      response=None, equip_status=None, **kwargs):
        """
            在起始区域抓取，在扫码器区域进行扫码，后放置到目标区域，扫码时进行条码匹配，主动放置到匹配错误的目标区域
            (如果扫码器安装与机器人末端。即：self.inborn_scan_code不为空。
                当 source=scanner时，先扫码，再搬运
                当 target=scanner时，先搬运，再扫码
            注：此时的error_target将没有用处)

            :param source: 起始抓取区域
            :param target: 目标放置区域
            :param scanner: 扫码器区域
            :param error_target: 匹配错误的目标区域，不主动放置
            :param barcode: 需要匹配的条码，若不传入需要匹配的条码，则为简单扫码指令
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :param wait: 是否在捷径点等待
            :param covered: 是否带盖
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        result = self.__driver.barcode_scan_ex(source, target, scanner, barcode, error_target,
                                               vel=vel, acc=acc, consumable=consumable, wait=wait, covered=covered)
        return {"result": result}

    @_checking_equip_status
    @_type_hints_checking
    def BarcodeScanExContinue(self, source: str, target: str, scanner: str, error_target: str, barcode: str = None,
                              vel: float = None, acc: float = None, consumable: int = None,
                              wait: int = 0, covered: int = 0,
                              response=None, equip_status=None, **kwargs):
        """
            在起始区域抓取，在扫码器区域进行扫码，后放置到目标区域，扫码时进行条码匹配，主动放置到匹配错误的目标区域，扫码不正确不报错

            :param source: 起始抓取区域
            :param target: 目标放置区域
            :param scanner: 扫码器区域
            :param error_target: 匹配错误的目标区域，不主动放置
            :param barcode: 需要匹配的条码，若不传入需要匹配的条码，则为简单扫码指令
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :param wait: 是否在捷径点等待
            :param covered: 是否带盖
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        result = self.__driver.barcode_scan_ex_continue(source, target, scanner, barcode, error_target,
                                                        vel=vel, acc=acc, consumable=consumable, wait=wait, covered=covered)
        return {"result": result}

    @_checking_equip_status
    @_type_hints_checking
    def SopaPipetteEjectTip(self, target: str,
             response=None, equip_status=None, **kwargs):
        """
            目标区域进行推枪头

            :param target: 目标区域

            :return:
        """
        self.__driver.clear_action_queue()
        self.__driver.action_queue.put('EjectTip,0')
        self.__driver.execute(target, ProcessType.Work)
        self.__driver.clear_action_queue()


    @_checking_equip_status
    @_type_hints_checking
    def SopaPipetteSuck(self, target: str, val: int = 0,
             response=None, equip_status=None, **kwargs):
        """
            目标区域进行吸液

            :param target: 目标区域
            :param val: 吸液绝对位

            :return:
        """
        self.__driver.clear_action_queue()
        self.__driver.action_queue.put('RelAspirate,' + str(val))
        self.__driver.execute(target, ProcessType.Work)
        self.__driver.clear_action_queue()

    @_checking_equip_status
    @_type_hints_checking
    def SopaPipetteDrain(self, target: str, val: int = 0,
                        response=None, equip_status=None, **kwargs):
        """
            目标区域进行排液

            :param target: 目标区域
            :param val: 排液绝对位

            :return:
        """
        self.__driver.clear_action_queue()
        self.__driver.action_queue.put('RelDrainage,' + str(val))
        self.__driver.execute(target, ProcessType.Work)
        self.__driver.clear_action_queue()

    # 2025.08.8 auto teaching by wj start
    @_checking_equip_status
    @_type_hints_checking
    def InkjetE800t_PRINT(self, target: str, val: str,
                               response=None, equip_status=None, **kwargs):
        """
            目标区域打开喷印

            :param target: 目标区域
            :param val: 喷码内容，用半角;分割。 例：要喷码 3个内容 "01; ;02" 支持跳空不喷 用半角空格。

            :return:
        """
        self.__driver.clear_action_queue()
        data = [str(ch.strip()) for ch in val.split(';')]
        for v in data:
            self.__driver.action_queue.put(v)
        self.__driver.execute(target, ProcessType.Work)
        self.__driver.clear_action_queue()

    @_checking_equip_status
    @_type_hints_checking
    def InkjetE800t_CLEAN_CLOSE_INK(self, peripheral: str, action: str, value: str,
                         response=None, equip_status=None, **kwargs):
        """
            清洗关墨线

            :param peripheral: 外围设备名称
            :param action: 动作类型
            :param value: 动作参数
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.peripheral_action(peripheral, action, value)

    def InkjetE800t_CLEAN_OPEN_INK(self, peripheral: str, action: str, value: str,
                         response=None, equip_status=None, **kwargs):
        """
            清洗开墨线

            :param peripheral: 外围设备名称
            :param action: 动作类型
            :param value: 动作参数
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.peripheral_action(peripheral, action, value)
    # 2025.08.8 auto teaching by wj end

    @_checking_equip_status
    @_type_hints_checking
    def Scan(self, target: str,
             vel: float = None, acc: float = None, consumable: int = None,
             wait: int = 0, covered: int = 0,
             response=None, equip_status=None, **kwargs):
        """
            目标扫码区域进行扫码，返回对应的条码

            :param target: 目标扫码区域
            :param vel: 速度
            :param acc: 加速度
            :param consumable: 耗材类型
            :param wait: 是否在捷径点等待
            :param covered: 是否带盖
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        result = self.__driver.execute(target, ProcessType.Work,
                                       vel=vel, acc=acc, consumable=consumable,
                                       wait=wait, covered=covered)
        if result["barcode"] == "":
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Blank Barcode")
        return {"result": result}

    @_checking_equip_status
    @_type_hints_checking
    def SwitchEOAT(self, name: str,
                   vel: float = None, acc: float = None,
                   response=None, equip_status=None, **kwargs):
        """
            切换末端工具

            :param name: 末端工具名称
            :param vel: 速度
            :param acc: 加速度
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.__driver.switch_eoat(name, vel, acc)

    @_checking_equip_status
    @_type_hints_checking
    def Teach(self, area: str, pose: str,
              response=None, equip_status=None, **kwargs):
        """
            示教区域动作

            :param area: 区域名称
            :param pose: 区域动作名称
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.__driver.teach(area, pose)

    @_checking_equip_status
    @_type_hints_checking
    def TeachArray(self, area: str, calc_type: str, poses: list,
                   response=None, equip_status=None, **kwargs):
        """
            队列示教，对阵列点位进行动作计算并保存

            :param area: 需要进行队列示教的区域名称
            :param calc_type: 计算方法类型
            :param poses: 需要计算的动作组
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.__driver.teach_array(area, calc_type, poses)

    @_type_hints_checking
    def GetCurrentPosition(self, response=None, equip_status=None, **kwargs):
        """
            获取当前机器人位置

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        position = self.__driver.get_current_position()
        return {"position": position}

    @_type_hints_checking
    def TrySyncAreas(self, response=None, equip_status=None, **kwargs):
        """
            同步机器人点位信息

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        # 执行
        areas = self.__driver.sync_areas()
        if response is not None:
            post_try_sync_areas = PostTrySyncAreas()
            post_try_sync_areas.data = areas
            response(data=post_try_sync_areas)
        return areas

    # 2024.05.22 sjhuang add
    @_type_hints_checking
    def EmergencyStop(self, response=None, equip_status=None, **kwargs):
        """
            机器人急停，该急停会触发软急停事件，需通过ResetRobot指令重置

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.emergency_stop()

    # endregion

    ####################################################################################################################
    #                                                 Action                                                           #
    ####################################################################################################################
    # region 动作控制
    @_checking_equip_status
    @_type_hints_checking
    def GripAction(self, action_type: str, value: str = '',
                   grasp: int = 0, access: int = 0, check_flag: int = 1,
                   response=None, equip_status=None, **kwargs):
        """
            抓手动作

            :param action_type: 动作类型
            :param value: 动作参数
            :param grasp: 是否抓取物体
            :param access: 是否安全等待返回(是否安全阻塞运动) 0安全(默认)  1不安全
            :param check_flag: 是否检测夹爪执行结果状态 1检测(默认)  0不检测
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.grip_action(action_type, value, grasp=grasp, access=access, check_flag=check_flag)

    @_checking_equip_status
    @_type_hints_checking
    def PeripheralAction(self, peripheral: str, action: str, value: str,
                         response=None, equip_status=None, **kwargs):
        """
            外围设备动作

            :param peripheral: 外围设备名称
            :param action: 动作类型
            :param value: 动作参数
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.peripheral_action(peripheral, action, value)

    # endregion

    ####################################################################################################################
    #                                                Camera                                                            #
    ####################################################################################################################
    # region 摄像头相关方法
    # 2023.11.21 nyz add
    @_checking_equip_status
    @_type_hints_checking
    def CalibrateLocation(self, location: str,
                          response=None, equip_status=None, **kwargs):
        """
            标签区域校准（示教标签信息）

            :param location: 定位点区域名称
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.calibrate_location(location)

    @_type_hints_checking
    def GetCameraJPG(self, response=None, equip_status=None, **kwargs):
        """
            获取摄像头图像

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.__driver.get_camera_jpg()

    @_type_hints_checking
    def GetCameraOffset(self, response=None, equip_status=None, **kwargs):
        """
            获取当前标签定位数据

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.get_camera_offset()

    # 2023.11.21 nyz add end

    # 2024.1.11 camera相关偏移配置及计算  nyz update
    @_checking_equip_status
    @_type_hints_checking
    def MoveCameraToRobotOffset(self, vel: float, acc: float,
                                response=None, equip_status=None, **kwargs):
        """
            移动机器人进行偏移修正（只修正位置，不改变姿态）

            :param vel: 修正时运动速度
            :param acc: 修正时运动加速度
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.move_camera_to_robot_offset(vel, acc)

    # 2024.1.11 camera相关偏移配置及计算  nyz update end
    # endregion

    ####################################################################################################################
    #                                                Vehicle                                                           #
    ####################################################################################################################
    # region 下装移动工具控制
    @_checking_equip_status
    @_type_hints_checking
    def VehicleHome(self, response=None, equip_status=None, **kwargs):
        """
            下装移动工具回零

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.__driver.vehicle_home()

    @_checking_equip_status
    @_type_hints_checking
    def VehicleSetPosition(self, position: str, velocity: float = 0.0, acceleration: float = 0.0,
                           response=None, equip_status=None, **kwargs):
        """
            下装移动工具移动到指定位置

            :param position: 指定目标位置
            :param velocity: 移动最大速度
            :param acceleration: 移动最大加速度
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.__driver.vehicle_set_position(position, velocity, acceleration)

    @_checking_equip_status
    @_type_hints_checking
    def VehicleReset(self, response=None, equip_status=None, **kwargs):
        """
            下装移动工具重置，自动修复下装移动工具相关问题

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.__driver.vehicle_reset()

    # 2023.04.26 nyz add
    @_checking_equip_status
    @_type_hints_checking
    def VehicleStop(self, response=None, equip_status=None, **kwargs):
        """
            下装移动工具运动停止

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.__driver.vehicle_stop()

    # 2023.04.26 nyz add end

    # 2023.12.21 nyz add
    @_type_hints_checking
    def VehicleGetMapList(self, response=None, equip_status=None, **kwargs):
        """
            获取下装移动工具的地图列表

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.vehicle_get_map_list()

    @_type_hints_checking
    def VehicleGetLoadMap(self, map_name: str,
                          response=None, equip_status=None, **kwargs):
        """
            下装移动工具获取地图信息

            :param map_name: 地图名称
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.vehicle_get_load_map(map_name)

    @_checking_equip_status
    @_type_hints_checking
    def VehicleControlMotion(self, vx: float = 0, vy: float = 0, vw: float = 0,
                             response=None, equip_status=None, **kwargs):
        """
            下装持续的方向运动开始

            :param vx: X方向的运动速度
            :param vy: Y方向的运动速度
            :param vw: W方向的旋转速度
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.vehicle_control_motion(vx, vy, vw)

    @_type_hints_checking
    def VehicleControlKeep(self, response=None, equip_status=None, **kwargs):
        """
            下装持续的方向运动保持

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.vehicle_control_keep()

    @_type_hints_checking
    def VehicleControlStop(self, response=None, equip_status=None, **kwargs):
        """
            下装持续的方向运动停止

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.vehicle_control_stop()

    # 2023.12.21 nyz add end
    # endregion

    ####################################################################################################################
    #                                               RobotControl                                                       #
    ####################################################################################################################
    # region 机械臂控制
    @_checking_equip_status
    @_type_hints_checking
    def RobotControlSetRobotIO(self, io_type: str, io_name: str, io_value: str,
                               response=None, equip_status=None, **kwargs):
        """
            设置机器人IO输出

            :param io_type: io类型
            :param io_name: io名称
            :param io_value: io值
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        # TODO 需要补充IO控制的相关功能
        # return self.__driver.set_io_status(io_type, io_name, io_value)
        return

    @_type_hints_checking
    def RobotControlInverse(self, waypoint: dict,
                            response=None, equip_status=None, **kwargs):
        """
            机器人运动学逆解

            :param waypoint: 路点信息
                e.g. {'joint': [0.0, 0.0, 0.0, 0.0], 'pose': [0.0, 0.0, 0.0, [0.0, 0.0, 0.0]]}
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.inverse(waypoint)

    @_type_hints_checking
    def RobotControlForward(self, waypoint: dict,
                            response=None, equip_status=None, **kwargs):
        """
            机器人运动学正解

            :param waypoint: 路点信息
                e.g. {'joint': [0.0, 0.0, 0.0, 0.0], 'pose': [0.0, 0.0, 0.0, [0.0, 0.0, 0.0]]}
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.forward(waypoint)

    @_checking_equip_status
    @_type_hints_checking
    def RobotControlSetJointsStepping(self, steps: list,
                                      vel: float, acc: float,
                                      response=None, equip_status=None, **kwargs):
        """
            机器人关节步进控制

            :param steps: 关节步进信息
            :param vel: 步进速度
            :param acc: 步进加速度
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.set_joints_stepping(steps, vel, acc)

    @_checking_equip_status
    @_type_hints_checking
    def RobotControlSetPoseStepping(self, steps: list,
                                    vel: float, acc: float,
                                    response=None, equip_status=None, **kwargs):
        """
            机器人姿态步进控制

            :param steps: 姿态步进信息
            :param vel: 步进速度
            :param acc: 步进加速度
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.set_pose_stepping(steps, vel, acc)

    # 2023.04.11 nyz add
    @_checking_equip_status
    @_type_hints_checking
    def RobotControlSetMotion(self, waypoint: str, motion: str,
                              vel: float, acc: float,
                              response=None, equip_status=None, **kwargs):
        """
            机器人进行手动运动控制（设置机械臂示教运动）

            :param waypoint: 目标位姿
            :param motion: 运动模式
            :param vel: 运动速度
            :param acc: 运动加速度
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.set_motion(waypoint, motion, vel, acc)

    @_type_hints_checking
    def RobotControlKeepMotionAlive(self, response=None, equip_status=None, **kwargs):
        """
            机器人手动运动控制保持

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.keep_motion()

    @_checking_equip_status
    @_type_hints_checking
    def RobotControlStopMotion(self, response=None, equip_status=None, **kwargs):
        """
            停止机器人手动运动控制

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.stop_motion()

    @_checking_equip_status
    @_type_hints_checking
    def RobotControlSetPoseTuning(self, directions: str,
                                  vel: float, acc: float,
                                  response=None, equip_status=None, **kwargs):
        """
            手动设置机器人姿态调整

            :param directions: 姿态调整方向,（x,y,z,rx,ry,rz）+/-
            :param vel: 运动速度
            :param acc: 运动加速度
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.set_pose_tuning(directions, vel, acc)

    @_type_hints_checking
    def RobotControlKeepPoseTuningAlive(self, response=None, equip_status=None, **kwargs):
        """
            机器人手动姿态调整保持

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.keep_pose_tuning()

    @_checking_equip_status
    @_type_hints_checking
    def RobotControlStopPoseTuning(self, response=None, equip_status=None, **kwargs):
        """
            机器人手动姿态调整停止

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.stop_pose_tuning()

    @_checking_equip_status
    @_type_hints_checking
    def RobotControlSetJointsTuning(self, directions: list,
                                    vel: float, acc: float,
                                    response=None, equip_status=None, **kwargs):
        """
            手动设置机器人关节调整

            :param directions: 关节调整方向
            :param vel: 运动速度
            :param acc: 运动加速度
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.set_joints_tuning(directions, vel, acc)

    @_type_hints_checking
    def RobotControlKeepJointsTuningAlive(self, response=None, equip_status=None, **kwargs):
        """
            机器人手动关节调整保持

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.keep_joints_tuning_alive()


    @_type_hints_checking
    def RobotControlStopJointsTuning(self, response=None, equip_status=None, **kwargs):
        """
            机器人手动关节调整停止

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.stop_joints_tuning_alive()

    # 2023.04.11 nyz add end

    @_checking_equip_status
    @_type_hints_checking
    def RobotControlShutdown(self, response=None, equip_status=None, **kwargs):
        """
            关闭机器人（断电，掉使能，断连）

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.robot_shutdown()

    # 2024.06.28 update by sjhuang start
    @_checking_equip_status
    @_type_hints_checking
    def RobotControlCalibrate(self, forced: int = 0,
                              response=None, equip_status=None, **kwargs):
        """
            机器人校准（归零）

            :param forced: 强制校准
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.robot_calibrate(forced=forced)

    # 2024.06.28 update by sjhuang end

    # 2025.08.26 视觉示教修正 by NYZ start
    @_checking_equip_status
    @_type_hints_checking
    def viewTeach(self, tag: str, response=None, equip_status=None, **kwargs):
        """
            视觉示教修正

            :param tag: 标签位名称
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.robot_view_teach(tag)


    # 2025.08.26 视觉示教修正 by NYZ end

    # 2024.07.22 update by sjhuang start
    @_checking_equip_status
    @_type_hints_checking
    def RobotControlRelease(self, response=None, equip_status=None, **kwargs):
        """
            机械臂关节上锁（开启示教模式）

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.robot_release()

    @_checking_equip_status
    @_type_hints_checking
    def RobotControlHold(self, response=None, equip_status=None, **kwargs):
        """
            机械臂关节解锁（关闭示教模式）

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.robot_hold()

    @_checking_equip_status
    @_type_hints_checking
    def RobotControlTeachingIdentify(self, response=None, equip_status=None, **kwargs):
        """
            拖拽示教模型参数自整定

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.robot_teaching_identify()

    @_checking_equip_status
    @_type_hints_checking
    def RobotControlCollisionIdentify(self, response=None, equip_status=None, **kwargs):
        """
            碰撞模型参数自整定

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.robot_collision_identify()

    # 2024.07.22 update by sjhuang end

    @_checking_equip_status
    @_type_hints_checking
    def RobotControlSetRobotCoordinateByName(self, name: str,
                                             response=None, equip_status=None, **kwargs):
        """
            设置机器人坐标系

            :param name: 坐标系名称
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.set_robot_coordinate_by_name(name)

    @_type_hints_checking
    def RobotControlGetRobotCoordinateName(self, response=None, equip_status=None, **kwargs):
        """
            获取机器人坐标系

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.get_robot_coordinate()

    ####################################################################################################################
    #                                              Configuration                                                       #
    ####################################################################################################################
    # region 配置
    # 2023.01.30 sjhunag add
    @_type_hints_checking
    def ConfigurationGetConfigurations(self, detail: int,
                                       response=None, equip_status=None, **kwargs):
        """
            获取系统配置文件信息

            :param detail: 是否需要更细节信息
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.get_configuration(detail)

    # 2023.02.21 sjhunag add
    @_type_hints_checking
    def ConfigurationSetConfigurations(self, config: str,
                                       response=None, equip_status=None, **kwargs):
        """
            设置系统配置文件信息

            :param config: 配置信息字符串
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.set_configuration(config)

    # 2023.02.21 sjhunag add
    @_type_hints_checking
    def ConfigurationGetRobotConfigurations(self, detail: int,
                                            response=None, equip_status=None, **kwargs):
        """
            获取机器人配置文件信息

            :param detail: 是否需要更细节信息
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.get_robot_configuration(detail)

    # 2023.02.21 sjhunag add
    @_type_hints_checking
    def ConfigurationSetRobotConfigurations(self, config: str,
                                            response=None, equip_status=None, **kwargs):
        """
            设置机器人配置文件信息

            :param config: 配置信息字符串
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.set_robot_configuration(config)

    # 2023.02.21 sjhunag add
    # @_type_hints_checking
    def ConfigurationGetActionDeviceConfiguration(self, response=None, equip_status=None, **kwargs):
        """
            获取系统配置文件信息

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.get_action_device_configuration()

    # endregion

    ####################################################################################################################
    #                                                 Database                                                         #
    ####################################################################################################################
    # region 数据库 TODO 数据库相关方法的格式需要修改
    # 2023.02.09 sjhunag add
    @_type_hints_checking
    def DatabaseFindAreas(self, name, description, rotation,
                          response=None, equip_status=None, **kwargs):
        return self.__driver.database.FindAreas(name, description, rotation)

    @_type_hints_checking
    def DatabaseGetEOATs(self, response=None, equip_status=None, **kwargs):
        return self.__driver.database.GetEOATs()

    # 2023.02.15 nyz add
    @_checking_equip_status
    @_type_hints_checking
    def DatabaseUpdateArea(self, editAreaEOAT, areaForward, areaNameList, areaOffsetZ,
                           response=None, equip_status=None, **kwargs):
        return self.__driver.database.UpdateArea(editAreaEOAT, areaForward, areaNameList, areaOffsetZ)

    # 2023.02.15 nyz add
    @_checking_equip_status
    @_type_hints_checking
    def DatabaseDeleteArea(self, deleName,
                           response=None, equip_status=None, **kwargs):
        return self.__driver.database.DeleteArea(deleName)

    # 2023.02.22 nyz add
    @_type_hints_checking
    def DatabaseGetAreasProcess(self, areaName, processType,
                                response=None, equip_status=None, **kwargs):
        return self.__driver.database.GetAreasProcess(areaName, processType)

    # 2023.03.07 nyz add
    @_type_hints_checking
    def DatabaseGetLinksProcess(self, link,
                                response=None, equip_status=None, **kwargs):
        return self.__driver.database.GetLinksProcess(link)

    # 2023.03.07 nyz add
    @_type_hints_checking
    def DatabaseGetAllLinkPose(self, response=None, equip_status=None, **kwargs):
        return self.__driver.database.DatabaseGetAllLinkPose()

    # 2023.02.22 nyz add
    @_type_hints_checking
    def DatabaseGetWaypoints(self, areaName, Pose,
                             response=None, equip_status=None, **kwargs):
        return self.__driver.database.GetWaypoints(areaName, Pose)

    # 2023.02.23 nyz add
    @_type_hints_checking
    def DatabaseGetCacheAreaPose(self, response=None, equip_status=None, **kwargs):
        return self.__driver.database.GetCacheAreaPose()

    # 2023.02.23 nyz add
    @_type_hints_checking
    def DatabaseGetCurrentWaypoint(self, response=None, equip_status=None, **kwargs):
        return self.__driver.database.GetCurrentWaypoint()

    # 2023.02.25 nyz add
    @_checking_equip_status
    @_type_hints_checking
    def DatabaseStackContinuation(self, response=None, equip_status=None, **kwargs):
        return self.__driver.database.StackContinuation()

    # 2023.02.25 nyz add
    @_type_hints_checking
    def DatabaseGetRealNameList(self, response=None, equip_status=None, **kwargs):
        return self.__driver.database.GetRealNameList()

    # 2023.02.27 nyz add
    @_type_hints_checking
    def DatabaseGetLogData(self, startDate, endDate, level,
                           response=None, equip_status=None, **kwargs):
        return self.__driver.database.GetLogData(startDate, endDate, level)

    # 2023.02.27 nyz add
    @_checking_equip_status
    @_type_hints_checking
    def DatabaseNewArea(self, nameList, eoat, pose, rotation, offsetZ, uplandZ,
                        teachPlateInsideZ, area_type, tag_area, atype,
                        response=None, equip_status=None, **kwargs):
        return self.__driver.database.CreateNewArea(nameList, eoat, pose, rotation, offsetZ, uplandZ, teachPlateInsideZ,
                                                    area_type, tag_area, atype)

    @_type_hints_checking
    def DatabaseGetAllTagArea(self, response=None, equip_status=None, **kwargs):
        return self.__driver.database.get_all_tag_area()

    # 2023.03.01 nyz add
    @_checking_equip_status
    @_type_hints_checking
    def DatabaseUpdateProcess(self, areaName, processType, processList,
                              response=None, equip_status=None, **kwargs):
        return self.__driver.database.updateProcess(areaName, processType, processList)

    # 2023.03.02 nyz add
    @_checking_equip_status
    @_type_hints_checking
    def DatabaseSaveWaypoint(self, areaName, Pose, waypoint,
                             response=None, equip_status=None, **kwargs):
        return self.__driver.database.SaveWaypoint(areaName, Pose, waypoint)

    # 2023.03.06 nyz add
    @_type_hints_checking
    def DatabaseFindLinksData(self, areaName1, areaName2,
                              response=None, equip_status=None, **kwargs):
        return self.__driver.database.FindLinksData(areaName1, areaName2)

    # 2023.03.06 nyz add
    @_type_hints_checking
    def DatabaseGetAreaPose(self, area_name,
                            response=None, equip_status=None, **kwargs):
        return self.__driver.database.GetAreaPose(area_name)

    # 2024.06.04 nyz add
    @_type_hints_checking
    def DatabaseGetPoseByRealName(self, real_name,
                                  response=None, equip_status=None, **kwargs):
        return self.__driver.database.get_pose_by_realname(real_name)

    @_type_hints_checking
    def DatabaseSaveInsideLink(self, real_name, pose,
                               response=None, equip_status=None, **kwargs):
        return self.__driver.database.save_inside_link(real_name, pose)

    @_type_hints_checking
    def DatabaseSaveGroupLink(self, from_real_name, from_pose, to_real_name, to_pose,
                              response=None, equip_status=None, **kwargs):
        return self.__driver.database.save_group_link(from_real_name, from_pose, to_real_name, to_pose)

    @_type_hints_checking
    def DatabaseGroupLinksDelete(self, from_real_name, to_real_name,
                                 response=None, equip_status=None, **kwargs):
        return self.__driver.database.delete_group_links(from_real_name, to_real_name)

    # 2023.03.08 nyz add
    @_checking_equip_status
    @_type_hints_checking
    def DatabaseSaveNewLink(self, linkName, areaFrom, areaTo, poseFrom, poseTo,
                            response=None, equip_status=None, **kwargs):
        return self.__driver.database.SaveNewLink(linkName, areaFrom, areaTo, poseFrom, poseTo)

    # 2023.03.10 nyz add
    @_type_hints_checking
    def DatabaseDeleteLink(self, linkName,
                           response=None, equip_status=None, **kwargs):
        return self.__driver.database.DeleteLink(linkName)

    # 2023.03.11 nyz add
    @_checking_equip_status
    @_type_hints_checking
    def DatabaseUpdateLinkProcess(self, link, processList,
                                  response=None, equip_status=None, **kwargs):
        return self.__driver.database.UpdateLinkProcess(link, processList)

    @_checking_equip_status
    @_type_hints_checking
    def DatabaseSaveGroupProcess(self, link, processList,
                                 response=None, equip_status=None, **kwargs):
        return self.__driver.database.update_group_link_process(link, processList)

    # 2023.04.07 nyz add
    @_type_hints_checking
    def DatabaseCheckProcess(self, area,
                             response=None, equip_status=None, **kwargs):
        return self.__driver.database.CheckProcess(area)

    # 2023.11.01 nyz add
    @_type_hints_checking
    def DatabaseGetConsumableData(self, response=None, equip_status=None, **kwargs):
        return self.__driver.database.GetConsumableData()

    @_checking_equip_status
    @_type_hints_checking
    def DatabaseSaveConsumableData(self, cid, consumable_type, name, wells, offset_inside_z,
                                   offset_uncover_z, offset_lid_bottom, offset_bottom,
                                   offset_covered, cover_squeexe, squeeze, unsqueeze,
                                   response=None, equip_status=None, **kwargs):
        return self.__driver.database.SaveConsumable(cid, consumable_type, name, wells, offset_inside_z,
                                                     offset_uncover_z, offset_lid_bottom, offset_bottom,
                                                     offset_covered, cover_squeexe, squeeze, unsqueeze)

    @_checking_equip_status
    @_type_hints_checking
    def DatabaseUpdateConsumableData(self, cid, consumable_type, name, wells, offset_inside_z,
                                     offset_uncover_z, offset_lid_bottom, offset_bottom,
                                     offset_covered, cover_squeexe, squeeze, unsqueeze,
                                     response=None, equip_status=None, **kwargs):
        return self.__driver.database.UpdateConsumable(cid, consumable_type, name, wells, offset_inside_z,
                                                       offset_uncover_z, offset_lid_bottom, offset_bottom,
                                                       offset_covered, cover_squeexe, squeeze, unsqueeze)

    @_checking_equip_status
    @_type_hints_checking
    def DatabaseDeleteConsumableData(self, cid,
                                     response=None, equip_status=None, **kwargs):
        return self.__driver.database.DeleteConsumable(cid)

    # 2025.03.19 nyz add 配置文件处理
    @_type_hints_checking
    def DatabaseGetRobotConfig(self, response=None, equip_status=None, **kwargs):
        return self.__driver.database.get_kernel_config()

    # 2025.03.19 nyz end 配置文件处理

    # endregion

    ####################################################################################################################
    #                                                  Script                                                          #
    ####################################################################################################################
    # region 脚本接口
    # 2022.11.10 add
    @_checking_equip_status
    @_type_hints_checking
    def ExecScript(self, contents: str, arguments: dict,
                   response=None, equip_status=None, **kwargs):
        """
            根据内容执行脚本

            :param contents: 脚本内容
            :param arguments: 脚本参数
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.blockly_queue.queue.clear()
        self.blockly_stop_script = False
        self.blockly_pause_script = False
        script_exec = ScriptExec()
        return script_exec.exec_script(self, contents, arguments)

    @_checking_equip_status
    @_type_hints_checking
    def ExecScriptByName(self, name: str, arguments: dict,
                         response=None, equip_status=None, **kwargs):
        """
            根据名称执行脚本

            :param name: 脚本名称
            :param arguments: 脚本参数
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.blockly_queue.queue.clear()
        self.blockly_stop_script = False
        self.blockly_pause_script = False
        script_exec = ScriptExec()
        return script_exec.exec_script_by_name(self, name, arguments)

    @_checking_equip_status
    @_type_hints_checking
    def StopScript(self, response=None, equip_status=None, **kwargs):
        """
            停止脚本运行

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.blockly_queue.queue.clear()
        self.blockly_stop_script = True
        self.blockly_pause_script = False
        script_exec = ScriptExec()
        script_exec.stop()

    @_checking_equip_status
    @_type_hints_checking
    def SaveScript(self, name: str, contents: str,
                   response=None, equip_status=None, **kwargs):
        """
            根据名称保存脚本内容

            :param name: 脚本名称
            :param contents: 脚本内容
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        script_exec = ScriptExec()
        script_exec.project.script.save(name, contents)

    @_checking_equip_status
    @_type_hints_checking
    def DeleteScript(self, name: str,
                     response=None, equip_status=None, **kwargs):
        """
            根据名称删除脚本

            :param name: 脚本名称
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        script_exec = ScriptExec()
        script_exec.project.script.delete(name)

    @_type_hints_checking
    def GetScript(self, name: str,
                  response=None, equip_status=None, **kwargs):
        """
            根据名称获取脚本内容

            :param name: 脚本名称
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        script_exec = ScriptExec()
        return script_exec.project.script.get(name)

    @_type_hints_checking
    def GetScriptList(self, response=None, equip_status=None, **kwargs):
        """
            获取脚本名称列表

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        script_exec = ScriptExec()
        return script_exec.project.script.list()

    @_type_hints_checking
    def GetScriptStatus(self, response=None, equip_status=None, **kwargs):
        """
            获取脚本执行状态

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        script_exec = ScriptExec()
        return script_exec.get_status()

    # endregion

    ####################################################################################################################
    #                                                 Blockly                                                          #
    ####################################################################################################################
    # region Blockly前台脚本调用执行方法
    # TODO 前台调用方法不需要格式处理
    # 2024.04.15 nyz add
    def blockly_exec(self, block_id, method, parameters):
        self.blockly_queue.queue.clear()
        time.sleep(0.1)
        try:
            while self.blockly_pause_script:
                time.sleep(1)
            if self.blockly_stop_script:
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Script stopped")
            self.blockly_queue.put(block_id + "___" + method + " " + parameters + " start")
            parameters_dict = json.loads(parameters, strict=False)
            func = getattr(self, method)
            _ret = func(**parameters_dict)
            if self.blockly_stop_script:
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Script stopped")
            self.blockly_queue.put(block_id + "___" + method + " " + parameters + " finish")
        except BaseError as err:
            self.blockly_queue.queue.clear()
            if not self.blockly_stop_script:
                self.blockly_queue.put(block_id + "___" + method + " " + parameters + " error:" + repr(err))
            raise err
        except Exception as err:
            self.blockly_queue.queue.clear()
            self.blockly_queue.put(block_id + "___" + method + " " + parameters + " error:" + repr(err))
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Blockly exec failed with error: %s" % repr(err))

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

    # 2024.04.15 nyz add
    @_type_hints_checking
    def BlocklySaveProgramXMLTXT(self, program_name: str, xml_txt: str,
                                 response=None, equip_status=None, **kwargs):
        """
            保存Blockly程序内容

            :param program_name: Blockly程序名称
            :param xml_txt: XML文本信息
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        script_exec = ScriptExec()
        return script_exec.save_program_xml_txt(program_name, xml_txt)

    @_type_hints_checking
    def BlocklyGetAllProgramName(self, response=None, equip_status=None, **kwargs):
        """
            获取所有Blockly程序名称

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        script_exec = ScriptExec()
        return script_exec.get_all_program_name()

    @_type_hints_checking
    def BlocklyShowProgramByName(self, program_name: str,
                                 response=None, equip_status=None, **kwargs):
        """
            根据名称获取Blockly程序

            :param program_name: Blockly程序名称
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        script_exec = ScriptExec()
        return script_exec.show_program_by_name(program_name)

    @_type_hints_checking
    def BlocklyDeleteProgram(self, program_name: str,
                             response=None, equip_status=None, **kwargs):
        """
            根据名称获取Blockly程序

            :param program_name: Blockly程序名称
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        script_exec = ScriptExec()
        return script_exec.delete_program(program_name)

    # 2024.04.15 nyz update end
    # endregion

    ####################################################################################################################
    #                                                Script API                                                        #
    ####################################################################################################################
    # FIXME 脚本接口是否需要删除？
    # region API
    @_checking_equip_status
    def ScriptGripAction(self, action_type, value='', grasp=0, access=False, check_flag=1,
                         response=None, equip_status=None, **kwargs):
        return self.__driver.grip_action(action_type, value, grasp, access, check_flag)

    @_checking_equip_status
    def ScriptPeripheralAction(self, peripheral, action, value,
                               response=None, equip_status=None, **kwargs):
        return self.__driver.peripheral_action(peripheral, action, value)

    def ScriptGetCurLocation(self, response=None, equip_status=None, **kwargs):
        return self.__driver.get_vehicle_location()

    @_checking_equip_status
    def ScriptGetCurLock(self, response=None, equip_status=None, **kwargs):
        return self.__driver.get_vehicle_lock()

    def ScriptGetBattery(self, response=None, equip_status=None, **kwargs):
        return self.__driver.get_vehicle_battery()

    @_checking_equip_status
    def ScriptCalibrateLocation(self, area,
                                response=None, equip_status=None, **kwargs):
        return self.__driver.calibrate_location(area)

    @_checking_equip_status
    def ScriptGetLocationOffset(self, area,
                                response=None, equip_status=None, **kwargs):
        return self.__driver.get_location_offset(area)

    @_checking_equip_status
    def ScriptSetCurLocationOffset(self, location, name, location_offset,
                                   response=None, equip_status=None, **kwargs):
        return self.__driver.set_cur_location_offset(location, name, location_offset)

    @_checking_equip_status
    def ScriptGetCurLocationOffset(self, response=None, equip_status=None, **kwargs):
        return self.__driver.get_cur_location_offset()

    @_checking_equip_status
    def ScriptClearCurLocationOffset(self, response=None, equip_status=None, **kwargs):
        return self.__driver.clear_cur_location_offset()

    # Add by sjhuang 20230920
    @_checking_equip_status
    def ScriptAlignLocation(self, area,
                            response=None, equip_status=None, **kwargs):
        return self.__driver.align_location(area)

    @_checking_equip_status
    def ScriptCalcPoseBaseLocation(self, current_pos, base_pos, target_pos,
                                   response=None, equip_status=None, **kwargs):
        return self.__driver.calc_pose_base_location(current_pos, base_pos, target_pos)

    # Add by sjhuang 20230920 end

    @_checking_equip_status
    def ScriptTeach(self, pose, response=None, equip_status=None, **kwargs):
        return self.__driver.teach(SpecialArea.SCRIPT.name, pose)

    @_checking_equip_status
    def ScriptGetPose(self, area, pose,
                      response=None, equip_status=None, **kwargs):
        return self.__driver.get_pose(area, pose)

    @_checking_equip_status
    def ScriptGetCurrentPose(self, model=PoseModelType.EULER,
                             response=None, equip_status=None, **kwargs):
        return self.__driver.get_current_pose(model)

    @_checking_equip_status
    def ScriptMove(self, waypoint, motion, vel, acc,
                   response=None, equip_status=None, **kwargs):
        return self.__driver.robot_move(waypoint, motion, vel, acc)

    @_checking_equip_status
    def ScriptForward(self, waypoint,
                      response=None, equip_status=None, **kwargs):
        return self.__driver.forward(waypoint)

    @_checking_equip_status
    def ScriptInverse(self, waypoint,
                      response=None, equip_status=None, **kwargs):
        return self.__driver.inverse(waypoint)

    @_checking_equip_status
    def ScriptResetRobot(self, recover, clear,
                         response=None, equip_status=None, **kwargs):
        return self.__driver.reset_event(recover, clear)

    @_checking_equip_status
    def ScriptGetConsumable(self, consumable,
                            response=None, equip_status=None, **kwargs):
        return self.__driver.get_consumable(consumable)

    # endregion

    ####################################################################################################################
    #                                                App Manager                                                       #
    ####################################################################################################################
    # region APP管理器接口
    # 2023.10.16 sjhuang add
    @_checking_equip_status
    @_type_hints_checking
    def AppStart(self, name: str,
                 response=None, equip_status=None, **kwargs):
        """
            根据名称启动APP

            :param name: APP名称
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.__app_manager.start(name)

    @_checking_equip_status
    @_type_hints_checking
    def AppRestart(self, name: str,
                   response=None, equip_status=None, **kwargs):
        """
            根据名称重新启动APP

            :param name: APP名称
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.__app_manager.restart(name)

    @_checking_equip_status
    @_type_hints_checking
    def AppStop(self, name: str,
                response=None, equip_status=None, **kwargs):
        """
            根据名称关闭APP

            :param name: APP名称
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.__app_manager.stop(name)

    @_type_hints_checking
    def AppState(self, name: str,
                 response=None, equip_status=None, **kwargs):
        """
            根据名称获取APP运行状态

            :param name: APP名称
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__app_manager.get_app_state(name)

    @_type_hints_checking
    def AppError(self, name: str,
                 response=None, equip_status=None, **kwargs):
        """
            根据名称获取APP运行错误信息

            :param name: APP名称
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__app_manager.get_app_error(name)

    @_type_hints_checking
    def AppGetList(self, response=None, equip_status=None, **kwargs):
        """
            获取APP列表

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__app_manager.app_names

    @_checking_equip_status
    @_type_hints_checking
    def AppEmitSignal(self, name: str, func: str, args: dict,
                      response=None, equip_status=None, **kwargs):
        """
            根据名称执行APP的内置方法

            :param name: APP名称
            :param func: 方法名
            :param args: 执行方法所需的参数
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__app_manager.emit_signal(name, func, args)

    # 2023.10.16 sjhuang end
    # endregion

    ####################################################################################################################
    #                                                   Other                                                          #
    ####################################################################################################################
    # region 相关接口
    @_type_hints_checking
    def GetEnum(self, key: str = None,
                response=None, equip_status=None, **kwargs):
        """
            获取机器人枚举值

            :param key: 枚举类型
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return GetEnumDict(key)

    @_type_hints_checking
    def SetLight(self, r: int, g: int, b: int, w: int = 0x00,
                 response=None, equip_status=None, **kwargs):
        """
            设置机器人灯光

            :param r: 红色值
            :param g: 绿色值
            :param b: 蓝色值
            :param w: 白色亮度值（大部分灯带无效）
            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        return self.__driver.set_light(r, g, b, w)

    # endregion

    ####################################################################################################################
    #                                                   Test                                                           #
    ####################################################################################################################
    # 2024.09.23 update by NYZ start
    def GetCurrentEndPos(self):
        return self.__driver.get_current_end_pos()

    # 2024.09.23 update by NYZ end

    # 2024.06.28 update by NYZ start
    @_checking_equip_status
    def PickBacteria(self, target, point_list, vel=None, acc=None,
                     response=None, equip_status=None, **kwargs):
        # str {"point_list":[[[1,2,3], [4,5,6], [7,8,9], [0,1,2]], [[1, 1, 1, 1], [2, 2, 2, 2], [3, 3, 3], [4, 4, 4]], ...... ]}
        self.__driver.set_bacteria_point_list(point_list)
        result = self.__driver.execute(target, ProcessType.Work, vel, acc)
        return {"result": result}

    # 2024.06.28 update by NYZ end

    # 2024.03.29 auto teaching by NYZ start
    @_checking_equip_status
    def auto_teach(self, forward_type, camera_height, teach_height, move_type, speed,
                   response=None, equip_status=None, **kwargs):
        return self.__driver.auto_robot_teach(forward_type, camera_height, teach_height, move_type, speed)

    @_checking_equip_status
    def FindBoardGetPose(self, forward_type, camera_height=0.08,
                         response=None, equip_status=None, **kwargs):
        return self.__driver.find_board_get_pose_matrix(forward_type, camera_height)

    @_checking_equip_status
    def P2BoardGetPose(self, response=None, equip_status=None, **kwargs):
        return self.__driver.p2_board_get_pose_matrix()

    # 2024.03.29 auto teaching by NYZ end

    # TODO 该接口在英矽PLC异常处理时使用，需要标准化
    @_type_hints_checking
    def RobotEquipInitialize(self, response=None, equip_status=None, **kwargs):
        """
            重置机器人PLC报警事件，并做相关回零操作

            :param response: Post响应回调
            :param equip_status: 设备状态回调

            :return:
        """
        self.__driver.reset_event(0, 1)
        self.__driver.peripheral_action("Rotary", "Home", "")
        self.__driver.peripheral_action("Rotary", "Rotation", "Forward0")
        self.__driver.vehicle_home()
