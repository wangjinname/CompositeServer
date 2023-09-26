import time
import threading

from ..utils.defines import PoseModelType

from Utils.error import BaseError
from Utils.defines import INITIALIZED
from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('listener')


# *********************************************************************************************************************#
#
# 监听
#
# *********************************************************************************************************************#
class StatusListener(object):
    """
        监听管理
    """
    def __init__(self, interface):
        self.__interface = interface
        self.__monitor = None
        self.__poller = None
        self.__simulator = None

    @property
    def monitor(self):
        return self.__monitor

    @property
    def poller(self):
        return self.__poller

    @property
    def simulator(self):
        return self.__simulator

    def start_monitor(self):
        if self.__monitor is None:
            self.__monitor = Monitor(self.__interface)
        if self.__poller is None:
            self.__poller = Poller(self.__interface)
        if self.__simulator is None:
            self.__simulator = Simulator(self.__interface)

    def stop_monitor(self):
        if self.__monitor is not None:
            self.__monitor.shutdown()
        if self.__poller is not None:
            self.__poller.shutdown()
        if self.__simulator is not None:
            self.__simulator.shutdown()


class Monitor(threading.Thread):
    """
        监听线程
    """
    def __init__(self, interface):
        super(Monitor, self).__init__()
        self.__interface = interface
        self.__is_active = False
        self.__robot_estop_flag = False
        self.__vehicle_estop_flag = False
        self.setDaemon(True)
        self.start()

    @property
    def is_active(self):
        return self.__is_active

    def run(self):
        self.__is_active = True
        while self.__is_active:
            try:
                if self.__interface.is_initialized == INITIALIZED and self.__interface.base_mode:
                    # 下装移动工具急停
                    if self.__interface.get_vehicle_emergency():
                        self.__interface.is_vehicle_estop = True
                        self.__interface.is_vehicle_startup = False
                        self.__vehicle_estop_flag = True
                        self.__interface.is_estop = True
                    else:
                        self.__interface.is_vehicle_estop = False

                    # 上装机械臂急停
                    if self.__interface.get_robot_emergency():
                        self.__interface.is_robot_estop = True
                        self.__interface.is_robot_startup = False
                        self.__robot_estop_flag = True
                        self.__interface.is_estop = True
                    else:
                        self.__interface.is_robot_estop = False
                    self.__recover_from_estop()
                time.sleep(1)
            except Exception as err:
                print(err)
                self.__is_active = False

    def __recover_from_estop(self):
        # 上装机械臂急停后打开
        if self.__robot_estop_flag and not self.__interface.is_robot_estop:
            # self.__interface.load_robot()
            self.__robot_estop_flag = False

        # 下装移动工具急停后打开
        if self.__vehicle_estop_flag and not self.__interface.is_vehicle_estop and not self.__robot_estop_flag:
            self.__interface.load_vehicle()
            self.__vehicle_estop_flag = False

        # 急停状态恢复
        if not self.__robot_estop_flag and not self.__vehicle_estop_flag:
            self.__interface.is_estop = False

    def shutdown(self):
        self.__is_active = False
        self.join()


class Poller(threading.Thread):
    """
        轮询线程
    """
    def __init__(self, interface):
        super(Poller, self).__init__()
        # 初始参数
        self.__location = None
        # 句柄及关键标志
        self.__interface = interface
        self.__is_active = False
        # 启动线程
        self.setDaemon(True)
        self.start()

    @property
    def is_active(self):
        return self.__is_active

    def run(self):
        """
            轮询循环
        """
        self.__is_active = True
        location_check = False
        if self.__interface.vehicle_model == "SEER":
            location_check = True
        while self.__is_active:
            if self.__interface.is_initialized == INITIALIZED and self.__interface.base_mode:
                # 当前下装位置检查
                try:
                    self.location_check(location_check)
                except Exception as err:
                    logger.warning("Location checking failed with error: %s" % repr(err))
            time.sleep(1)

    def location_check(self, location_check):
        if location_check and self.__interface.vehicle_enable:
            cur_location = self.__interface.vehicle.GetLocation()
            if self.__location is None:
                self.__location = cur_location
            else:
                if self.__location != cur_location:
                    self.__location = cur_location
                    self.__interface.clear_cur_location_offset()

    def shutdown(self):
        self.__is_active = False
        self.join()


class Simulator(threading.Thread):
    """
        仿真模拟线程
    """
    def __init__(self, interface):
        super(Simulator, self).__init__()
        # 句柄及关键标志
        self.__interface = interface
        self.__is_active = False
        # 数据池
        self.__current_pose = None
        # 启动线程
        self.setDaemon(True)
        self.start()

    @property
    def is_active(self):
        return self.__is_active

    @property
    def current_pose(self):
        return self.__current_pose

    def run(self):
        """
            轮询循环
        """
        self.__is_active = True
        while self.__is_active:
            if self.__interface.is_initialized == INITIALIZED and self.__interface.base_mode:
                # 机械臂姿态获取
                try:
                    self.__current_pose = self.__interface.get_current_pose(PoseModelType.EULER)
                except BaseError as err:
                    time.sleep(2)
                except Exception as err:
                    # logger.warning("GetCurrentPose failed with error: %s" % repr(err))
                    time.sleep(2)
            time.sleep(0.1)

    def shutdown(self):
        self.__is_active = False
        self.join()
