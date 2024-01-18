# Thirdparty
import copy
import math
import numpy
import time
import os

# Location
from ..defines import *
from ..iteaching import ITeaching

# Utils
from OmniLibs.utils.error import *
from OmniLibs.utils.unit import *

from resources import APP_PATH


# /********************************************************************************************************************/
# /*****************************************      RS5 Teaching module       *******************************************/
# /********************************************************************************************************************/
class RS5Teaching(ITeaching):
    def __init__(self, arguments):
        ITeaching.__init__(self, arguments)
        # PID Controller params, Only PD actived
        self.ratio = {"1": 0.0, "2": 400.0, "3": 0.0, "4": 0.0, "5": 0.0}  # 常值力矩比率
        self.lower_ratio = {"1": 1.0, "2": 235.29, "3": 1.0, "4": 1.0, "5": 1.0}  # 位置下限的力矩比率
        self.upper_ratio = {"1": 1.0, "2": 800.0, "3": 1.0, "4": 1.0, "5": 1.0}  # 位置上限的力矩比率
        self.lower_torque = {"1": -800.0, "2": 0.0, "3": -800.0, "4": -1500.0, "5": -1000.0}  # 位置下限的反向最大力矩
        self.upper_torque = {"1": 800.0, "2": 0.0, "3": 800.0, "4": 1500.0, "5": 1000.0}  # 位置上限的反向最大力矩
        self.near = {"1": 15.0, "2": 25.0, "3": 15.0, "4": 15.0, "5": 15.0}  # 靠近极限值的范围
        self.Kp = {"1": 0.0, "2": 0.0, "3": 0.1, "4": 0.3, "5": 8.0}
        self.Ki = {"1": 0.0, "2": 0.0, "3": 0.0, "4": 0.0, "5": 0.0}
        self.Kd = {"1": 0.0, "2": 0.0, "3": 0.05, "4": 0.1, "5": 7.8}
        self.error = {"1": 0.0, "2": 0.0, "3": 0.0, "4": 0.0, "5": 0.0}
        self.last_error = {"1": 0.0, "2": 0.0, "3": 0.0, "4": 0.0, "5": 0.0}
        self.integral_error = {"1": 0.0, "2": 0.0, "3": 0.0, "4": 0.0, "5": 0.0}
        self.differential_error = {"1": 0.0, "2": 0.0, "3": 0.0, "4": 0.0, "5": 0.0}

        self.__kinematics = None
        self.__dynamics = None

        if CheckTypes.is_dictionary(arguments):
            if "kinematics" in arguments.keys():
                self.__kinematics = arguments["kinematics"]
            if "dynamics" in arguments.keys():
                self.__dynamics = arguments["dynamics"]

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def judge(self, context):
        """
            Judge Robot teaching variables

            :param context: Robot context

            :return:
        """
        joint_ids = context.joint_ids
        if len(joint_ids) == 5:
            lower_angle_limit = context.interface.get_joint_parameters(joint_ids, 'lower_angle_limit')
            upper_angle_limit = context.interface.get_joint_parameters(joint_ids, 'upper_angle_limit')
            position = context.parameters["position"]
            torque = context.parameters["torque"]
            # print(position, torque)
            if self.__dynamics is not None:
                q0 = []
                q1 = []
                q2 = []
                for key in position.keys():
                    q0.append(position[key])
                    q1.append(0.0)
                    q2.append(0.0)
                rne = self.__dynamics.rne(q0, q1, q2)
                rne = dict(zip(joint_ids, rne))
                current = dict()
                for key in torque.keys():
                    if key == "2":
                        if position[key] > upper_angle_limit[key] - self.near[key]:
                            current[key] = rne[key] / self.upper_ratio[key]
                        elif position[key] < lower_angle_limit[key] + self.near[key]:
                            current[key] = rne[key] / self.lower_ratio[key]
                        else:
                            current[key] = rne[key] / self.ratio[key]
                    else:
                        if (position[key] > upper_angle_limit[key] - self.near[key]) and torque[key] > 0:
                            current[key] = -torque[key] * self.upper_ratio[key]
                            if current[key] < self.lower_torque[key]:
                                current[key] = self.lower_torque[key]
                        elif position[key] < lower_angle_limit[key] + self.near[key] and torque[key] < 0:
                            current[key] = -torque[key] * self.lower_ratio[key]
                            if current[key] > self.upper_torque[key]:
                                current[key] = self.upper_torque[key]
                        else:
                            current[key] = self.pid_controller(key, torque[key], rne[key])
                return JUDGE_ACTION_SET_CURRENT, current
        return JUDGE_ACTION_NONE, ""

    def pid_controller(self, aid, target, practical):
        self.error[aid] = target - practical
        self.integral_error[aid] += self.error[aid]
        self.differential_error[aid] = self.last_error[aid] - self.error[aid]
        proportion_out = self.Kp[aid] * self.error[aid]
        integral_out = self.Ki[aid] * self.integral_error[aid]
        differential_out = self.Kd[aid] * self.differential_error[aid]
        pid_out = proportion_out + integral_out + differential_out
        return pid_out

