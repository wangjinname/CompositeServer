# -*- coding: utf-8 -*-
# Thirdparty
import copy
import time

# Location
from ..defines import *
from ..iteaching import ITeaching

# Utils
from OmniLibs.utils.unit import *


# /********************************************************************************************************************/
# /*****************************************      RS5 Teaching module       *******************************************/
# /********************************************************************************************************************/
class RS5Teaching(ITeaching):
    OFFSET = 10.0
    VEL = 10.0
    ACC = 20.0

    def __init__(self, arguments):
        ITeaching.__init__(self, arguments)
        # PID Controller params, Only PD actived
        self.ratio = {"1": 1.0, "2": 1.3, "3": 1.0, "4": 1.0, "5": 1.0}  # 稳态下力矩比率
        self.lower_ratio = {"1": 1.0, "2": 1.6, "3": 1.0, "4": 1.0, "5": 1.0}  # 位置下限的力矩比率
        self.upper_ratio = {"1": 1.0, "2": 0.5, "3": 1.0, "4": 1.0, "5": 1.0}  # 位置上限的力矩比率
        self.lower_torque = {"1": -800.0, "2": 0.0, "3": -800.0, "4": -1500.0, "5": -1000.0}  # 位置下限的反向最大力矩(输出)
        self.upper_torque = {"1": 800.0, "2": 0.0, "3": 800.0, "4": 1500.0, "5": 1000.0}  # 位置上限的反向最大力矩(输出)
        self.near = {"1": 15.0, "2": 25.0, "3": 15.0, "4": 15.0, "5": 15.0}  # 靠近极限值的范围
        self.Kp = {"1": 0.0, "2": 0.0, "3": 0.1, "4": 0.3, "5": 8.0}
        self.Ki = {"1": 0.0, "2": 0.0, "3": 0.0, "4": 0.0, "5": 0.0}
        self.Kd = {"1": 0.0, "2": 0.0, "3": 0.05, "4": 0.1, "5": 7.8}
        self.error = {"1": 0.0, "2": 0.0, "3": 0.0, "4": 0.0, "5": 0.0}
        self.last_error = {"1": 0.0, "2": 0.0, "3": 0.0, "4": 0.0, "5": 0.0}
        self.integral_error = {"1": 0.0, "2": 0.0, "3": 0.0, "4": 0.0, "5": 0.0}
        self.differential_error = {"1": 0.0, "2": 0.0, "3": 0.0, "4": 0.0, "5": 0.0}

        # Steady Torque
        self.st = {"1": None, "2": None, "3": None, "4": None, "5": None}
        self.st_last_error = {"1": 0.0, "2": 0.0, "3": 0.0, "4": 0.0, "5": 0.0}
        self.st_prev_error = {"1": 0.0, "2": 0.0, "3": 0.0, "4": 0.0, "5": 0.0}
        self.st_Kp = 0.001
        self.st_Ki = 0.0
        self.st_Kd = 0.0

        # Edge
        self.lower_edge = {"1": False, "2": False, "3": False, "4": False, "5": False}
        self.upper_edge = {"1": False, "2": False, "3": False, "4": False, "5": False}

        # Identifying
        self.identify_lower_torque = {"1": 65536, "2": 65536, "3": 65536, "4": 65536, "5": 65536}
        self.identify_upper_torque = {"1": -65536, "2": -65536, "3": -65536, "4": -65536, "5": -65536}
        self.identify_steady_torque = {"1": 0.0, "2": 0.0, "3": 0.0, "4": 0.0, "5": 0.0}

        self.torque_list = []

        self.__kinematics = None
        self.__dynamics = None

        if CheckTypes.is_dictionary(arguments):
            if "kinematics" in arguments.keys():
                self.__kinematics = arguments["kinematics"]
            if "dynamics" in arguments.keys():
                self.__dynamics = arguments["dynamics"]
            if "identification" in arguments.keys():
                identification = arguments["identification"]
                if CheckTypes.is_dictionary(identification):
                    if "ratio" in identification.keys():
                        self.ratio = identification["ratio"]
                    if "lower_ratio" in identification.keys():
                        self.lower_ratio = identification["lower_ratio"]
                    if "upper_ratio" in identification.keys():
                        self.upper_ratio = identification["upper_ratio"]
                    if "lower_torque" in identification.keys():
                        self.lower_torque = identification["lower_torque"]
                    if "upper_torque" in identification.keys():
                        self.upper_torque = identification["upper_torque"]
                    if "near" in identification.keys():
                        self.near = identification["near"]
                    if "Kp" in identification.keys():
                        self.Kp = identification["Kp"]
                    if "Ki" in identification.keys():
                        self.Ki = identification["Ki"]
                    if "Kd" in identification.keys():
                        self.Kd = identification["Kd"]
                    if "st_Kp" in identification.keys():
                        self.st_Kp = identification["st_Kp"]
                    if "st_Ki" in identification.keys():
                        self.st_Ki = identification["st_Ki"]
                    if "st_Kd" in identification.keys():
                        self.st_Kd = identification["st_Kd"]

        # self.txt_file = open(os.path.join(HOME_PATH, "collision.txt"), "w")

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
            velocity = context.parameters["velocity"]
            torque = context.parameters["torque"]
            current = context.parameters["current"]
            # timestamp = time.monotonic()

            if not self.initial:
                for aid in joint_ids:
                    self.st[aid] = torque[aid]
                self.initial = True

            # print(torque, current)
            if self.identifying:
                if self.catching:
                    for key in torque.keys():
                        if current[key] > self.identify_upper_torque[key]:
                            self.identify_upper_torque[key] = current[key]
                        if current[key] < self.identify_lower_torque[key]:
                            self.identify_lower_torque[key] = current[key]
                return JUDGE_ACTION_NONE, ""

            if self.__dynamics is not None:
                q0 = []
                q1 = []
                q2 = []
                for key in position.keys():
                    q0.append(position[key])
                    q1.append(velocity[key])
                    q2.append(0.0)
                rne = self.__dynamics.rne(q0, q1, q2)
                rne = dict(zip(joint_ids, rne))
                # Print
                # print(timestamp, velocity, torque, rne, current)
                # self.txt_file.write("%s|%s|%s|%s|%s\n" % (timestamp, velocity, torque, rne, current))
                # Calc realtime torque
                for key in torque.keys():
                    if key == '2':
                        # if position[key] > upper_angle_limit[key] - self.near[key]:
                        #     current[key] = rne[key] * self.upper_ratio[key]
                        # elif position[key] < lower_angle_limit[key] + self.near[key]:
                        #     current[key] = rne[key] * self.lower_ratio[key]
                        # else:
                        current[key] = rne[key] * self.ratio[key]
                    else:
                        real_torque = (torque[key] - self.st[key])
                        pid_out, le, ie = self.position_pid(rne[key], real_torque,
                                                            self.Kp[key], self.Ki[key], self.Kd[key],
                                                            self.last_error[key], self.integral_error[key])
                        self.last_error[key] = le
                        self.integral_error[key] = ie
                        # Upper edge
                        if (position[key] > upper_angle_limit[key] - self.near[key]) or self.upper_edge[key]:
                            if self.upper_edge[key] and position[key] < upper_angle_limit[key] - self.near[key]:
                                error = (upper_angle_limit[key] - self.near[key]) - position[key]
                                if error > 0.5 * self.near[key]:
                                    error = 0.5 * self.near[key]
                                ratio = error / (0.5 * self.near[key])
                                current[key] = ratio * pid_out
                                if position[key] < upper_angle_limit[key] - 1.5 * self.near[key]:
                                    self.upper_edge[key] = False
                            else:
                                if real_torque < 0.0:
                                    current[key] = real_torque * self.upper_ratio[key]
                                    self.upper_edge[key] = True
                        # Lower edge
                        elif position[key] < lower_angle_limit[key] + self.near[key] or self.lower_edge[key]:
                            if self.lower_edge[key] and position[key] > lower_angle_limit[key] + self.near[key]:
                                error = position[key] - (lower_angle_limit[key] + self.near[key])
                                if error > 0.5 * self.near[key]:
                                    error = 0.5 * self.near[key]
                                ratio = error / (0.5 * self.near[key])
                                current[key] = ratio * pid_out
                                if position[key] > lower_angle_limit[key] + 1.5 * self.near[key]:
                                    self.lower_edge[key] = False
                            else:
                                if real_torque > 0.0:
                                    current[key] = real_torque * self.lower_ratio[key]
                                    self.lower_edge[key] = True
                        # Normal
                        else:
                            current[key] = pid_out
                            # Rebase steady torque
                            if self.st[key] is not None and abs(velocity[key]) < 1e-6:
                                pid_out, last_error, prev_error = self.position_pid(torque[key], self.st[key],
                                                                                    self.st_Kp, self.st_Ki, self.st_Kd,
                                                                                    self.st_last_error[key],
                                                                                    self.st_prev_error[key])
                                self.st[key] += pid_out
                                self.st_last_error[key] = last_error
                                self.st_prev_error[key] = prev_error
                    # Limit
                    if current[key] < self.lower_torque[key]:
                        current[key] = self.lower_torque[key]
                    if current[key] > self.upper_torque[key]:
                        current[key] = self.upper_torque[key]
                return JUDGE_ACTION_SET_CURRENT, current
        return JUDGE_ACTION_NONE, ""

    def identify(self, commander):
        """
            Identify module

            :param commander: Robot commander

            :return:
        """
        joint_ids = commander.get_joint_ids()
        vel = dict(zip(joint_ids, [self.VEL] * len(joint_ids)))
        acc = dict(zip(joint_ids, [self.ACC] * len(joint_ids)))
        if len(joint_ids) == 5:
            self.identifying = True
            time.sleep(0.5)
            lower_angle_limit = commander.get_joint_parameters(joint_ids, 'lower_angle_limit')
            upper_angle_limit = commander.get_joint_parameters(joint_ids, 'upper_angle_limit')
            joints = commander.context.parameters["position"]
            # Homing
            home = copy.deepcopy(joints)
            for aid in joint_ids:
                if aid != '2':
                    home[aid] = 0.0
            commander.run_position(joint_ids, home, vel, acc)
            commander.wait_for_motors(joint_ids)
            time.sleep(1)
            # Catching steady variables
            position = commander.context.parameters["position"]
            velocity = commander.context.parameters["velocity"]
            current = commander.context.parameters["current"]
            q0 = []
            q1 = []
            q2 = []
            for key in position.keys():
                self.identify_steady_torque[key] = current[key]
                q0.append(position[key])
                q1.append(velocity[key])
                q2.append(0.0)
            rne = self.__dynamics.rne(q0, q1, q2)
            rne = dict(zip(joint_ids, rne))
            # Reset variables
            self.identify_lower_torque = {"1": 65536, "2": 65536, "3": 65536, "4": 65536, "5": 65536}
            self.identify_upper_torque = {"1": -65536, "2": -65536, "3": -65536, "4": -65536, "5": -65536}
            # identifying
            self.catching = True
            try:
                for aid in joint_ids:
                    # Forward
                    target = copy.deepcopy(joints)
                    target[aid] += self.OFFSET
                    if target[aid] > upper_angle_limit[aid]:
                        target[aid] = upper_angle_limit[aid]
                    commander.run_position(joint_ids, target, vel, acc)
                    commander.wait_for_motors(joint_ids)
                    time.sleep(0.5)
                    # Homing
                    commander.run_position(joint_ids, home, vel, acc)
                    commander.wait_for_motors(joint_ids)
                    time.sleep(0.5)
                    # Inverse
                    target = copy.deepcopy(joints)
                    target[aid] -= self.OFFSET
                    if target[aid] < lower_angle_limit[aid]:
                        target[aid] = lower_angle_limit[aid]
                    commander.run_position(joint_ids, target, vel, acc)
                    commander.wait_for_motors(joint_ids)
                    time.sleep(0.5)
                    # Homing
                    commander.run_position(joint_ids, home, vel, acc)
                    commander.wait_for_motors(joint_ids)
                    time.sleep(0.5)
            except Exception as err:
                raise err
            finally:
                self.catching = False
                self.identifying = False

            for aid in joint_ids:
                if aid == '2':
                    if abs(rne[aid]) > 1e-6:
                        ratio = self.identify_steady_torque[aid] / rne[aid]
                    else:
                        ratio = 0.0
                    if abs(self.identify_steady_torque[aid]) > 1e-6:
                        lower = (self.identify_lower_torque[aid] / self.identify_steady_torque[aid]) * ratio
                        upper = (self.identify_upper_torque[aid] / self.identify_steady_torque[aid]) * ratio
                    else:
                        lower = 0.0
                        upper = 0.0
                    self.ratio[aid] = ratio
                    self.lower_ratio[aid] = lower
                    self.upper_ratio[aid] = upper
                else:
                    self.ratio[aid] = 1.0
                    self.lower_ratio[aid] = 1.0
                    self.upper_ratio[aid] = 1.0
                self.lower_torque[aid] = self.identify_lower_torque[aid] * 1.5
                self.upper_torque[aid] = self.identify_upper_torque[aid] * 1.5
            identification = {
                'ratio': self.ratio,
                'lower_ratio': self.lower_ratio,
                'upper_ratio': self.upper_ratio,
                'lower_torque': self.lower_torque,
                'upper_torque': self.upper_torque,
                'near': self.near,
                'Kp': self.Kp, 'Ki': self.Ki, 'Kd': self.Kd,
                'st_Kp': self.st_Kp, 'st_Ki': self.st_Ki, 'st_Kd': self.st_Kd
                }
            return identification

    @staticmethod
    def position_pid(target, practical, Kp, Ki, Kd, last_error, integral_error):
        """
            PID controller

            :param target: Target value
            :param practical: Practical value
            :param Kp: Kp value
            :param Ki: Ki value
            :param Kd: Kd value
            :param last_error: Last error
            :param integral_error: Integral error

            :return:
        """
        error = target - practical
        integral_error += error
        differential_error = last_error - error
        proportion_out = Kp * error
        integral_out = Ki * integral_error
        differential_out = Kd * differential_error
        pid_out = proportion_out + integral_out + differential_out
        return pid_out, last_error, integral_error

    @staticmethod
    def incremental_pid(target, practical, Kp, Ki, Kd, last_error, prev_error):
        """
            PID controller

            :param target: Target value
            :param practical: Practical value
            :param Kp: Kp value
            :param Ki: Ki value
            :param Kd: Kd value
            :param last_error: Last error
            :param prev_error: Integral error

            :return:
        """
        error = target - practical
        pid_out = Kp * error - Ki * last_error + Kd * prev_error
        prev_error = last_error
        last_error = error
        return pid_out, last_error, prev_error
