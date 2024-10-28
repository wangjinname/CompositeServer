# -*- coding: utf-8 -*-
# Thirdparty
import copy
import math
import numpy
import time
import os
import random

# Location
from ..defines import *
from ..icollision import ICollision

# Utils
from OmniLibs.utils.error import *
from OmniLibs.utils.unit import *

from resources import HOME_PATH


# /********************************************************************************************************************/
# /*************************************      Axis Torque Collision module       **************************************/
# /********************************************************************************************************************/
class RS5Collision(ICollision):
    DURATION = 1 * 60
    VEL = 10.0
    ACC = 20.0

    VEL_RATIO = 0.2
    LEVEL_RATIO = 0.5
    IDENTIFY_RATIO = 1.3

    INIT_COUNT = 20

    def __init__(self, arguments):
        ICollision.__init__(self, arguments)
        self.__kinematics = None
        self.__dynamics = None

        self.init_current = {"1": None, "2": None, "3": None, "4": None, "5": None}
        self.init_count = 0

        self.upper = {'1': 2178.54, '2': 1153.83, '3': 2384.33, '4': 4269.13, '5': 1774.12}
        self.lower = {'1': -2546.14, '2': -108.67, '3': -2917.07, '4': -3630.80, '5': -1624.87}

        # Identifying
        self.identify_lower = {"1": 65536, "2": 65536, "3": 65536, "4": 65536, "5": 65536}
        self.identify_upper = {"1": -65536, "2": -65536, "3": -65536, "4": -65536, "5": -65536}

        self.last_timestamp = None
        self.last_position = None
        self.last_velocity = None

        if CheckTypes.is_dictionary(arguments):
            if "kinematics" in arguments.keys():
                self.__kinematics = arguments["kinematics"]
            if "dynamics" in arguments.keys():
                self.__dynamics = arguments["dynamics"]
            if "identification" in arguments.keys():
                identification = arguments["identification"]
                if CheckTypes.is_dictionary(identification):
                    if "upper" in identification.keys():
                        self.upper = identification["upper"]
                    if "lower" in identification.keys():
                        self.lower = identification["lower"]

        # self.txt_file = open(os.path.join(HOME_PATH, "collision.txt"), "w")

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def judge(self, context):
        """
            Judge Robot is collision or not

            :param context: Robot context

            :return:
        """
        joint_ids = context.joint_ids
        velocity_limit = context.interface.get_joint_parameters(joint_ids, 'velocity_limit')
        if len(joint_ids) == 5:
            position = context.parameters["position"]
            velocity = context.parameters["velocity"]
            torque = context.parameters["torque"]
            current = context.parameters["current"]
            timestamp = time.monotonic()

            if not self.initial:
                for aid in joint_ids:
                    if self.init_current[aid] is None:
                        self.init_current[aid] = current[aid]
                        continue
                    self.init_current[aid] += current[aid]
                self.init_count += 1
                if self.init_count > self.INIT_COUNT:
                    for aid in joint_ids:
                        self.init_current[aid] /= self.INIT_COUNT
                    self.initial = True

            if self.identifying:
                if self.catching:
                    for key in current.keys():
                        if current[key] > self.identify_upper[key]:
                            self.identify_upper[key] = current[key]
                        if current[key] < self.identify_lower[key]:
                            self.identify_lower[key] = current[key]
                return JUDGE_ACTION_NONE, ""

            if self.__dynamics is not None and self.initial and not self.collision:
                # Cala acceleration
                # acceleration = dict()
                # if self.last_velocity is None or self.last_timestamp is None:
                #     for key in position.keys():
                #         acceleration[key] = 0.0
                # else:
                #     for key in position.keys():
                #         acceleration[key] = (velocity[key] - self.last_velocity[key]) \
                #                             / (timestamp - self.last_timestamp)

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
                # print(timestamp, self.init_current, rne, current)
                # self.txt_file.write("%s|%s|%s|%s|%s\n" % (timestamp, velocity, torque, rne, current))
                # The smaller the value, the more sensitive it is
                for key in current.keys():
                    # 关节存在电流与速度时，才能进行力检测
                    # if abs(current[key]) > 0.001 and abs(velocity[key]) > 0.001:
                    if abs(current[key]) > 0.001:
                        vel_rank = abs(velocity[key]) / velocity_limit[key]
                        upper = self.upper[key] * (((1 - self.VEL_RATIO) + vel_rank * self.VEL_RATIO)
                                                   + self.LEVEL_RATIO * (1 - (self.level / 10)))
                        lower = self.lower[key] * (((1 - self.VEL_RATIO) + vel_rank * self.VEL_RATIO)
                                                   + self.LEVEL_RATIO * (1 - (self.level / 10)))
                        # print("初始电流：", self.init_current)
                        if self.init_current[key] is not None:
                            init_offset = self.init_current[key] - rne[key]
                            offset = current[key] - rne[key]
                            # print("误差计算：", init_offset, offset)
                            # TODO 对解除碰撞的异常如何有效解决
                            if init_offset > upper or init_offset < lower:
                                # 脱离碰撞
                                if upper > offset > lower:
                                    self.init_current[key] = None
                                # 是否对二次碰撞提示报警
                                # if abs(offset) > abs(init_offset) * 1.5:
                                #     print(velocity, self.init_current, rne,
                                #           current, offset, upper, lower, init_offset)
                                #     self.collision = True
                                #     return JUDGE_ACTION_COLLISION, "The %s joint collision" % key
                            else:
                                self.init_current[key] = None
                        else:
                            offset = current[key] - rne[key]
                            if offset > upper or offset < lower:
                                print(velocity, self.init_current, rne, current, offset, upper, lower)
                                self.collision = True
                                return JUDGE_ACTION_COLLISION, "The %s joint collision" % key
                # Record
                self.last_timestamp = timestamp
                self.last_position = copy.deepcopy(position)
                self.last_velocity = copy.deepcopy(velocity)

                # Catch offset
                # offset = copy.deepcopy(torque)
                # for key in offset.keys():
                #     offset[key] = current[key] - rne[key]
                #     if offset[key] > self.upper[key]:
                #         self.upper[key] = offset[key]
                #     if offset[key] < self.lower[key]:
                #         self.lower[key] = offset[key]
                # print(self.lower, self.upper)

        return JUDGE_ACTION_NONE, ""

    def identify(self, commander):
        """
            Identify module

            :param commander: Robot commander

            :return:
        """
        joint_ids = commander.get_joint_ids()
        lower_angle_limit = commander.get_joint_parameters(joint_ids, 'lower_angle_limit')
        upper_angle_limit = commander.get_joint_parameters(joint_ids, 'upper_angle_limit')
        velocity_limit = commander.get_joint_parameters(joint_ids, 'velocity_limit')
        acceleration_limit = commander.get_joint_parameters(joint_ids, 'acceleration_limit')
        if len(joint_ids) == 5:
            self.identifying = True
            time.sleep(0.5)
            joints = commander.context.parameters["position"]
            # Homing
            home = copy.deepcopy(joints)
            for aid in joint_ids:
                if aid != '2':
                    home[aid] = 0.0
            vel = dict(zip(joint_ids, [self.VEL] * len(joint_ids)))
            acc = dict(zip(joint_ids, [self.ACC] * len(joint_ids)))
            commander.run_position(joint_ids, home, vel, acc)
            commander.wait_for_motors(joint_ids)
            time.sleep(1)
            # Reset variables
            self.identify_lower = {"1": 65536, "2": 65536, "3": 65536, "4": 65536, "5": 65536}
            self.identify_upper = {"1": -65536, "2": -65536, "3": -65536, "4": -65536, "5": -65536}
            # identifying
            self.catching = True
            try:
                for aid in joint_ids:
                    timeout = time.monotonic() + self.DURATION
                    while True:
                        if time.monotonic() > timeout:
                            break

                        vel = dict()
                        acc = dict()
                        joints = dict()
                        vel[aid] = random.uniform(velocity_limit[aid] * 0.9, velocity_limit[aid])
                        acc[aid] = random.uniform(acceleration_limit[aid] * 0.9, acceleration_limit[aid])
                        if aid == '5':
                            # TODO 关节大范围旋转可能碰撞到本体导致异常
                            joints[aid] = random.uniform(-130, 130)
                        else:
                            joints[aid] = random.uniform(lower_angle_limit[aid], upper_angle_limit[aid])
                        commander.run_position([aid], joints, vel, acc)
                        commander.wait_for_motors([aid])
                        time.sleep(0.5)
                    vel = dict(zip(joint_ids, [self.VEL] * len(joint_ids)))
                    acc = dict(zip(joint_ids, [self.ACC] * len(joint_ids)))
                    commander.run_position(joint_ids, home, vel, acc)
                    commander.wait_for_motors(joint_ids)
                    time.sleep(1)
            except Exception as err:
                raise err
            finally:
                self.catching = False
                self.identifying = False

            for aid in joint_ids:
                self.lower[aid] = self.identify_lower[aid] * self.IDENTIFY_RATIO
                self.upper[aid] = self.identify_upper[aid] * self.IDENTIFY_RATIO
            identification = {'upper': self.upper, 'lower': self.lower}
            return identification

    def recover(self):
        if self.collision:
            self.initial = False
            self.collision = False
            print("RS5 Collision recover")
