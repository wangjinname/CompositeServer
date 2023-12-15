# Thirdparty
import copy
import math
import numpy
import time
import os

# Location
from ..defines import *
from ..icollision import ICollision

# Utils
from OmniLibs.utils.error import *
from OmniLibs.utils.unit import *

from resources import APP_PATH


# /********************************************************************************************************************/
# /*************************************      Axis Torque Collision module       **************************************/
# /********************************************************************************************************************/
class RS5Collision(ICollision):
    MAX_SIZE = 100
    DEFAULT_RATIO = 100
    DEFAULT_OFFSET = 500

    def __init__(self, arguments):
        ICollision.__init__(self, arguments)
        self.__torque_timestamp = list()
        self.__torque = list()

        self.__ratio = self.DEFAULT_RATIO
        self.__offset = self.DEFAULT_OFFSET

        self.__kinematics = None
        self.__dynamics = None

        if CheckTypes.is_dictionary(arguments):
            if "ratio" in arguments.keys():
                self.__ratio = float(arguments["ratio"])
            if "offset" in arguments.keys():
                self.__offset = float(arguments["offset"])

            if "kinematics" in arguments.keys():
                self.__kinematics = arguments["kinematics"]
            if "dynamics" in arguments.keys():
                self.__dynamics = arguments["dynamics"]

        self.last_timestamp = None
        self.last_position = None
        self.last_velocity = None

        # self.txt_file = open(os.path.join(APP_PATH, "collision.txt"), "w")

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
        if len(joint_ids) == 5:
            position = context.parameters["position"]
            velocity = context.parameters["velocity"]
            torque = context.parameters["torque"]
            timestamp = time.monotonic()

            if self.__dynamics is not None:
                for aid in joint_ids:
                    if str(aid) != "1":
                        if str(aid) == "2":
                            if velocity[aid] < -5.0:
                                offset = (velocity[aid] + 140) * 0.1 if velocity[aid] < -140 else 0.0
                                if torque[aid] < -160 + offset:
                                    print(timestamp, velocity, torque)
                                    return JUDGE_ACTION_COLLISION, "The %s joint collision" % aid
                            if velocity[aid] > 5.0:
                                offset = (velocity[aid] - 40) * 2.0 if velocity[aid] > 40 else 0.0
                                if torque[aid] > 1250 + offset:
                                    print(timestamp, velocity, torque)
                                    return JUDGE_ACTION_COLLISION, "The %s joint collision" % aid
                        if str(aid) == "3":
                            if abs(torque[aid]) > 11000 + 60 * abs(velocity[aid]):
                                print(timestamp, velocity, torque)
                                return JUDGE_ACTION_COLLISION, "The %s joint collision" % aid
                        if str(aid) == "4":
                            if abs(torque[aid]) > 8000 + 50 * abs(velocity[aid]):
                                print(timestamp, velocity, torque)
                                return JUDGE_ACTION_COLLISION, "The %s joint collision" % aid
                        if str(aid) == "5":
                            if abs(torque[aid]) > 5500:
                                print(timestamp, velocity, torque)
                                return JUDGE_ACTION_COLLISION, "The %s joint collision" % aid
            else:
                acceleration = dict()
                if self.last_velocity is None or self.last_timestamp is None:
                    for key in position.keys():
                        acceleration[key] = 0.0
                else:
                    for key in position.keys():
                        acceleration[key] = (velocity[key] - self.last_velocity[key]) \
                                            / (timestamp - self.last_timestamp)

                q0 = []
                q1 = []
                q2 = []
                for key in position.keys():
                    q0.append(position[key])
                    q1.append(velocity[key])
                    q2.append(acceleration[key])
                rne = self.__dynamics.rne(q0, q1, q2)
                rne = dict(zip(joint_ids, rne))
                print(timestamp, velocity, torque, rne)
                self.last_timestamp = timestamp
                self.last_position = copy.deepcopy(position)
                self.last_velocity = copy.deepcopy(velocity)
                # self.txt_file.write("%s|%s|%s|%s|%s\n" % (timestamp, velocity, torque, rne, rnea))

        return JUDGE_ACTION_NONE, ""

