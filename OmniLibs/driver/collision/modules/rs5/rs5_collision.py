# Thirdparty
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
        self.__level = 6
        self.__torque_timestamp = list()
        self.__torque = list()
        self.__ratio = self.DEFAULT_RATIO
        self.__offset = self.DEFAULT_OFFSET
        if CheckTypes.is_dictionary(arguments):
            if "ratio" not in arguments.keys():
                self.__ratio = float(arguments["ratio"])
            if "offset" not in arguments.keys():
                self.__offset = float(arguments["offset"])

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
        if len(joint_ids) != 5:
            velocity = context.parameters["velocity"]
            torque = context.parameters["torque"]
            timestamp = time.monotonic()
            for aid in joint_ids:
                if str(aid) != "1":
                    if str(aid) == "2":
                        if velocity[aid] < -5.0:
                            offset = (velocity[aid] + 140) * 0.1 if velocity[aid] < -140 else 0.0
                            if torque[aid] < -80 + offset:
                                print(timestamp, velocity, torque)
                                return JUDGE_ACTION_COLLISION, "The %s joint collision" % aid
                        if velocity[aid] > 5.0:
                            offset = (velocity[aid] - 40) * 2.0 if velocity[aid] > 40 else 0.0
                            if torque[aid] > 1150 + offset:
                                print(timestamp, velocity, torque)
                                return JUDGE_ACTION_COLLISION, "The %s joint collision" % aid
                    if str(aid) == "3":
                        if abs(torque[aid]) > 10000:
                            print(timestamp, velocity, torque)
                            return JUDGE_ACTION_COLLISION, "The %s joint collision" % aid
                    if str(aid) == "4":
                        if abs(torque[aid]) > 4000:
                            print(timestamp, velocity, torque)
                            return JUDGE_ACTION_COLLISION, "The %s joint collision" % aid
                    if str(aid) == "5":
                        if abs(torque[aid]) > 4000:
                            print(timestamp, velocity, torque)
                            return JUDGE_ACTION_COLLISION, "The %s joint collision" % aid
            # self.txt_file.write("%s %s %s\n" % (timestamp, current, torque))
            # self.__torque.append(torque)
            # self.__torque_timestamp.append(timestamp)
            # if len(self.__torque_timestamp) > self.MAX_SIZE:
            #     self.__torque.pop(0)
            #     self.__torque_timestamp.pop(0)
            #
            # for index in range(len(self.__torque_timestamp) - 1, -1, -1):
            #     if timestamp - self.__torque_timestamp[index] > 1.0:
            #         # print(timestamp, self.__torque_timestamp[index], self.__torque[index], torque)
            #         # for aid in joint_ids:
            #         #     torque_increase = abs(self.__torque[index][aid] - torque[aid])
            #         #     if torque_increase > 2000:
            #         #         print(aid)
            #         #         return True
            #         break
        return JUDGE_ACTION_NONE, ""

    def set_level(self, level):
        """
            Set Robot collision level

            :param level: Collision level

            :return:
        """
        if level not in range(1, 11):
            error_message = "'level' is out of range, must be in the range of 1-10"
            raise ParamError(XIMAGING_ERROR_COLLISION_ILLPARAM, error_message)

        self.__level = level
