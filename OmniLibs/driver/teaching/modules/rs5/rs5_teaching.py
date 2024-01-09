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
            position = context.parameters["position"]
            velocity = context.parameters["velocity"]
            torque = context.parameters["torque"]
            timestamp = time.monotonic()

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
                print(timestamp, velocity, torque, rne)
        return JUDGE_ACTION_NONE, ""

