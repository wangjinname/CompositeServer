# -*- coding: utf-8 -*-
# Thirdparty
import math
import numpy

# Location
from .defines import *

# Utils
from OmniLibs.utils.error import *
from OmniLibs.utils.unit import *


# /********************************************************************************************************************/
# /**********************************************      IKinematics      ***********************************************/
# /********************************************************************************************************************/
class IDynamics(object):
    def __init__(self, joint_size, dyn_table):
        # Load dynamics param
        self.joint_size = joint_size
        self.dyn_table = dyn_table

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    # Virtual function
    def rne(self, joints, velocity, acceleration):
        """
            Inverse dynamics

            :param joints: Joint angles.
            :param velocity: Joint velocity.
            :param acceleration: Joint acceleration.

            :return: Joint torque
        """
        pass
