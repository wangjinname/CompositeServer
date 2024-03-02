# -*- coding: utf-8 -*-
# Thirdparty
import math
import numpy

# Location
from .defines import *


# /********************************************************************************************************************/
# /**********************************************      ITrajectory      ***********************************************/
# /********************************************************************************************************************/
class TrajectoryInfo(object):
    def __init__(self, depart_point=0, aimed_point=0, loop=0, rate_section=0, rate_total=0):
        self.success = False
        self.depart_point = depart_point
        self.aimed_point = aimed_point
        self.loop = loop
        self.rate_section = rate_section
        self.rate_total = rate_total


class TrajectoryPVT(object):
    def __init__(self, position=None, velocity=None, delta_t=None):
        self.position = position
        self.velocity = velocity
        self.delta_t = delta_t


class ITrajectory(object):
    def __init__(self, arguments):
        self.arguments = arguments

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    # Virtual function
    def set(self, poses, velocity, acceleration, delta_t, loop, closed):
        """
            Set poses to trajectory generator

            :param poses: Robot poses
            :param velocity: Max velocity for trajectory
            :param acceleration: Max acceleration for trajectory
            :param delta_t: Delta time
            :param loop: Trajectory loops
            :param closed: Trajectory is closed or not

            :return:
        """
        pass

    # Virtual function
    def add(self, poses, velocity):
        """
            Add poses to trajectory generator

            :param poses: Robot poses
            :param velocity: Max velocity for trajectory

            :return:
        """
        pass

    # Virtual function
    def get(self):
        """
            Get PVT point from trajectory generator

            :return: PVT point and info
        """
        return None

    # Virtual function
    def reset(self):
        """
            Reset trajectory generator

            :return:
        """
        pass

    # Virtual function
    def clear(self):
        """
            Clear trajectory generator

            :return:
        """
        pass
