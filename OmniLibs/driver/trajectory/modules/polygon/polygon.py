# -*- coding: utf-8 -*-
# Thirdparty
import time

# Location
from ..defines import *
from ..itrajectory import ITrajectory, TrajectoryInfo

# Utils
from OmniLibs.utils.error import *
from OmniLibs.utils.unit import *

from SitePackages import transformations


# /********************************************************************************************************************/
# /***************************************      Polygon Trajectory module       ***************************************/
# /********************************************************************************************************************/
class Node(object):
    def __init__(self, point=None, euler=None):
        self.point = point
        self.euler = euler


class LineT(object):
    def __init__(self):
        self.tacc = 0.0
        self.tnorm = 0.0
        self.tdec = 0.0
        self.d = 0.0
        self.dacc = 0.0
        self.dnorm = 0.0
        self.maxv = 0.0

    @property
    def t(self):
        return self.tacc + self.tnorm + self.tdec


class Polygon(ITrajectory):
    def __init__(self, arguments):
        ITrajectory.__init__(self, arguments)
        self.vertices = list()
        self.velocity = 0.0
        self.acceleration = 0.0
        self.delta_t = 0.0
        self.closed = False
        self.repeat = 0
        self.size = 0

        self.section = list()
        self.gradient = list()

        self.loop = 1
        self.cindex = 0

        self.cd = 0.0
        self.ct = 0.0

        self.is_set = False

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def set(self, points, velocity, acceleration, delta_t, loop, closed):
        """
            Set points to trajectory generator

            :param points: Robot points
            :param velocity: Max velocity for trajectory
            :param acceleration: Max acceleration for trajectory
            :param delta_t: Delta time
            :param loop: Trajectory loops
            :param closed: Trajectory is closed or not

            :return:
        """
        # Set variables and check
        self.vertices.clear()
        for point in points:
            if len(point) != 2:
                raise Exception("Illegal points parameter")
            pos = point[0]
            ori = point[1]
            if not CheckTypes.is_type_of(pos, Point3D) or not CheckTypes.is_type_of(ori, Euler):
                raise Exception("Illegal points parameter")
            self.vertices.append(Node(pos, ori))
        if not CheckTypes.is_number(velocity) or velocity < MIN_VELOCITY:
            raise ParamError(XIMAGING_ERROR_TRAJECTORY_ILLPARAM, "Illegal velocity parameter")
        self.velocity = velocity
        if not CheckTypes.is_number(acceleration) or acceleration < MIN_VELOCITY:
            raise ParamError(XIMAGING_ERROR_TRAJECTORY_ILLPARAM, "Illegal acceleration parameter")
        self.acceleration = acceleration
        if not CheckTypes.is_number(delta_t):
            raise ParamError(XIMAGING_ERROR_TRAJECTORY_ILLPARAM, "Illegal delta_t parameter")
        self.delta_t = delta_t
        if not CheckTypes.is_bool(closed):
            raise ParamError(XIMAGING_ERROR_TRAJECTORY_ILLPARAM, "Illegal closed parameter")
        self.closed = closed
        if not CheckTypes.is_integer(loop):
            raise ParamError(XIMAGING_ERROR_TRAJECTORY_ILLPARAM, "Illegal loop parameter")
        if closed:
            self.repeat = loop
            self.size = len(self.vertices)
        else:
            self.repeat = 1
            self.size = len(self.vertices) - 1
        self.is_set = True
        self.generate()

    def generate(self):
        """
            Trajectory generator

            :return:
        """
        tacc = self.velocity * velratio / self.acceleration
        dacc = self.velocity * 2 * tacc / pi
        for i in range(self.size):
            lt = LineT()
            lt.d = Point3D.distance(self.vertices[i].point, self.vertices[(i + 1) % len(self.vertices)].point)
            if (dacc * 2) <= lt.d:
                lt.tacc = tacc
                lt.tnorm = tacc + (lt.d - 2 * dacc) / self.velocity
                lt.tdec = lt.tacc + lt.tnorm

                lt.dacc = dacc
                lt.dnorm = lt.d - 2 * lt.dacc

                lt.maxv = self.velocity
            else:
                lt.maxv = math.sqrt(lt.d * pi * self.acceleration / (4 * velratio))

                lt.tacc = lt.maxv * velratio / self.acceleration
                lt.tnorm = lt.tacc
                lt.tdec = lt.tacc * 2

                lt.dnorm = 0
                lt.dacc = lt.d / 2
            self.section.append(lt)
            dp = self.vertices[(i + 1) % len(self.vertices)].point - self.vertices[i].point
            self.gradient.append(dp.equalize())
            if lt.t < self.delta_t:
                raise ParamError(XIMAGING_ERROR_TRAJECTORY_ILLPARAM, "Key trajectory point is too close")

    def add(self, poses, velocity):
        """
            Add poses to trajectory generator

            :param poses: Robot poses
            :param velocity: Max velocity for trajectory

            :return:
        """
        pass

    def get(self):
        """
            Get PVT point from trajectory generator

            :return: PVT point and info
        """
        info = TrajectoryInfo()

        if not self.is_set:
            raise AssertError(XIMAGING_ERROR_TRAJECTORY_ASSERT, "Trajectory generator is not set")

        lt = self.section[self.cindex]
        if self.ct < lt.tacc:
            self.cd = lt.maxv * (2 * lt.tacc / pi) * (1 - math.cos((self.ct / (2 * lt.tacc)) * pi))
        elif lt.tacc <= self.ct <= lt.tnorm:
            self.cd = lt.dacc + lt.maxv * (self.ct - lt.tacc)
        else:
            self.cd = lt.dacc + lt.dnorm + lt.maxv * (2 * lt.tacc / pi) \
                      * math.sin(((self.ct - lt.tnorm) / (2 * lt.tacc)) * pi)

        if (self.ct < (lt.tdec - EPS)) and ((self.ct + self.delta_t) > lt.tdec):
            self.ct = lt.tdec
            self.cd = lt.d
        elif self.ct >= (lt.tdec - EPS):
            self.ct = 0
            self.cd = 0
            self.cindex += 1
        else:
            self.ct += self.delta_t

        if self.cindex >= self.size:
            self.loop += 1
            self.cindex %= self.size

        info.depart_point = self.cindex
        info.aimed_point = (self.cindex + 1) % len(self.vertices)
        info.loop = self.loop
        info.rate_section = self.cd / self.section[self.cindex].d

        section_total = 0.0
        for i in range(self.size):
            section_total += self.section[i].d
        sec = (self.loop - 1) + self.cd if self.loop > 1 else self.cd
        info.rate_total = (section_total * sec) / (section_total * self.repeat)
        if self.repeat < self.loop:
            info.rate_total = 1
            info.success = False
            return None, info

        p1 = self.vertices[info.depart_point].point
        # p2 = self.vertices[info.aimed_point].point
        e1 = self.vertices[info.depart_point].euler
        e2 = self.vertices[info.aimed_point].euler
        q1 = transformations.quaternion_from_euler(math.radians(e1.roll),
                                                   math.radians(e1.pitch),
                                                   math.radians(e1.yaw))
        q2 = transformations.quaternion_from_euler(math.radians(e2.roll),
                                                   math.radians(e2.pitch),
                                                   math.radians(e2.yaw))
        q = transformations.quaternion_slerp(q1, q2, info.rate_section)
        e = transformations.euler_from_quaternion(q)
        euler = Euler(e[0], e[1], e[2], mode='radian')

        point = self.gradient[self.cindex] * self.cd + p1
        # euler = self.vertices[0].euler
        info.success = True
        return [point, euler], info

    def reset(self):
        """
            Reset trajectory generator

            :return:
        """
        self.is_set = False
        self.loop = 1
        self.cindex = 0
        self.ct = 0
        self.cd = 0

    def clear(self):
        """
            Clear trajectory generator

            :return:
        """
        self.vertices = list()
        self.velocity = 0.0
        self.acceleration = 0.0
        self.delta_t = 0.0
        self.closed = False
        self.repeat = 0
        self.size = 0

        self.section = list()
        self.gradient = list()

        self.loop = 1
        self.cindex = 0

        self.cd = 0.0
        self.ct = 0.0

        self.is_set = False
