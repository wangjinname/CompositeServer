# -*- coding: utf-8 -*-
# Thirdparty
import math
import numpy
import copy

# Location
from ..defines import *
from ..itrajectory import ITrajectory, TrajectoryInfo, TrajectoryPVT

# Utils
from OmniLibs.utils.error import *
from OmniLibs.utils.unit import *


# /********************************************************************************************************************/
# /***************************************      Joints Trajectory module       ****************************************/
# /********************************************************************************************************************/
class SecParam(object):
    def __init__(self, dist, v1, v2, v3):
        self.p1const = 0.0
        self.p2const = 0.0

        self.dist = dist
        self.v1 = v1
        self.v2 = v3
        self.vt = v2
        self.va = 0.0
        self.tacc = 0.0
        self.tuni = 0.0
        self.tdec = 0.0
        self.ts = 0.0

    def set_time_scale(self, ta, tu, td):
        self.tacc = ta
        self.tuni = tu
        self.tdec = td
        self.ts = ta + tu + td
        if self.dist == 0:
            return self.ts
        if self.tacc == 0 and self.tuni == 0:
            self.va = self.vt
            self.tdec = self.dist / (invpi * (self.vt - self.v2) + self.v2)
            self.ts = self.tuni + self.tacc + self.tdec
        elif self.tuni == 0 and self.tdec == 0:
            self.va = self.vt
            self.tacc = self.dist / (invpi * (self.vt - self.v1) + self.v1)
            self.ts = self.tuni + self.tacc + self.tdec
        else:
            self.va = (self.dist - self.v1 * self.tacc - self.v2 * self.tdec +
                       invpi * (self.v1 * self.tacc + self.v2 * self.tdec)) \
                      / (invpi * (self.tacc + self.tdec) + self.tuni)
        if math.fabs(self.va) > math.fabs(self.vt):
            self.tuni = math.fabs(((self.dist - self.v1 * self.tacc - self.v2 * self.tdec +
                                    invpi * (self.v1 * self.tacc + self.v2 * self.tdec)) / self.vt)
                                  - invpi * (self.tacc + self.tdec))
            self.ts = self.tuni + self.tacc + self.tdec
            self.va = self.vt
        self.p1const = self.v1 * self.tacc + (self.va - self.v1) * ((2 * self.tacc) / pi)
        self.p2const = self.p1const + self.va * self.tuni
        return self.ts

    def get(self, t):
        v = None
        p = None
        if self.tacc > t >= 0:
            v = self.v1 + (self.va - self.v1) * math.sin((t / self.tacc) * (pi / 2))
            p = self.v1 * t + (self.va - self.v1) * ((2 * self.tacc) / pi) * (1 - math.cos((t / self.tacc) * (pi / 2)))
        elif (self.tacc + self.tuni) >= t >= self.tacc:
            v = self.va
            p = self.p1const + self.va * (t - self.tacc)
        elif self.ts >= t > (self.tacc + self.tuni):
            v = self.v2 + (self.va - self.v2) * math.sin(((self.ts - t) / self.tdec) * (pi / 2))
            p = self.p2const + self.v2 * (t - self.tacc - self.tuni) + (self.va - self.v2) * ((2 * self.tdec) / pi) \
                * math.sin(((t - self.tacc - self.tuni) / self.tdec) * (pi / 2))
        return p, v


class Joints(ITrajectory):
    def __init__(self, arguments):
        ITrajectory.__init__(self, arguments)
        self.input_velocity = 0.0
        self.velocity = list()
        self.acceleration = 0.0
        self.delta_t = 0.0
        self.closed = False

        self.repeat = 0
        self.segments = 0
        self.section = 0
        self.cycle = 1

        self.poses = list()
        self.dists = list()
        self.interval = list()

        self.sfunc = list()
        self.start_section = list()
        self.end_section = list()

        self.tnow = 0.0
        self.recent = 0.0

        self.is_set = False
        self.is_end = False
        self.looptime = 0.0

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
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
        # Check joint ids
        if "joint_ids" not in self.arguments.keys():
            raise AssertError(XIMAGING_ERROR_TRAJECTORY_ASSERT, "Unknown joint ids in joints trajectory generator")
        joint_ids = self.arguments["joint_ids"]
        # Set variables and check
        self.poses = poses
        for pose in self.poses:
            if not CheckTypes.is_list_of_numbers(pose, len(joint_ids)):
                raise ParamError(XIMAGING_ERROR_TRAJECTORY_ILLPARAM, "Illegal poses parameter")
        self.input_velocity = velocity
        self.velocity.clear()
        if not CheckTypes.is_number(velocity) or velocity < MIN_VELOCITY:
            raise ParamError(XIMAGING_ERROR_TRAJECTORY_ILLPARAM, "Illegal velocity parameter")
        for index in range(len(self.poses) - 1):
            self.velocity.append(velocity)
        if not CheckTypes.is_number(acceleration) or acceleration < MIN_ACCELERATION:
            raise ParamError(XIMAGING_ERROR_TRAJECTORY_ILLPARAM, "Illegal acceleration parameter")
        self.acceleration = acceleration
        if not CheckTypes.is_number(delta_t):
            raise ParamError(XIMAGING_ERROR_TRAJECTORY_ILLPARAM, "Illegal delta_t parameter")
        self.delta_t = delta_t
        self.recent = delta_t
        if not CheckTypes.is_bool(closed):
            raise ParamError(XIMAGING_ERROR_TRAJECTORY_ILLPARAM, "Illegal closed parameter")
        self.closed = closed
        if not CheckTypes.is_integer(loop):
            raise ParamError(XIMAGING_ERROR_TRAJECTORY_ILLPARAM, "Illegal loop parameter")
        if closed:
            self.repeat = loop
            self.velocity.append(velocity)
        else:
            self.repeat = 1
        self.segments = len(self.velocity)
        self.is_set = True
        self.generate()

    def generate(self):
        """
            Trajectory generator

            :return:
        """
        joint_ids = self.arguments["joint_ids"]
        self.dists.clear()
        self.interval.clear()

        interval_calc = list()

        # 计算位置距离
        for s in range(self.segments):
            ns = (s + 1) % len(self.poses)
            dist = list()
            for index in range(len(joint_ids)):
                dist.append(self.poses[ns][index] - self.poses[s][index])
            self.dists.append(dist)

        # 计算时间间隔
        for s in range(self.segments):
            maxt = 0
            for index in range(len(joint_ids)):
                temp = math.fabs(self.dists[s][index] / self.velocity[s])
                if temp > maxt:
                    maxt = temp
            interval_calc.append(maxt)
            self.interval.append(maxt)
            self.looptime += maxt

        if self.looptime < EPS:
            raise AssertError(XIMAGING_ERROR_TRAJECTORY_ILLPARAM, "Illegal target pose")

        # 计算速度期望
        # 起点，开始速度为0
        for index in range(len(joint_ids)):
            v = self.dists[0][index] / interval_calc[0] if interval_calc[0] != 0 else 0
            v3 = 0
            if self.segments > 1:
                vns = (self.dists[1][index] / interval_calc[1]) if interval_calc[1] != 0 else 0
                if v * vns > 0:
                    v3 = (v + vns) / 2
            self.start_section.append(SecParam(self.dists[0][index], 0, v, v3))

        # 终点，结尾速度为0
        for index in range(len(joint_ids)):
            v1 = 0
            s = self.segments - 1
            v = self.dists[s][index] / interval_calc[s] if interval_calc[s] != 0 else 0
            if self.segments > 1:
                ls = self.segments - 2
                vls = (self.dists[ls][index] / interval_calc[ls]) if interval_calc[ls] != 0 else 0
                if v * vls > 0:
                    v1 = (v + vls) / 2
            self.end_section.append(SecParam(self.dists[s][index], v1, v, 0))

        # 循环部分
        for s in range(self.segments):
            sec = list()
            for index in range(len(joint_ids)):
                v1 = 0
                v = (self.dists[s][index] / interval_calc[s]) if interval_calc[s] != 0 else 0
                v3 = 0

                ls = (s - 1) if s > 0 else self.segments - 1
                vls = (self.dists[ls][index] / interval_calc[ls]) if interval_calc[ls] != 0 else 0
                if v * vls > 0:
                    v1 = (v + vls) / 2

                ns = (s + 1) % self.segments
                vns = (self.dists[ns][index] / interval_calc[ns]) if interval_calc[ns] != 0 else 0
                if v * vns > 0:
                    v3 = (v + vns) / 2
                sec.append(SecParam(self.dists[s][index], v1, v, v3))
            self.sfunc.append(sec)

        # 计算
        for s in range(self.segments):
            if s == 0:
                sec = self.start_section
            elif s == self.segments - 1:
                sec = self.end_section
            else:
                sec = self.sfunc[s]

            tacc = 0.0
            tdec = 0.0
            for index in range(len(joint_ids)):
                temp1 = math.fabs(sec[index].vt - sec[index].v1) / self.acceleration
                temp2 = math.fabs(sec[index].vt - sec[index].v2) / self.acceleration
                if tacc < temp1:
                    tacc = temp1
                if tdec < temp2:
                    tdec = temp2

            if interval_calc[s] < (tacc + tdec):
                interval_calc[s] = tacc + tdec

            for index in range(len(joint_ids)):
                interval_ret = sec[index].set_time_scale(tacc, interval_calc[s] - tacc - tdec, tdec)
                if interval_ret > self.interval[s]:
                    self.interval[s] = interval_ret

        # 起始点处理
        tacc = 0.0
        tdec = 0.0
        for index in range(len(joint_ids)):
            temp1 = math.fabs(self.start_section[index].vt - self.start_section[index].v1) / self.acceleration
            temp2 = math.fabs(self.start_section[index].vt - self.start_section[index].v2) / self.acceleration
            if tacc < temp1:
                tacc = temp1
            if tdec < temp2:
                tdec = temp2

        if tacc == 0 and self.interval[0] < tdec:
            tdec = self.interval[0]
        elif self.interval[0] < tacc and tdec == 0:
            tacc = self.interval[0]
        else:
            if self.interval[0] < (tacc + tdec):
                self.interval[0] = tacc + tdec

        for index in range(len(joint_ids)):
            self.start_section[index].set_time_scale(tacc, self.interval[0] - tacc - tdec, tdec)

        # 终止点处理
        tacc = 0.0
        tdec = 0.0
        for index in range(len(joint_ids)):
            temp1 = math.fabs(self.end_section[index].vt - self.end_section[index].v1) / self.acceleration
            temp2 = math.fabs(self.end_section[index].vt - self.end_section[index].v2) / self.acceleration
            if tacc < temp1:
                tacc = temp1
            if tdec < temp2:
                tdec = temp2

        if tacc == 0 and self.interval[self.segments - 1] < tdec:
            tdec = self.interval[self.segments - 1]
        elif self.interval[self.segments - 1] < tacc and tdec == 0:
            tacc = self.interval[self.segments - 1]
        else:
            if self.interval[self.segments - 1] < (tacc + tdec):
                self.interval[self.segments - 1] = tacc + tdec

        for index in range(len(joint_ids)):
            self.end_section[index].set_time_scale(tacc, self.interval[self.segments - 1] - tacc - tdec, tdec)

        # 循环计算
        for s in range(self.segments):
            tacc = 0.0
            tdec = 0.0
            for index in range(len(joint_ids)):
                temp1 = math.fabs(self.sfunc[s][index].vt - self.sfunc[s][index].v1) / self.acceleration
                temp2 = math.fabs(self.sfunc[s][index].vt - self.sfunc[s][index].v2) / self.acceleration
                if tacc < temp1:
                    tacc = temp1
                if tdec < temp2:
                    tdec = temp2

            if tacc == 0 and self.interval[s] < tdec:
                tdec = self.interval[s]
            elif self.interval[s] < tacc and tdec == 0:
                tacc = self.interval[s]
            else:
                if self.interval[s] < (tacc + tdec):
                    self.interval[s] = tacc + tdec

            for index in range(len(joint_ids)):
                self.sfunc[s][index].set_time_scale(tacc, self.interval[s] - tacc - tdec, tdec)

    def add(self, poses, velocity=None):
        """
            Add poses to trajectory generator

            :param poses: Robot poses
            :param velocity: Max velocity for trajectory

            :return:
        """
        if not self.is_set:
            raise AssertError(XIMAGING_ERROR_TRAJECTORY_ASSERT, "Trajectory generator is not set")

        if self.repeat != 1 or self.closed:
            raise AssertError(XIMAGING_ERROR_TRAJECTORY_ASSERT, "Trajectory generator in repeat or closed")

        vel = self.input_velocity
        if velocity is not None:
            vel = velocity
            if vel < MIN_VELOCITY:
                vel = MIN_VELOCITY

        joint_ids = self.arguments["joint_ids"]

        # 计算位置距离
        dist = list()
        for index in range(len(joint_ids)):
            dist.append(poses[index] - self.poses[-1][index])

        # 计算时间间隔
        maxt = 0
        for index in range(len(joint_ids)):
            temp = math.fabs(dist[index] / vel)
            if temp > maxt:
                maxt = temp

        if maxt < EPS:
            return

        self.poses.append(poses)
        self.velocity.append(vel)
        self.dists.append(dist)
        interval_calc = copy.deepcopy(self.interval)
        interval_calc.append(maxt)
        self.interval.append(maxt)
        self.looptime += maxt
        self.segments += 1

        if self.section < self.segments - 2:
            print("section")
            self.end_section.clear()

            # 终点，结尾速度为0
            s = self.segments - 1
            for index in range(len(joint_ids)):
                v1 = 0
                v = self.dists[s][index] / interval_calc[s] if interval_calc[s] != 0 else 0
                if self.segments > 1:
                    ls = self.segments - 2
                    vls = (self.dists[ls][index] / interval_calc[ls]) if interval_calc[ls] != 0 else 0
                    if v * vls > 0:
                        v1 = (v + vls) / 2
                print("end_section v: ", v1, v, 0)
                self.end_section.append(SecParam(self.dists[s][index], v1, v, 0))

            # 终止点运行时间计算
            tacc = 0.0
            tdec = 0.0
            for index in range(len(joint_ids)):
                temp1 = math.fabs(self.end_section[index].vt - self.end_section[index].v1) / self.acceleration
                temp2 = math.fabs(self.end_section[index].vt - self.end_section[index].v2) / self.acceleration
                if tacc < temp1:
                    tacc = temp1
                if tdec < temp2:
                    tdec = temp2

            if tacc == 0 and interval_calc[s] < tdec:
                tdec = interval_calc[s]
            elif interval_calc[s] < tacc and tdec == 0:
                tacc = interval_calc[s]
            else:
                if interval_calc[s] < (tacc + tdec):
                    interval_calc[s] = tacc + tdec

            for index in range(len(joint_ids)):
                interval_ret = self.end_section[index].set_time_scale(tacc, interval_calc[s] - tacc - tdec, tdec)
                print("end_section t: ", tacc, interval_calc[s] - tacc - tdec, tdec, interval_ret)
                if interval_ret > self.interval[s]:
                    self.interval[s] = interval_ret

            self.sfunc.pop(-1)
            for s in range(self.segments - 2, self.segments):
                sec = list()
                for index in range(len(joint_ids)):
                    v1 = 0
                    v = (self.dists[s][index] / interval_calc[s]) if interval_calc[s] != 0 else 0
                    v3 = 0

                    ls = (s - 1) if s > 0 else self.segments - 1
                    vls = (self.dists[ls][index] / interval_calc[ls]) if interval_calc[ls] != 0 else 0
                    if v * vls > 0:
                        v1 = (v + vls) / 2

                    ns = (s + 1) % self.segments
                    vns = (self.dists[ns][index] / interval_calc[ns]) if interval_calc[ns] != 0 else 0
                    if v * vns > 0:
                        v3 = (v + vns) / 2
                    sec.append(SecParam(self.dists[s][index], v1, v, v3))
                self.sfunc.append(sec)

            for s in range(self.segments - 2, self.segments):
                if s == self.segments - 1:
                    sec = self.end_section
                else:
                    sec = self.sfunc[s]

                tacc = 0.0
                tdec = 0.0
                for index in range(len(joint_ids)):
                    temp1 = math.fabs(sec[index].vt - sec[index].v1) / self.acceleration
                    temp2 = math.fabs(sec[index].vt - sec[index].v2) / self.acceleration
                    if tacc < temp1:
                        tacc = temp1
                    if tdec < temp2:
                        tdec = temp2

                if tacc == 0 and interval_calc[s] < tdec:
                    tdec = interval_calc[s]
                elif interval_calc[s] < tacc and tdec == 0:
                    tacc = interval_calc[s]
                else:
                    if interval_calc[s] < (tacc + tdec):
                        interval_calc[s] = tacc + tdec

                for index in range(len(joint_ids)):
                    interval_ret = sec[index].set_time_scale(tacc, interval_calc[s] - tacc - tdec, tdec)
                    if interval_ret > self.interval[s]:
                        self.interval[s] = interval_ret

        # else:
        #     print("segments")
        #     self.end_section.clear()
        #
        #     # 终点，结尾速度为0
        #     s = self.segments - 1
        #     for index in range(len(joint_ids)):
        #         v = self.dists[s][index] / self.interval[s] if self.interval[s] != 0 else 0
        #         self.end_section.append(SecParam(self.dists[s][index], 0, v, 0))
        #
        #     # 终止点处理
        #     tacc = 0.0
        #     tdec = 0.0
        #     for index in range(len(joint_ids)):
        #         temp1 = math.fabs(self.end_section[index].vt - self.end_section[index].v1) / self.acceleration
        #         temp2 = math.fabs(self.end_section[index].vt - self.end_section[index].v2) / self.acceleration
        #         if tacc < temp1:
        #             tacc = temp1
        #         if tdec < temp2:
        #             tdec = temp2
        #
        #     # if tacc == 0 and self.interval[s] < tdec:
        #     #     tdec = self.interval[s]
        #     # elif self.interval[s] < tacc and tdec == 0:
        #     #     tacc = self.interval[s]
        #     # else:
        #     if self.interval[s] < (tacc + tdec):
        #         self.interval[s] = tacc + tdec
        #
        #     for index in range(len(joint_ids)):
        #         self.end_section[index].set_time_scale(tacc, self.interval[s] - tacc - tdec, tdec)

    def get(self):
        """
            Get PVT point from trajectory generator

            :return: PVT point and info
        """
        info = TrajectoryInfo()
        if not self.is_set:
            raise AssertError(XIMAGING_ERROR_TRAJECTORY_ASSERT, "Trajectory generator is not set")

        if 0 < self.repeat < self.cycle:
            raise AssertError(XIMAGING_ERROR_TRAJECTORY_ASSERT, "Trajectory generator out of repeat range")

        if self.section > (self.segments - 1):
            raise AssertError(XIMAGING_ERROR_TRAJECTORY_ASSERT, "Trajectory generator out of section range")

        if self.cycle == 1 and self.section == 0:
            nsection = self.start_section
        elif self.cycle == self.repeat and self.section == (self.segments - 1):
            nsection = self.end_section
        else:
            nsection = self.sfunc[self.section]

        pose = list()
        for index in range(len(nsection)):
            p, v = nsection[index].get(self.tnow)
            if p is None or v is None:
                raise AssertError(XIMAGING_ERROR_TRAJECTORY_ASSERT, "Generate position and velocity value failed")
            pose.append(TrajectoryPVT(p + self.poses[self.section][index], v, self.recent))

        info.depart_point = self.section
        info.aimed_point = (self.section + 1) % self.segments
        info.loop = self.cycle
        info.rate_section = self.tnow / self.interval[self.section]
        tnow_total = 0.0
        for i in range(self.section):
            tnow_total += self.interval[i]
        info.rate_total = (tnow_total + self.tnow) / self.looptime

        self.tnow += self.delta_t
        if self.tnow >= self.interval[self.section]:
            self.tnow -= self.interval[self.section]
            for i in range(self.section, self.segments, 1):
                self.section += 1
                if self.section >= self.segments or self.tnow < self.interval[self.section]:
                    break
                else:
                    self.tnow -= self.interval[self.section]
            if self.section >= self.segments:
                if self.repeat == 0 or self.cycle < self.repeat:
                    self.section = 0
                    self.cycle += 1
                else:
                    if self.is_end:
                        info.success = False
                        return pose, info
                    self.recent = self.delta_t - self.tnow
                    self.section -= 1
                    self.tnow = self.interval[self.section]
                    self.is_end = True
        info.success = True
        return pose, info

    def reset(self):
        """
            Reset trajectory generator

            :return:
        """
        self.is_set = False
        self.is_end = False
        self.section = 0
        self.cycle = 1
        self.tnow = 0.0
        self.recent = self.delta_t

    def clear(self):
        """
            Clear trajectory generator

            :return:
        """
        self.velocity.clear()
        self.poses.clear()
        self.dists.clear()
        self.interval.clear()
        self.sfunc.clear()
        self.start_section.clear()
        self.end_section.clear()

        self.is_end = False
        self.section = 0
        self.cycle = 1
        self.tnow = 0.0
        self.recent = self.delta_t
        self.acceleration = 60.0
        self.closed = False
        self.repeat = 1
        self.looptime = 0
