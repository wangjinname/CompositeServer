# -*- coding: utf-8 -*-
# Thirdparty
import math
import numpy

# Location
from ..defines import *
from ..ikinematics import IKinematics

# Utils
from OmniLibs.utils.error import *
from OmniLibs.utils.unit import *


# /********************************************************************************************************************/
# /****************************************      SWWW module kinematics      ******************************************/
# /********************************************************************************************************************/
class SWWW(IKinematics):
    def __init__(self, joint_size, dh_table, handtype):
        IKinematics.__init__(self, joint_size, dh_table, handtype)

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def inverse(self, point, euler, previews):
        # Solutions
        solutions = list()
        if euler.roll != 0.0 or euler.pitch != 0.0:
            raise ExecuteError(XIMAGING_ERROR_KINEMATIC_NO_SOLUTION,
                               "Point(%s, %s, %s), Euler(%s, %s, %s) "
                               "don't have any solutions in %s kinematics module"
                               % (point.x, point.y, point.z, euler.roll, euler.pitch, euler.yaw, "wswww"))
        # Transfrom to offset rotation matrix
        rotation = numpy.array(OrientationMethod.euler_matrix(euler.roll, euler.pitch, euler.yaw))
        rotation[0, 3] = point.x
        rotation[1, 3] = point.y
        rotation[2, 3] = point.z
        # Calc base rotation matrix
        rotation = numpy.dot(self.base_offset_inv, rotation)
        rotation = numpy.dot(rotation, self.end_offset_inv)

        _nx = rotation[0][0]
        _ny = rotation[1][0]

        a2 = self.dh_table["link2"]["a"]
        a3 = self.dh_table["link3"]["a"]
        a4 = self.dh_table["link4"]["a"]

        d1 = self.dh_table["link1"]["d"]
        d2 = self.dh_table["link2"]["d"]
        d3 = self.dh_table["link3"]["d"]
        d4 = self.dh_table["link4"]["d"]

        th2 = math.radians(self.dh_table["link2"]["theta"])
        th3 = math.radians(self.dh_table["link3"]["theta"])
        th4 = math.radians(self.dh_table["link4"]["theta"])

        _px = rotation[0][3]
        _py = rotation[1][3]
        pz = rotation[2][3]

        nx = _nx
        ny = _ny
        px = _px - a2
        py = _py

        c2 = (math.pow(px, 2) + math.pow(py, 2) - math.pow(a3, 2) - math.pow(a4, 2)) / (2 * a3 * a4)
        c2_r = 1.0 - math.pow(c2, 2)
        if c2_r < 0.0:
            if c2_r > -EPS:
                temp = 0.0
            else:
                raise ExecuteError(XIMAGING_ERROR_KINEMATIC_NO_SOLUTION,
                                   "Point(%s, %s, %s), Euler(%s, %s, %s) "
                                   "don't have any solutions in %s kinematics module"
                                   % (point.x, point.y, point.z, euler.roll, euler.pitch, euler.yaw, "wswww"))
        s2_values = [math.sqrt(1 - math.pow(c2, 2)), -math.sqrt(1 - math.pow(c2, 2))]
        for s2 in s2_values:
            m = math.atan2(py, px)
            n = math.atan2(a4 * s2, a3 + a4 * c2)
            joint2 = m - n
            joint3 = math.atan2(s2, c2) - th3
            joint1 = pz - d1 - d2 - d3 - d4
            joint4 = math.atan2(ny, nx) - joint2 - math.atan2(s2, c2) - th4
            solutions.append([joint1, math.degrees(self.adjust(joint2)),
                              math.degrees(self.adjust(joint3)), math.degrees(self.adjust(joint4))])
        # Select best solution
        best_solution = None
        distance = MAX_DISTANCE
        for solution in solutions:
            # Range
            range_flag = True
            for i in range(self.joint_size):
                upper = self.dh_table["joint%s" % (i + 1)]["upper"]
                lower = self.dh_table["joint%s" % (i + 1)]["lower"]
                if solution[i] < lower or solution[i] > upper:
                    range_flag = False
                    break
            if not range_flag:
                continue

            # Judgment of left and right hand
            if self.handtype == KINEMATIC_HANDTYPE_LEFT:
                if solution[2] + th3 < 0:
                    continue
            elif self.handtype == KINEMATIC_HANDTYPE_RIGHT:
                if solution[2] + th3 > 0:
                    continue
            # Calc distance
            if previews is not None:
                joint_dis = 0.0
                for i in range(self.joint_size):
                    joint_dis += abs(solution[i] - previews[i])
                if joint_dis < distance:
                    best_solution = solution
                    distance = joint_dis
            else:
                return solution
        # Check solution
        if best_solution is None:
            raise ExecuteError(XIMAGING_ERROR_KINEMATIC_NO_SOLUTION,
                               "Point(%s, %s, %s), Euler(%s, %s, %s) "
                               "don't have any solutions in %s kinematics module"
                               % (point.x, point.y, point.z, euler.roll, euler.pitch, euler.yaw, "wswww"))
        return best_solution










        # # Calc joint1
        # z_axis = rotation[2, 3]
        # d1 = self.dh_table["link1"]["d"]
        # joint1 = z_axis - d1
        # # Calc joint2
        # x_axis = rotation[0, 3]
        # y_axis = rotation[1, 3]
        # a1 = self.dh_table["link3"]["a"]
        # a2 = self.dh_table["link4"]["a"]
        # a3 = self.dh_table["link2"]["a"]
        # c2 = ((x_axis-a3)**2 + y_axis**2 - a1**2 - a2**2) / (2 * a1 * a2)
        # s2_values = [math.sqrt(1 - c2 ** 2), -math.sqrt(1 - c2 ** 2)]
        # for s2 in s2_values:
        #     m = math.atan2(y_axis, x_axis-a3)
        #     n = math.atan2(a2*s2, a1+a2*c2)
        #     u = math.degrees(m-n)
        #     if abs(u) > 180:
        #         joint2 = 360 + u
        #     else:
        #         joint2 = u
        #     # Calc joint3
        #     q = math.atan2(s2, c2)
        #     joint3 = math.degrees(q)
        #     # Calc joint4
        #     t = euler.yaw - joint2 - joint3
        #     if abs(t) > 180:
        #         joint4 = 360 + t
        #     else:
        #         joint4 = t
        #     solutions.append([joint1, joint2, joint3, joint4])
        # # Judgment of left and right hand
        # if self.handtype == KINEMATIC_HANDTYPE_RIGHT:
        #     b_solutions = []
        #     for sol in solutions:
        #         if sol[2] < 0:
        #             continue
        #         b_solutions.append(sol)
        #     return b_solutions
        # elif self.handtype == KINEMATIC_HANDTYPE_LEFT:
        #     b_solutions = []
        #     for sol in solutions:
        #         if sol[2] > 0:
        #             continue
        #         b_solutions.append(sol)
        #     return b_solutions
        # else:
        #     b_solutions = solutions
        # # Check solution
        # if not b_solutions:
        #     raise ExecuteError(XIMAGING_ERROR_KINEMATIC_NO_SOLUTION,
        #                        "Point(%s, %s, %s), Euler(%s, %s, %s) don't have any"" solutions in %s kinematics module"
        #                        % (point.x, point.y, point.z, euler.roll, euler.pitch, euler.yaw, "swww"))
        # # Select best solution
        # best_solution = b_solutions
        # distance = MAX_DISTANCE
        # for solution in b_solutions:
        #     joint_dis = 0.0
        #     for i in range(self.joint_size):
        #         joint_dis += abs(solution[i] - previews[i])
        #     if joint_dis < distance:
        #         best_solution = solution
        #         distance = joint_dis
        # return best_solution
