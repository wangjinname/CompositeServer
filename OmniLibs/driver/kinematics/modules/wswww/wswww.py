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
# /*****************************************      XYZ module kinematics      ******************************************/
# /********************************************************************************************************************/
class WSWWW(IKinematics):
    def __init__(self, joint_size, dh_table, handtype):
        IKinematics.__init__(self, joint_size, dh_table, handtype)

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def forward(self, joints):
        """
            Transfrom joints of robot to position and orientation of robot end

            :param joints: joint angles.

            :return: point and euler
        """
        # Check limit
        for i in range(self.joint_size):
            if self.dh_table["joint%s" % (i + 1)]["lower"] > joints[i] \
                    or joints[i] > self.dh_table["joint%s" % (i + 1)]["upper"]:
                raise AssertError(XIMAGING_ERROR_KINEMATIC_ASSERT, "Joint %s out of range" % (i + 1))

        # Calc base rotation matrix
        rotation = numpy.identity(4)
        joint_cnt = -1
        for key in self.dh_table.keys():
            if "link" in key:
                if joint_cnt >= 0:
                    offset = self.dh_table["joint%s" % (joint_cnt + 1)]["offset"]
                    flip = self.dh_table["joint%s" % (joint_cnt + 1)]["flip"]
                    type = self.dh_table["joint%s" % (joint_cnt + 1)]["type"]
                    delta = (joints[joint_cnt] + offset) * -1 if flip else joints[joint_cnt] + offset
                else:
                    offset = 0.0
                    flip = 0
                    type = 'WRIST'
                    delta = 0.0
                if type == 'SLIDE':
                    theta = math.radians(self.dh_table[key]["theta"])
                    alpha = math.radians(self.dh_table[key]["alpha"])
                    d = self.dh_table[key]["d"] + delta
                    a = self.dh_table[key]["a"]
                else:
                    theta = math.radians(self.dh_table[key]["theta"] + delta)
                    alpha = math.radians(self.dh_table[key]["alpha"])
                    d = self.dh_table[key]["d"]
                    a = self.dh_table[key]["a"]
                matrix = self.dh_trans(alpha, a, d, theta)
                rotation = numpy.dot(rotation, matrix)
                joint_cnt += 1

        # Calc offset rotation matrix
        rotation = numpy.dot(self.base_offset, rotation)
        rotation = numpy.dot(rotation, self.end_offset)
        # Transfrom to pose
        point = Point3D(rotation[0, 3], rotation[1, 3], rotation[2, 3])
        euler = OrientationMethod.euler_from_matrix(rotation)
        return point, euler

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
        # Get joint1
        joint1 = 0.0
        if previews is not None:
            joint1 = math.radians(previews[0])
        rotation_joint1 = numpy.array(OrientationMethod.euler_matrix(0.0, 0.0, -math.degrees(joint1)))
        rotation = numpy.dot(rotation_joint1, rotation)

        _nx = rotation[0][0]
        _ny = rotation[1][0]

        a3 = self.dh_table["link3"]["a"]
        a4 = self.dh_table["link4"]["a"]
        a5 = self.dh_table["link5"]["a"]

        d0 = self.dh_table["link0"]["d"]
        d1 = self.dh_table["link1"]["d"]
        d2 = self.dh_table["link2"]["d"]
        d3 = self.dh_table["link3"]["d"]
        d4 = self.dh_table["link4"]["d"]
        d5 = self.dh_table["link5"]["d"]

        th1 = math.radians(self.dh_table["link1"]["theta"])
        th3 = math.radians(self.dh_table["link3"]["theta"])
        th4 = math.radians(self.dh_table["link4"]["theta"])
        th5 = math.radians(self.dh_table["link5"]["theta"])

        _px = rotation[0][3]
        _py = rotation[1][3]
        pz = rotation[2][3]

        nx = _nx
        ny = _ny
        px = _px - a3
        py = _py
        if th1 != 0.0:
            nx = _nx * math.cos(th1) + _ny * math.sin(th1)
            ny = -_nx * math.sin(th1) + _ny * math.cos(th1)
            px = _px * math.cos(th1) + _py * math.sin(th1) - a3
            py = -_px * math.sin(th1) + _py * math.cos(th1)

        c2 = (math.pow(px, 2) + math.pow(py, 2) - math.pow(a4, 2) - math.pow(a5, 2)) / (2 * a4 * a5)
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
            n = math.atan2(a5 * s2, a4 + a5 * c2)
            joint3 = m - n
            joint4 = math.atan2(s2, c2) - th4
            joint2 = pz - d0 - d1 - d2 - d3 - d4 - d5
            joint5 = math.atan2(ny, nx) - joint3 - math.atan2(s2, c2) - th5
            if joint5 < -math.pi:
                joint5 += math.pi * 2
            if joint5 > math.pi:
                joint5 -= math.pi * 2
            solutions.append([math.degrees(self.adjust(joint1)), joint2, math.degrees(self.adjust(joint3)),
                              math.degrees(self.adjust(joint4)), math.degrees(self.adjust(joint5))])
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
                if solution[3] + th4 < 0:
                    continue
            elif self.handtype == KINEMATIC_HANDTYPE_RIGHT:
                if solution[3] + th4 > 0:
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
