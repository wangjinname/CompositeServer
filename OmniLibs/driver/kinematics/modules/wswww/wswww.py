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
        # Transfrom to offset rotation matrix
        rotation = numpy.array(OrientationMethod.euler_matrix(euler.roll, euler.pitch, euler.yaw))
        rotation[0, 3] = point.x
        rotation[1, 3] = point.y
        rotation[2, 3] = point.z
        # Calc base rotation matrix
        rotation = numpy.dot(self.base_offset_inv, rotation)
        rotation = numpy.dot(rotation, self.end_offset_inv)
        # Calc joint1
        z_axis = rotation[2, 3]
        d1 = self.dh_table["link1"]["d"]
        joint1 = z_axis - d1
        # Calc joint2
        x_axis = rotation[0, 3]
        y_axis = rotation[1, 3]
        a1 = self.dh_table["link3"]["a"]
        a2 = self.dh_table["link4"]["a"]
        a3 = self.dh_table["link2"]["a"]
        c2 = ((x_axis-a3)**2 + y_axis**2 - a1**2 - a2**2) / (2 * a1 * a2)
        s2_values = [math.sqrt(1 - c2 ** 2), -math.sqrt(1 - c2 ** 2)]
        for s2 in s2_values:
            m = math.atan2(y_axis, x_axis-a3)
            n = math.atan2(a2*s2, a1+a2*c2)
            u = math.degrees(m-n)
            if abs(u) > 180:
                joint2 = 360 + u
            else:
                joint2 = u
            # Calc joint3
            q = math.atan2(s2, c2)
            joint3 = math.degrees(q)
            # Calc joint4
            t = euler.yaw - joint2 - joint3
            if abs(t) > 180:
                joint4 = 360 + t
            else:
                joint4 = t
            solutions.append([joint1, joint2, joint3, joint4])
        # Judgment of left and right hand
        if self.handtype == KINEMATIC_HANDTYPE_RIGHT:
            b_solutions = []
            for sol in solutions:
                if sol[2] < 0:
                    continue
                b_solutions.append(sol)
            return b_solutions
        elif self.handtype == KINEMATIC_HANDTYPE_LEFT:
            b_solutions = []
            for sol in solutions:
                if sol[2] > 0:
                    continue
                b_solutions.append(sol)
            return b_solutions
        else:
            b_solutions = solutions
        # Check solution
        if not b_solutions:
            raise ExecuteError(XIMAGING_ERROR_KINEMATIC_NO_SOLUTION,
                               "Point(%s, %s, %s), Euler(%s, %s, %s) don't have any"" solutions in %s kinematics module"
                               % (point.x, point.y, point.z, euler.roll, euler.pitch, euler.yaw, "swww"))
        # Select best solution
        best_solution = b_solutions
        distance = MAX_DISTANCE
        for solution in b_solutions:
            joint_dis = 0.0
            for i in range(self.joint_size):
                joint_dis += abs(solution[i] - previews[i])
            if joint_dis < distance:
                best_solution = solution
                distance = joint_dis
        return best_solution
