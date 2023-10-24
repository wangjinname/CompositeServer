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
class XYZ(IKinematics):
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
        """
            Transfrom position and orientation of robot end to joints of robot

            :param point: position of robot end.
            :param euler: orientation of robot end.
            :param previews: base joints of robot.

            :return: joints of robot
        """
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
        # x = a0 + a3 + (d1 + (joint1 + offset1) @ flip1))
        # y = a1 + (d2 + (joint2 + offset2) @ flip2))
        # z = a2 + d0 + (d3 + (joint3 + offset3) @ flip3))
        # Calc joint1
        x_axis = rotation[0, 3]
        a0 = self.dh_table["link0"]["a"]
        a3 = self.dh_table["link3"]["a"]
        d1 = self.dh_table["link1"]["d"]
        offset1 = self.dh_table["joint1"]["offset"]
        flip1 = self.dh_table["joint1"]["flip"]
        joint1 = x_axis - a0 - a3 - d1
        joint1 = -joint1 - offset1 if flip1 else joint1 - offset1
        # Calc joint2
        y_axis = rotation[1, 3]
        a1 = self.dh_table["link1"]["a"]
        d2 = self.dh_table["link2"]["d"]
        offset2 = self.dh_table["joint2"]["offset"]
        flip2 = self.dh_table["joint2"]["flip"]
        joint2 = y_axis - a1 - d2
        joint2 = -joint2 - offset2 if flip2 else joint2 - offset2
        # Calc joint3
        z_axis = rotation[2, 3]
        a2 = self.dh_table["link0"]["a"]
        d0 = self.dh_table["link0"]["d"]
        d3 = self.dh_table["link3"]["d"]
        offset3 = self.dh_table["joint3"]["offset"]
        flip3 = self.dh_table["joint3"]["flip"]
        joint3 = z_axis - a2 - d0 - d3
        joint3 = -joint3 - offset3 if flip3 else joint3 - offset3
        solutions.append([joint1, joint2, joint3])
        # Check solution
        if not solutions:
            raise ExecuteError(XIMAGING_ERROR_KINEMATIC_NO_SOLUTION,
                               "Point(%s, %s, %s), Euler(%s, %s, %s) do not have any solutions in %s kinematics module"
                               % (point.x, point.y, point.z, euler.roll, euler.pitch, euler.yaw, "XYZ"))
        # Select best solution
        best_solution = solutions[0]
        distance = MAX_DISTANCE
        for solution in solutions:
            joint_dis = 0.0
            for i in range(self.joint_size):
                joint_dis += solution[i] - previews[i]
            if joint_dis < distance:
                best_solution = solution
                distance = joint_dis
        return best_solution
