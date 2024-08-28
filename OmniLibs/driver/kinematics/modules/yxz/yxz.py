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
# /*****************************************      XYZ module kinematics      ******************************************/
# /********************************************************************************************************************/
class YXZ(IKinematics):
    def __init__(self, joint_size, dh_table, handtype):
        IKinematics.__init__(self, joint_size, dh_table, handtype)

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def inverse(self, point, euler, previews, handtype_match=True, closer=False):
        """
            Transfrom position and orientation of robot end to joints of robot

            :param point: Position of robot end.
            :param euler: Orientation of robot end.
            :param previews: Base joints of robot.
            :param handtype_match: Matching hand-type of previews
            :param closer: As closer as previews

            :return: Joints of robot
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
        a3 = self.dh_table["link3"]["a"]
        d1 = self.dh_table["link1"]["d"]
        offset1 = self.dh_table["joint1"]["offset"]
        flip1 = self.dh_table["joint1"]["flip"]
        joint1 = x_axis - a3 - d1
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
        d3 = self.dh_table["link3"]["d"]
        offset3 = self.dh_table["joint3"]["offset"]
        flip3 = self.dh_table["joint3"]["flip"]
        joint3 = z_axis - d3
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
