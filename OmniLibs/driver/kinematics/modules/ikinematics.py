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
class IKinematics(object):
    def __init__(self, joint_size, dh_table, handtype=None):
        # Load kinematics param
        self.joint_size = joint_size
        self.dh_table = dh_table
        # Set hand-type
        self.handtype = KINEMATIC_HANDTYPE_FREE
        if handtype is not None:
            self.handtype = handtype
        # Offset
        self.base_offset = numpy.identity(4)
        self.end_offset = numpy.identity(4)
        self.base_offset_inv = numpy.identity(4)
        self.end_offset_inv = numpy.identity(4)

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    @staticmethod
    def adjust(r):
        ar = r
        if ar > math.pi:
            ar -= math.pi * 2
        if ar < -math.pi:
            ar += math.pi * 2
        return ar

    @staticmethod
    def dh_trans(alpha, a, d, theta):
        """
            Return DH matrix base DH params (alpha, a, d, theta)

            :param alpha: Link twist.
            :param a: Link length(x).
            :param d: Link offset(z).
            :param theta: Joint angle.

            :return: DH matrix
        """
        stheta = math.sin(theta)
        ctheta = math.cos(theta)
        salpha = math.sin(alpha)
        calpha = math.cos(alpha)
        # # standard DH model
        # matrix = numpy.array([[ctheta, -stheta * calpha, stheta * salpha, a * ctheta],
        #                       [stheta, ctheta * calpha, -ctheta * salpha, a * stheta],
        #                       [0.0, salpha, calpha, d],
        #                       [0.0, 0.0, 0.0, 1]])
        # modified DH model
        matrix = numpy.array([[ctheta, -stheta, 0.0, a],
                              [stheta * calpha, ctheta * calpha, -salpha, -salpha * d],
                              [stheta * salpha, ctheta * salpha, calpha, calpha * d],
                              [0.0, 0.0, 0.0, 1]])
        return matrix

    # Virtual function
    def forward(self, joints):
        """
            Transfrom joints of robot to position and orientation of robot end

            :param joints: Joint angles.

            :return: Point and Euler
        """
        # Check limit
        for i in range(self.joint_size):
            if self.dh_table["joint%s" % (i + 1)]["lower"] > joints[i] \
                    or joints[i] > self.dh_table["joint%s" % (i + 1)]["upper"]:
                raise AssertError(XIMAGING_ERROR_KINEMATIC_ASSERT, "Joint %s out of range" % (i + 1))

        # Calc base rotation matrix
        rotation = numpy.identity(4)
        joint_cnt = 0
        for i in range(self.joint_size):
            joint_cnt = i + 1
            offset = self.dh_table["joint%s" % joint_cnt]["offset"]
            flip = self.dh_table["joint%s" % joint_cnt]["flip"]
            jtype = str(self.dh_table["joint%s" % joint_cnt]["type"]).upper()
            delta = (joints[i] + offset) * -1 if flip else joints[i] + offset
            if jtype == PRISMATIC:
                theta = math.radians(self.dh_table["link%s" % joint_cnt]["theta"])
                alpha = math.radians(self.dh_table["link%s" % joint_cnt]["alpha"])
                d = self.dh_table["link%s" % joint_cnt]["d"] + delta
                a = self.dh_table["link%s" % joint_cnt]["a"]
            elif jtype == REVOLUTE or jtype == CONTINUOUS:
                theta = math.radians(self.dh_table["link%s" % joint_cnt]["theta"] + delta)
                alpha = math.radians(self.dh_table["link%s" % joint_cnt]["alpha"])
                d = self.dh_table["link%s" % joint_cnt]["d"]
                a = self.dh_table["link%s" % joint_cnt]["a"]
            else:
                raise AssertError(XIMAGING_ERROR_KINEMATIC_ASSERT, "Illegal joint type %s" % jtype)
            matrix = self.dh_trans(alpha, a, d, theta)
            rotation = numpy.dot(rotation, matrix)

        joint_cnt += 1
        if "link%s" % joint_cnt in self.dh_table.keys():
            theta = math.radians(self.dh_table["link%s" % joint_cnt]["theta"])
            alpha = math.radians(self.dh_table["link%s" % joint_cnt]["alpha"])
            d = self.dh_table["link%s" % joint_cnt]["d"]
            a = self.dh_table["link%s" % joint_cnt]["a"]
            matrix = self.dh_trans(alpha, a, d, theta)
            rotation = numpy.dot(rotation, matrix)

        # Calc offset rotation matrix
        rotation = numpy.dot(self.base_offset, rotation)
        rotation = numpy.dot(rotation, self.end_offset)
        # Transfrom to pose
        point = Point3D(rotation[0, 3], rotation[1, 3], rotation[2, 3])
        euler = OrientationMethod.euler_from_matrix(rotation)
        return point, euler

    # Virtual function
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
        pass

    def set_base_offset(self, base_offset):
        """
            Set base offset matrix for kinematics

            :param base_offset: Base offset matrix.

            :return:
        """
        self.base_offset = base_offset
        self.base_offset_inv = numpy.linalg.inv(self.base_offset)

    def set_end_offset(self, end_offset):
        """
            Set end offset matrix for kinematics

            :param end_offset: End offset matrix.

            :return:
        """
        self.end_offset = end_offset
        self.end_offset_inv = numpy.linalg.inv(self.end_offset)

    def set_hand_type(self, handtype):
        """
            Set hand-type for kinematics

            :param handtype: Hand-type.

            :return:
        """
        self.handtype = handtype

    # Add by sjhuang 20240509
    def get_edge_point(self, joints, direction, coordinate_type=COOR_BASE):
        """
            Get work range edge point base on joint angles

            :param joints: Joint angles.
            :param direction: Edge direction.
            :param coordinate_type: Coordinate type

            :return: Point, Euler and Joint
        """
        raise AssertError(XIMAGING_ERROR_KINEMATIC_ASSERT, "No supported")
    # Add by sjhuang 20240509 end

    # Add by sjhuang 20240523
    def get_stepping_point(self, joints, step_point, step_euler, coordinate_type=COOR_BASE):
        """
            Get stepping point base on joints and stepping value

            :param joints: Current joints
            :param step_point: Stepping value.
            :param step_euler: Stepping value.
            :param coordinate_type: Coordinate type

            :return: Point, Euler and Joint
        """
        raise AssertError(XIMAGING_ERROR_KINEMATIC_ASSERT, "No supported")
    # Add by sjhuang 20240523 end
