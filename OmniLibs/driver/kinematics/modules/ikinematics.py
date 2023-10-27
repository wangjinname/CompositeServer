# Thirdparty
import math
import numpy

# Location
from .defines import *


# /********************************************************************************************************************/
# /**********************************************      IKinematics      ***********************************************/
# /********************************************************************************************************************/
class IKinematics(object):
    def __init__(self, joint_size, dh_table, handtype=None):
        # Load kinematics param
        self.joint_size = joint_size
        self.dh_table = dh_table
        print(self.dh_table)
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

            :param joints: joint angles.

            :return: point and euler
        """
        pass

    # Virtual function
    def inverse(self, point, euler, previews):
        """
            Transfrom position and orientation of robot end to joints of robot

            :param point: position of robot end.
            :param euler: orientation of robot end.
            :param previews: base joints of robot.

            :return: joints of robot
        """
        pass

    def set_base_offset(self, base_offset):
        """
            Set base offset matrix for kinematics

            :param base_offset: base offset matrix.

            :return:
        """
        self.base_offset = base_offset
        self.base_offset_inv = numpy.linalg.inv(self.base_offset)

    def set_end_offset(self, end_offset):
        """
            Set end offset matrix for kinematics

            :param end_offset: end offset matrix.

            :return:
        """
        self.end_offset = end_offset
        self.end_offset_inv = numpy.linalg.inv(self.end_offset)

    def set_hand_type(self, handtype):
        """
            Set hand-type for kinematics

            :param handtype: hand-type.

            :return:
        """
        self.handtype = handtype
