# -*- coding: utf-8 -*-
# Thirdparty
import numpy
from scipy.spatial.transform import Rotation


# /********************************************************************************************************************/
# /*******************************************      OrientationMethod      ********************************************/
# /********************************************************************************************************************/
class OrientationMethod:

    @staticmethod
    def euler_from_matrix(matrix, axes='xyz'):
        """
            Return Euler angles from rotation matrix for specified axis sequence.
            Matrix: [ R P
                      0 1 ]

            :return: Euler (roll, pitch, yaw)
        """
        matrix = numpy.array(matrix)
        rotation_matrix = Rotation.from_matrix(matrix[:3, :3])
        euler = rotation_matrix.as_euler(axes, degrees=True).tolist()
        return euler

    @staticmethod
    def euler_matrix(roll, pitch, yaw, axes='xyz'):
        """
            Return homogeneous rotation matrix from Euler angles and axis sequence.

            :return: Matrix: [ R P
                               0 1 ]
        """
        rotation_matrix = Rotation.from_euler(axes, [roll, pitch, yaw], degrees=True).as_matrix()
        rotation_matrix = numpy.hstack([rotation_matrix, [[0.0], [0.0], [0.0]]])
        rotation_matrix = numpy.vstack([rotation_matrix, [0, 0, 0, 1]])
        return rotation_matrix.tolist()

    @staticmethod
    def quaternion_from_matrix(matrix):
        """
            Return quaternion from rotation matrix.

            :return: Quaternion [w, x, y, z]
        """
        matrix = numpy.array(matrix)
        quaternion = Rotation.from_matrix(matrix[:3, :3]).as_quat().tolist()
        return [quaternion[3], quaternion[0], quaternion[1], quaternion[2]]

    @staticmethod
    def quaternion_matrix(quaternion):
        """
            Return homogeneous rotation matrix from quaternion [w, x, y, z].

            :return: Matrix: [ R P
                               0 1 ]
        """
        quaternion = [quaternion[1], quaternion[2], quaternion[3], quaternion[0]]
        rotation_matrix = Rotation.from_quat(quaternion).as_matrix()
        rotation_matrix = numpy.hstack([rotation_matrix, [[0.0], [0.0], [0.0]]])
        rotation_matrix = numpy.vstack([rotation_matrix, [0, 0, 0, 1]])
        return rotation_matrix.tolist()
