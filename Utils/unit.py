from scipy.spatial.transform import Rotation as R


class OrientationMethod:
    @staticmethod
    def euler_from_matrix(matrix, axes='xyz'):
        """
            Return Euler angles from rotation matrix for specified axis sequence.
            :return Rz, Ry, Rx (Yaw, Pitch, Roll)
        """
        rotation_matrix = R.from_matrix(matrix)
        return rotation_matrix.as_euler(axes, degrees=True).tolist()

    @staticmethod
    def euler_matrix(roll, pitch, yaw, axes='xyz'):
        """
            Return homogeneous rotation matrix from Euler angles and axis sequence.
        """
        rotation_matrix = R.from_euler(axes, [roll, pitch, yaw], degrees=True)
        return rotation_matrix.as_matrix().tolist()

    @staticmethod
    def quaternion_from_matrix(matrix):
        """
            Return quaternion from rotation matrix [x, y, z, w].
        """
        rotation_matrix = R.from_matrix(matrix)
        return rotation_matrix.as_quat().tolist()

    @staticmethod
    def quaternion_matrix(quaternion):
        """
            Return homogeneous rotation matrix from quaternion [x, y, z, w].
        """
        rotation_matrix = R.from_quat(quaternion)
        return rotation_matrix.as_matrix().tolist()


# if __name__ == "__main__":
#     quater = [-0.526, -0.740, -0.411, -0.088]
#     matrix = OrientationMethod.quaternion_matrix([quater[1], quater[2], quater[3], quater[0]])
#     print(matrix)
#     euler = OrientationMethod.euler_from_matrix(matrix)
#     print(euler)








