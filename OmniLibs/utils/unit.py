# -*- coding: utf-8 -*-
# Thirdparty
import math
import numpy
from numbers import Number
from scipy.spatial.transform import Rotation

# Utils
from OmniLibs.utils.check import CheckTypes
from OmniLibs.utils.error import *


# /********************************************************************************************************************/
# /*************************************************      Tools      **************************************************/
# /********************************************************************************************************************/
def clean_cos(cos_angle):
    return min(1.0, max(cos_angle, -1.0))


# /********************************************************************************************************************/
# /************************************************      Point3D      *************************************************/
# /********************************************************************************************************************/
class Point3D:
    def __init__(self, x, y, z):
        self.x = x
        self.y = y
        self.z = z

    def __add__(self, other):
        if CheckTypes.is_type_of(other, Point3D):
            nx = self.x + other.x
            ny = self.y + other.y
            nz = self.z + other.z
            return Point3D(nx, ny, nz)
        elif CheckTypes.is_list(other):
            if len(other) == 3:
                nx = self.x + other[0]
                ny = self.y + other[1]
                nz = self.z + other[2]
                return Point3D(nx, ny, nz)
            elif len(other) == 2:
                nx = self.x + other[0]
                ny = self.y + other[1]
                nz = self.z
                return Point3D(nx, ny, nz)
            else:
                raise UnitError(XIMAGING_ERROR_UNIT_ADD, "Unexpected summand")
        else:
            raise UnitError(XIMAGING_ERROR_UNIT_ADD, "Unexpected summand")

    def __radd__(self, other):
        if CheckTypes.is_type_of(other, Point3D):
            nx = other.x + self.x
            ny = other.y + self.y
            nz = other.z + self.z
            return Point3D(nx, ny, nz)
        elif CheckTypes.is_list(other):
            if len(other) == 3:
                nx = other[0] + self.x
                ny = other[1] + self.y
                nz = other[2] + self.z
                return Point3D(nx, ny, nz)
            elif len(other) == 2:
                nx = other[0] + self.x
                ny = other[1] + self.y
                nz = self.z
                return Point3D(nx, ny, nz)
            else:
                raise UnitError(XIMAGING_ERROR_UNIT_RADD, "Unexpected addend")
        else:
            raise UnitError(XIMAGING_ERROR_UNIT_RADD, "Unexpected addend")

    def __sub__(self, other):
        if CheckTypes.is_type_of(other, Point3D):
            nx = self.x - other.x
            ny = self.y - other.y
            nz = self.z - other.z
            return Point3D(nx, ny, nz)
        elif CheckTypes.is_list(other):
            if len(other) == 3:
                nx = self.x - other[0]
                ny = self.y - other[1]
                nz = self.z - other[2]
                return Point3D(nx, ny, nz)
            elif len(other) == 2:
                nx = self.x - other[0]
                ny = self.y - other[1]
                nz = self.z
                return Point3D(nx, ny, nz)
            else:
                raise UnitError(XIMAGING_ERROR_UNIT_SUB, "Unexpected minuend")
        else:
            raise UnitError(XIMAGING_ERROR_UNIT_SUB, "Unexpected minuend")

    def __rsub__(self, other):
        if CheckTypes.is_type_of(other, Point3D):
            nx = other.x - self.x
            ny = other.y - self.y
            nz = other.z - self.z
            return Point3D(nx, ny, nz)
        elif CheckTypes.is_list(other):
            if len(other) == 3:
                nx = other[0] - self.x
                ny = other[1] - self.y
                nz = other[2] - self.z
                return Point3D(nx, ny, nz)
            elif len(other) == 2:
                nx = other[0] - self.x
                ny = other[1] - self.y
                nz = self.z
                return Point3D(nx, ny, nz)
            else:
                raise UnitError(XIMAGING_ERROR_UNIT_RSUB, "Unexpected subtrahend")
        else:
            raise UnitError(XIMAGING_ERROR_UNIT_RSUB, "Unexpected subtrahend")

    def __mul__(self, other):
        if CheckTypes.is_type_of(other, Point3D):
            nx = self.y * other.z - self.z * other.y
            ny = self.z * other.x - self.x * other.z
            nz = self.x * other.y - self.y * other.x
            return Point3D(nx, ny, nz)
        elif CheckTypes.is_list(other):
            if len(other) == 3:
                nx = self.y * other[3] - self.z * other[2]
                ny = self.z * other[1] - self.x * other[3]
                nz = self.x * other[2] - self.y * other[1]
                return Point3D(nx, ny, nz)
        elif CheckTypes.is_number(other):
            nx = self.x * other
            ny = self.y * other
            nz = self.z * other
            return Point3D(nx, ny, nz)
        raise UnitError(XIMAGING_ERROR_UNIT_MUL, "Unexpected multiplicand")

    def __rmul__(self, other):
        if CheckTypes.is_list(other):
            if len(other) == 3:
                other = Point3D(other[0], other[1], other[2])

        if CheckTypes.is_number(other):
            nx = self.x * other
            ny = self.y * other
            nz = self.z * other
            return Point3D(nx, ny, nz)

        if CheckTypes.is_type_of(other, Point3D):
            nx = other.y * self.z - other.z * self.y
            ny = other.z * self.x - other.x * self.z
            nz = other.x * self.y - other.y * self.x
            return Point3D(nx, ny, nz)

        raise UnitError(XIMAGING_ERROR_UNIT_RMUL, "Unexpected multiplier")

    def dot(self, other):
        if CheckTypes.is_type_of(other, Point3D):
            return self.x * other.x + self.y * other.y + self.z * other.z
        elif CheckTypes.is_list(other):
            if len(other) == 3:
                return self.x * other[0] + self.y * other[1] + self.z * other[2]

        return UnitError(XIMAGING_ERROR_UNIT_MUL, "Unexpected multiplicand")

    def tolist(self):
        return [self.x, self.y, self.z]

    def module(self):
        return math.sqrt(math.pow(self.x, 2) + math.pow(self.y, 2) + math.pow(self.z, 2))

    def equalize(self):
        mod = self.module()
        if math.fabs(mod) < 1e-6:
            mod = 0
        else:
            mod = 1 / mod
        return Point3D(self.x * mod, self.y * mod, self.z * mod)

    @staticmethod
    def fromlist(plist):
        if CheckTypes.is_list(plist):
            if len(plist) == 3:
                return Point3D(plist[0], plist[1], plist[2])

        raise UnitError(XIMAGING_ERROR_UNIT_FMT, "The point is supposed to be like [x, y, z]")

    @staticmethod
    def distance(p1, p2):
        dp = p1 - p2
        return math.sqrt(math.pow(dp.x, 2) + math.pow(dp.y, 2) + math.pow(dp.z, 2))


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

            :return: Euler
        """
        matrix = numpy.array(matrix)
        rotation_matrix = Rotation.from_matrix(matrix[:3, :3])
        euler = rotation_matrix.as_euler(axes, degrees=True).tolist()
        return Euler(euler[0], euler[1], euler[2])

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
            Return quaternion from rotation matrix [x, y, z, w].

            :return: Quaternion
        """
        matrix = numpy.array(matrix)
        quaternion = Rotation.from_matrix(matrix[:3, :3]).as_quat().tolist()
        return Quaternion(quaternion[0], quaternion[1], quaternion[2], quaternion[3])

    @staticmethod
    def quaternion_matrix(quaternion):
        """
            Return homogeneous rotation matrix from quaternion [x, y, z, w].

            :return: Matrix: [ R P
                               0 1 ]
        """
        rotation_matrix = Rotation.from_quat(quaternion).as_matrix()
        rotation_matrix = numpy.hstack([rotation_matrix, [[0.0], [0.0], [0.0]]])
        rotation_matrix = numpy.vstack([rotation_matrix, [0, 0, 0, 1]])
        return rotation_matrix.tolist()


# /********************************************************************************************************************/
# /*************************************************      Euler      **************************************************/
# /********************************************************************************************************************/
class Euler:
    def __init__(self, roll, pitch, yaw, mode="degree"):
        if "degree" == mode:
            self.roll = roll
            self.pitch = pitch
            self.yaw = yaw
        elif "radian" == mode:
            self.roll = math.degrees(roll)
            self.pitch = math.degrees(pitch)
            self.yaw = math.degrees(yaw)
        else:
            raise UnitError(XIMAGING_ERROR_UNIT_UM, "'degree' or 'radian' is required")

    def __add__(self, other):
        if CheckTypes.is_type_of(other, Euler):
            nroll = self.roll + other.roll
            npitch = self.pitch + other.pitch
            nyaw = self.yaw + other.yaw
            return Euler(nroll, npitch, nyaw)
        elif CheckTypes.is_list_of_numbers(other, 3):
            nroll = self.roll + other[0]
            npitch = self.pitch + other[1]
            nyaw = self.yaw + other[2]
            return Euler(nroll, npitch, nyaw)
        else:
            raise UnitError(XIMAGING_ERROR_UNIT_ADD, "Unexpected summand")

    def __radd__(self, other):
        if CheckTypes.is_type_of(other, Euler):
            nroll = self.roll + other.roll
            npitch = self.pitch + other.pitch
            nyaw = self.yaw + other.yaw
            return Euler(nroll, npitch, nyaw)
        elif CheckTypes.is_list_of_numbers(other, 3):
            nroll = self.roll + other[0]
            npitch = self.pitch + other[1]
            nyaw = self.yaw + other[2]
            return Euler(nroll, npitch, nyaw)
        else:
            raise UnitError(XIMAGING_ERROR_UNIT_RADD, "Unexpected addend")

    def degree(self):
        return [self.roll, self.pitch, self.yaw]

    def radian(self):
        return [math.radians(self.roll), math.radians(self.pitch), math.radians(self.yaw)]

    @staticmethod
    def fromlist(elist, mode="degree"):
        if CheckTypes.is_list_of_numbers(elist, 3):
            return Euler(elist[0], elist[1], elist[2], mode)
        else:
            raise UnitError(XIMAGING_ERROR_UNIT_FMT, "list is required")

    def toQuaternion(self):
        q = OrientationMethod.quaternion_from_matrix(
            OrientationMethod.euler_matrix(math.radians(self.roll),
                                           math.radians(self.pitch),
                                           math.radians(self.yaw)))
        return Quaternion(q[0], q[1], q[2], q[3])

    @staticmethod
    def fromQuaternion(q):
        if CheckTypes.is_type_of(q, Euler):
            return q

        if CheckTypes.is_list_of_numbers(q, 4):
            q = Quaternion(q[0], q[1], q[2], q[3])

        if not CheckTypes.is_type_of(q, Quaternion):
            raise UnitError(XIMAGING_ERROR_UNIT_FMT, "quaternion is required")

        e = OrientationMethod.euler_from_matrix(
            OrientationMethod.quaternion_matrix([q.x, q.y, q.z, q.w]))
        return e


# /********************************************************************************************************************/
# /**********************************************      Quaternion      ************************************************/
# /********************************************************************************************************************/
class Quaternion:

    def __init__(self, x, y, z, w):
        self.x = x
        self.y = y
        self.z = z
        self.w = w

    def __add__(self, other):
        if CheckTypes.is_type_of(other, Quaternion):
            nx = self.x + other.x
            ny = self.y + other.y
            nz = self.z + other.z
            nw = self.w + other.w
            return Quaternion(nx, ny, nz, nw)
        elif CheckTypes.is_list_of_numbers(other, 4):
            nx = self.x + other[0]
            ny = self.y + other[1]
            nz = self.z + other[2]
            nw = self.w + other[3]
            return Quaternion(nx, ny, nz, nw)
        raise UnitError(XIMAGING_ERROR_UNIT_ADD, "Unexpected summand")

    def __radd__(self, other):
        if CheckTypes.is_type_of(other, Quaternion):
            nx = self.x + other.x
            ny = self.y + other.y
            nz = self.z + other.z
            nw = self.w + other.w
            return Quaternion(nx, ny, nz, nw)
        elif CheckTypes.is_list_of_numbers(other, 4):
            nx = self.x + other[0]
            ny = self.y + other[1]
            nz = self.z + other[2]
            nw = self.w + other[3]
            return Quaternion(nx, ny, nz, nw)
        raise UnitError(XIMAGING_ERROR_UNIT_RADD, "Unexpected addend")

    def __sub__(self, other):
        if CheckTypes.is_type_of(other, Quaternion):
            nx = self.x - other.x
            ny = self.y - other.y
            nz = self.z - other.z
            nw = self.w - other.w
            return Quaternion(nx, ny, nz, nw)
        elif CheckTypes.is_list_of_numbers(other, 4):
            nx = self.x - other[0]
            ny = self.y - other[1]
            nz = self.z - other[2]
            nw = self.w - other[3]
            return Quaternion(nx, ny, nz, nw)
        raise UnitError(XIMAGING_ERROR_UNIT_SUB, "Unexpected minuend")

    def __rsub__(self, other):
        if CheckTypes.is_type_of(other, Quaternion):
            nx = other.x - self.x
            ny = other.y - self.y
            nz = other.z - self.z
            nw = other.w - self.w
            return Quaternion(nx, ny, nz, nw)
        elif CheckTypes.is_list_of_numbers(other, 4):
            nx = other[0] - self.x
            ny = other[1] - self.y
            nz = other[2] - self.z
            nw = other[3] - self.w
            return Quaternion(nx, ny, nz, nw)
        raise UnitError(XIMAGING_ERROR_UNIT_RSUB, "Unexpected subtrahend")

    def __mul__(self, other):
        if CheckTypes.is_type_of(other, Quaternion):
            nx = self.y * other.z - self.z * other.y + self.w * other.x + other.w * self.x
            ny = self.z * other.x - self.x * other.z + self.w * other.y + other.w * self.y
            nz = self.x * other.y - self.y * other.x + self.w * other.z + other.w * self.z
            nw = self.w * other.w - self.x * other.x - self.y * other.y - self.z * other.z
            return Quaternion(nx, ny, nz, nw)
        elif CheckTypes.is_list_of_numbers(other, 4):
            nx = self.y * other[0] - self.z * other[1] + self.w * other[0] + other[3] * self.x
            ny = self.z * other[2] - self.x * other[2] + self.w * other[1] + other[3] * self.y
            nz = self.x * other[1] - self.y * other[0] + self.w * other[2] + other[3] * self.z
            nw = self.w * other[3] - self.x * other[0] - self.y * other[1] - self.z * other[0]
            return Quaternion(nx, ny, nz, nw)
        elif CheckTypes.is_number(other):
            nx = self.x * other
            ny = self.y * other
            nz = self.z * other
            nw = self.w * other
            return Quaternion(nx, ny, nz, nw)
        raise UnitError(XIMAGING_ERROR_UNIT_MUL, "Unexpected multiplicand")

    def __rmul__(self, other):
        if CheckTypes.is_number(other):
            other = Quaternion(0, 0, 0, other)
        elif CheckTypes.is_list_of_numbers(other, 4):
            other = Quaternion(other[0], other[1], other[2], other[3])

        if CheckTypes.is_type_of(other, Quaternion):
            nx = other.y * self.z - other.z * self.y + other.w * self.x + self.w * other.x
            ny = other.z * self.x - other.x * self.z + other.w * self.y + self.w * other.y
            nz = other.x * self.y - other.y * self.x + other.w * self.z + self.w * other.z
            nw = other.w * self.w - other.x * self.x - other.y * self.y - other.z * self.z
            return Quaternion(nx, ny, nz, nw)

        raise UnitError(XIMAGING_ERROR_UNIT_RMUL, "Unexpected multiplier")

    def __truediv__(self, divedend):
        if CheckTypes.is_number(divedend):
            if divedend != 0:
                nx = self.x / divedend
                ny = self.y / divedend
                nz = self.z / divedend
                nw = self.w / divedend
                return Quaternion(nx, ny, nz, nw)
            else:
                raise UnitError(XIMAGING_ERROR_UNIT_DIV, "Unexpected Dividend: 0")
        else:
            raise UnitError(XIMAGING_ERROR_UNIT_DIV, "Unexpected Dividend")

    def __pow__(self, power, modulo=None):
        if CheckTypes.is_number(power):
            raise UnitError(XIMAGING_ERROR_UNIT_POW, "Unexpected power")
        theta = math.acos(clean_cos(self.w))
        cospt = math.cos(theta * power)
        sinpt = math.sin(theta * power)
        nq = Quaternion.norm(Quaternion(self.x, self.y, self.z, 0))
        nx = sinpt * nq.x
        ny = sinpt * nq.y
        nz = sinpt * nq.z
        nw = cospt
        return Quaternion(nx, ny, nz, nw)

    def star(self):
        nx = -self.x
        ny = -self.y
        nz = -self.z
        nw = self.w
        return Quaternion(nx, ny, nz, nw)

    def dot(self, other):
        if CheckTypes.is_type_of(other, Quaternion):
            vx = self.x * other.x
            vy = self.y * other.y
            vz = self.z * other.z
            vw = self.w * other.w
            return vw + vx + vy + vz
        elif CheckTypes.is_list_of_numbers(other, 4):
            vx = self.x * other[0]
            vy = self.y * other[1]
            vz = self.z * other[2]
            vw = self.w * other[3]
            return vw + vx + vy + vz
        raise UnitError(XIMAGING_ERROR_UNIT_MUL, "Unexpected multiplicand")

    @staticmethod
    def exp(q):
        if not CheckTypes.is_type_of(q, Quaternion):
            raise UnitError(XIMAGING_ERROR_UNIT_FMT, "quaternion is required")

        if CheckTypes.is_list_of_numbers(q, 4):
            q = Quaternion(q[0], q[1], q[2], q[3])

        nq = Quaternion.norm(Quaternion(q.x, q.y, q.z, 0))
        theta = math.acos(clean_cos(q.w))
        sint = math.sin(theta)
        nx = sint * nq.x
        ny = sint * nq.y
        nz = sint * nq.z
        nw = math.cos(theta * q.w)
        return Quaternion(nx, ny, nz, nw)

    @staticmethod
    def log(q):
        if not CheckTypes.is_type_of(q, Quaternion):
            raise UnitError(XIMAGING_ERROR_UNIT_FMT, "quaternion is required")

        if CheckTypes.is_list_of_numbers(q, 4):
            q = Quaternion(q[0], q[1], q[2], q[3])

        nq = Quaternion.norm(Quaternion(q.x, q.y, q.z, 0))
        theta = math.acos(clean_cos(q.w))
        nx = theta * nq.x
        ny = theta * nq.y
        nz = theta * nq.z
        nw = 0
        return Quaternion(nx, ny, nz, nw)

    @staticmethod
    def norm(q):
        if not CheckTypes.is_type_of(q, Quaternion):
            raise UnitError(XIMAGING_ERROR_UNIT_FMT, "quaternion is required")

        if CheckTypes.is_list_of_numbers(q, 4):
            q = Quaternion(q[0], q[1], q[2], q[3])

        D = math.sqrt(q.dot(q))
        if D == 0:
            return q
        nx = q.x / D
        ny = q.y / D
        nz = q.z / D
        nw = q.w / D
        return Quaternion(nx, ny, nz, nw)

    def tolist(self):
        return [self.x, self.y, self.z, self.w]

    @staticmethod
    def fromlist(qlist):
        if CheckTypes.is_list_of_numbers(qlist, 4):
            return Quaternion(qlist[0], qlist[1], qlist[2], qlist[3])
        else:
            raise UnitError(XIMAGING_ERROR_UNIT_FMT, "list is required")

    def toEuler(self):
        euler = OrientationMethod.euler_from_matrix(
            OrientationMethod.quaternion_matrix([self.x, self.y, self.z, self.w]))
        return euler

    @staticmethod
    def fromEuler(e):
        if CheckTypes.is_type_of(e, Quaternion):
            return e

        if CheckTypes.is_list_of_numbers(e, 3):
            e = Euler(e[0], e[1], e[2])

        if not CheckTypes.is_type_of(e, Euler):
            raise UnitError(XIMAGING_ERROR_UNIT_FMT, "Euler is required")

        q = OrientationMethod.quaternion_from_matrix(
            OrientationMethod.euler_matrix(math.radians(e.roll),
                                           math.radians(e.pitch),
                                           math.radians(e.yaw)))
        return q


if __name__ == "__main__":
    euler = [90.6042843, 0.0197508, -179.7336728]
    matrix = OrientationMethod.euler_matrix(euler[0], euler[1], euler[2])
    print(matrix)
    euler_new = OrientationMethod.euler_from_matrix(matrix)
    print(euler_new.degree())
    quaternion = OrientationMethod.quaternion_from_matrix(matrix)
    print(quaternion.tolist())
    matrix = OrientationMethod.quaternion_matrix(quaternion.tolist())
    print(matrix)
