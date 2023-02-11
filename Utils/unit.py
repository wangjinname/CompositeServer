from numbers import Number
import math
import numpy

from error import BaseError

deltaMin = 0.0001

# epsilon for testing whether a number is close to zero
_EPS = numpy.finfo(float).eps * 4.0
# axis sequences for Euler angles
_NEXT_AXIS = [1, 2, 0, 1]
# map axes strings to/from tuples of inner axis, parity, repetition, frame
_AXES2TUPLE = {
    'sxyz': (0, 0, 0, 0), 'sxyx': (0, 0, 1, 0), 'sxzy': (0, 1, 0, 0),
    'sxzx': (0, 1, 1, 0), 'syzx': (1, 0, 0, 0), 'syzy': (1, 0, 1, 0),
    'syxz': (1, 1, 0, 0), 'syxy': (1, 1, 1, 0), 'szxy': (2, 0, 0, 0),
    'szxz': (2, 0, 1, 0), 'szyx': (2, 1, 0, 0), 'szyz': (2, 1, 1, 0),
    'rzyx': (0, 0, 0, 1), 'rxyx': (0, 0, 1, 1), 'ryzx': (0, 1, 0, 1),
    'rxzx': (0, 1, 1, 1), 'rxzy': (1, 0, 0, 1), 'ryzy': (1, 0, 1, 1),
    'rzxy': (1, 1, 0, 1), 'ryxy': (1, 1, 1, 1), 'ryxz': (2, 0, 0, 1),
    'rzxz': (2, 0, 1, 1), 'rxyz': (2, 1, 0, 1), 'rzyz': (2, 1, 1, 1)}
_TUPLE2AXES = dict((v, k) for k, v in _AXES2TUPLE.items())

UNIT_OK            = 0x00000000 # everything is ok(0)
UNIT_ERROR_ADD     = 0x00000001 # Unexpected summand(1)
UNIT_ERROR_RADD    = 0x00000002 # Unexpected addend(2)
UNIT_ERROR_SUB     = 0x00000004 # Unexpected minuend(4)
UNIT_ERROR_RSUB    = 0x00000008 # Unexpected subtrahend(8)
UNIT_ERROR_MUL     = 0x00000010 # Unexpected multiplicand(16)
UNIT_ERROR_RMUL    = 0x00000020 # Unexpected multiplier(32)
UNIT_ERROR_FMT     = 0x00000040 # Format error(64)
UNIT_ERROR_UM      = 0x00000080 # Unexpected mode(128)
UNIT_ERROR_DIV     = 0x00000100 # Unexpected mode(256)
UNIT_ERROR_POW     = 0x00000200 # Unexpected mode(512)

class UnitError(BaseError):
    __qualname__ = 'UnitError'

    def __init__(self, message_code, message_text):
        BaseError.__init__(self, 'UnitError', message_code, message_text)

def clean_cos(cos_angle):
    return min(1.0, max(cos_angle, -1.0))

class Point3D:
    def __init__(self, x, y, z = 0):
        self.x = x
        self.y = y
        self.z = z

    def __add__(self, other):
        if isinstance(other, Point3D):
            nx = self.x + other.x
            ny = self.y + other.y
            nz = self.z + other.z
            return Point3D(nx, ny, nz)
        elif isinstance(other, list):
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
                raise UnitError("C1100", UNIT_ERROR_ADD, "Unexpected summand.")
        else:
            raise UnitError("C1101", UNIT_ERROR_ADD, "Unexpected summand.")

    def __radd__(self, other):
        if isinstance(other, Point3D):
            nx = other.x + self.x
            ny = other.y + self.y
            nz = other.z + self.z
            return Point3D(nx, ny, nz)
        elif isinstance(other, list):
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
                raise UnitError("C1105", UNIT_ERROR_RADD, "Unexpected addend.")
        else:
            raise UnitError("C1106", UNIT_ERROR_RADD, "Unexpected addend.")

    def __sub__(self, other):
        if isinstance(other, Point3D):
            nx = self.x - other.x
            ny = self.y - other.y
            nz = self.z - other.z
            return Point3D(nx, ny, nz)
        elif isinstance(other, list):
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
                raise UnitError("C1110", UNIT_ERROR_SUB, "Unexpected minuend.")
        else:
            raise UnitError("C1111", UNIT_ERROR_SUB, "Unexpected minuend.")

    def __rsub__(self, other):
        if isinstance(other, Point3D):
            nx = other.x - self.x
            ny = other.y - self.y
            nz = other.z - self.z
            return Point3D(nx, ny, nz)
        elif isinstance(other, list):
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
                raise UnitError("C1115", UNIT_ERROR_RSUB, "Unexpected subtrahend.")
        else:
            raise UnitError("C1116", UNIT_ERROR_RSUB, "Unexpected subtrahend.")

    def __mul__(self, other):
        if isinstance(other, Point3D):
            nx = self.y * other.z - self.z * other.y
            ny = self.z * other.x - self.x * other.z
            nz = self.x * other.y - self.y * other.x
            return Point3D(nx, ny, nz)
        elif isinstance(other, list):
            if len(other) == 3:
                nx = self.y * other[3] - self.z * other[2]
                ny = self.z * other[1] - self.x * other[3]
                nz = self.x * other[2] - self.y * other[1]
                return Point3D(nx, ny, nz)
        elif isinstance(other, Number):
            nx = self.x * other
            ny = self.y * other
            nz = self.z * other
            return Point3D(nx, ny, nz)
        raise UnitError("C1120", UNIT_ERROR_MUL, "Unexpected multiplicand.")

    def __rmul__(self, other):
        if isinstance(other, list):
            if len(other) == 3:
                other = Point3D(other[0], other[1], other[2])

        if isinstance(other, Number):
            nx = self.x * other
            ny = self.y * other
            nz = self.z * other
            return Point3D(nx, ny, nz)

        if isinstance(other, Point3D):
            nx = other.y * self.z - other.z * self.y
            ny = other.z * self.x - other.x * self.z
            nz = other.x * self.y - other.y * self.x
            return Point3D(nx, ny, nz)

        raise UnitError("C1125", UNIT_ERROR_RMUL, "Unexpected multiplier.")

    def dot(self, other):
        if isinstance(other, Point3D):
            return self.x * other.x + self.y * other.y + self.z * other.z
        elif isinstance(other, list):
            if len(other) == 3:
                return self.x * other[0] + self.y * other[1] + self.z * other[2]

        return UnitError("C1130", UNIT_ERROR_MUL, "Unexpected multiplicand.")

    def tolist(self):
        return [self.x, self.y, self.z]

    @staticmethod
    def fromlist(plist):
        if isinstance(plist, list):
            if len(plist) == 2:
                return Point3D(plist[0], plist[1])
            elif len(plist) == 3:
                return Point3D(plist[0], plist[1], plist[2])

        raise UnitError("C1135", UNIT_ERROR_FMT, "the point is supposed to be like [x, y] or [x, y, z].")


class OrientationMethod:

    @staticmethod
    def euler_from_matrix(matrix, axes='sxyz'):
        """
            Return Euler angles from rotation matrix for specified axis sequence.
        """

        try:
            firstaxis, parity, repetition, frame = _AXES2TUPLE[axes.lower()]
        except (AttributeError, KeyError):
            _ = _TUPLE2AXES[axes]
            firstaxis, parity, repetition, frame = axes
        i = firstaxis
        j = _NEXT_AXIS[i + parity]
        k = _NEXT_AXIS[i - parity + 1]
        M = numpy.array(matrix, dtype=numpy.float64, copy=False)[:3, :3]
        if repetition:
            sy = math.sqrt(M[i, j] * M[i, j] + M[i, k] * M[i, k])
            if sy > _EPS:
                ax = math.atan2(M[i, j], M[i, k])
                ay = math.atan2(sy, M[i, i])
                az = math.atan2(M[j, i], -M[k, i])
            else:
                ax = math.atan2(-M[j, k], M[j, j])
                ay = math.atan2(sy, M[i, i])
                az = 0.0
        else:
            cy = math.sqrt(M[i, i] * M[i, i] + M[j, i] * M[j, i])
            if cy > _EPS:
                ax = math.atan2(M[k, j], M[k, k])
                ay = math.atan2(-M[k, i], cy)
                az = math.atan2(M[j, i], M[i, i])
            else:
                ax = math.atan2(-M[j, k], M[j, j])
                ay = math.atan2(-M[k, i], cy)
                az = 0.0
        if parity:
            ax, ay, az = -ax, -ay, -az
        if frame:
            ax, az = az, ax
        return Euler(ax, ay, az, mode="radian")

    @staticmethod
    def euler_matrix(ai, aj, ak, axes='sxyz'):
        """
            Return homogeneous rotation matrix from Euler angles and axis sequence.
        """
        try:
            firstaxis, parity, repetition, frame = _AXES2TUPLE[axes]
        except (AttributeError, KeyError):
            _ = _TUPLE2AXES[axes]
            firstaxis, parity, repetition, frame = axes

        i = firstaxis
        j = _NEXT_AXIS[i + parity]
        k = _NEXT_AXIS[i - parity + 1]

        if frame:
            ai, ak = ak, ai
        if parity:
            ai, aj, ak = -ai, -aj, -ak

        si, sj, sk = math.sin(ai), math.sin(aj), math.sin(ak)
        ci, cj, ck = math.cos(ai), math.cos(aj), math.cos(ak)
        cc, cs = ci * ck, ci * sk
        sc, ss = si * ck, si * sk

        M = numpy.identity(4)
        if repetition:
            M[i, i] = cj
            M[i, j] = sj * si
            M[i, k] = sj * ci
            M[j, i] = sj * sk
            M[j, j] = -cj * ss + cc
            M[j, k] = -cj * cs - sc
            M[k, i] = -sj * ck
            M[k, j] = cj * sc + cs
            M[k, k] = cj * cc - ss
        else:
            M[i, i] = cj * ck
            M[i, j] = sj * sc - cs
            M[i, k] = sj * cc + ss
            M[j, i] = cj * sk
            M[j, j] = sj * ss + cc
            M[j, k] = sj * cs - sc
            M[k, i] = -sj
            M[k, j] = cj * si
            M[k, k] = cj * ci
        return M

    @staticmethod
    def quaternion_from_matrix(matrix):
        """
            Return quaternion from rotation matrix.
        """

        q = numpy.empty((4,), dtype=numpy.float64)
        M = numpy.array(matrix, dtype=numpy.float64, copy=False)[:4, :4]
        t = numpy.trace(M)
        if t > M[3, 3]:
            q[3] = t
            q[2] = M[1, 0] - M[0, 1]
            q[1] = M[0, 2] - M[2, 0]
            q[0] = M[2, 1] - M[1, 2]
        else:
            i, j, k = 0, 1, 2
            if M[1, 1] > M[0, 0]:
                i, j, k = 1, 2, 0
            if M[2, 2] > M[i, i]:
                i, j, k = 2, 0, 1
            t = M[i, i] - (M[j, j] + M[k, k]) + M[3, 3]
            q[i] = t
            q[j] = M[i, j] + M[j, i]
            q[k] = M[k, i] + M[i, k]
            q[3] = M[k, j] - M[j, k]
        q *= 0.5 / math.sqrt(t * M[3, 3])
        return Quaternion.fromlist(q.tolist())

    @staticmethod
    def quaternion_matrix(quaternion):
        """
            Return homogeneous rotation matrix from quaternion.
        """

        q = numpy.array(quaternion[:4], dtype=numpy.float64, copy=True)
        nq = numpy.dot(q, q)
        if nq < _EPS:
            return numpy.identity(4)
        q *= math.sqrt(2.0 / nq)
        q = numpy.outer(q, q)
        return numpy.array((
            (1.0 - q[1, 1] - q[2, 2], q[0, 1] - q[2, 3], q[0, 2] + q[1, 3], 0.0),
            (q[0, 1] + q[2, 3], 1.0 - q[0, 0] - q[2, 2], q[1, 2] - q[0, 3], 0.0),
            (q[0, 2] - q[1, 3], q[1, 2] + q[0, 3], 1.0 - q[0, 0] - q[1, 1], 0.0),
            (0.0, 0.0, 0.0, 1.0)
        ), dtype=numpy.float64)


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
            raise UnitError("C1140", UNIT_ERROR_UM, "'degree' or 'radian' is required.")

    def __add__(self, other):
        if isinstance(other, Euler):
            nroll = self.roll + other.roll
            npitch = self.pitch + other.pitch
            nyaw = self.yaw + other.yaw
            return Euler(nroll, npitch, nyaw)
        elif isinstance(other, list) and len(other) == 3:
            nroll = self.roll + other[0]
            npitch = self.pitch + other[1]
            nyaw = self.yaw + other[2]
            return Euler(nroll, npitch, nyaw)
        else:
            raise UnitError("C1145", UNIT_ERROR_ADD, "Unexpected summand.")

    def __radd__(self, other):
        if isinstance(other, Euler):
            nroll = self.roll + other.roll
            npitch = self.pitch + other.pitch
            nyaw = self.yaw + other.yaw
            return Euler(nroll, npitch, nyaw)
        elif isinstance(other, list) and len(other) == 3:
            nroll = self.roll + other[0]
            npitch = self.pitch + other[1]
            nyaw = self.yaw + other[2]
            return Euler(nroll, npitch, nyaw)
        else:
            raise UnitError("C1150", UNIT_ERROR_RADD, "Unexpected addend.")

    def degree(self):
        return [self.roll, self.pitch, self.yaw]

    def radian(self):
        return [math.radians(self.roll), math.radians(self.pitch), math.radians(self.yaw)]

    @staticmethod
    def fromlist(elist, mode="degree"):
        if isinstance(elist, list) and len(elist) == 3:
            return Euler(elist[0], elist[1], elist[2], mode)
        else:
            raise UnitError("C1155", UNIT_ERROR_FMT, "list is required.")

    def toQuaternion(self):
        q = OrientationMethod.quaternion_from_matrix(
            OrientationMethod.euler_matrix(math.radians(self.roll),
                                           math.radians(self.pitch),
                                           math.radians(self.yaw))).tolist()
        return Quaternion(q[0], q[1], q[2], q[3])

    @staticmethod
    def fromQuaternion(q):
        if isinstance(q, Euler):
            return q

        if isinstance(q, list) and len(q) == 4:
            q = Quaternion(q[0], q[1], q[2], q[3])

        if not isinstance(q, Quaternion):
            raise UnitError("C1155", UNIT_ERROR_FMT, "quaternion is required.")

        e = OrientationMethod.euler_from_matrix(
            OrientationMethod.quaternion_matrix([q.w, q.x, q.y, q.z]))
        return e


class Quaternion:

    def __init__(self, x, y, z, w):
        if 1 < w < 1 + deltaMin:
            w = 1
        if -1 - deltaMin < w < -1:
            w = -1

        self.w = w
        self.x = x
        self.y = y
        self.z = z

    def __add__(self, other):
        if isinstance(other, Quaternion):
            nw = self.w + other.w
            nx = self.x + other.x
            ny = self.y + other.y
            nz = self.z + other.z
            return Quaternion(nw, nx, ny, nz)
        elif isinstance(other, list):
            if len(other) == 4:
                nw = self.w + other[0]
                nx = self.x + other[1]
                ny = self.y + other[2]
                nz = self.z + other[3]
                return Quaternion(nw, nx, ny, nz)
        raise UnitError("C1160", UNIT_ERROR_ADD, "Unexpected summand.")

    def __radd__(self, other):
        if isinstance(other, Quaternion):
            nw = self.w + other.w
            nx = self.x + other.x
            ny = self.y + other.y
            nz = self.z + other.z
            return Quaternion(nw, nx, ny, nz)
        elif isinstance(other, list):
            if len(other) == 4:
                nw = self.w + other[0]
                nx = self.x + other[1]
                ny = self.y + other[2]
                nz = self.z + other[3]
                return Quaternion(nw, nx, ny, nz)
        raise UnitError("C1165", UNIT_ERROR_RADD, "Unexpected addend.")

    def __sub__(self, other):
        if isinstance(other, Quaternion):
            nw = self.w - other.w
            nx = self.x - other.x
            ny = self.y - other.y
            nz = self.z - other.z
            return Quaternion(nw, nx, ny, nz)
        elif isinstance(other, list):
            if len(other) == 4:
                nw = self.w - other[0]
                nx = self.x - other[1]
                ny = self.y - other[2]
                nz = self.z - other[3]
                return Quaternion(nw, nx, ny, nz)
        raise UnitError("C1170", UNIT_ERROR_SUB, "Unexpected minuend.")

    def __rsub__(self, other):
        if isinstance(other, Quaternion):
            nw = other.w - self.w
            nx = other.x - self.x
            ny = other.y - self.y
            nz = other.z - self.z
            return Quaternion(nw, nx, ny, nz)
        elif isinstance(other, list):
            if len(other) == 4:
                nw = other[0] - self.w
                nx = other[1] - self.x
                ny = other[2] - self.y
                nz = other[3] - self.z
                return Quaternion(nw, nx, ny, nz)
        raise UnitError("C1175", UNIT_ERROR_RSUB, "Unexpected subtrahend.")

    def __mul__(self, other):
        if isinstance(other, Quaternion):
            nw = self.w * other.w - self.x * other.x - self.y * other.y - self.z * other.z
            nx = self.y * other.z - self.z * other.y + self.w * other.x + other.w * self.x
            ny = self.z * other.x - self.x * other.z + self.w * other.y + other.w * self.y
            nz = self.x * other.y - self.y * other.x + self.w * other.z + other.w * self.z
            return Quaternion(nw, nx, ny, nz)
        elif isinstance(other, list):
            if len(other) == 4:
                nw = self.w * other[0] - self.x * other[1] - self.y * other[2] - self.z * other[3]
                nx = self.y * other[3] - self.z * other[2] + self.w * other[1] + other[0] * self.x
                ny = self.z * other[1] - self.x * other[3] + self.w * other[2] + other[0] * self.y
                nz = self.x * other[2] - self.y * other[1] + self.w * other[3] + other[0] * self.z
                return Quaternion(nw, nx, ny, nz)
        elif isinstance(other, Number):
            nw = self.w * other
            nx = self.x * other
            ny = self.y * other
            nz = self.z * other
            return Quaternion(nw, nx, ny, nz)
        raise UnitError("C1180", UNIT_ERROR_MUL, "Unexpected multiplicand.")

    def __rmul__(self, other):
        if isinstance(other, Number):
            other = Quaternion(other, 0, 0, 0)
        elif isinstance(other, list):
            if len(other) == 4:
                other = Quaternion(other[0], other[1], other[2], other[3])

        if isinstance(other, Quaternion):
            nw = other.w * self.w - other.x * self.x - other.y * self.y - other.z * self.z
            nx = other.y * self.z - other.z * self.y + other.w * self.x + self.w * other.x
            ny = other.z * self.x - other.x * self.z + other.w * self.y + self.w * other.y
            nz = other.x * self.y - other.y * self.x + other.w * self.z + self.w * other.z
            return Quaternion(nw, nx, ny, nz)

        raise UnitError("C1185", UNIT_ERROR_RMUL, "Unexpected multiplier.")

    def __truediv__(self, divedend):
        if isinstance(divedend, Number):
            if divedend != 0:
                nw = self.w / divedend
                nx = self.x / divedend
                ny = self.y / divedend
                nz = self.z / divedend
                return Quaternion(nw, nx, ny, nz)
            else:
                raise UnitError("C1190", UNIT_ERROR_DIV, "Unexpected Dividend: 0.")
        else:
            raise UnitError("C1195", UNIT_ERROR_DIV, "Unexpected Dividend.")

    def __pow__(self, power, modulo=None):
        if not isinstance(power, Number):
            raise UnitError("C1200", UNIT_ERROR_POW, "Unexpected power.")
        theta = math.acos(clean_cos(self.w))
        cospt = math.cos(theta * power)
        sinpt = math.sin(theta * power)
        nq = Quaternion.norm(Quaternion(0, self.x, self.y, self.z))
        nw = cospt
        nx = sinpt * nq.x
        ny = sinpt * nq.y
        nz = sinpt * nq.z
        return Quaternion(nw, nx, ny, nz)

    def star(self):
        nw = self.w
        nx = -self.x
        ny = -self.y
        nz = -self.z
        return Quaternion(nw, nx, ny, nz)

    def dot(self, other):
        if isinstance(other, Quaternion):
            vw = self.w * other.w
            vx = self.x * other.x
            vy = self.y * other.y
            vz = self.z * other.z
            return vw + vx + vy + vz
        elif isinstance(other, list):
            if len(other) == 4:
                vw = self.w * other[0]
                vx = self.x * other[1]
                vy = self.y * other[2]
                vz = self.z * other[3]
                return vw + vx + vy + vz

        raise UnitError("C1205", UNIT_ERROR_MUL, "Unexpected multiplicand.")

    @staticmethod
    def exp(q):
        if isinstance(q, list) and len(q) == 4:
            q = Quaternion(q[0], q[1], q[2], q[3])

        if not isinstance(q, Quaternion):
            raise UnitError("C1210", UNIT_ERROR_FMT, "quaternion is required.")

        nq = Quaternion.norm(Quaternion(0, q.x, q.y, q.z))
        theta = math.acos(clean_cos(q.w))
        sint = math.sin(theta)
        nw = math.cos(theta * q.w)
        nx = sint * nq.x
        ny = sint * nq.y
        nz = sint * nq.z
        return Quaternion(nw, nx, ny, nz)

    @staticmethod
    def log(q):
        if isinstance(q, list) and len(q) == 4:
            q = Quaternion(q[0], q[1], q[2], q[3])

        if not isinstance(q, Quaternion):
            raise UnitError("C1215", UNIT_ERROR_FMT, "quaternion is required.")

        nq = Quaternion.norm(Quaternion(0, q.x, q.y, q.z))
        theta = math.acos(clean_cos(q.w))
        nw = 0
        nx = theta * nq.x
        ny = theta * nq.y
        nz = theta * nq.z
        return Quaternion(nw, nx, ny, nz)

    @staticmethod
    def norm(q):
        if isinstance(q, list) and len(q) == 4:
            q = Quaternion(q[0], q[1], q[2], q[3])

        if not isinstance(q, Quaternion):
            raise UnitError("C1220", UNIT_ERROR_FMT, "quaternion is required.")

        D = math.sqrt(q.dot(q))
        if D == 0:
            return q
        nw = q.w / D
        nx = q.x / D
        ny = q.y / D
        nz = q.z / D
        return Quaternion(nw, nx, ny, nz)

    def tolist(self):
        return [self.w, self.x, self.y, self.z]

    @staticmethod
    def fromlist(qlist):
        if isinstance(qlist, list) and len(qlist) == 4:
            return Quaternion(qlist[0], qlist[1], qlist[2], qlist[3])
        else:
            raise UnitError("C1225", UNIT_ERROR_FMT, "list is required.")

    def toEuler(self):
        euler = OrientationMethod.euler_from_matrix(
            OrientationMethod.quaternion_matrix([self.w, self.x, self.y, self.z]))
        return euler

    @staticmethod
    def fromEuler(e):
        if isinstance(e, Quaternion):
            return e

        if isinstance(e, list) and len(e) == 3:
            e = Euler(e[0], e[1], e[2])

        if not isinstance(e, Euler):
            raise UnitError("C1230", UNIT_ERROR_FMT, "Euler is required.")

        q = OrientationMethod.quaternion_from_matrix(
            OrientationMethod.euler_matrix(math.radians(e.roll),
                                           math.radians(e.pitch),
                                           math.radians(e.yaw))).tolist()
        return q


def unitformat(pt, tf="Quaternion"):
    if len(pt) == 2:
        ### [list, *]
        if isinstance(pt[0], list):
            if len(pt[0]) == 3 or len(pt[0]) == 2:
                point = Point3D.fromlist(pt[0])
            else:
                raise UnitError("C1235", UNIT_ERROR_FMT, "Invalid position format.")
        ### [Point3D, *]
        elif isinstance(pt[0], Point3D):
            point = pt[0]
        else:
            raise UnitError("C1236", UNIT_ERROR_FMT, "Invalid position format.")

        ### [*, list]
        if isinstance(pt[1], list):
            ### [*, [roll, pitch, yaw]]
            if len(pt[1]) == 3:
                quat = Euler.fromlist(pt[1]).toQuaternion()
            ### [*, [qw, qx, qy, qz]]
            elif len(pt[1]) == 4:
                quat = Quaternion.fromlist(pt[1])
            else:
                raise UnitError("C1237", UNIT_ERROR_FMT, "Invalid position format.")
        ### [*, Quaternion]
        elif isinstance(pt[1], Quaternion):
            quat = pt[1]
        ### [*, Euler]
        elif isinstance(pt[1], Euler):
            quat = pt[1].toQuaternion()
        else:
            raise UnitError("C1238", UNIT_ERROR_FMT, "Invalid position format.")

    elif len(pt) == 4:
        ### [list, roll, pitch, yaw]
        if isinstance(pt[0], list):
            if len(pt[0]) == 3 or len(pt[0]) == 2:
                point = Point3D.fromlist(pt[0])
            else:
                raise UnitError("C1238", UNIT_ERROR_FMT, "Invalid position format.")
            quat = Euler(pt[1], pt[2], pt[3]).toQuaternion()
        ### [Point3D, roll, pitch, yaw]
        elif isinstance(pt[0], Point3D):
            point = pt[0]
            quat = Euler(pt[1], pt[2], pt[3]).toQuaternion()
        ### [x, y, z, list]
        elif isinstance(pt[3], list):
            point = Point3D(pt[0], pt[1], pt[2])
            # [x, y, z, [roll, pitch, yaw]]
            if len(pt[3]) == 3:
                quat = Euler.fromlist(pt[3]).toQuaternion()
            # [x, y, z, [qw, qx, qy, qz]]
            elif len(pt[3]) == 4:
                quat = Quaternion.fromlist(pt[3])
            else:
                raise UnitError("C1239", UNIT_ERROR_FMT, "Invalid position format.")
        ### [x, y, z, Quaternion]
        elif isinstance(pt[3], Quaternion):
            point = Point3D(pt[0], pt[1], pt[2])
            quat = pt[3]
        ### [x, y, z, Euler]
        elif isinstance(pt[3], Euler):
            point = Point3D(pt[0], pt[1], pt[2])
            quat = pt[3].toQuaternion()
        else:
            raise UnitError("C1240", UNIT_ERROR_FMT, "Invalid position format.")
    # [*, qw, qx, qy, qz]
    elif len(pt) == 5:
        if isinstance(pt[0], list):
            if len(pt[0]) == 3 or len(pt[0]) == 2:
                point = Point3D.fromlist(pt[0])
                quat = Quaternion(pt[1], pt[2], pt[3], pt[4])
            else:
                raise UnitError("C1241", UNIT_ERROR_FMT, "Invalid position format.")
        elif isinstance(pt[0], Point3D):
            point = pt[0]
            quat = Quaternion(pt[1], pt[2], pt[3], pt[4])
        else:
            raise UnitError("C1242", UNIT_ERROR_FMT, "Invalid position format.")
    # [x, y, z, roll, pitch, yaw]
    elif len(pt) == 6:
        point = Point3D(pt[0], pt[1], pt[2])
        quat = Euler(pt[3], pt[4], pt[5]).toQuaternion()
    # [x, y, z, qw, qx, qy, qz]
    elif len(pt) == 7:
        point = Point3D(pt[0], pt[1], pt[2])
        quat = Quaternion(pt[3], pt[4], pt[5], pt[6])
    else:
        raise UnitError("C1243", UNIT_ERROR_FMT, "Invalid position format.")

    if tf in ['Quaternion', 'quaternion', 'Q', 'q', 'Quat', 'quat']:
        return point, quat

    if tf in ['Euler', 'euler', 'E', 'e']:
        return point, quat.toEuler()

    return point, quat