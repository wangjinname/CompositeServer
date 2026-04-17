import math

import numpy

from OmniLibs.driver.kinematics.modules.defines import KINEMATIC_HANDTYPE_FREE, KINEMATIC_HANDTYPE_LEFT, KINEMATIC_HANDTYPE_RIGHT, MAX_DISTANCE
from OmniLibs.utils.error import ExecuteError, XIMAGING_ERROR_KINEMATIC_NO_SOLUTION
from OmniLibs.utils.unit import OrientationMethod, Point3D, Euler

dh_table = {
    'link1': {'alpha': 0.0, 'a': 0.0, 'd': 222.5, 'theta': 0.0},
    'link2': {'alpha': 0.0, 'a': 0.0, 'd': 0.0, 'theta': 0.0},
    'link3': {'alpha': 0.0, 'a': 165.0, 'd': -74.0, 'theta': 0.0},
    'link4': {'alpha': 0.0, 'a': 325.0, 'd': -78.0, 'theta': 180.0},
    'link5': {'alpha': 0.0, 'a': 275.0, 'd': 0.0, 'theta': 180.0},
    'joint1': {'lower': -359.9, 'upper': 359.9, 'flip': 0, 'offset': 0.0, 'type': 'REVOLUTE'},
    'joint2': {'lower': -0.5, 'upper': 475.0, 'flip': 0, 'offset': 0.0, 'type': 'PRISMATIC'},
    'joint3': {'lower': -115.0, 'upper': 115.0, 'flip': 0, 'offset': 0.0, 'type': 'REVOLUTE'},
    'joint4': {'lower': -179.9, 'upper': 179.9, 'flip': 0, 'offset': 0.0, 'type': 'REVOLUTE'},
    'joint5': {'lower': -359.9, 'upper': 359.9, 'flip': 0, 'offset': 0.0, 'type': 'REVOLUTE'}
}

EPS = 0.0001

# inverse

def adjust(r):
    ar = r
    if ar > math.pi:
        ar -= math.pi * 2
    if ar < -math.pi:
        ar += math.pi * 2
    return ar

def inverse(point, euler, previews, handtype_match=True, closer=False):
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
     if euler.roll != 0.0 or euler.pitch != 0.0:
         print("不支持的姿态")
         return
     # Transfrom to offset rotation matrix
     rotation = numpy.array(OrientationMethod.euler_matrix(euler.roll, euler.pitch, euler.yaw))
     rotation[0, 3] = point.x
     rotation[1, 3] = point.y
     rotation[2, 3] = point.z
     # Calc base rotation matrix

     # Get DH table variables
     a3 = dh_table["link3"]["a"]
     a4 = dh_table["link4"]["a"]
     a5 = dh_table["link5"]["a"]

     d1 = dh_table["link1"]["d"]
     d3 = dh_table["link3"]["d"]
     d4 = dh_table["link4"]["d"]

     joint1 = dh_table["link1"]["theta"]
     th4 = math.radians(dh_table["link4"]["theta"])


     new_joints = [0, 0, 0, 0, 0]
     if previews is not None:
         joint1 += previews[0]
     rotation_joint1 = numpy.array(OrientationMethod.euler_matrix(0.0, 0.0, -joint1))
     rotation = numpy.dot(rotation_joint1, rotation)

     _px = rotation[0][3]
     _py = rotation[1][3]

     px = _px - a3
     py = _py
     # print("px: {0}  py:{1}".format(px, py))

     # Check handtype
     handtype = KINEMATIC_HANDTYPE_FREE
     if previews[3] != 0.0:
         handtype_define = adjust(math.radians(previews[3]) - th4)
         if handtype_define < 0:
             handtype = KINEMATIC_HANDTYPE_LEFT
             # print("左手")
         if handtype_define > 0:
             handtype = KINEMATIC_HANDTYPE_RIGHT
             # print("右手")

     new_joints[0] = joint1
     new_joints[1] = point.z - d4 - d3 - d1
     a45_2 = math.pow(px, 2) + math.pow(py, 2)
     a45 = math.sqrt(a45_2)
     if a45 > a4 + a5:
         raise ExecuteError(XIMAGING_ERROR_KINEMATIC_NO_SOLUTION, "The position is unreachable")
     cos_r2 = (math.pow(a4, 2) + a45_2 - math.pow(a5, 2)) / (2 * a4 * a45)
     r2 = abs(math.degrees(math.acos(cos_r2)))
     # print("r2 : ", r2)
     r1 = abs(math.degrees(math.atan(py / px)))
     # print("r1 : ", r1)
     if handtype == KINEMATIC_HANDTYPE_RIGHT:
         if py < 0:
             joint3 = 0 - (r1 + r2)
         else:
             joint3 = 0 - (r2 - r1)
     else:
         if py > 0:
             joint3 = r1 + r2
         else:
             joint3 = r2 - r1
     new_joints[2] = joint3

     cos4 = (math.pow(a4, 2) + math.pow(a5, 2) - a45_2) / (2 * a4 * a5)
     new_joints[3] = math.degrees(math.acos(cos4))
     if previews[3] * new_joints[3] < 0:
         new_joints[3] = -1 * new_joints[3]

     r14 = new_joints[0] + new_joints[2] + new_joints[3]
     r5 = euler.yaw - r14
     if r5 - previews[4] >= 180:
         new_joints[4] = r5 - 360
     elif previews[4] - r5 >= 180:
         new_joints[4] = r5 + 360
     else:
         new_joints[4] = r5

     return new_joints



# point = Point3D(482.7857227108892, 55.225698225874034, 297.581)
# euler = Euler(0.0, 0.0, -22.484208127523267)
# previews = [11.462860107421875, 227.08100000000002, -57.78145677611684, -64.24844165561575, 88.08283021654718]
# print("inverse 参考:  [11.462860107421875, 227.08100000000002, -57.78090668329394, -64.25026985225087, 88.08410830059964]")

point = Point3D(528.74, -384.07000000000005, 365.0)
euler = Euler(0.0, 0.0, -45.89999999999999)
previews = [-31.251983642578125, 289.733, 20.7684326171875, 101.97750854492188, 213.60653686523438]

ret = inverse(point, euler, previews)
print("inverse ret: ", ret)
