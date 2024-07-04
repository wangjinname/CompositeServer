# -*- coding: utf-8 -*-
# Thirdparty
import copy
import math
import time
import numpy

# Location
from ..defines import *
from ..ikinematics import IKinematics

# Utils
from OmniLibs.utils.error import *
from OmniLibs.utils.unit import *


# /********************************************************************************************************************/
# /****************************************      WSWW module kinematics      ******************************************/
# /********************************************************************************************************************/
class WSWW(IKinematics):
    def __init__(self, joint_size, dh_table, handtype):
        IKinematics.__init__(self, joint_size, dh_table, handtype)

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def inverse(self, point, euler, previews, handtype_match=False):
        # Solutions
        solutions = list()
        if euler.roll != 0.0 or euler.pitch != 0.0:
            raise ExecuteError(XIMAGING_ERROR_KINEMATIC_NO_SOLUTION,
                               "Point(%s, %s, %s), Euler(%s, %s, %s) "
                               "don't have any solutions in %s kinematics module"
                               % (point.x, point.y, point.z, euler.roll, euler.pitch, euler.yaw, "wsw"))
        # Transfrom to offset rotation matrix
        rotation = numpy.array(OrientationMethod.euler_matrix(euler.roll, euler.pitch, euler.yaw))
        rotation[0, 3] = point.x
        rotation[1, 3] = point.y
        rotation[2, 3] = point.z
        # Calc base rotation matrix
        rotation = numpy.dot(self.base_offset_inv, rotation)
        rotation = numpy.dot(rotation, self.end_offset_inv)

        _nx = rotation[0][0]
        _ny = rotation[1][0]

        # a1 = self.dh_table["link1"]["a"]
        a2 = self.dh_table["link2"]["a"]
        a3 = self.dh_table["link3"]["a"]
        a4 = self.dh_table["link4"]["a"]

        d1 = self.dh_table["link1"]["d"]
        d2 = self.dh_table["link2"]["d"]
        d3 = self.dh_table["link3"]["d"]
        d4 = self.dh_table["link4"]["d"]

        # th1 = math.radians(self.dh_table["link1"]["theta"])
        # th2 = math.radians(self.dh_table["link2"]["theta"])
        th3 = math.radians(self.dh_table["link3"]["theta"])
        th4 = math.radians(self.dh_table["link4"]["theta"])

        _px = rotation[0][3]
        _py = rotation[1][3]
        pz = rotation[2][3]

        nx = _nx
        ny = _ny
        px = _px - a2
        py = _py

        # Check handtype
        handtype = KINEMATIC_HANDTYPE_FREE
        if previews[2] + th3 > 0:
            handtype = KINEMATIC_HANDTYPE_LEFT
        if previews[2] + th3 > 0:
            handtype = KINEMATIC_HANDTYPE_LEFT

        # analytical solution
        c2 = (math.pow(px, 2) + math.pow(py, 2) - math.pow(a3, 2) - math.pow(a4, 2)) / (2 * a3 * a4)
        c2_r = 1.0 - math.pow(c2, 2)
        if c2_r < 0.0:
            if c2_r > -EPS:
                temp = 0.0
            else:
                raise ExecuteError(XIMAGING_ERROR_KINEMATIC_NO_SOLUTION,
                                   "Point(%s, %s, %s), Euler(%s, %s, %s) "
                                   "don't have any solutions in %s kinematics module"
                                   % (point.x, point.y, point.z, euler.roll, euler.pitch, euler.yaw, "wsw"))
        s2_values = [math.sqrt(1 - math.pow(c2, 2)), -math.sqrt(1 - math.pow(c2, 2))]
        for s2 in s2_values:
            m = math.atan2(py, px)
            n = math.atan2(a4 * s2, a3 + a4 * c2)
            joint1 = m - n
            joint2 = pz - d1 - d2 - d3 - d4
            joint3 = math.atan2(s2, c2) - th3
            joint4 = math.atan2(ny, nx) - joint1 - math.atan2(s2, c2) - th4
            solutions.append([math.degrees(self.adjust(joint1)), joint2,
                              math.degrees(self.adjust(joint3)), math.degrees(self.adjust(joint4))])
        # Select best solution
        best_solution = None
        distance = MAX_DISTANCE
        for solution in solutions:
            # Range
            range_flag = True
            for i in range(self.joint_size):
                upper = self.dh_table["joint%s" % (i + 1)]["upper"]
                lower = self.dh_table["joint%s" % (i + 1)]["lower"]
                if solution[i] < lower or solution[i] > upper:
                    range_flag = False
                    break
            if not range_flag:
                continue

            # Judgment of left and right hand
            if not handtype_match:
                if self.handtype == KINEMATIC_HANDTYPE_LEFT:
                    if solution[2] + th3 < 0:
                        continue
                elif self.handtype == KINEMATIC_HANDTYPE_RIGHT:
                    if solution[2] + th3 > 0:
                        continue
            else:
                if handtype == KINEMATIC_HANDTYPE_LEFT:
                    if solution[2] + th3 < 0:
                        continue
                elif handtype == KINEMATIC_HANDTYPE_RIGHT:
                    if solution[2] + th3 > 0:
                        continue
            # Calc distance
            if previews is not None:
                joint_dis = 0.0
                for i in range(self.joint_size):
                    joint_dis += abs(solution[i] - previews[i])
                if joint_dis < distance:
                    best_solution = solution
                    distance = joint_dis
            else:
                return solution
        # Check solution
        if best_solution is None:
            raise ExecuteError(XIMAGING_ERROR_KINEMATIC_NO_SOLUTION,
                               "Point(%s, %s, %s), Euler(%s, %s, %s) "
                               "don't have any solutions in %s kinematics module"
                               % (point.x, point.y, point.z, euler.roll, euler.pitch, euler.yaw, "wsw"))
        return best_solution

    # Add by sjhuang 20240523
    def get_edge_point(self, joints, direction, coordinate_type=COOR_BASE):
        """
            Get work range edge point base on joint angles

            :param joints: joint angles.
            :param direction: edge direction.
            :param coordinate_type: Coordinate type

            :return: point and euler
        """
        # Get egde point
        edge_joints = copy.deepcopy(joints)
        if direction == X_FORWARD:
            c_point, c_euler = self.forward(joints)
            last_point = Point3D.fromlist(c_point.tolist())
            new_point = Point3D.fromlist(c_point.tolist())
            while True:
                new_point = Point3D(new_point.x + 30, new_point.y, new_point.z)
                try:
                    self.inverse(new_point, c_euler, edge_joints, handtype_match=True)
                    last_point = Point3D.fromlist(new_point.tolist())
                except ExecuteError:
                    while True:
                        new_point = Point3D(new_point.x - 2, new_point.y, new_point.z)
                        try:
                            self.inverse(new_point, c_euler, edge_joints, handtype_match=True)
                            last_point = Point3D.fromlist(new_point.tolist())
                            break
                        except ExecuteError:
                            time.sleep(0.001)
                            continue
                    break
                time.sleep(0.001)
            point = Point3D.fromlist(last_point.tolist())
            euler = Euler.fromlist(c_euler.degree())
        elif direction == X_REVERSE:
            c_point, c_euler = self.forward(joints)
            last_point = Point3D.fromlist(c_point.tolist())
            new_point = Point3D.fromlist(c_point.tolist())
            while True:
                new_point = Point3D(new_point.x - 30, new_point.y, new_point.z)
                try:
                    self.inverse(new_point, c_euler, edge_joints, handtype_match=True)
                    last_point = Point3D.fromlist(new_point.tolist())
                except ExecuteError:
                    while True:
                        new_point = Point3D(new_point.x + 2, new_point.y, new_point.z)
                        try:
                            self.inverse(new_point, c_euler, edge_joints, handtype_match=True)
                            last_point = Point3D.fromlist(new_point.tolist())
                            break
                        except ExecuteError:
                            time.sleep(0.001)
                            continue
                    break
                time.sleep(0.001)
            point = Point3D.fromlist(last_point.tolist())
            euler = Euler.fromlist(c_euler.degree())
        elif direction == Y_FORWARD:
            c_point, c_euler = self.forward(joints)
            last_point = Point3D.fromlist(c_point.tolist())
            new_point = Point3D.fromlist(c_point.tolist())
            while True:
                new_point = Point3D(new_point.x, new_point.y + 30, new_point.z)
                try:
                    self.inverse(new_point, c_euler, edge_joints, handtype_match=True)
                    last_point = Point3D.fromlist(new_point.tolist())
                except ExecuteError:
                    while True:
                        new_point = Point3D(new_point.x, new_point.y - 2, new_point.z)
                        try:
                            self.inverse(new_point, c_euler, edge_joints, handtype_match=True)
                            last_point = Point3D.fromlist(new_point.tolist())
                            break
                        except ExecuteError:
                            time.sleep(0.001)
                            continue
                    break
                time.sleep(0.001)
            point = Point3D.fromlist(last_point.tolist())
            euler = Euler.fromlist(c_euler.degree())
        elif direction == Y_REVERSE:
            c_point, c_euler = self.forward(joints)
            last_point = Point3D.fromlist(c_point.tolist())
            new_point = Point3D.fromlist(c_point.tolist())
            while True:
                new_point = Point3D(new_point.x, new_point.y - 30, new_point.z)
                try:
                    self.inverse(new_point, c_euler, edge_joints, handtype_match=True)
                    last_point = Point3D.fromlist(new_point.tolist())
                except ExecuteError:
                    while True:
                        new_point = Point3D(new_point.x, new_point.y + 2, new_point.z)
                        try:
                            self.inverse(new_point, c_euler, edge_joints, handtype_match=True)
                            last_point = Point3D.fromlist(new_point.tolist())
                            break
                        except ExecuteError:
                            time.sleep(0.001)
                            continue
                    break
                time.sleep(0.001)
            point = Point3D.fromlist(last_point.tolist())
            euler = Euler.fromlist(c_euler.degree())
        elif direction == Z_FORWARD:
            upper = self.dh_table["joint2"]["upper"]
            edge_joints[1] = upper - 1
            point, euler = self.forward(edge_joints)
        elif direction == Z_REVERSE:
            lower = self.dh_table["joint2"]["lower"]
            edge_joints[1] = lower + 1
            point, euler = self.forward(edge_joints)
        # Orientation tuning not supported in wsw
        elif direction == RX_FORWARD:
            point, euler = self.forward(edge_joints)
        elif direction == RX_REVERSE:
            point, euler = self.forward(edge_joints)
        elif direction == RY_FORWARD:
            point, euler = self.forward(edge_joints)
        elif direction == RY_REVERSE:
            point, euler = self.forward(edge_joints)
        elif direction == RZ_FORWARD:
            point, euler = self.forward(edge_joints)
        elif direction == RZ_REVERSE:
            point, euler = self.forward(edge_joints)
        else:
            raise AssertError(XIMAGING_ERROR_KINEMATIC_ASSERT, "No supported direction")
        return point, euler
    # Add by sjhuang 20240509 end
