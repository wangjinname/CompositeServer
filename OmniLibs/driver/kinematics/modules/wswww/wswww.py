# -*- coding: utf-8 -*-
# Thirdparty
import math
import numpy
import copy
import time

# Location
from ..defines import *
from ..ikinematics import IKinematics

# Utils
from OmniLibs.utils.error import *
from OmniLibs.utils.unit import *


# /********************************************************************************************************************/
# /****************************************      WSWWW module kinematics      *****************************************/
# /********************************************************************************************************************/
class WSWWW(IKinematics):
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
        solutions = list()
        if euler.roll != 0.0 or euler.pitch != 0.0:
            raise ExecuteError(XIMAGING_ERROR_KINEMATIC_NO_SOLUTION,
                               "Point(%s, %s, %s), Euler(%s, %s, %s) "
                               "don't have any solutions in %s kinematics module"
                               % (point.x, point.y, point.z, euler.roll, euler.pitch, euler.yaw, "wswww"))
        # Transfrom to offset rotation matrix
        rotation = numpy.array(OrientationMethod.euler_matrix(euler.roll, euler.pitch, euler.yaw))
        rotation[0, 3] = point.x
        rotation[1, 3] = point.y
        rotation[2, 3] = point.z
        # Calc base rotation matrix
        rotation = numpy.dot(self.base_offset_inv, rotation)
        rotation = numpy.dot(rotation, self.end_offset_inv)

        # Get DH table variables
        a3 = self.dh_table["link3"]["a"]
        a4 = self.dh_table["link4"]["a"]
        a5 = self.dh_table["link5"]["a"]

        d1 = self.dh_table["link1"]["d"]
        d2 = self.dh_table["link2"]["d"]
        d3 = self.dh_table["link3"]["d"]
        d4 = self.dh_table["link4"]["d"]
        d5 = self.dh_table["link5"]["d"]

        th1 = math.radians(self.dh_table["link1"]["theta"])
        th3 = math.radians(self.dh_table["link3"]["theta"])
        th4 = math.radians(self.dh_table["link4"]["theta"])
        th5 = math.radians(self.dh_table["link5"]["theta"])

        upper5 = self.dh_table["joint5"]["upper"]
        lower5 = self.dh_table["joint5"]["lower"]

        # Get joint1
        joint1 = th1
        if previews is not None:
            joint1 += previews[0]
        rotation_joint1 = numpy.array(OrientationMethod.euler_matrix(0.0, 0.0, -joint1))
        rotation = numpy.dot(rotation_joint1, rotation)

        _nx = rotation[0][0]
        _ny = rotation[1][0]

        _px = rotation[0][3]
        _py = rotation[1][3]
        pz = rotation[2][3]

        nx = _nx
        ny = _ny
        px = _px - a3
        py = _py

        # Check handtype
        handtype = KINEMATIC_HANDTYPE_FREE
        if previews[3] != 0.0:
            handtype_define = self.adjust(math.radians(previews[3]) - th4)
            if handtype_define < 0:
                handtype = KINEMATIC_HANDTYPE_LEFT
            if handtype_define > 0:
                handtype = KINEMATIC_HANDTYPE_RIGHT

        c2 = (math.pow(px, 2) + math.pow(py, 2) - math.pow(a4, 2) - math.pow(a5, 2)) / (2 * a4 * a5)
        c2_r = 1.0 - math.pow(c2, 2)
        if c2_r < 0.0:
            if c2_r > -EPS:
                c2_r = 0.0
            else:
                raise ExecuteError(XIMAGING_ERROR_KINEMATIC_NO_SOLUTION,
                                   "Point(%s, %s, %s), Euler(%s, %s, %s) "
                                   "don't have any solutions in %s kinematics module"
                                   % (point.x, point.y, point.z, euler.roll, euler.pitch, euler.yaw, "wswww"))
        s2_values = [math.sqrt(c2_r), -math.sqrt(c2_r)]
        for s2 in s2_values:
            m = math.atan2(py, px)
            n = math.atan2(a5 * s2, a4 + a5 * c2)
            joint3 = m - n
            joint4 = math.atan2(s2, c2) - th4
            joint2 = pz - d1 - d2 - d3 - d4 - d5
            joint5 = math.atan2(ny, nx) - joint3 - math.atan2(s2, c2) - th5
            joint5 = self.adjust(joint5)
            solutions.append([joint1, joint2, math.degrees(self.adjust(joint3)),
                              math.degrees(self.adjust(joint4)), math.degrees(joint5)])
            # 拓展末端轴工作空间
            # 正极限
            for i in range(int(math.radians(upper5) / math.pi)):
                joint5_offset = joint5 + math.pi * 2 * (i + 1)
                solutions.append([joint1, joint2, math.degrees(self.adjust(joint3)),
                                  math.degrees(self.adjust(joint4)), math.degrees(joint5_offset)])
            # 负极限
            for i in range(int(math.radians(lower5) / -math.pi)):
                joint5_offset = joint5 - math.pi * 2 * (i + 1)
                solutions.append([joint1, joint2, math.degrees(self.adjust(joint3)),
                                  math.degrees(self.adjust(joint4)), math.degrees(joint5_offset)])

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
                handtype_judge = self.adjust(math.radians(solution[3]) - th4)
                if self.handtype == KINEMATIC_HANDTYPE_LEFT:
                    if handtype_judge > 0:
                        continue
                elif self.handtype == KINEMATIC_HANDTYPE_RIGHT:
                    if handtype_judge < 0:
                        continue
            else:
                handtype_judge = self.adjust(math.radians(solution[3]) - th4)
                if handtype == KINEMATIC_HANDTYPE_LEFT:
                    if handtype_judge > 0:
                        continue
                elif handtype == KINEMATIC_HANDTYPE_RIGHT:
                    if handtype_judge < 0:
                        continue

            if closer and (previews[4] - solution[4] > upper5 * 0.8 or previews[4] - solution[4] < lower5 * 0.8):
                # if solution[4] * previews[4] < 0:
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
                               % (point.x, point.y, point.z, euler.roll, euler.pitch, euler.yaw, "wswww"))
        return best_solution

    def inverse2(self, point, euler, previews, handtype_match=True, closer=False):
        if euler.roll != 0.0 or euler.pitch != 0.0:
            raise ExecuteError(XIMAGING_ERROR_KINEMATIC_NO_SOLUTION,
                               "Point(%s, %s, %s), Euler(%s, %s, %s) "
                               "don't have any solutions in %s kinematics module"
                               % (point.x, point.y, point.z, euler.roll, euler.pitch, euler.yaw, "wswww"))
        # Transfrom to offset rotation matrix
        rotation = numpy.array(OrientationMethod.euler_matrix(euler.roll, euler.pitch, euler.yaw))
        rotation[0, 3] = point.x
        rotation[1, 3] = point.y
        rotation[2, 3] = point.z
        # Calc base rotation matrix

        # Get DH table variables
        a3 = self.dh_table["link3"]["a"]
        a4 = self.dh_table["link4"]["a"]
        a5 = self.dh_table["link5"]["a"]

        d1 = self.dh_table["link1"]["d"]
        d3 = self.dh_table["link3"]["d"]
        d4 = self.dh_table["link4"]["d"]

        joint1 = self.dh_table["link1"]["theta"]
        th4 = math.radians(self.dh_table["link4"]["theta"])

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
            handtype_define = self.adjust(math.radians(previews[3]) - th4)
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

    # Add by sjhuang 20240523
    def get_edge_point(self, joints, direction, coordinate_type=COOR_BASE):
        """
            Get work range edge point base on joint angles

            :param joints: Joint angles.
            :param direction: Edge direction.
            :param coordinate_type: Coordinate type

            :return: Point, Euler and Joint
        """
        # Get edge point
        edge_joints = copy.deepcopy(joints)
        if direction == X_FORWARD:
            point, euler, edge_joints = self.__calc_edge(copy.deepcopy(joints), 30, 0, 0, -15, coordinate_type)
        elif direction == X_REVERSE:
            point, euler, edge_joints = self.__calc_edge(copy.deepcopy(joints), -30, 0, 0, -15, coordinate_type)
        elif direction == Y_FORWARD:
            point, euler, edge_joints = self.__calc_edge(copy.deepcopy(joints), 0, 30, 0, -15, coordinate_type)
        elif direction == Y_REVERSE:
            point, euler, edge_joints = self.__calc_edge(copy.deepcopy(joints), 0, -30, 0, -15, coordinate_type)
        elif direction == Z_FORWARD:
            upper = self.dh_table["joint2"]["upper"]
            edge_joints[1] = upper - 1
            point, euler = self.forward(edge_joints)
        elif direction == Z_REVERSE:
            lower = self.dh_table["joint2"]["lower"]
            edge_joints[1] = lower + 1
            point, euler = self.forward(edge_joints)
        elif direction == RX_FORWARD:
            point, euler = self.forward(edge_joints)
        elif direction == RX_REVERSE:
            point, euler = self.forward(edge_joints)
        elif direction == RY_FORWARD:
            point, euler = self.forward(edge_joints)
        elif direction == RY_REVERSE:
            point, euler = self.forward(edge_joints)
        elif direction == RZ_FORWARD:
            point, euler, edge_joints = self.__calc_ori_edge(copy.deepcopy(joints), 0, 0, 10, -3, coordinate_type)
        elif direction == RZ_REVERSE:
            point, euler, edge_joints = self.__calc_ori_edge(copy.deepcopy(joints), 0, 0, -10, -3, coordinate_type)
        else:
            raise AssertError(XIMAGING_ERROR_KINEMATIC_ASSERT, "No supported direction")
        return point, euler, edge_joints
    # Add by sjhuang 20240523 end

    def __calc_edge(self, joints, x_offset, y_offset, z_offset, ratio, coordinate_type):
        """
            Calc work range edge point base on joint angles

            :param joints: Joint angles.
            :param x_offset: X position offset.
            :param y_offset: Y position offset.
            :param z_offset: Z position offset.
            :param ratio: Offset ratio
            :param coordinate_type: Coordinate type

            :return: Point, Euler and Joint
        """
        edge_joints = copy.deepcopy(joints)
        c_point, c_euler = self.forward(joints)
        last_point = Point3D.fromlist(c_point.tolist())
        new_point = Point3D.fromlist(c_point.tolist())
        while True:
            if coordinate_type == COOR_TOOL:
                # Base Matrix
                base_matrix = numpy.array(OrientationMethod.euler_matrix(c_euler.roll, c_euler.pitch, c_euler.yaw))
                base_matrix[0, 3] = new_point.x
                base_matrix[1, 3] = new_point.y
                base_matrix[2, 3] = new_point.z
                # Offset Matrix
                offset_matrix = numpy.array(OrientationMethod.euler_matrix(0, 0, 0))
                offset_matrix[0, 3] = x_offset
                offset_matrix[1, 3] = y_offset
                offset_matrix[2, 3] = z_offset
                new_matrix = numpy.dot(base_matrix, offset_matrix)
                new_point = Point3D(new_matrix[0, 3], new_matrix[1, 3], new_matrix[2, 3])
            else:
                new_point = Point3D(new_point.x + x_offset,
                                    new_point.y + y_offset,
                                    new_point.z + z_offset)
            try:
                edge_joints = self.inverse(new_point, c_euler, edge_joints, closer=True)
                last_point = Point3D.fromlist(new_point.tolist())
            except ExecuteError:
                while True:
                    if coordinate_type == COOR_TOOL:
                        # Base Matrix
                        base_matrix = numpy.array(
                            OrientationMethod.euler_matrix(c_euler.roll, c_euler.pitch, c_euler.yaw))
                        base_matrix[0, 3] = new_point.x
                        base_matrix[1, 3] = new_point.y
                        base_matrix[2, 3] = new_point.z
                        # Offset Matrix
                        offset_matrix = numpy.array(OrientationMethod.euler_matrix(0, 0, 0))
                        offset_matrix[0, 3] = x_offset / ratio
                        offset_matrix[1, 3] = y_offset / ratio
                        offset_matrix[2, 3] = z_offset / ratio
                        new_matrix = numpy.dot(base_matrix, offset_matrix)
                        new_point = Point3D(new_matrix[0, 3], new_matrix[1, 3], new_matrix[2, 3])
                    else:
                        new_point = Point3D(new_point.x + x_offset / ratio,
                                            new_point.y + y_offset / ratio,
                                            new_point.z + z_offset / ratio)
                    try:
                        edge_joints = self.inverse(new_point, c_euler, edge_joints, closer=True)
                        last_point = Point3D.fromlist(new_point.tolist())
                        break
                    except ExecuteError:
                        time.sleep(0.001)
                        continue
                break
            time.sleep(0.001)
        point = Point3D.fromlist(last_point.tolist())
        euler = Euler.fromlist(c_euler.degree())
        return point, euler, edge_joints

    def __calc_ori_edge(self, joints, rx_offset, ry_offset, rz_offset, ratio, coordinate_type):
        """
            Calc work range edge point base on joint angles

            :param joints: Joint angles.
            :param rx_offset: X Orientation offset.
            :param ry_offset: Y Orientation offset.
            :param rz_offset: Z Orientation offset.
            :param ratio: Offset ratio
            :param coordinate_type: Coordinate type

            :return: Point, Euler and Joint
        """
        edge_joints = copy.deepcopy(joints)
        c_point, c_euler = self.forward(joints)
        last_euler = Euler.fromlist(c_euler.degree())
        new_euler = Euler.fromlist(c_euler.degree())
        while True:
            if coordinate_type == COOR_TOOL:
                # Base Matrix
                base_matrix = numpy.array(OrientationMethod.euler_matrix(new_euler.roll,
                                                                         new_euler.pitch,
                                                                         new_euler.yaw))
                # Offset Matrix
                offset_matrix = numpy.array(OrientationMethod.euler_matrix(rx_offset, ry_offset, rz_offset))
                new_matrix = numpy.dot(base_matrix, offset_matrix)
                new_euler = OrientationMethod.euler_from_matrix(new_matrix)
            else:
                # Base Matrix
                base_matrix = numpy.array(OrientationMethod.euler_matrix(new_euler.roll,
                                                                         new_euler.pitch,
                                                                         new_euler.yaw))
                # Offset Matrix
                offset_matrix = numpy.array(OrientationMethod.euler_matrix(rx_offset, ry_offset, rz_offset))
                new_matrix = numpy.dot(offset_matrix, base_matrix)
                new_euler = OrientationMethod.euler_from_matrix(new_matrix)

            try:
                edge_joints = self.inverse(c_point, new_euler, edge_joints, closer=True)
                last_euler = Euler.fromlist(new_euler.degree())
            except ExecuteError:
                while True:
                    if coordinate_type == COOR_TOOL:
                        # Base Matrix
                        base_matrix = numpy.array(OrientationMethod.euler_matrix(new_euler.roll,
                                                                                 new_euler.pitch,
                                                                                 new_euler.yaw))
                        # Offset Matrix
                        offset_matrix = numpy.array(OrientationMethod.euler_matrix(rx_offset / ratio,
                                                                                   ry_offset / ratio,
                                                                                   rz_offset / ratio))
                        new_matrix = numpy.dot(base_matrix, offset_matrix)
                        new_euler = OrientationMethod.euler_from_matrix(new_matrix)
                    else:
                        # Base Matrix
                        base_matrix = numpy.array(OrientationMethod.euler_matrix(new_euler.roll,
                                                                                 new_euler.pitch,
                                                                                 new_euler.yaw))
                        # Offset Matrix
                        offset_matrix = numpy.array(OrientationMethod.euler_matrix(rx_offset / ratio,
                                                                                   ry_offset / ratio,
                                                                                   rz_offset / ratio))
                        new_matrix = numpy.dot(offset_matrix, base_matrix)
                        new_euler = OrientationMethod.euler_from_matrix(new_matrix)

                    try:
                        edge_joints = self.inverse(c_point, new_euler, edge_joints, closer=True)
                        last_euler = Euler.fromlist(new_euler.degree())
                        break
                    except ExecuteError:
                        time.sleep(0.001)
                        continue
                break
            time.sleep(0.001)
        point = Point3D.fromlist(c_point.tolist())
        euler = Euler.fromlist(last_euler.degree())
        return point, euler, edge_joints

    # Add by sjhuang 20240523
    def get_stepping_point(self, joints, step_point, step_euler, coordinate_type=COOR_BASE):
        """
            Get stepping point base on joints and stepping value

            :param joints: Current joints
            :param step_point: Stepping position value.
            :param step_euler: Stepping orientation value.
            :param coordinate_type: Coordinate type

            :return: Point, Euler and Joint
        """
        base_point, base_euler = self.forward(joints)
        # 位置步进
        if step_point.module() > EPS:
            # Base Matrix
            base_matrix = numpy.array(OrientationMethod.euler_matrix(base_euler.roll,
                                                                     base_euler.pitch,
                                                                     base_euler.yaw))
            base_matrix[0, 3] = base_point.x
            base_matrix[1, 3] = base_point.y
            base_matrix[2, 3] = base_point.z
            # Stepping Matrix
            stepping_matrix = numpy.array(OrientationMethod.euler_matrix(step_euler.roll,
                                                                         step_euler.pitch,
                                                                         step_euler.yaw))
            stepping_matrix[0, 3] = step_point.x
            stepping_matrix[1, 3] = step_point.y
            stepping_matrix[2, 3] = step_point.z
            # Calc
            if coordinate_type == COOR_TOOL:
                new_matrix = numpy.dot(base_matrix, stepping_matrix)
            else:
                new_matrix = numpy.dot(stepping_matrix, base_matrix)
        # 姿态步进
        else:
            # Base Matrix
            base_matrix = numpy.array(OrientationMethod.euler_matrix(base_euler.roll,
                                                                     base_euler.pitch,
                                                                     base_euler.yaw))
            # Stepping Matrix
            stepping_matrix = numpy.array(OrientationMethod.euler_matrix(step_euler.roll,
                                                                         step_euler.pitch,
                                                                         step_euler.yaw))
            # Calc
            if coordinate_type == COOR_TOOL:
                new_matrix = numpy.dot(base_matrix, stepping_matrix)
            else:
                new_matrix = numpy.dot(stepping_matrix, base_matrix)
            new_matrix[0, 3] = base_point.x
            new_matrix[1, 3] = base_point.y
            new_matrix[2, 3] = base_point.z
        new_point = Point3D(new_matrix[0, 3], new_matrix[1, 3], new_matrix[2, 3])
        new_euler = OrientationMethod.euler_from_matrix(new_matrix)
        new_joints = self.inverse(new_point, new_euler, joints, closer=True)
        return new_point, new_euler, new_joints
    # Add by sjhuang 20240523 end
