# -*- coding: utf-8 -*-
import math

from .defines import PoseModelType, AxisType

from Utils.unit import OrientationMethod
from Utils.error import AssertError, XIMAGING_ERROR_ASSERT
from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('tools')


def to_normal_joint(joint, axis_type):
    joint_data = []
    for i in range(len(axis_type)):
        if axis_type[i] == AxisType.REVOLUTE:
            joint_data.append(math.degrees(joint[i]))
        elif axis_type[i] == AxisType.PRISMATIC:
            joint_data.append(joint[i])
        else:
            joint_data.append(joint[i])
    return joint_data


def to_robot_joint(joint, axis_type):
    joint_data = []
    for i in range(len(axis_type)):
        if axis_type[i] == AxisType.REVOLUTE:
            joint_data.append(math.radians(joint[i]))
        elif axis_type[i] == AxisType.PRISMATIC:
            joint_data.append(joint[i])
        else:
            joint_data.append(joint[i])
    return joint_data


def robot2normal(waypoint, axis_type, model=PoseModelType.EULER):
    """
        机械臂位姿转换为示教器标准位姿（Quatornoin to Euler）
        Euler角表征为：[roll, pitch, yaw]
        Quatornion表征为：[w, x, y, z]即[q1, q2, q3, q4]

        :param waypoint: 机械臂路点信息
        :param axis_type: 关节类型
        :param model: 姿态描述类型
        :return:
    """
    value = {'joint': None, 'pose': None}
    if model == PoseModelType.ROTATION_MATRIX:
        # 2023.11.14 nyz update
        # value["joint"] = [math.degrees(joint) for joint in waypoint['joint']]
        value["joint"] = to_normal_joint(waypoint['joint'], axis_type)
        # 2023.11.14 nyz update end
        rotation_matrix = OrientationMethod.quaternion_matrix(waypoint['ori'])
        rotation_matrix[0][3] = waypoint["pos"][0]
        rotation_matrix[1][3] = waypoint["pos"][1]
        rotation_matrix[2][3] = waypoint["pos"][2]
        value["pose"] = rotation_matrix
    elif model == PoseModelType.QUATERNION:
        # 2023.11.14 nyz update
        # value["joint"] = [math.degrees(joint) for joint in waypoint['joint']]
        value["joint"] = to_normal_joint(waypoint['joint'], axis_type)
        # 2023.11.14 nyz update end
        quaternion = waypoint['ori']
        pose = [waypoint['pos'][0], waypoint['pos'][1], waypoint['pos'][2], quaternion]
        value["pose"] = pose
    elif model == PoseModelType.EULER:
        # 2023.11.14 nyz update
        # value["joint"] = [math.degrees(joint) for joint in waypoint['joint']]
        value["joint"] = to_normal_joint(waypoint['joint'], axis_type)
        # 2023.11.14 nyz update end
        rotation_matrix = OrientationMethod.quaternion_matrix(waypoint['ori'])
        euler = OrientationMethod.euler_from_matrix(rotation_matrix)
        pose = [waypoint['pos'][0], waypoint['pos'][1], waypoint['pos'][2], euler]
        value["pose"] = pose
    else:
        error_message = "Unrecognized pose model type"
        logger.error(error_message)
        raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
    return value


def normal2robot(waypoint, axis_type, model=PoseModelType.EULER):
    """
        示教器标准位姿转换为机械臂位姿（Euler to Quatornion）
        Euler角表征为：[roll, pitch, yaw]
        Quatornion表征为：[w, x, y, z]即[q1, q2, q3, q4]

        :param waypoint: 标准位姿信息
        :param axis_type: 关节类型
        :param model: 姿态描述类型
        :return:
    """
    # 2023.11.14 nyz update
    jointdata = to_robot_joint(waypoint['joint'], axis_type)
    # value = {'joint': [math.radians(joint) for joint in waypoint['joint']],
    #          'pos': [0.0, 0.0, 0.0], 'ori': [0.0, 0.0, 0.0, 0.0]}
    value = {'joint': jointdata, 'pos': [0.0, 0.0, 0.0], 'ori': [0.0, 0.0, 0.0, 0.0]}
    # 2023.11.14 nyz update end
    if model == PoseModelType.ROTATION_MATRIX:
        value['pos'] = [waypoint['pose'][0][3], waypoint['pose'][1][3], waypoint['pose'][2][3]]
        matrix = [waypoint['pose'][0][:3], waypoint['pose'][1][:3], waypoint['pose'][2][:3]]
        quaternion = OrientationMethod.quaternion_from_matrix(matrix)
        value['ori'] = quaternion
    elif model == PoseModelType.QUATERNION:
        value['pos'] = waypoint['pose'][:3]
        value['ori'] = waypoint['pose'][3]
    elif model == PoseModelType.EULER:
        value['pos'] = waypoint['pose'][:3]
        matrix = OrientationMethod.euler_matrix(waypoint['pose'][3][0], waypoint['pose'][3][1], waypoint['pose'][3][2])
        quaternion = OrientationMethod.quaternion_from_matrix(matrix)
        value['ori'] = quaternion
    else:
        error_message = "Unrecognized pose model type"
        logger.error(error_message)
        raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
    return value
