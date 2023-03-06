import math
from .defines import PoseModelType
from Utils.unit import OrientationMethod
from Utils.error import AssertError, XIMAGING_ERROR_ASSERT
from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('tools')


def aubo2normal(waypoint, model=PoseModelType.EULER):
    """
        aubo机械臂位姿转标准位姿

        :param waypoint: aubo机械臂路点信息
        :param model: 姿态描述类型
        :return:
    """
    value = {'joint': None, 'pose': None}
    if model == PoseModelType.ROTATION_MATRIX:
        value["joint"] = [math.degrees(joint) for joint in waypoint['joint']]
        rotation_matrix = OrientationMethod.quaternion_matrix([waypoint['ori'][1], waypoint['ori'][2],
                                                               waypoint['ori'][3], waypoint['ori'][0]])
        rotation_matrix.append([0, 0, 0, 1])
        rotation_matrix[0].append(waypoint["pos"][0])
        rotation_matrix[1].append(waypoint["pos"][1])
        rotation_matrix[2].append(waypoint["pos"][2])
        value["pose"] = rotation_matrix
    elif model == PoseModelType.QUATERNION:
        value["joint"] = [math.degrees(joint) for joint in waypoint['joint']]
        pose = [waypoint['pos'][0], waypoint['pos'][1], waypoint['pos'][2], waypoint['ori']]
        value["pose"] = pose
    elif model == PoseModelType.EULER:
        value["joint"] = [math.degrees(joint) for joint in waypoint['joint']]
        rotation_matrix = OrientationMethod.quaternion_matrix([waypoint['ori'][1], waypoint['ori'][2],
                                                               waypoint['ori'][3], waypoint['ori'][0]])
        euler = OrientationMethod.euler_from_matrix(rotation_matrix)
        pose = [waypoint['pos'][0], waypoint['pos'][1], waypoint['pos'][2], euler]
        value["pose"] = pose
    else:
        error_message = "Unrecognized pose model type"
        logger.error(error_message)
        raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
    return value


def normal2aubo(waypoint, model=PoseModelType.EULER):
    """
        标准位姿转aubo机械臂位姿

        :param waypoint: 标准位姿信息
        :param model: 姿态描述类型
        :return:
    """
    value = {'joint': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 'pos': [0.0, 0.0, 0.0], 'ori': [0.0, 0.0, 0.0, 0.0]}
    if model == PoseModelType.ROTATION_MATRIX:
        value["joint"] = [math.radians(joint) for joint in waypoint['joint']]
        value['pos'] = [waypoint['pose'][0][3], waypoint['pose'][1][3], waypoint['pose'][2][3]]
        matrix = [waypoint['pose'][0][:3], waypoint['pose'][1][:3], waypoint['pose'][2][:3]]
        quaternion = OrientationMethod.quaternion_from_matrix(matrix)
        value['ori'] = [quaternion[3], quaternion[0], quaternion[1], quaternion[2]]
    elif model == PoseModelType.QUATERNION:
        value["joint"] = [math.radians(joint) for joint in waypoint['joint']]
        value['pos'] = waypoint['pose'][:3]
        value['ori'] = waypoint['pose'][3]
    elif model == PoseModelType.EULER:
        value["joint"] = [math.radians(joint) for joint in waypoint['joint']]
        value['pos'] = waypoint['pose'][:3]
        matrix = OrientationMethod.euler_matrix(waypoint['pose'][3][0], waypoint['pose'][3][1],
                                                waypoint['pose'][3][2])
        quaternion = OrientationMethod.quaternion_from_matrix(matrix)
        value['ori'] = [quaternion[3], quaternion[0], quaternion[1], quaternion[2]]
    else:
        error_message = "Unrecognized pose model type"
        logger.error(error_message)
        raise AssertError(XIMAGING_ERROR_ASSERT, error_message)
    return value
