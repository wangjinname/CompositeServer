# -*- coding: utf-8 -*-
# Thirdparty
import importlib
import copy

# Location
from OmniLibs.driver.kinematics.modules.defines import *

# Utils
from OmniLibs.utils.error import *
from OmniLibs.utils.check import CheckTypes
from OmniLibs.utils.unit import *
from OmniLibs import logger


# /********************************************************************************************************************/
# /***********************************************      Kinematics      ***********************************************/
# /********************************************************************************************************************/
def inverse_check(func):
    def _wrapped_func(*args, **kwargs):
        if len(args) < 1 or not isinstance(args[0], Kinematics):
            error_message = "Functions that use the handle parameter wrapper need 'self' as the first statement"
            raise AssertError(XIMAGING_ERROR_KINEMATIC_ASSERT, error_message)

        point = None
        if isinstance(args[1], Point3D):
            point = args[1]
        elif isinstance(args[1], list):
            if len(args[1]) == 3 or len(args[1]) == 2:
                point = Point3D.fromlist(args[1])
            else:
                error_message = "Length of 'point' parameter is not 2 or 3"
                raise ParamError(XIMAGING_ERROR_KINEMATIC_ILLPARAM, error_message)
        else:
            error_message = "'point' parameter is not type of list or Point3D"
            raise ParamError(XIMAGING_ERROR_KINEMATIC_ILLPARAM, error_message)

        euler = None
        if isinstance(args[2], Quaternion):
            euler = args[2].toEuler()
        elif isinstance(args[2], Euler):
            euler = args[2]
        elif isinstance(args[2], list):
            if len(args[2]) == 3:
                euler = Euler.fromlist(args[2])
            elif len(args[2]) == 4:
                euler = Quaternion.fromlist(args[2]).toEuler()
        if euler is None:
            error_message = "'orientation' parameter is not type of Quaternion, Euler or list"
            raise ParamError(XIMAGING_ERROR_KINEMATIC_ILLPARAM, error_message)

        args = args[:1] + (point, euler,) + args[3:]
        return func(*args, **kwargs)
    return _wrapped_func


class Kinematics:
    def __init__(self, name):
        self.__kinematics_name = name
        self.__kinematics = None
        self.__joint_size = 0
        self.__dh_table = dict()

    @property
    def kinematics_name(self):
        return self.__kinematics_name

    @property
    def DH(self):
        return self.__dh_table

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def load(self, dh_table, handtype='free'):
        """
            Load kinematics module

            :param dh_table: DH params.
            :param handtype: Hand-type for kinematics.

            :return:
        """
        # Check param
        if not CheckTypes.is_string(self.__kinematics_name):
            self.__kinematics_name = str(self.__kinematics_name)

        if not CheckTypes.is_dictionary(dh_table):
            error_message = "DH table is not type of dictionary"
            raise ParamError(XIMAGING_ERROR_KINEMATIC_ILLPARAM, error_message)

        self.__joint_size = 0
        for key in dh_table.keys():
            if not CheckTypes.is_dictionary(dh_table[key]):
                error_message = "The %s of DH table is not type of dictionary" % str(key)
                raise ParamError(XIMAGING_ERROR_KINEMATIC_ILLPARAM, error_message)
            if "joint" in key:
                self.__joint_size += 1
                key_words = ['lower', 'upper', 'flip', 'offset', 'type']
            else:
                key_words = ['alpha', 'a', 'd', 'theta']
            for dh_key in key_words:
                if dh_key not in dh_table[key]:
                    error_message = "The %s line of DH table has unrecognized key (%s)" % (key, dh_key)
                    raise ParamError(XIMAGING_ERROR_KINEMATIC_ILLPARAM, error_message)
        self.__dh_table = dh_table

        # Check hand-type
        if not CheckTypes.is_string(handtype):
            handtype = str(handtype)

        kinematic_handtype = KINEMATIC_HANDTYPE_FREE
        lowercase = handtype.lower()
        if lowercase in ['left', 'l']:
            kinematic_handtype = KINEMATIC_HANDTYPE_LEFT
        elif lowercase in ['right', 'r']:
            kinematic_handtype = KINEMATIC_HANDTYPE_RIGHT

        # Load kinematics
        try:
            package = 'OmniLibs.driver.kinematics.modules'
            module = importlib.import_module(".%s" % self.__kinematics_name, package=package)
            self.__kinematics = module.load(self.__joint_size, dh_table, kinematic_handtype)
        except ModuleNotFoundError as err:
            error_message = "Could not find %s kinematic package" % self.__kinematics_name
            raise ExecuteError(XIMAGING_ERROR_KINEMATIC_LOAD, error_message)
        except Exception as err:
            error_message = "Load %s kinematic package failed with error: %s" \
                            % (self.__kinematics_name, repr(err))
            raise ExecuteError(XIMAGING_ERROR_KINEMATIC_LOAD, error_message)

    def forward(self, joints):
        """
            Transfrom joints of robot to position and orientation of robot end

            :param joints: Joint angles.

            :return: Point and Euler
        """
        # Check param
        if not CheckTypes.is_list_of_numbers(joints, self.__joint_size):
            error_message = "'joints' must be of type int/float list and " \
                            "The length of 'joints' must be matching length of 'joint_ids'."
            raise ParamError(XIMAGING_ERROR_KINEMATIC_ILLPARAM, error_message)

        # Forward kinematics
        try:
            return self.__kinematics.forward(copy.deepcopy(joints))
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Forward kinematics with error: %s" % repr(err)
            raise ExecuteError(XIMAGING_ERROR_KINEMATIC_FORWARD, error_message)

    @inverse_check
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
        # Check param
        if not isinstance(point, Point3D):
            error_message = "'point' parameter is not type of Point3D"
            raise ParamError(XIMAGING_ERROR_KINEMATIC_ILLPARAM, error_message)

        if not isinstance(euler, Euler):
            error_message = "'euler' parameter is not type of Euler"
            raise ParamError(XIMAGING_ERROR_KINEMATIC_ILLPARAM, error_message)

        if previews is None:
            previews = [0 for i in range(self.__joint_size)]

        if not CheckTypes.is_list_of_numbers(previews, self.__joint_size):
            error_message = "'previews' must be of type int/float list and " \
                            "The length of 'position' must be matching length of 'joint_ids'."
            raise ParamError(XIMAGING_ERROR_KINEMATIC_ILLPARAM, error_message)

        # Inverse kinematics
        try:
            return self.__kinematics.inverse(copy.deepcopy(point), copy.deepcopy(euler), copy.deepcopy(previews),
                                             handtype_match=handtype_match, closer=closer)
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Inverse kinematics with error: %s" % repr(err)
            raise ExecuteError(XIMAGING_ERROR_KINEMATIC_INVERSE, error_message)

    def set_handtype(self, handtype='free'):
        """
            Set hand type for kinematics

            :param handtype: Hand-type.

            :return:
        """
        if not CheckTypes.is_string(handtype):
            handtype = str(handtype)
        # Check kinematic hand-type
        kinematic_handtype = KINEMATIC_HANDTYPE_FREE
        lowercase = handtype.lower()
        if lowercase in ['left', 'l']:
            kinematic_handtype = KINEMATIC_HANDTYPE_LEFT
        elif lowercase in ['right', 'r']:
            kinematic_handtype = KINEMATIC_HANDTYPE_RIGHT

        # Set hand-type for kinematics
        try:
            return self.__kinematics.set_hand_type(kinematic_handtype)
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Set hand type for kinematics with error: %s" % repr(err)
            raise ExecuteError(XIMAGING_ERROR_KINEMATIC_EXEC, error_message)

    def set_endpos_offset(self, point, euler):
        """
            Set end offset for kinematics

            :param point: Position of end pos.
            :param euler: Orientation of end pos.

            :return:
        """
        if not isinstance(point, Point3D):
            error_message = "'point' parameter is not type of Point3D"
            raise ParamError(XIMAGING_ERROR_KINEMATIC_ILLPARAM, error_message)

        if not isinstance(euler, Euler):
            error_message = "'euler' parameter is not type of Euler"
            raise ParamError(XIMAGING_ERROR_KINEMATIC_ILLPARAM, error_message)

        try:
            rotation = numpy.array(OrientationMethod.euler_matrix(euler.roll, euler.pitch, euler.yaw))
            rotation[0, 3] = point.x
            rotation[1, 3] = point.y
            rotation[2, 3] = point.z
            return self.__kinematics.set_end_offset(rotation)
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Set endpos offset for kinematics with error: %s" % repr(err)
            raise ExecuteError(XIMAGING_ERROR_KINEMATIC_EXEC, error_message)

    def set_base_offset(self, point, euler):
        """
            Set base offset for kinematics

            :param point: Position of base pos.
            :param euler: Orientation of base pos.

            :return:
        """
        if not isinstance(point, Point3D):
            error_message = "'point' parameter is not type of Point3D"
            raise ParamError(XIMAGING_ERROR_KINEMATIC_ILLPARAM, error_message)

        if not isinstance(euler, Euler):
            error_message = "'euler' parameter is not type of Euler"
            raise ParamError(XIMAGING_ERROR_KINEMATIC_ILLPARAM, error_message)

        try:
            rotation = numpy.array(OrientationMethod.euler_matrix(euler.roll, euler.pitch, euler.yaw))
            rotation[0, 3] = point.x
            rotation[1, 3] = point.y
            rotation[2, 3] = point.z
            return self.__kinematics.set_base_offset(rotation)
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Set base offset for kinematics with error: %s" % repr(err)
            raise ExecuteError(XIMAGING_ERROR_KINEMATIC_EXEC, error_message)

    # Add by sjhuang 20240509
    def get_edge_point(self, joints, direction, coordinate_type=COOR_BASE):
        """
            Get work range edge point base on joint angles

            :param joints: Joint angles.
            :param direction: Edge direction.
            :param coordinate_type: Coordinate type

            :return: Point, Euler and Joint
        """
        # Check param
        if not CheckTypes.is_list_of_numbers(joints, self.__joint_size):
            error_message = "'joints' must be of type int/float list and " \
                            "The length of 'joints' must be matching length of 'joint_ids'."
            raise ParamError(XIMAGING_ERROR_KINEMATIC_ILLPARAM, error_message)

        # Get edge point
        try:
            return self.__kinematics.get_edge_point(copy.deepcopy(joints), direction, coordinate_type)
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Get edge point with error: %s" % repr(err)
            raise ExecuteError(XIMAGING_ERROR_KINEMATIC_EXEC, error_message)
    # Add by sjhuang 20240509 end

    # Add by sjhuang 20240523
    def get_stepping_point(self, joints, step_point, step_euler, coordinate_type=COOR_BASE):
        """
            Get stepping point base on joints and stepping value

            :param joints: Current joints
            :param step_point: Stepping value.
            :param step_euler: Stepping value.
            :param coordinate_type: Coordinate type

            :return: Point, Euler and Joint
        """
        # Check param
        if not CheckTypes.is_list_of_numbers(joints, self.__joint_size):
            error_message = "'joints' must be of type int/float list and " \
                            "The length of 'joints' must be matching length of 'joint_ids'."
            raise ParamError(XIMAGING_ERROR_KINEMATIC_ILLPARAM, error_message)

        if not isinstance(step_point, Point3D):
            error_message = "'step_point' parameter is not type of Point3D"
            raise ParamError(XIMAGING_ERROR_KINEMATIC_ILLPARAM, error_message)

        if not isinstance(step_euler, Euler):
            error_message = "'step_euler' parameter is not type of Euler"
            raise ParamError(XIMAGING_ERROR_KINEMATIC_ILLPARAM, error_message)

        # Get stepping point
        try:
            return self.__kinematics.get_stepping_point(joints,
                                                        step_point, step_euler,
                                                        coordinate_type)
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Get stepping point with error: %s" % repr(err)
            raise ExecuteError(XIMAGING_ERROR_KINEMATIC_EXEC, error_message)
    # Add by sjhuang 20240523 end
