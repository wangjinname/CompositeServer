# Thirdparty
import configparser
import copy
import os
import time
import json

# Location
from OmniLibs import OMNILIBS_COMPO_PATH, OMNILIBS_ROBOT_CONFIG_PATH, OMNILIBS_EOAT_CONFIG_PATH
from OmniLibs.driver.commander import *
from OmniLibs.driver.kinematics.kinematics import *
from OmniLibs.driver.EOAT.EOAT import *

# Utils
from OmniLibs.utils.error import *
from OmniLibs.utils.check import CheckTypes
from OmniLibs.utils.unit import *
from OmniLibs import logger


# /********************************************************************************************************************/
# /************************************************      Defines      *************************************************/
# /********************************************************************************************************************/
UNINITIALIZED = 0
INITIALIZING = 1
INITIALIZED = 2


# /********************************************************************************************************************/
# /*********************************************      Config Loader      **********************************************/
# /********************************************************************************************************************/
class RobotConfig:
    __MOTOR_SECTION = 'MOTORS'
    __KINEMATICS_SECTION = 'KINEMATICS'
    __BASEOFFSET_SECTION = 'BASEOFFSET'
    __LINK_SECTION = 'LINK'

    @staticmethod
    def read_parameter(config_type, config_parameter, config_file):
        if config_type not in config_file.sections():
            error_message = "Config file %s doesn't contain section %s" % (config_file, config_type)
            raise Exception(error_message)
        if config_parameter not in config_file[config_type]:
            error_message = "Parameter '%s' in [%s] could not be read" % (str(config_parameter), str(config_type))
            raise Exception(error_message)
        return config_file[config_type][config_parameter]

    def __init__(self, name):
        self.__name = name
        self.__file_path = os.path.join(OMNILIBS_ROBOT_CONFIG_PATH, name)

        self.__motors = list()
        self.__motor_count = 0
        self.__default_parameters = dict()

        self.__base_offset = dict()

        self.__kinematics = None
        self.__handtype = None
        self.__links = dict()

    def load(self):
        # Name check
        if not os.path.exists(self.__file_path):
            raise ConfigError(XIMAGING_ERROR_DRIVER_CONFIG, "Unknown config file (%s)" % self.__name)
        self.__load_components()
        self.__load_default_parameters()
        return self

    def __load_components(self):
        file_name = self.__name
        try:
            model_path = os.path.normpath(os.path.join(self.__file_path, file_name))
            model_config_file = configparser.ConfigParser(strict=True)
            model_config_file.read(model_path)
            self.__read_motor_parameters(model_config_file)
            self.__read_links(model_config_file)
            self.__read_base_offset(model_config_file)
        except Exception as err:
            raise ConfigError(XIMAGING_ERROR_DRIVER_CONFIG, "Read base parameters with error: %s" % repr(err))
        except configparser.DuplicateOptionError:
            error_message = "Two parameters in '%s' have the same name" % file_name
            raise ConfigError(XIMAGING_ERROR_DRIVER_CONFIG, error_message)
        except configparser.DuplicateSectionError:
            error_message = "Two parameter sections in '%s' have the same name" % file_name
            raise ConfigError(XIMAGING_ERROR_DRIVER_CONFIG, error_message)
        except configparser.MissingSectionHeaderError:
            error_message = "A section in '%s' is missing" % file_name
            raise ConfigError(XIMAGING_ERROR_DRIVER_CONFIG, error_message)
        return self

    def __load_default_parameters(self):
        file_name = 'default'
        try:
            model_path = os.path.normpath(os.path.join(self.__file_path, file_name))
            default_params_file = configparser.ConfigParser(strict=True)
            default_params_file.read(model_path)
            self.__read_default_parameters(default_params_file)
        except Exception as err:
            raise ConfigError(XIMAGING_ERROR_DRIVER_CONFIG, "Read base parameters with error: %s" % repr(err))
        except configparser.DuplicateOptionError:
            error_message = "Two parameters in '%s' have the same name" % file_name
            raise ConfigError(XIMAGING_ERROR_DRIVER_CONFIG, error_message)
        except configparser.DuplicateSectionError:
            error_message = "Two parameter sections in '%s' have the same name" % file_name
            raise ConfigError(XIMAGING_ERROR_DRIVER_CONFIG, error_message)
        except configparser.MissingSectionHeaderError:
            error_message = "A section in '%s' is missing" % file_name
            raise ConfigError(XIMAGING_ERROR_DRIVER_CONFIG, error_message)
        return self

    def __read_motor_parameters(self, file):
        self.__motors = []
        self.__motor_count = int(self.read_parameter(self.__MOTOR_SECTION, 'count', file))
        for i in range(self.__motor_count):
            motor = self.read_parameter(self.__MOTOR_SECTION, 'motor'+str(i+1), file)
            self.__motors.append(motor)

    def __read_base_offset(self, file):
        if self.__BASEOFFSET_SECTION in file.sections():
            self.__base_offset = {}
            params = self.read_parameter(self.__BASEOFFSET_SECTION, 'offset', file)
            self.__base_offset = dict(json.loads(params))
        else:
            self.__base_offset = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0}

    def __read_links(self, file):
        if self.__KINEMATICS_SECTION in file.sections():
            self.__kinematics = self.read_parameter(self.__KINEMATICS_SECTION, 'model', file)
            try:
                self.__handtype = self.read_parameter(self.__KINEMATICS_SECTION, 'type', file)
            except Exception as err:
                self.__handtype = None
        else:
            self.__kinematics = None

        if not self.__kinematics:
            return

        self.__links = {}
        self.__link_count = int(self.read_parameter(self.__LINK_SECTION, 'count', file))
        for i in range(self.__link_count):
            link_parameters = self.read_parameter(self.__LINK_SECTION, 'link'+str(i), file)
            self.__links['link'+str(i)] = dict(json.loads(link_parameters))

    def __read_default_parameters(self, file):
        self.__default_parameters = {}
        keys = {'velocity_in_deg', 'acceleration_in_deg',
                'velocity_in_mm', 'acceleration_in_mm'}

        for key in keys:
            value = float(self.read_parameter('DEFAULT_VALUE', key, file))
            if value < 0:
                error_message = "%s '%s' has to be positive." % (str(key), str(value))
                raise ConfigError(XIMAGING_ERROR_DRIVER_CONFIG, error_message)
            self.__default_parameters[key] = value

    def get_motors(self):
        return self.__motors

    def get_base_offset(self):
        return self.__base_offset

    def get_links(self):
        return self.__links

    def get_kinematics(self):
        return self.__kinematics

    def get_handtype(self):
        return self.__handtype

    def get_default_value(self, param_name):
        if param_name not in self.__default_parameters.keys():
            raise ConfigError(XIMAGING_ERROR_DRIVER_CONFIG,
                              "Unrecognized config key '%s' in default parameters" % param_name)
        return self.__default_parameters[param_name]


# /********************************************************************************************************************/
# /*************************************************      Driver      *************************************************/
# /********************************************************************************************************************/
def initialized(func):
    """ prior decorator.

    """

    def _wrapped_func(*args, **kwargs):
        if len(args) < 1 or not isinstance(args[0], Driver):
            error_message = 'Functions that use the handle parameter wrapper need "self" as the first statement.'
            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)

        _self = args[0]
        if _self.isInitialized != INITIALIZED:
            error_message = "Driver is not initialized."
            raise AssertError(XIMAGING_ERROR_NO_INIT, error_message)
        ans = func(*args, **kwargs)
        return ans
    return _wrapped_func


def format_parameters(func):
    def _convert_joint_ids_into_list(self, joint_ids):
        if CheckTypes.is_integer(joint_ids):
            joint_ids = [joint_ids]

        if CheckTypes.is_list(joint_ids):
            if len(joint_ids) == 0:
                error_message = "'joint_ids' must contain at least one value"
                raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)

            exist_joint_ids = self.get_joint_ids()
            if len(exist_joint_ids) == 0:
                error_message = "No joint ids can be used in controlboard"
                raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)

            for index in range(len(joint_ids)):
                if CheckTypes.is_integer(joint_ids[index]):
                    joint_ids[index] = str(joint_ids[index])
                if not CheckTypes.is_string(joint_ids[index]):
                    error_message = "Each joint id must either of type int"
                    raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
                if joint_ids[index] not in exist_joint_ids:
                    error_message = "'%s' is not an existing joint id" % str(joint_ids[index])
                    raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
            return list(joint_ids)

        else:
            error_message = "'joint_ids' must be of type int or type list"
            raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)

    def _convert_answer_into_type(joint_ids, answer):
        if answer is None:
            return answer
        if not CheckTypes.is_dictionary(answer):
            error_message = "'answer' has to be of type dictionary"
            raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)

        answer_list = []
        for _id in joint_ids:
            answer_list.append(answer[str(_id)])
        return answer_list

    def _wrapped_func(*args, **kwargs):
        if len(args) < 1 or not isinstance(args[0], Driver):
            assertion_message = "Functions that use the handle parameter wrapper need 'self' as the first statement"
            raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, error_message)

        _self = args[0]
        if len(args) < 2:
            _joint_ids = _self.get_joint_ids()
        else:
            _joint_ids = args[1]
        joint_ids_list = _convert_joint_ids_into_list(_self, _joint_ids)
        args = args[:1] + (joint_ids_list,) + args[2:]
        ans = func(*args, **kwargs)
        ans = _convert_answer_into_type(joint_ids_list, ans)
        return ans
    return _wrapped_func


class Driver:
    def __init__(self):
        # Setup variable
        self.__parameters = None
        self.__name = ''
        self.__mode = OFFLINE
        # Robot config handle
        self.__config = None
        # Robot commander handle
        self.__commander = None
        # Robot kinematics
        self.__kinematics_name = None
        self.__kinematics = None
        self.__dh_table = dict()
        # Robot EOAT handle
        self.__EOAT = None
        # Robot initialization filag
        self.__is_initialized = UNINITIALIZED

    @property
    def enabled(self):
        return self.__commander.enabled

    @property
    def isInitialized(self):
        return self.__is_initialized

    @property
    def kinematics(self):
        return self.__kinematics

    @property
    def kinematics_name(self):
        return self.__kinematics_name

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def load(self, name, mode=ONLINE, parameters=None):
        # Check initialization state
        if self.__is_initialized == INITIALIZING:
            error_message = "%s is initializing" % name
            err = AssertError(XIMAGING_ERROR_NO_INIT, error_message)
            logger.error(err.message)
            raise err

        if self.__is_initialized == INITIALIZED:
            error_message = "%s is already initialized" % name
            err = AssertError(XIMAGING_ERROR_NO_INIT, error_message)
            logger.error(err.message)
            raise err

        # Set initialization flag
        self.__is_initialized = INITIALIZING
        # Load setup variable
        self.__parameters = parameters
        self.__name = name
        self.__mode = mode
        # Load Robot config
        try:
            logger.info("Loading configuration file")
            self.__config = RobotConfig(self.__name).load()
        except ConfigError as e:
            logger.error('Failure in loading Robot configuration: %s' % e.message_text)
            self.__is_initialized = UNINITIALIZED
            raise e
        # Load Robot commander
        self.__commander = Commander(mode, self.__parameters, OMNILIBS_COMPO_PATH)
        try:
            self.__commander.add_joints(self.__config.get_motors())
        except BaseError as e:
            self.__commander.finalize()
            self.__is_initialized = UNINITIALIZED
            raise e
        logger.info("Initialize the Robot(%s) in mode %s"
                    % (self.__name, 'ONLINE' if self.__mode == ONLINE else 'OFFLINE'))

        # Load kinematics
        self.__kinematics_name = self.__config.get_kinematics()
        if self.__kinematics_name:
            try:
                # Create kinematics handle
                logger.info("Loading %s Kinematics model" % self.__kinematics_name)
                self.__kinematics = Kinematics(self.__kinematics_name)
                # Generate DH table
                links = self.__config.get_links()
                handtype = self.__config.get_handtype()
                self.__dh_table = copy.deepcopy(links)
                for joint in self.get_joint_ids():
                    lower = self.__commander.get_joint_parameters(joint, "lower_angle_limit")
                    upper = self.__commander.get_joint_parameters(joint, "upper_angle_limit")
                    flip = self.__commander.get_joint_parameters(joint, "kinematics_flip")
                    offset = self.__commander.get_joint_parameters(joint, "kinematics_offset")
                    self.__dh_table["joint" + str(joint)] = {"lower": lower[joint], "upper": upper[joint],
                                                             "flip": flip[joint], "offset": offset[joint]}
                self.__kinematics.load(self.__dh_table, handtype)
                base_offset = self.__config.get_base_offset()
                base_offset_point = Point3D(base_offset['x'], base_offset['y'], base_offset['z'])
                base_offset_euler = Euler(base_offset['roll'], base_offset['pitch'], base_offset['yaw'])
                self.__kinematics.set_base_offset(base_offset_point, base_offset_euler)
            except Exception as err:
                self.__kinematics = None
                warning_message = "Device(%s) failed to load its Kinematics model with error %s" \
                                  % (name, repr(err))
                logger.warning(warning_message)
        else:
            logger.warning("Device(%s) do not have Kinematics model" % name)
        self.__is_initialized = INITIALIZED

    def finalize(self):
        if self.__is_initialized != UNINITIALIZED:
            # Unload EOAT
            self.unload_EOAT()
            # Clear flag
            self.__is_initialized = UNINITIALIZED
            self.__parameters = None
            self.__name = ''
            self.__mode = OFFLINE
            # Clear Robot config handle
            self.__config = None
            # Clear Robot kinematics
            self.__kinematics_name = None
            self.__kinematics = None
            self.__dh_table = dict()
            # Clear Robot commander handle
            self.__commander.finalize()
            self.__commander = None
            logger.info("Successfully disconnect Robot")

    @initialized
    @format_parameters
    def power_on(self, joint_ids):
        """
            power on the robot

            :param joint_ids: joint ids which are to be power on.
        """
        try:
            self.__commander.power_on(joint_ids)
        except BaseError as err:
            logger.error(err.message)
            raise err

    @initialized
    @format_parameters
    def power_off(self, joint_ids):
        """
            power off the robot

            :param joint_ids: joint ids which are to be power off.
        """
        try:
            self.__commander.power_off(joint_ids)
        except BaseError as err:
            logger.error(err.message)
            raise err

    def get_joint_ids(self):
        return self.__commander.get_joint_ids()

    # ///////////////////////////////////////////////////////////
    # Torque control function declarations
    # ///////////////////////////////////////////////////////////
    @initialized
    @format_parameters
    def get_released_status(self, joint_ids):
        """
            Get robot release status

            :param joint_ids: Joint ids
            :return: release status
        """
        try:
            return self.__commander.check_released(joint_ids)
        except BaseError as err:
            logger.error(err.message)
            raise err

    @initialized
    @format_parameters
    def release(self, joint_ids):
        """
            release the robot.

            :param joint_ids: joint ids which are to be released.
        """
        try:
            self.__commander.release(joint_ids)
        except BaseError as err:
            logger.error(err.message)
            raise err

    @initialized
    @format_parameters
    def hold(self, joint_ids):
        """
            hold the robot

            :param joint_ids: joint ids which are to be held.
        """
        try:
            self.__commander.hold(joint_ids)
        except BaseError as err:
            logger.error(err.message)
            raise err

    # ///////////////////////////////////////////////////////////
    # Motion control function declarations
    # ///////////////////////////////////////////////////////////
    @initialized
    def stop(self):
        """
            stop the robot.

            :return:
        """
        try:
            self.__commander.stop()
        except BaseError as err:
            logger.error(err.message)
            raise err

    @initialized
    @format_parameters
    def calibrate(self, joint_ids):
        """
            Robot Homing

            :param joint_ids: joint ids which are to be homed.
            :return:
        """
        try:
            return self.__commander.calibrate(joint_ids)
        except BaseError as err:
            logger.error(err.message)
            raise err

    @initialized
    @format_parameters
    def move_joints(self, joint_ids, position, velocity=None, acceleration=None, block=False):
        """
            Move joints moves the robot into a specified pose.

            :param joint_ids: joint id that are to be included in the motion.
            :param position: position by which the joints will move measured in [degrees].
            :param velocity: velocity by which the joints will move measured in [degrees/seconds].
            :param acceleration: acceleration by which the joints will move measured in [degrees/seconds^2].
            :param block: flag on whether this is a blocking motion.
            :return:
        """
        def recalculate_parameter_for_movement(joint_ids, position, parameters, limits):
            # 当前位置
            current_position = self.__commander.get_joints(joint_ids)
            # 计算偏差
            position_delta = {}
            for aid in joint_ids:
                position_delta[aid] = current_position[aid] - position[aid]
            position_max = max(abs(angle_i) for angle_i in position_delta.values())
            if position_max > 0:
                for aid in joint_ids:
                    if abs(position_delta[aid]) < 1:
                        position_delta[aid] = 1
                        continue
                    parameters[aid] = abs(position_delta[aid] / position_max * parameters[aid])
            limit_delta = {}
            for aid in joint_ids:
                limit_delta[aid] = (limits[aid] - parameters[aid]) / limits[aid]
            limit_min = min(limit_delta.values())
            if limit_min < 0:
                limit_actuator = None
                for aid in joint_ids:
                    if limit_min == limit_delta[aid]:
                        limit_actuator = aid
                        break
                ratio = limits[limit_actuator] / parameters[limit_actuator]
                for aid in joint_ids:
                    parameters[aid] *= 0.999 * ratio
            return parameters

        try:
            # set velocity as default value
            # float
            if velocity is None:
                velocity = self.__config.get_default_value('velocity_in_deg')
            elif not CheckTypes.is_number(velocity) and not CheckTypes.is_list_of_numbers(velocity):
                error_message = "'velocity' needs to be a number or a list matching the length or the joint ids"
                raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)

            # set acceleration as default value
            # float
            if acceleration is None:
                velocity_in_deg = self.__config.get_default_value('velocity_in_deg')
                acceleration_in_deg = self.__config.get_default_value('acceleration_in_deg')
                acceleration = velocity / velocity_in_deg * acceleration_in_deg
            elif not CheckTypes.is_number(acceleration) and not CheckTypes.is_list_of_numbers(acceleration):
                error_message = "'acceleration' needs to be a number or a list matching the length or the joint ids"
                raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)

            logger.info("Move Joint %s to Position %s with velocity: %s and acceleration: %s in %s mode"
                        % (joint_ids, position, velocity, acceleration, "block" if block else "nonblock"))

            recalculate = {'position': False, 'velocity': False, 'acceleration': False}
            parameters = {'position': position, 'velocity': velocity, 'acceleration': acceleration}

            for current_parameter in parameters:
                if CheckTypes.is_number(parameters[current_parameter]):
                    recalculate[current_parameter] = True
                    parameters[current_parameter] = {aid: parameters[current_parameter] for aid in joint_ids}
                elif type(parameters[current_parameter]) is list \
                        and len(parameters[current_parameter]) == len(joint_ids):
                    if not CheckTypes.is_list_of_numbers(parameters[current_parameter]):
                        error_message = "'%s' needs to contain numbers" % current_parameter
                        raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
                    parameters[current_parameter] = dict(zip(joint_ids, parameters[current_parameter]))
                elif type(parameters[current_parameter]) is dict \
                        and len(parameters[current_parameter]) == len(joint_ids):
                    if not CheckTypes.is_list_of_numbers(parameters[current_parameter]):
                        error_message = "'%s' needs to contain numbers" % current_parameter
                        raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
                else:
                    error_message = "'%s' needs to be a number " \
                                    "or a list matching the length of the joint ids" % current_parameter
                    raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
        except ParamError as e:
            logger.error(e.message_text)
            raise e

        try:
            velocity_limits = self.__commander.get_joint_parameters(joint_ids, 'velocity_limit')
            parameters['velocity'] = recalculate_parameter_for_movement(joint_ids, parameters['position'],
                                                                        parameters['velocity'], velocity_limits)

            acceleration_limits = self.__commander.get_joint_parameters(joint_ids, 'acceleration_limit')
            parameters['acceleration'] = recalculate_parameter_for_movement(joint_ids, parameters['position'],
                                                                            parameters['acceleration'],
                                                                            acceleration_limits)

            self.__commander.run_position(joint_ids,
                                          parameters['position'],
                                          parameters['velocity'],
                                          parameters['acceleration'])
            if block:
                self.__commander.wait_for_motors(joint_ids)
        except BaseError as e:
            logger.error(e.message_text)
            raise e

    @initialized
    def move_endpos(self, point, euler, velocity=None, acceleration=None, block=False):
        """
            Move robot end to target position described by x, y, z, roll, pitch and yaw.

        Args:
            :param point: x, y, z, coordinate parameters measured in [mm].
            :param euler: roll, pitch, yaw, directional parameters measured in [degrees].
            :param velocity: velocity by which the joints will move measured in [degrees/seconds].
            :param acceleration: acceleration by which the joints will move measured in [degrees/seconds^2].
            :param block: flag on whether this is a blocking motion.
            :return:
        """
        # Check kinematics module
        if not self.__kinematics:
            error_message = "There is no kinematic module for this Device(%s), " \
                            "this function keeps disabled" % self.__name
            err = ParamError(XIMAGING_ERROR_PARAMS, error_message)
            logger.error(err.message)
            raise err
        # Check point and tranfrom to Point3D
        if not CheckTypes.is_type_of(point, Point3D) and not CheckTypes.is_list_of_numbers(point, length=3):
            error_message = "'point' must be of type [x, y, z] or Point3D"
            err = ParamError(XIMAGING_ERROR_PARAMS, error_message)
            logger.error(err.message)
            raise err
        if CheckTypes.is_list_of_numbers(point, length=3):
            point = Point3D.fromlist(point)
        # Check euler and tranfrom to Euler
        if not CheckTypes.is_type_of(point, Euler) and not CheckTypes.is_list_of_numbers(euler, length=3):
            error_message = "'euler' must be of type [roll, pitch, yaw] or Euler"
            err = ParamError(XIMAGING_ERROR_PARAMS, error_message)
            logger.error(err.message)
            raise err
        if CheckTypes.is_list_of_numbers(euler, length=3):
            euler = Euler.fromlist(euler)
        # Check velocity and acceleration
        if velocity is not None and not CheckTypes.is_number(velocity):
            error_message = "'velocity' must be of type number or None"
            err = ParamError(XIMAGING_ERROR_PARAMS, error_message)
            logger.error(err.message)
            raise err
        if acceleration is not None and not CheckTypes.is_number(acceleration):
            error_message = "'acceleration' must be of type number or None"
            err = ParamError(XIMAGING_ERROR_PARAMS, error_message)
            logger.error(err.message)
            raise err
        # Check block
        if not CheckTypes.is_bool(block):
            error_message = "'block' must be of type boolean"
            err = ParamError(XIMAGING_ERROR_PARAMS, error_message)
            logger.error(err.message)
            raise err

        try:
            joint_ids = self.get_joint_ids()
            current_joints = self.get_joints(joint_ids)
            target_joints = self.__kinematics.inverse(point, euler, current_joints)
            self.move_joints(joint_ids, target_joints, velocity, acceleration, block)
        except BaseError as err:
            logger.error(err.message)
            raise err

    @initialized
    @format_parameters
    def move_velocity(self, joint_ids, velocity, acceleration=None):
        """
            Move joints moves the robot into a specified velocity.

            :param joint_ids: joint id that are to be included in the motion.
            :param velocity: velocity by which the joints will move measured in [degrees/seconds].
            :param acceleration: acceleration by which the joints will move measured in [degrees/seconds^2].
            :return:
        """
        if acceleration is None:
            acceleration = velocity / self.__config.get_default_value(
                'velocity_in_deg') * self.__config.get_default_value('acceleration_in_deg')
        elif not CheckTypes.is_number(acceleration) and not CheckTypes.is_list_of_numbers(acceleration):
            error_message = "'acceleration' needs to be a number or a list matching the length or the joint ids"
            raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)

        parameters = {'velocity': velocity, 'acceleration': acceleration}
        format_parameters = {'velocity': velocity, 'acceleration': acceleration}

        for current_parameter in parameters.keys():
            if not CheckTypes.is_number(parameters[current_parameter]):
                error_message = "'%s' must be a number if only one motor is to be moved" % current_parameter
                raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
            if not CheckTypes.is_dictionary(parameters[current_parameter]):
                format_parameters[current_parameter] = dict()
                for aid in joint_ids:
                    format_parameters[current_parameter][aid] = parameters[current_parameter]
            else:
                if len(parameters[current_parameter]) != len(joint_ids):
                    error_message = "Length of '%s' need to match the joint ids" % current_parameter
                    raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)

                format_parameters[current_parameter] = dict()
                for aid in parameters[current_parameter]:
                    if aid not in joint_ids:
                        error_message = "Dictionary keys of '%s' need to match the joint ids" % current_parameter
                        raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
                    format_parameters[current_parameter][aid] = parameters[current_parameter]

        try:
            self.__commander.run_velocity(joint_ids,
                                          format_parameters['velocity'],
                                          format_parameters['acceleration'])
        except BaseError as e:
            logger.error(e.message_text)
            raise e

    @initialized
    @format_parameters
    def wait_for_joints(self, joint_ids):
        """
            This function allows for a script to wait until a joint motion is finished.
            This is a blocking function.

            :param joint_ids: list of motor ids that are to be waited for.
            :return:
        """
        try:
            return self.__commander.wait_for_motors(joint_ids)
        except BaseError as e:
            logger.error(e.message_text)
            raise e

    @initialized
    @format_parameters
    def reset_fault_status(self, joint_ids):
        """
            Reset fault status.

            :return:
        """
        try:
            return self.__commander.reset_fault_status(joint_ids)
        except BaseError as e:
            logger.error(e.message_text)
            raise e

    # ///////////////////////////////////////////////////////////
    # Setting function declarations
    # ///////////////////////////////////////////////////////////
    @initialized
    @format_parameters
    def set_current(self, joint_ids, currents):
        """
            Set current in torque motion, this function is only effective in torque motion

            :param joint_ids: execute for the following joint ids.
            :param currents: Current will be setting
            :return:
        """
        try:
            if CheckTypes.is_number(currents):
                signal = {str(aid): currents for aid in joint_ids}
            elif CheckTypes.is_list_of_numbers(currents, length=len(joint_ids)):
                format_currents = dict()
                for index in range(len(joint_ids)):
                    format_currents[joint_ids[index]] = currents[index]
                currents = copy.deepcopy(format_currents)
            elif CheckTypes.is_dict_of_numbers(currents, length=len(joint_ids), key_range=joint_ids):
                pass
            else:
                error_message = "'currents' must be type of number, list of numbers and dict of numbers"
                raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
            self.__commander.set_current(joint_ids, currents)
        except BaseError as err:
            logger.error(err.message)
            raise err

    @initialized
    @format_parameters
    def set_output(self, joint_ids, signals):
        """
            Set output signal.

            :param joint_ids: execute for the following joint ids.
            :param signals: Output signal
            :return:
        """
        try:
            if CheckTypes.is_number(signals):
                signal = {str(aid): signals for aid in joint_ids}
            elif CheckTypes.is_list_of_numbers(signals, length=len(joint_ids)):
                format_signals = dict()
                for index in range(len(joint_ids)):
                    format_signals[joint_ids[index]] = signals[index]
                signals = copy.deepcopy(format_signals)
            elif CheckTypes.is_dict_of_numbers(signals, length=len(joint_ids), key_range=joint_ids):
                pass
            else:
                error_message = "'signals' must be type of number, list of numbers and dict of numbers"
                raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
            return self.__commander.set_output(joint_ids, signals)
        except BaseError as err:
            logger.error(err.message)
            raise err

    # ///////////////////////////////////////////////////////////
    # Reading function declarations
    # ///////////////////////////////////////////////////////////
    @initialized
    @format_parameters
    def get_joints(self, joint_ids):
        """
            Get current joint position measured in Deg.

            :param joint_ids: execute for the following joint ids.
            :return: Joints position <list>
        """
        try:
            return self.__commander.get_joints(joint_ids)
        except BaseError as err:
            logger.error(err.message)
            raise err

    @initialized
    def get_endpos(self):
        """
            Get the current position of the end effector.
            specially the Device must has its kinematic file.

            :return: Point3D class, Euler class
        """
        # Check kinematics module
        if not self.__kinematics:
            error_message = "There is no kinematic module for this Device(%s), " \
                            "this function keeps disabled" % self.__name
            err = ParamError(XIMAGING_ERROR_PARAMS, error_message)
            logger.error(err.message)
            raise err

        try:
            return self.__kinematics.forward(self.get_joints())
        except BaseError as err:
            logger.error(err.message)
            raise err

    @initialized
    @format_parameters
    def get_velocity(self, joint_ids):
        """
            Get current joint velocity measured in Deg/s.

            :param joint_ids: execute for the following joint ids.
            :return: Joints velocity <list>
        """
        try:
            return self.__commander.get_velocity(joint_ids)
        except BaseError as err:
            logger.error(err.message)
            raise err

    @initialized
    @format_parameters
    def get_current(self, joint_ids):
        """
            Get current joint current.

            :param joint_ids: execute for the following joint ids.
            :return: Joints current <list>
        """
        try:
            return self.__commander.get_current(joint_ids)
        except BaseError as err:
            logger.error(err.message)
            raise err

    @initialized
    @format_parameters
    def get_fault_status(self, joint_ids):
        """
            Get current joint fault status.

            :param joint_ids: execute for the following joint ids.
            :return: Joints fault status <list>
        """
        try:
            return self.__commander.get_fault_status(joint_ids)
        except BaseError as err:
            logger.error(err.message)
            raise err

    @initialized
    @format_parameters
    def get_buffer_status(self, joint_ids):
        """
            Get current joint PVT buffer status.

            :param joint_ids: execute for the following joint ids.
            :return: Joints buffer status <list>
        """
        try:
            return self.__commander.get_buffer_status(joint_ids)
        except BaseError as err:
            logger.error(err.message)
            raise err

    @initialized
    @format_parameters
    def get_event_status(self, joint_ids):
        """
            Get current joint event status.

            :param joint_ids: execute for the following joint ids.
            :return: Joints event status <list>
        """
        try:
            return self.__commander.get_event_status(joint_ids)
        except BaseError as err:
            logger.error(err.message)
            raise err

    @initialized
    @format_parameters
    def get_input(self, joint_ids):
        """
            Get current joint IO status.

            :param joint_ids: execute for the following joint ids.
            :return: Joints IO status <list>
        """
        try:
            return self.__commander.get_input(joint_ids)
        except BaseError as err:
            logger.error(err.message)
            raise err

    @initialized
    @format_parameters
    def get_motion_event(self, joint_ids):
        """
            Get current joint motion event.

            :param joint_ids: execute for the following joint ids.
            :return: Joints motion event <list>
        """
        try:
            return self.__commander.get_motion_event(joint_ids)
        except BaseError as err:
            logger.error(err.message)
            raise err

    @initialized
    @format_parameters
    def get_joint_parameters(self, joint_ids, param):
        """
            Get joint parameters.

            :param joint_ids: execute for the following joint ids.
            :param param: name of parameter
            :return: Joints parameters <list>
        """
        try:
            return self.__commander.get_joint_parameters(joint_ids, param)
        except BaseError as e:
            logger.error(e.message_text)
            raise e

    @initialized
    def get_default_parameters(self, param):
        """
            Get default parameters.

            :param param: name of default parameter
            :return: Default parameter
        """
        try:
            return self.__config.get_default_value(param)
        except BaseError as e:
            logger.error(e.message_text)
            raise e

    # ///////////////////////////////////////////////////////////
    # Context access function declarations
    # ///////////////////////////////////////////////////////////
    @initialized
    def add_monitor_param(self, status):
        """
            Add monitor params.

            :param status: params id.
        """
        try:
            self.__commander.context.add_monitor_param(status)
        except BaseError as err:
            logger.error(err.message)
            raise err

    @initialized
    def remove_monitor_param(self, status):
        """
            Remove monitor params.

            :param status: params id.
        """
        try:
            self.__commander.context.remove_monitor_param(status)
        except BaseError as err:
            logger.error(err.message)
            raise err

    # ///////////////////////////////////////////////////////////
    # EOAT function declarations
    # ///////////////////////////////////////////////////////////
    @initialized
    def load_EOAT(self, name):
        """
            Load EOAT.

            :param name: name of EOAT.

            :return:
        """
        # Check kinematics module
        if not self.__kinematics:
            error_message = "There is no kinematic module for this Device(%s), " \
                            "this function keeps kinematics offset disabled" % self.__name
            logger.warning(error_message)

        # Check EOAT module exist
        eoat_path = os.path.normpath(os.path.join(OMNILIBS_EOAT_CONFIG_PATH, name))
        if not os.path.exists(eoat_path):
            error_message = "EOAT does not exist."
            err = aramError(XIMAGING_ERROR_PARAMS, error_message)
            logger.error(err.message)
            raise err
        # Check EOAT module config file exist
        eoat_params_path = os.path.join(eoat_path, 'parameters')
        if not os.path.exists(eoat_params_path):
            error_message = "EOAT's parameters does not exist."
            err = aramError(XIMAGING_ERROR_PARAMS, error_message)
            logger.error(err.message)
            raise err

        try:
            # Unload previous EOAT
            if self.__EOAT is not None:
                if self.__EOAT.name == name:
                    return
                self.__EOAT.unload()
                self.__EOAT = None
            # Load EOAT
            self.__EOAT = EOAT()
            self.__EOAT.load(name, self.__mode, self.__commander.connections)
            # Set endpos offset
            if not self.__kinematics:
                point_offset = Point3D.fromlist([self.__EOAT.config.kinematics["x"],
                                                 self.__EOAT.config.kinematics["y"],
                                                 self.__EOAT.config.kinematics["z"]])
                euler_offset = Euler.fromlist([self.__EOAT.config.kinematics["roll"],
                                               self.__EOAT.config.kinematics["pitch"],
                                               self.__EOAT.config.kinematics["yaw"]])
                self.__kinematics.set_endpos_offset(point_offset, euler_offset)
        except BaseError as err:
            logger.error(err.message)
            raise err

    @initialized
    def emit_EOAT_signal(self, func, args):
        """
            Emit end effector signal.

            :param func: EOAT function name
            :param args: function arguments

            :return: Function return
        """

        try:
            if self.__EOAT is not None:
                return self.__EOAT.emit_signal(func, args)
        except BaseError as err:
            logger.error(err.message)
            raise err

    @initialized
    def unload_EOAT(self):
        """
            Unload end effector.

            :return:
        """
        try:
            # Unload EOAT
            if self.__EOAT is not None:
                self.__EOAT.unload()
                self.__EOAT = None
                if not self.__kinematics:
                    point_offset = Point3D(0.0, 0.0, 0.0)
                    euler_offset = Euler(0.0, 0.0, 0.0)
                    self.__kinematics.set_endpos_offset(point_offset, euler_offset)
        except BaseError as err:
            logger.error(err.message)
            raise err

    # ///////////////////////////////////////////////////////////
    # Tool function declarations
    # ///////////////////////////////////////////////////////////
    @staticmethod
    def wait(timesecond):
        time.sleep(timesecond)
