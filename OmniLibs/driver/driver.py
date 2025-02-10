# -*- coding: utf-8 -*-
# Thirdparty
import ast
import threading
import time

# Location
from OmniLibs.driver.commander import *
from OmniLibs.driver.context import MotionStatus
from OmniLibs.driver.kinematics.kinematics import *
from OmniLibs.driver.dynamics.dynamics import *
from OmniLibs.driver.EOAT.EOAT import *
from OmniLibs.driver.assembly.assembly import *

from OmniLibs.driver.extensions.statelight.statelight import StateLight
from OmniLibs.driver.extensions.safety_io.safety_io import SafetyIO

from OmniLibs.driver.trajectory.trajectory import Trajectory
from OmniLibs.driver.collision.collision import Collision
from OmniLibs.driver.teaching.teaching import Teaching

# Utils
from OmniLibs.utils.unit import *
from OmniLibs import logger


# /********************************************************************************************************************/
# /************************************************      Defines      *************************************************/
# /********************************************************************************************************************/
UNINITIALIZED = 0  # 未初始化
INITIALIZING = 1  # 初始化中
INITIALIZED = 2  # 已初始化


# /********************************************************************************************************************/
# /*********************************************      Config Loader      **********************************************/
# /********************************************************************************************************************/
class RobotConfig:
    MAX_MOTOR_COUNT = 255

    __MOTOR_SECTION = 'MOTORS'
    __KINEMATICS_SECTION = 'KINEMATICS'
    __DYNAMICS_SECTION = 'DYNAMICS'
    __BASEOFFSET_SECTION = 'BASEOFFSET'
    __LINK_SECTION = 'LINK'
    __COLLISION_SECTION = 'COLLISION'
    __TEACHING_SECTION = 'TEACHING'
    __EXTENSIONS_SECTION = 'EXTENSIONS'

    @staticmethod
    def read_parameter(config_type, config_parameter, config_file):
        """
            Read parameters for config file

            :param config_type: Section name for config file
            :param config_parameter: Parameter name for config file
            :param config_file: Config file handle

            :return: config parameter
        """
        if config_type not in config_file.sections():
            error_message = "Config file %s doesn't contain section %s" % (config_file, config_type)
            raise Exception(error_message)
        if config_parameter not in config_file[config_type]:
            error_message = "Parameter '%s' in [%s] could not be read" % (str(config_parameter), str(config_type))
            raise Exception(error_message)
        return config_file[config_type][config_parameter]

    @staticmethod
    def write_parameter(config_type, config_parameter, config_value, config_file):
        """
            Write parameters for config file

            :param config_type: Section name for config file
            :param config_parameter: Parameter name for config file
            :param config_value: Value for config file
            :param config_file: Config file handle
            :return:
        """
        if not config_file.has_section(config_type):
            config_file.add_section(config_type)
        config_file.set(config_type, config_parameter, config_value)

    def __init__(self, name):
        # Robot name
        self.__name = name
        # Robot config path
        self.__file_path = os.path.join(OMNILIBS_ROBOT_CONFIG_PATH, name)
        # Motor related cache
        self.__motors = list()
        self.__motor_count = 0
        self.__default_parameters = dict()
        # Kinematics related cache
        self.__base_offset = dict()
        self.__kinematics = None
        self.__handtype = None
        self.__links = dict()
        # Dynamics related cache
        self.__dynamics = None
        # Collision related cache
        self.__collision = None
        self.__collision_identification = dict()
        # Teaching related cache
        self.__teaching = None
        self.__teaching_identification = dict()
        # Extensions related cache
        self.__statelight = None
        self.__safety_io = None

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def load(self):
        """
            Load config parameters

            :return: RobotConfig instance
        """
        # Name check
        if not os.path.exists(self.__file_path):
            raise ConfigError(XIMAGING_ERROR_DRIVER_CONFIG, "Unknown config file (%s)" % self.__name)
        # Load robot related parameters
        self.__load_components()
        # Load default parameters
        self.__load_default_parameters()
        return self

    def __load_components(self):
        """
            Load Robot components.
            Include motor parameters, kinematics model and so on.

            :return:
        """
        file_name = self.__name
        try:
            model_path = os.path.normpath(os.path.join(self.__file_path, file_name))
            model_config_file = configparser.ConfigParser(inline_comment_prefixes=('#', ';'))
            model_config_file.read(model_path)
            self.__read_motor_parameters(model_config_file)
            self.__read_kinematics(model_config_file)
            self.__read_dynamics(model_config_file)
            self.__read_base_offset(model_config_file)
            self.__read_collision(model_config_file)
            self.__read_teaching(model_config_file)
            self.__read_extensions(model_config_file)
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

    def __load_default_parameters(self):
        """
            Load default parameters.
            Include default velocity, acceleration and so on.

            :return:
        """
        file_name = 'default'
        try:
            model_path = os.path.normpath(os.path.join(self.__file_path, file_name))
            default_params_file = configparser.ConfigParser(inline_comment_prefixes=('#', ';'))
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

    def __read_motor_parameters(self, file):
        """
            Read motor parameters from config file.

            :return:
        """
        self.__motors = []
        self.__motor_count = int(self.read_parameter(self.__MOTOR_SECTION, 'count', file))
        for i in range(self.__motor_count):
            motor = self.read_parameter(self.__MOTOR_SECTION, 'motor'+str(i+1), file)
            self.__motors.append(motor)

    def __read_base_offset(self, file):
        """
            Read base offset parameters from config file.

            :return:
        """
        if self.__BASEOFFSET_SECTION in file.sections():
            self.__base_offset = {}
            params = self.read_parameter(self.__BASEOFFSET_SECTION, 'offset', file)
            self.__base_offset = ast.literal_eval(params)
        else:
            self.__base_offset = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0}

    def __read_kinematics(self, file):
        """
            Read DH model parameters from config file.

            :return:
        """
        if self.__KINEMATICS_SECTION in file.sections():
            self.__kinematics = self.read_parameter(self.__KINEMATICS_SECTION, 'model', file)
            try:
                self.__handtype = self.read_parameter(self.__KINEMATICS_SECTION, 'type', file)
            except Exception:
                self.__handtype = None

        if not self.__kinematics:
            return

        self.__links = {}
        self.__link_count = self.MAX_MOTOR_COUNT
        for i in range(self.__link_count):
            link = 'link'+str(i+1)
            if link in file[self.__LINK_SECTION]:
                link_parameters = self.read_parameter(self.__LINK_SECTION, link, file)
                self.__links['link'+str(i+1)] = ast.literal_eval(link_parameters)

    def __read_dynamics(self, file):
        """
            Read dynamics model parameters from config file.

            :return:
        """
        if self.__DYNAMICS_SECTION in file.sections():
            self.__dynamics = self.read_parameter(self.__DYNAMICS_SECTION, 'model', file)

        if not self.__dynamics:
            return

    def __read_collision(self, file):
        """
            Read collision model from config file.

            :return:
        """
        if self.__COLLISION_SECTION in file.sections():
            self.__collision = self.read_parameter(self.__COLLISION_SECTION, 'model', file)
            if 'identification' in file[self.__COLLISION_SECTION]:
                self.__collision_identification = ast.literal_eval(self.read_parameter(self.__COLLISION_SECTION,
                                                                                       'identification', file))

    def __read_teaching(self, file):
        """
            Read teaching model from config file.

            :return:
        """
        if self.__TEACHING_SECTION in file.sections():
            self.__teaching = self.read_parameter(self.__TEACHING_SECTION, 'model', file)
            if 'identification' in file[self.__TEACHING_SECTION]:
                self.__teaching_identification = ast.literal_eval(self.read_parameter(self.__TEACHING_SECTION,
                                                                                      'identification', file))

    def __read_extensions(self, file):
        """
            Read extensions parameters from config file.

            :return:
        """
        if self.__EXTENSIONS_SECTION in file.sections():
            try:
                self.__statelight = ast.literal_eval(self.read_parameter(self.__EXTENSIONS_SECTION,
                                                                         'state_light', file))
            except Exception:
                self.__statelight = None

            try:
                self.__safety_io = ast.literal_eval(self.read_parameter(self.__EXTENSIONS_SECTION,
                                                                        'safety_io', file))
            except Exception:
                self.__safety_io = None

    def __read_default_parameters(self, file):
        """
            Read default parameters from config file.

            :return:
        """
        self.__default_parameters = {}
        keys = {'velocity_in_deg', 'acceleration_in_deg',
                'velocity_in_mm', 'acceleration_in_mm',
                'interval_in_record', 'interval_in_calculation'}

        optional_keys = {'disconnect_time'}

        for key in keys:
            value = float(self.read_parameter('DEFAULT_VALUE', key, file))
            if value < 0:
                error_message = "%s '%s' has to be positive." % (str(key), str(value))
                raise ConfigError(XIMAGING_ERROR_DRIVER_CONFIG, error_message)
            self.__default_parameters[key] = value

        for key in optional_keys:
            if key in file['DEFAULT_VALUE']:
                value = float(self.read_parameter('DEFAULT_VALUE', key, file))
                if value < 0:
                    error_message = "%s '%s' has to be positive." % (str(key), str(value))
                    raise ConfigError(XIMAGING_ERROR_DRIVER_CONFIG, error_message)
                self.__default_parameters[key] = value

    # ///////////////////////////////////////////////////////////
    # Read function declarations
    # ///////////////////////////////////////////////////////////
    def get_motors(self):
        """
            Get motor parameters.

            :return: Motor parameters
        """
        return self.__motors

    def get_base_offset(self):
        """
            Get base offset parameters.

            :return: Base offset
        """
        return self.__base_offset

    def get_links(self):
        """
            Get DH model links parameters.

            :return: DH model links
        """
        return self.__links

    def get_kinematics(self):
        """
            Get DH model name.

            :return: DH model name
        """
        return self.__kinematics

    def get_dynamics(self):
        """
            Get dynamics model name.

            :return: Dynamics model name
        """
        return self.__dynamics

    def get_handtype(self):
        """
            Get default hand-type for kinematics.

            :return: Default hand-type for kinematics
        """
        return self.__handtype

    def get_collision(self):
        """
            Get collision module name.

            :return: Collision module name
        """
        return self.__collision

    def get_collision_identification(self):
        """
            Get collision module identification.

            :return: Collision module identification
        """
        return self.__collision_identification

    def get_teaching(self):
        """
            Get teaching module name.

            :return: Teaching module name
        """
        return self.__teaching

    def get_teaching_identification(self):
        """
            Get teaching module identification.

            :return: Teaching module identification
        """
        return self.__teaching_identification

    def get_state_light(self):
        """
            Get state light params.

            :return: State light params
        """
        return self.__statelight

    def get_safety_io(self):
        """
            Get safety io params.

            :return: Safety io params
        """
        return self.__safety_io

    def get_default_value(self, param_name):
        """
            Get default parameters.

            :param param_name: name of parameter

            :return: Default parameter matching name
        """
        if param_name not in self.__default_parameters.keys():
            raise ConfigError(XIMAGING_ERROR_DRIVER_CONFIG,
                              "Unrecognized config key '%s' in default parameters" % param_name)
        return self.__default_parameters[param_name]

    # ///////////////////////////////////////////////////////////
    # Read function declarations
    # ///////////////////////////////////////////////////////////
    def __set_config(self, config_type, config_parameter, config_value):
        """
            Set config and write file

            :param config_type: Section name for config file
            :param config_parameter: Parameter name for config file
            :param config_value: Value for config file

            :return:
        """
        file_name = self.__name
        try:
            model_path = os.path.normpath(os.path.join(self.__file_path, file_name))
            model_config_file = configparser.ConfigParser(inline_comment_prefixes=('#', ';'))
            model_config_file.read(model_path)
            self.write_parameter(config_type, config_parameter, config_value, model_config_file)
            model_config_file.write(open(model_path, "w"))
        except Exception as err:
            raise ConfigError(XIMAGING_ERROR_DRIVER_CONFIG, "Set config with error: %s" % repr(err))

    def set_collision_identification(self, identification):
        """
            Get collision module identification.

            :return: Collision module identification
        """
        self.__collision_identification = identification
        self.__set_config(self.__COLLISION_SECTION, 'identification', str(self.__collision_identification))

    def set_teaching_identification(self, identification):
        """
            Get teaching module identification.

            :return: Teaching module identification
        """
        self.__teaching_identification = identification
        self.__set_config(self.__TEACHING_SECTION, 'identification', str(self.__teaching_identification))


# /********************************************************************************************************************/
# /*************************************************      Driver      *************************************************/
# /********************************************************************************************************************/
def initialized(func):
    """
        Prior decorator, checking initialized state.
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
    """
        Prior decorator, convert joint_ids parameter into list and convert return value into list
    """
    def _convert_joint_ids_into_list(self, joint_ids):
        """
            Convert joint_ids parameter into list.
        """
        # If joint_ids is integer, convert into list
        if CheckTypes.is_integer(joint_ids):
            joint_ids = [joint_ids]
        # Check validily, contain at least one value and match valid joint ids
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
        """
            Convert return value into list.
        """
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
            raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, assertion_message)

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
        # Motion Status handle
        self.__motion_status = MotionStatus()
        # Robot config handle
        self.__config = None
        self.__lower_angle_limit = dict()
        self.__upper_angle_limit = dict()
        self.__velocity_limit = dict()
        self.__acceleration_limit = dict()
        self.__is_trajectory_supported = dict()
        # Robot commander handle
        self.__commander = None
        # Robot kinematics
        self.__kinematics_name = None
        self.__kinematics = None
        self.__dh_table = dict()
        # Robot dynamics
        self.__dynamics_name = None
        self.__dynamics = None
        self.__dyn_table = dict()
        # Robot EOAT handle
        self.__EOAT = None
        # Robot Assemblies handle
        self.__assemblies = dict()
        # Robot collision module handle
        self.__collision_name = None
        self.__collision = None
        self.__collision_identification = None
        # Robot teaching module handle
        self.__teaching_name = None
        self.__teaching = None
        self.__teaching_identification = None
        # Extensions handle
        self.__statelight = None
        self.__safety_io = None
        # Robot initialization filag
        self.__is_initialized = UNINITIALIZED
        # PVT Move process error
        self.__process_error = None

    @property
    def enabled(self):
        """
            Commander enabled state
        """
        if self.__commander is not None:
            return self.__commander.enabled
        else:
            return False

    @property
    def isInitialized(self):
        """
            Initialization state
        """
        return self.__is_initialized

    @property
    def kinematics(self):
        """
            Kinematics handle
        """
        return self.__kinematics

    @property
    def kinematics_name(self):
        """
            Kinematics model name
        """
        return self.__kinematics_name

    @property
    def dynamics(self):
        """
            Dynamics handle
        """
        return self.__dynamics

    @property
    def dynamics_name(self):
        """
            Dynamics model name
        """
        return self.__dynamics_name

    @property
    def motion_status(self):
        """
            Motion Status
        """
        return self.__motion_status

    @property
    def statelight(self):
        """
            Motion Status
        """
        return self.__statelight

    @property
    def safety_io(self):
        """
            Motion Status
        """
        return self.__safety_io

    @property
    def event(self):
        """
            Get current event from context
        """
        return self.__commander.context.event

    # ///////////////////////////////////////////////////////////
    # Event function declarations
    # ///////////////////////////////////////////////////////////
    def set_event_callback(self, callback):
        """
            Set event callback function to context

            :param callback: Callback function

            :return:
        """
        self.__commander.context.set_event_callback(callback)

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def load(self, name, mode=ONLINE, parameters=None):
        """
            Initialize device and load kinematics model.

            :param name: Device name
            :param mode: Simulation mode
            :param parameters: Communication parameters

            :return:
        """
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

        # Load State Light extension
        state_light_connection = self.__config.get_state_light()
        if state_light_connection is not None:
            try:
                self.__statelight = StateLight(state_light_connection, self.__mode)
                self.__statelight.initialize()
                self.__motion_status.set_state_light(self.__statelight)
            except OmniError as err:
                self.__statelight = None
                logger.warning("Device(%s) load default State Light failed, %s" % (name, repr(err)))
            except Exception as err:
                self.__statelight = None
                logger.warning("Device(%s) load default State Light failed with unknow error %s"
                               % (name, repr(err)))

        # Load Safety io extension
        safety_io_connection = self.__config.get_safety_io()
        if safety_io_connection is not None:
            try:
                self.__safety_io = SafetyIO(safety_io_connection, self.__mode)
                self.__safety_io.initialize()
            except OmniError as err:
                self.__safety_io = None
                logger.warning("Device(%s) load default Safety IO failed, %s" % (name, repr(err)))
            except Exception as err:
                self.__safety_io = None
                logger.warning("Device(%s) load default Safety IO failed with unknow error %s"
                               % (name, repr(err)))

        # Load Robot commander
        disconnect_time = None
        try:
            disconnect_time = self.__config.get_default_value('disconnect_time')
        except ConfigError as err:
            logger.warning(err.message)
        self.__commander = Commander(mode, self.__parameters, OMNILIBS_COMPO_PATH,
                                     self.__motion_status, self.__safety_io,
                                     disconnect_time=disconnect_time)
        try:
            # Add joints into commander
            self.__commander.add_joints(self.__config.get_motors())
        except OmniError as e:
            self.__commander.finalize()
            self.__is_initialized = UNINITIALIZED
            self.__motion_status.Error(str(e))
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
                    joint_type = self.__commander.get_joint_parameters(joint, "type")
                    self.__dh_table["joint" + str(joint)] = {"lower": lower[joint], "upper": upper[joint],
                                                             "flip": flip[joint], "offset": offset[joint],
                                                             "type": joint_type[joint]}
                # Load kinematics model
                self.__kinematics.load(self.__dh_table, handtype)
                # Set base offset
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

        # Load dynamics
        if self.__kinematics_name:
            self.__dynamics_name = self.__config.get_dynamics()
            if self.__dynamics_name:
                try:
                    # Create dynamics handle
                    logger.info("Loading %s dynamics model" % self.__dynamics_name)
                    self.__dynamics = Dynamics(self.__dynamics_name)
                    # Generate dynamics table
                    links = self.__config.get_links()
                    self.__dyn_table = copy.deepcopy(links)
                    for joint in self.get_joint_ids():
                        lower = self.__commander.get_joint_parameters(joint, "lower_angle_limit")
                        upper = self.__commander.get_joint_parameters(joint, "upper_angle_limit")
                        flip = self.__commander.get_joint_parameters(joint, "kinematics_flip")
                        offset = self.__commander.get_joint_parameters(joint, "kinematics_offset")
                        joint_type = self.__commander.get_joint_parameters(joint, "type")
                        m = self.__commander.get_joint_parameters(joint, "dynamics_m")
                        com = self.__commander.get_joint_parameters(joint, "dynamics_com")
                        i = self.__commander.get_joint_parameters(joint, "dynamics_i")
                        jm = self.__commander.get_joint_parameters(joint, "dynamics_jm")
                        b = self.__commander.get_joint_parameters(joint, "dynamics_b")
                        tc = self.__commander.get_joint_parameters(joint, "dynamics_tc")
                        g = self.__commander.get_joint_parameters(joint, "transmission_ratio")
                        self.__dyn_table["joint" + str(joint)] = {"lower": lower[joint], "upper": upper[joint],
                                                                  "flip": flip[joint], "offset": offset[joint],
                                                                  "type": joint_type[joint],
                                                                  "m": m[joint], "com": com[joint], "i": i[joint],
                                                                  "jm": jm[joint], "b": b[joint], "tc": tc[joint],
                                                                  "g": g[joint]}
                    # Load dynamics model
                    self.__dynamics.load(self.__dyn_table)
                except Exception as err:
                    self.__dynamics = None
                    warning_message = "Device(%s) failed to load its dynamics model with error %s" % (name, repr(err))
                    logger.warning(warning_message)
            else:
                logger.warning("Device(%s) do not have dynamics model" % name)

        self.__lower_angle_limit = self.__commander.get_joint_parameters(self.__commander.get_joint_ids(),
                                                                         'lower_angle_limit')
        self.__upper_angle_limit = self.__commander.get_joint_parameters(self.__commander.get_joint_ids(),
                                                                         'upper_angle_limit')
        self.__velocity_limit = self.__commander.get_joint_parameters(self.__commander.get_joint_ids(),
                                                                      'velocity_limit')
        self.__acceleration_limit = self.__commander.get_joint_parameters(self.__commander.get_joint_ids(),
                                                                          'acceleration_limit')
        self.__is_trajectory_supported = self.__commander.get_joint_parameters(self.__commander.get_joint_ids(),
                                                                               'is_trajectory_supported')
        self.__is_initialized = INITIALIZED

        # Load Collision module
        try:
            self.enable_collision()
        except OmniError as err:
            logger.warning(err.message)

        # Load Teaching module
        try:
            self.enable_teaching()
        except OmniError as err:
            logger.warning(err.message)

        # Set motion state to ready
        self.__motion_status.Recover()

    def finalize(self):
        """
            Finalize device.
            Clear all related cache.

            :return:
        """
        if self.__is_initialized != UNINITIALIZED:
            # Unload Collision module
            self.disable_collision()
            # Unload Teaching module
            self.disable_teaching()
            # Unload EOAT
            self.unload_EOAT()
            # Unload Assemblies
            for assembly in list(self.__assemblies.keys()):
                self.unload_assembly(assembly)
            # Power off
            try:
                self.power_off()
            except OmniError as err:
                logger.warning(err.message)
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
            # Clear Robot dynamics
            self.__dynamics_name = None
            self.__dynamics = None
            self.__dyn_table = dict()
            # Clear Robot commander handle
            self.__commander.finalize()
            self.__commander = None
            logger.info("Successfully disconnect Robot")

    @initialized
    @format_parameters
    def power_on(self, joint_ids):
        """
            Power on the robot

            :param joint_ids: Joint ids which are to be power on.

            :return:
        """
        try:
            self.__commander.power_on(joint_ids)
        except OmniError as err:
            logger.error(err.message)
            raise err

    @initialized
    @format_parameters
    def power_off(self, joint_ids):
        """
            Power off the robot

            :param joint_ids: Joint ids which are to be power off.

            :return:
        """
        try:
            self.__commander.power_off(joint_ids)
        except OmniError as err:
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

            :return: Release status
        """
        try:
            return self.__commander.check_released(joint_ids)
        except OmniError as err:
            logger.error(err.message)
            raise err

    @initialized
    @format_parameters
    def release(self, joint_ids):
        """
            Release the robot.

            :param joint_ids: Joint ids which are to be released.

            :return:
        """
        try:
            self.__commander.release(joint_ids)
        except OmniError as err:
            logger.error(err.message)
            raise err

        release_status = self.__commander.check_released(self.get_joint_ids())
        if True in release_status.values():
            if not self.__motion_status.Release():
                error_message = "It can't Release robot"
                raise AssertError(XIMAGING_ERROR_DRIVER_CONFLICT, error_message)

    @initialized
    @format_parameters
    def hold(self, joint_ids):
        """
            Hold the robot

            :param joint_ids: Joint ids which are to be held.

            :return:
        """
        try:
            self.__commander.hold(joint_ids)
        except OmniError as err:
            logger.error(err.message)
            raise err

        release_status = self.__commander.check_released(self.get_joint_ids())
        if True not in release_status.values():
            if not self.__motion_status.Hold():
                error_message = "It can't Hold robot"
                raise AssertError(XIMAGING_ERROR_DRIVER_CONFLICT, error_message)

    # ///////////////////////////////////////////////////////////
    # Motion control function declarations
    # ///////////////////////////////////////////////////////////
    @initialized
    def emergency_stop(self):
        """
            Stop the motion and set in emergency stop state.

            :return:
        """
        try:
            self.__commander.stop()
            self.__motion_status.Error("Emergency stop")
        except OmniError as err:
            # self.__motion_status.Rollback()
            logger.error(err.message)
            raise err

    @initialized
    def stop(self):
        """
            Stop the motion.

            :return:
        """
        try:
            self.__commander.stop()
        except OmniError as err:
            # self.__motion_status.Rollback()
            logger.error(err.message)
            raise err

    @initialized
    def halt(self):
        """
            Halt the robot.

            :return:
        """
        try:
            self.__commander.halt()
        except OmniError as err:
            # self.__motion_status.Rollback()
            logger.error(err.message)
            raise err

    @initialized
    def recover(self):
        """
            Recover from error state

            :return:
        """
        try:
            self.__commander.recover()
        except OmniError as err:
            logger.error(err.message)
            raise err
        finally:
            if self.__collision is not None:
                self.__collision.recover()

    @initialized
    @format_parameters
    def calibrate(self, joint_ids):
        """
            Joints Homing

            :param joint_ids: Joint ids which are to be homed.

            :return:
        """
        try:
            self.__commander.calibrate(joint_ids)
        except OmniError as err:
            logger.error(err.message)
            raise err

    @initialized
    @format_parameters
    def move_joints(self, joint_ids, joints, velocity=None, acceleration=None, block=False, advance=False):
        """
            Move joints moves the robot into a specified pose.

            :param joint_ids: Joint id that are to be included in the motion.
            :param joints: Position by which the joints will move measured in [degrees].
            :param velocity: Velocity by which the joints will move measured in [degrees/seconds].
            :param acceleration: Acceleration by which the joints will move measured in [degrees/seconds^2].
            :param block: Flag on whether this is a blocking motion.
            :param advance: Completed motion in advance.

            :return:
        """
        def recalculate_parameter_for_movement(ids, position, params, limits):
            # Delta flag
            delta_flag = {}
            # Get current positon
            current_position = self.__commander.get_joints(ids, indeed=True)
            # Calc position error
            position_delta = {}
            for aid in ids:
                position_delta[aid] = current_position[aid] - position[aid]
            position_max = max(abs(angle_i) for angle_i in position_delta.values())
            for aid in ids:
                delta_flag[aid] = False
                # Position is too closed
                if abs(position_delta[aid]) < 0.1:
                    position_delta[aid] = 0.1
                    delta_flag[aid] = True
                    continue
                if position_max > 0:
                    params[aid] = abs(position_delta[aid] / position_max * params[aid])
            if list(delta_flag.values()).count(False) != 1:
                for aid in ids:
                    delta_flag[aid] = True
            limit_delta = {}
            for aid in ids:
                limit_delta[aid] = (limits[aid] - params[aid]) / limits[aid]
            limit_min = min(limit_delta.values())
            if limit_min < 0:
                limit_actuator = None
                for aid in ids:
                    if limit_min == limit_delta[aid]:
                        limit_actuator = aid
                        break
                ratio = limits[limit_actuator] / params[limit_actuator]
                for aid in ids:
                    if delta_flag[aid]:
                        params[aid] *= 0.999 * ratio
                    else:
                        params[aid] *= 0.999
                        if params[aid] > limits[aid]:
                            params[aid] = limits[aid]
            return params

        try:
            if velocity is None:
                # Set velocity as default value
                velocity = self.__config.get_default_value('velocity_in_deg')
            elif not CheckTypes.is_number(velocity) and not CheckTypes.is_list_of_numbers(velocity):
                error_message = "'velocity' needs to be a number or a list matching the length or the joint ids"
                raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)

            if acceleration is None:
                # Set acceleration as default value
                velocity_in_deg = self.__config.get_default_value('velocity_in_deg')
                acceleration_in_deg = self.__config.get_default_value('acceleration_in_deg')
                acceleration = velocity / velocity_in_deg * acceleration_in_deg
            elif not CheckTypes.is_number(acceleration) and not CheckTypes.is_list_of_numbers(acceleration):
                error_message = "'acceleration' needs to be a number or a list matching the length or the joint ids"
                raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)

            recalculate = {'position': False, 'velocity': False, 'acceleration': False}
            parameters = {'position': joints, 'velocity': velocity, 'acceleration': acceleration}
            # Check validity and format parameters
            for current_parameter in parameters:
                if CheckTypes.is_number(parameters[current_parameter]):
                    recalculate[current_parameter] = True
                    parameters[current_parameter] = {aid: parameters[current_parameter] for aid in joint_ids}
                elif type(parameters[current_parameter]) is list \
                        and len(parameters[current_parameter]) == len(joint_ids):
                    parameters[current_parameter] = dict(zip(joint_ids, parameters[current_parameter]))
                else:
                    error_message = "'%s' needs to be a number " \
                                    "or a list matching the length of the joint ids" % current_parameter
                    raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)

            # Recalculate velocity and acceleration
            parameters['velocity'] = recalculate_parameter_for_movement(joint_ids, parameters['position'],
                                                                        parameters['velocity'], self.__velocity_limit)
            parameters['acceleration'] = recalculate_parameter_for_movement(joint_ids, parameters['position'],
                                                                            parameters['acceleration'],
                                                                            self.__acceleration_limit)
            # Check limit
            for aid in joint_ids:
                target_position = parameters['position'][aid]
                if target_position < self.__lower_angle_limit[aid] or target_position > self.__upper_angle_limit[aid]:
                    error_message = "The planned motion would put joint '%s' " \
                                    "outside of its angle limit: %s" % (aid, target_position)
                    raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
            for aid in joint_ids:
                if abs(parameters['velocity'][aid]) > self.__velocity_limit[aid]:
                    error_message = "The planned motion would exceed the velocity limit of joint %s" % aid
                    raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
                if abs(parameters['acceleration'][aid]) > self.__acceleration_limit[aid]:
                    error_message = "The planned motion would exceed the acceleration limit of joint %s" % aid
                    raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
        except ParamError as e:
            logger.error(e.message_text)
            raise e

        try:
            # Motion start
            self.__commander.run_position(joint_ids,
                                          parameters['position'],
                                          parameters['velocity'],
                                          parameters['acceleration'])
            if block:
                # Wait for motion stopping
                self.__commander.wait_for_motors(joint_ids, advance=advance)
        except OmniError as e:
            logger.error(e.message_text)
            raise e

    @initialized
    def move_endpos(self, point, euler, velocity=None, acceleration=None, block=False, advance=False):
        """
            Move robot end to target position described by x, y, z, roll, pitch and yaw.

            :param point: x, y, z, coordinate parameters measured in [mm].
            :param euler: roll, pitch, yaw, directional parameters measured in [degrees].
            :param velocity: Velocity by which the joints will move measured in [degrees/seconds].
            :param acceleration: Acceleration by which the joints will move measured in [degrees/seconds^2].
            :param block: Flag on whether this is a blocking motion.
            :param advance: Completed motion in advance

            :return:
        """
        # Check kinematics module
        if not self.__kinematics:
            error_message = "There is no kinematic module for this Device(%s), " \
                            "move endpos keeps disabled" % self.__name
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
        if not CheckTypes.is_type_of(euler, Euler) and not CheckTypes.is_list_of_numbers(euler, length=3):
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
            # Inverse kinematics
            joint_ids = self.get_joint_ids()
            current_joints = self.get_joints(joint_ids)
            target_joints = self.__kinematics.inverse(point, euler, current_joints)
            # Move joints
            self.move_joints(joint_ids, target_joints, velocity, acceleration, block, advance)
        except OmniError as err:
            logger.error(err.message)
            raise err

    @initialized
    @format_parameters
    def move_velocity(self, joint_ids, velocity, acceleration=None):
        """
            Move joints moves the robot into a specified velocity.

            :param joint_ids: Joint id that are to be included in the motion.
            :param velocity: Velocity by which the joints will move measured in [degrees/seconds].
            :param acceleration: Acceleration by which the joints will move measured in [degrees/seconds^2].

            :return:
        """
        try:
            # Check acceleration
            if acceleration is None:
                acceleration = self.__config.get_default_value('acceleration_in_deg')
            elif not CheckTypes.is_number(acceleration) and not CheckTypes.is_list_of_numbers(acceleration):
                error_message = "'acceleration' needs to be a number or a list matching the length or the joint ids"
                raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)

            parameters = {'velocity': velocity, 'acceleration': acceleration}
            fmt_parameters = {'velocity': velocity, 'acceleration': acceleration}
            # Check validity and format parameters
            for current_parameter in parameters.keys():
                if not CheckTypes.is_number(parameters[current_parameter]):
                    error_message = "'%s' must be a number if only one motor is to be moved" % current_parameter
                    raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
                if not CheckTypes.is_dictionary(parameters[current_parameter]):
                    fmt_parameters[current_parameter] = dict()
                    for aid in joint_ids:
                        fmt_parameters[current_parameter][aid] = parameters[current_parameter]
                else:
                    if len(parameters[current_parameter]) != len(joint_ids):
                        error_message = "Length of '%s' need to match the joint ids" % current_parameter
                        raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
                    fmt_parameters[current_parameter] = dict()
                    for aid in parameters[current_parameter]:
                        if aid not in joint_ids:
                            error_message = "Dictionary keys of '%s' need to match the joint ids" % current_parameter
                            raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
                        fmt_parameters[current_parameter][aid] = parameters[current_parameter]
        except ParamError as e:
            logger.error(e.message_text)
            raise e

        try:
            # Motion start
            self.__commander.run_velocity(joint_ids, fmt_parameters['velocity'], fmt_parameters['acceleration'])
        except OmniError as e:
            logger.error(e.message_text)
            raise e

    @initialized
    @format_parameters
    def wait_for_joints(self, joint_ids, advance=False):
        """
            This function allows for a script to wait until a joint motion is finished.
            This is a blocking function.

            :param joint_ids: List of joint ids that are to be waited for.
            :param advance: Completed motion in advance.

            :return:
        """
        try:
            return self.__commander.wait_for_motors(joint_ids, advance=advance)
        except OmniError as e:
            logger.error(e.message_text)
            raise e

    @initialized
    @format_parameters
    def reset_fault_status(self, joint_ids):
        """
            Reset fault status.

            :param joint_ids: Execute for the following joint ids.

            :return:
        """
        try:
            return self.__commander.reset_fault_status(joint_ids)
        except OmniError as e:
            logger.error(e.message_text)
            raise e

    @initialized
    @format_parameters
    def movej(self, joint_ids, joints, velocity, acceleration, block=True, advance=False):
        """
            Trajectory for joint coordinate

            :param joint_ids: Execute for the following joint ids.
            :param joints: Target joints
            :param velocity: Velocity by which the joints will move measured in [degrees/seconds].
            :param acceleration: Acceleration by which the joints will move measured in [degrees/seconds^2].
            :param block: Flag on whether this is a blocking motion.
            :param advance: Completed motion in advance.

            return:
        """
        try:
            # Check Parameters
            if not CheckTypes.is_list_of_numbers(joints, len(joint_ids)):
                raise Exception("The joints is illegal")
            if not CheckTypes.is_number(velocity):
                velocity = float(velocity)
            if not CheckTypes.is_number(acceleration):
                acceleration = float(acceleration)
            # # 检查参数有效性
            # for aid in joint_ids:
            #     if velocity > self.__velocity_limit[aid]:
            #         raise Exception("The planned motion would exceed the velocity limit of joint %s" % aid)
            #     if acceleration > self.__acceleration_limit[aid]:
            #         raise Exception("The planned motion would exceed the acceleration limit of joint %s" % aid)
        except Exception as err:
            logger.error(str(err))
            raise ParamError(XIMAGING_ERROR_PARAMS, str(err))

        logger.info("MoveJ %s to Position %s with velocity: %s and acceleration: %s"
                    % (joint_ids, joints, velocity, acceleration))

        try:
            ids = self.get_joint_ids()
            jmove = Trajectory("joints")
            jmove.load({"joint_ids": ids})
            current = self.get_joints(ids, indeed=True)
            target_joints = copy.deepcopy(current)
            for i in range(len(ids)):
                for j in range(len(joint_ids)):
                    if str(ids[i]) == str(joint_ids[j]):
                        target_joints[i] = joints[j]
                        if not self.__is_trajectory_supported[joint_ids[j]]:
                            # TODO 关节误差需要用一个更好的方式衡量
                            if abs(current[i] - target_joints[i]) > 0.2:
                                raise ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE,
                                                   "Joint %s does not support trajectory movement" % joint_ids[j])
            points = [current, target_joints]
            # jmove.set(points, velocity, acceleration, PVT_DURATION, 1, False)
            jmove.set(points, velocity, acceleration, PVT_DURATION, 1, False)
            # Clear move process error
            self.__process_error = None
            # Start thread
            move_thread = threading.Thread(target=self.move_process, args=(joint_ids, target_joints, None, None,
                                                                           None,
                                                                           jmove, 'movej', advance, ))
            move_thread.setDaemon(True)
            move_thread.start()
            time.sleep(0.1)
            self.__commander.wait_for_pvt_motion_start()
            if block:
                # Wait for motion stopping
                self.__commander.wait_for_motors(ids, advance=advance)
            if self.__process_error is not None:
                raise self.__process_error
        except OmniError as e:
            logger.error(e.message_text)
            raise e
        except Exception as err:
            error_message = "Can not generate PVT trajectory with error: %s" % str(err)
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE, error_message)

    @initialized
    def movel(self, point, euler, velocity, acceleration, block=True, advance=False):
        """
            Trajectory for Cartesian Coordinate

            :param point: x, y, z, coordinate parameters measured in [mm].
            :param euler: roll, pitch, yaw, directional parameters measured in [degrees].
            :param velocity: Velocity by which the joints will move measured in [degrees/seconds].
            :param acceleration: Acceleration by which the joints will move measured in [degrees/seconds^2].
            :param block: Flag on whether this is a blocking motion.
            :param advance: Completed motion in advance.

            return:
        """
        # Check kinematics module
        if not self.__kinematics:
            error_message = "There is no kinematic module for this Device(%s), " \
                            "move endpos keeps disabled" % self.__name
            err = ParamError(XIMAGING_ERROR_PARAMS, error_message)
            logger.error(err.message)
            raise err

        try:
            # Check point and tranfrom to Point3D
            if not CheckTypes.is_type_of(point, Point3D) and not CheckTypes.is_list_of_numbers(point, length=3):
                error_message = "'point' must be of type [x, y, z] or Point3D"
                err = ParamError(XIMAGING_ERROR_PARAMS, error_message)
                raise err
            if CheckTypes.is_list_of_numbers(point, length=3):
                point = Point3D.fromlist(point)
            # Check euler and tranfrom to Euler
            if not CheckTypes.is_type_of(euler, Euler) and not CheckTypes.is_list_of_numbers(euler, length=3):
                error_message = "'euler' must be of type [roll, pitch, yaw] or Euler"
                err = ParamError(XIMAGING_ERROR_PARAMS, error_message)
                raise err
            if CheckTypes.is_list_of_numbers(euler, length=3):
                euler = Euler.fromlist(euler)
            if not CheckTypes.is_number(velocity):
                velocity = float(velocity)
            if not CheckTypes.is_number(acceleration):
                acceleration = float(acceleration)
        except OmniError as e:
            logger.error(e.message_text)
            raise e
        except Exception as err:
            logger.error(str(err))
            raise ParamError(XIMAGING_ERROR_PARAMS, str(err))

        logger.info("MoveL to Pose %s, %s with velocity: %s and acceleration: %s"
                    % (point.tolist(), euler.degree(), velocity, acceleration))

        try:
            lmove = Trajectory("polygon")
            lmove.load()
            joint_ids = self.get_joint_ids()
            current_joints = self.get_joints(joint_ids, indeed=True)
            target_joints = self.__kinematics.inverse(point, euler, current_joints)
            for i in range(len(joint_ids)):
                if not self.__is_trajectory_supported[joint_ids[i]]:
                    # TODO 关节误差需要用一个更好的方式衡量
                    if abs(current_joints[i] - target_joints[i]) > 0.2:
                        raise ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE,
                                           "Joint %s does not support trajectory movement" % joint_ids[i])
            cur_point, cur_euler = self.__kinematics.forward(current_joints)
            points = [[cur_point, cur_euler], [point, euler]]
            # lmove.set(points, velocity, acceleration, PVT_DURATION, 1, False)
            lmove.set(points, velocity, acceleration, PVT_DURATION, 1, False)
            # Clear move process error
            self.__process_error = None
            # Start thread
            move_thread = threading.Thread(target=self.move_process, args=(joint_ids, target_joints, point, euler,
                                                                           current_joints,
                                                                           lmove, 'movel', advance, ))
            move_thread.setDaemon(True)
            move_thread.start()
            time.sleep(0.1)
            # Wait for pvt motion starting
            logger.info("Wait for pvt motion starting")
            self.__commander.wait_for_pvt_motion_start()
            logger.info("PVT motion start")
            if block:
                # Wait for motion stopping
                self.__commander.wait_for_motors(joint_ids, advance=advance)
            if self.__process_error is not None:
                raise self.__process_error
        except OmniError as e:
            logger.error(e.message_text)
            raise e
        except Exception as err:
            error_message = "Can not generate PVT trajectory with error: %s" % str(err)
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE, error_message)

    @initialized
    def move_process(self, joint_ids, joints, point, euler, previews,
                     trajectory, trajectory_type='movej', advance=False):
        """
            Force the robot to move along the planned route in PVT mode.

            :param joint_ids: Execute for the following joint ids.
            :param joints: Target joints
            :param point: Target point
            :param euler: Target euler
            :param previews: Current joints
            :param trajectory: Trajectory generator instance
            :param trajectory_type: Trajectory type, movel or movej
            :param advance: Completed motion in advance.

            :return:
        """
        try:
            # Get joint ids
            ids = self.get_joint_ids()
            motion_complete_preview = self.get_joint_parameters(ids, "motion_complete_preview")
            if trajectory_type == 'movej':
                # Add trajectory points into pvt motion
                pvts = list()
                last_flag = list()
                send_count = 0
                while True:
                    pvt, info = trajectory.get()
                    if len(last_flag) > 0 and last_flag[-1]:
                        logger.info("MoveJ motion completed ahead of schedule")
                        break
                    if pvt is not None:
                        p = list()
                        v = list()
                        is_preview = list()
                        for i in range(len(ids)):
                            for j in range(len(joint_ids)):
                                if ids[i] == joint_ids[j]:
                                    pvt_p = pvt[i].position
                                    pvt_v = pvt[i].velocity
                                    lower_limit_p = self.__lower_angle_limit[joint_ids[j]]
                                    upper_limit_p = self.__upper_angle_limit[joint_ids[j]]
                                    limit_v = self.__velocity_limit[joint_ids[j]]
                                    if pvt_p < lower_limit_p or pvt_p > upper_limit_p:
                                        raise Exception("The planned motion would put joint '%s' "
                                                        "outside of its angle limit: %s" % (joint_ids[j], pvt_p))
                                    if pvt_v > limit_v:
                                        raise Exception("The planned motion would exceed "
                                                        "the velocity limit of joint %s" % joint_ids[j])
                                    p.append(pvt_p)
                                    v.append(pvt_v)
                                    if abs(joints[i] - pvt[i].position) < motion_complete_preview[i] and advance:
                                        is_preview.append(True)
                                    else:
                                        is_preview.append(False)
                        if False not in is_preview:
                            v = [0.0 for _ in v]
                            pvts.append([p, v, PVT_DURATION])
                            last_flag.append(True)
                        else:
                            pvts.append([p, v, PVT_DURATION])
                            last_flag.append(False)
                        if send_count == 0:
                            # Create PVT
                            self.__commander.create_pvt_motion(joint_ids)
                        # Set PVT Points
                        position = dict(zip(joint_ids, pvts[send_count][0]))
                        velocity = dict(zip(joint_ids, pvts[send_count][1]))
                        duration = pvts[send_count][2]
                        self.__commander.add_point_to_pvt_motion(position, velocity, duration, last_flag[send_count])
                        send_count += 1
                    if not info.success:
                        last_flag[-1] = True
                        if send_count == len(pvts):
                            # Send last point
                            position = dict(zip(joint_ids, pvts[-1][0]))
                            velocity = dict(zip(joint_ids, pvts[-1][1]))
                            duration = pvts[-1][2]
                            self.__commander.add_point_to_pvt_motion(position, velocity, duration,
                                                                     last_flag[-1])
                        break
                    time.sleep(0.001)
                max_count = len(pvts)
                for cnt in range(send_count, max_count):
                    # Set PVT Points
                    position = dict(zip(joint_ids, pvts[cnt][0]))
                    velocity = dict(zip(joint_ids, pvts[cnt][1]))
                    duration = pvts[cnt][2]
                    self.__commander.add_point_to_pvt_motion(position, velocity, duration, last_flag[cnt])
                    time.sleep(0.001)
            if trajectory_type == 'movel':
                joint_size = len(ids)
                # Cache
                lastproc = 0
                initial_position = None
                last_point = None
                second_last_point = None
                last_flag = list()
                last_previews = copy.deepcopy(previews)
                # Add trajectory points into pvt motion
                pvts = list()
                send_count = 0
                while True:
                    line, info = trajectory.get()
                    if len(last_flag) > 0 and last_flag[-1]:
                        logger.info("MoveL motion completed ahead of schedule")
                        break
                    if line is not None:
                        # if info.rate_section < lastproc:
                        #     lastproc = 0
                        # predict = [previews[index]
                        #            + (joints[info.aimed_point][index] - previews[index])
                        #            * ((info.rate_section - lastproc) / (1 - lastproc))
                        #            for index in range(joint_size)]
                        # lastproc = info.rate_section
                        # pt, eu = self.__kinematics.forward(predict)
                        is_motion_complete = list()
                        inv = self.__kinematics.inverse(line[0], line[1], last_previews, closer=True)
                        for i in range(len(inv)):
                            if abs(joints[i] - inv[i]) < motion_complete_preview[i] and advance:
                                is_motion_complete.append(True)
                            else:
                                is_motion_complete.append(False)
                        last_previews = inv
                        if not initial_position:
                            initial_position = inv
                        if False not in is_motion_complete:
                            pvts.append([inv, None, PVT_DURATION])
                            last_flag.append(True)
                        else:
                            pvts.append([inv, None, PVT_DURATION])
                            last_flag.append(False)
                        this_velocity = []
                        if len(pvts) > 2:
                            for i in range(joint_size):
                                current_velocity = (pvts[-1][0][i] - second_last_point[0][i]) \
                                                   / (last_point[2] + pvts[-1][2])
                                this_velocity.append(current_velocity)
                            pvts[-2][1] = this_velocity
                            pvts[-1][1] = [0] * joint_size
                            # Set PVT Points
                            position = dict(zip(ids, pvts[send_count][0]))
                            velocity = dict(zip(ids, pvts[send_count][1]))
                            duration = pvts[send_count][2]
                            for aid in ids:
                                pvt_p = position[aid]
                                pvt_v = velocity[aid]
                                lower_limit_p = self.__lower_angle_limit[aid]
                                upper_limit_p = self.__upper_angle_limit[aid]
                                limit_v = self.__velocity_limit[aid]
                                if pvt_p < lower_limit_p or pvt_p > upper_limit_p:
                                    raise Exception("The planned motion would put joint '%s' "
                                                    "outside of its angle limit: %s" % (aid, pvt_p))
                                if pvt_v > limit_v:
                                    raise Exception("The planned motion would exceed "
                                                    "the velocity limit of joint %s" % aid)
                            self.__commander.add_point_to_pvt_motion(position, velocity,
                                                                     duration, last_flag[send_count])
                            send_count += 1
                        elif len(pvts) == 2:
                            for i in range(joint_size):
                                current_velocity = (pvts[1][0][i] - initial_position[i]) / (pvts[0][2] + pvts[1][2])
                                this_velocity.append(current_velocity)
                            pvts[-2][1] = this_velocity
                            pvts[-1][1] = [0] * joint_size
                            # Create PVT
                            self.__commander.create_pvt_motion(ids)
                        if len(pvts) > 1:
                            second_last_point = pvts[-2].copy()
                        last_point = pvts[-1].copy()
                    if not info.success:
                        last_flag[-1] = True
                        if send_count == len(pvts):
                            # Send last point
                            position = dict(zip(joint_ids, pvts[-1][0]))
                            velocity = dict(zip(joint_ids, pvts[-1][1]))
                            duration = pvts[-1][2]
                            self.__commander.add_point_to_pvt_motion(position, velocity, duration,
                                                                     last_flag[-1])
                        break
                    time.sleep(0.001)
                max_count = len(pvts)
                for cnt in range(send_count, max_count):
                    # Set PVT Points
                    position = dict(zip(ids, pvts[cnt][0]))
                    velocity = dict(zip(ids, pvts[cnt][1]))
                    duration = pvts[cnt][2]
                    for aid in ids:
                        pvt_p = position[aid]
                        pvt_v = velocity[aid]
                        lower_limit_p = self.__lower_angle_limit[aid]
                        upper_limit_p = self.__upper_angle_limit[aid]
                        limit_v = self.__velocity_limit[aid]
                        if pvt_p < lower_limit_p or pvt_p > upper_limit_p:
                            raise Exception("The planned motion would put joint '%s' "
                                            "outside of its angle limit: %s" % (aid, pvt_p))
                        if pvt_v > limit_v:
                            raise Exception("The planned motion would exceed "
                                            "the velocity limit of joint %s" % aid)
                    self.__commander.add_point_to_pvt_motion(position, velocity, duration, last_flag[cnt])
                    time.sleep(0.001)
        except OmniError as e:
            logger.error(e.message_text)
            # raise e
        except Exception as err:
            error_message = "Move process with error: %s" % str(err)
            logger.error(error_message)
            self.__process_error = ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE, error_message)

    # region Disable PVT API
    # @initialized
    # def update_motion(self, joint_ids):
    #     """
    #         Execute the PVT motion stored in path point buffer.
    #         After execution, PVT points may still be added to the motor buffer.
    #
    #         :param joint_ids: Execute for the following joint ids.
    #
    #         :return:
    #     """
    #     try:
    #         self.__commander.update_motion(joint_ids)
    #         logger.info("Setup PVT motion successfully.")
    #     except OmniError as e:
    #         logger.error(e.message_text)
    #         raise e
    #
    # @initialized
    # def set_up_pvt_motion(self, joint_ids, initial_position, position, velocity, duration):
    #     """
    #         Setup PVT motion and add a first PVT point to the motor buffer.
    #
    #         :param joint_ids: List of motor ids that are to be used for the movement.
    #         :param initial_position: Initial position of the PVT motion [degree].
    #         :param position: Final position of motor in degrees [degree].
    #         :param velocity: Final velocity at final position in degrees per second [degree/s].
    #         :param duration: Time the motor takes to get to the final position in seconds [s].
    #
    #         :return:
    #     """
    #     try:
    #         self.__commander.set_up_pvt_motion(joint_ids, initial_position, position, velocity, duration)
    #     except OmniError as e:
    #         logger.error(e.message_text)
    #         raise e
    #
    # @initialized
    # def send_pvt_point(self, joint_ids, p, v, t):
    #     """
    #         Send pvt point to force robot move in pvt mode.
    #
    #         :param joint_ids: joint ids that are to be included in the pvt motion.
    #         :param p: position
    #         :param v: velocity
    #         :param t: time
    #
    #         :return:
    #     """
    #     try:
    #         self.__commander.send_pvt_point(joint_ids, p, v, t)
    #     except OmniError as e:
    #         logger.error(e.message_text)
    #         raise e
    # endregion

    # ///////////////////////////////////////////////////////////
    # Setting function declarations
    # ///////////////////////////////////////////////////////////
    @initialized
    @format_parameters
    def set_current(self, joint_ids, currents):
        """
            Set current in torque motion, this function is only effective in torque motion

            :param joint_ids: Execute for the following joint ids.
            :param currents: Current will be setting

            :return:
        """
        try:
            # Check validity and format parameters
            if CheckTypes.is_number(currents):
                currents = {str(aid): currents for aid in joint_ids}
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
            # Set current
            self.__commander.set_current(joint_ids, currents)
        except OmniError as err:
            logger.error(err.message)
            raise err

    @initialized
    @format_parameters
    def set_output(self, joint_ids, signals):
        """
            Set output signal.

            :param joint_ids: Execute for the following joint ids.
            :param signals: Output signal

            :return:
        """
        try:
            # Check validity and format parameters
            if CheckTypes.is_number(signals):
                signals = {str(aid): signals for aid in joint_ids}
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
            # Set output
            return self.__commander.set_output(joint_ids, signals)
        except OmniError as err:
            logger.error(err.message)
            raise err

    # ///////////////////////////////////////////////////////////
    # Reading function declarations
    # ///////////////////////////////////////////////////////////
    @initialized
    @format_parameters
    def get_joints(self, joint_ids, indeed=False):
        """
            Get current joint position measured in Deg.

            :param joint_ids: Execute for the following joint ids.
            :param indeed: Get joints without context

            :return: Joints position <list>
        """
        try:
            return self.__commander.get_joints(joint_ids, indeed)
        except OmniError as err:
            # logger.error(err.message)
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
                            "get endpos keeps disabled" % self.__name
            err = ParamError(XIMAGING_ERROR_PARAMS, error_message)
            # logger.error(err.message)
            raise err

        try:
            return self.__kinematics.forward(self.get_joints())
        except OmniError as err:
            # logger.error(err.message)
            raise err

    @initialized
    @format_parameters
    def get_velocity(self, joint_ids):
        """
            Get current joint velocity measured in Deg/s.

            :param joint_ids: Execute for the following joint ids.

            :return: Joints velocity <list>
        """
        try:
            return self.__commander.get_velocity(joint_ids)
        except OmniError as err:
            # logger.error(err.message)
            raise err

    @initialized
    @format_parameters
    def get_current(self, joint_ids):
        """
            Get current joint current.

            :param joint_ids: Execute for the following joint ids.
            :return: Joints current <list>
        """
        try:
            return self.__commander.get_current(joint_ids)
        except OmniError as err:
            # logger.error(err.message)
            raise err

    @initialized
    @format_parameters
    def get_fault_status(self, joint_ids):
        """
            Get current joint fault status.

            :param joint_ids: Execute for the following joint ids.

            :return: Joints fault status <list>
        """
        try:
            return self.__commander.get_fault_status(joint_ids)
        except OmniError as err:
            # logger.error(err.message)
            raise err

    @initialized
    @format_parameters
    def get_buffer_status(self, joint_ids):
        """
            Get current joint PVT buffer status.

            :param joint_ids: Execute for the following joint ids.

            :return: Joints buffer status <list>
        """
        try:
            return self.__commander.get_buffer_status(joint_ids)
        except OmniError as err:
            # logger.error(err.message)
            raise err

    @initialized
    @format_parameters
    def get_event_status(self, joint_ids):
        """
            Get current joint event status.

            :param joint_ids: Execute for the following joint ids.

            :return: Joints event status <list>
        """
        try:
            return self.__commander.get_event_status(joint_ids)
        except OmniError as err:
            # logger.error(err.message)
            raise err

    @initialized
    @format_parameters
    def get_input(self, joint_ids):
        """
            Get current joint IO status.

            :param joint_ids: Execute for the following joint ids.

            :return: Joints IO status <list>
        """
        try:
            return self.__commander.get_input(joint_ids)
        except OmniError as err:
            # logger.error(err.message)
            raise err

    @initialized
    @format_parameters
    def get_motion_event(self, joint_ids):
        """
            Get current joint motion event.

            :param joint_ids: Execute for the following joint ids.

            :return: Joints motion event <list>
        """
        try:
            return self.__commander.get_motion_event(joint_ids)
        except OmniError as err:
            # logger.error(err.message)
            raise err

    @initialized
    @format_parameters
    def get_joint_parameters(self, joint_ids, param):
        """
            Get joint parameters.

            :param joint_ids: Execute for the following joint ids.
            :param param: Name of parameter

            :return: Joints parameters <list>
        """
        try:
            return self.__commander.get_joint_parameters(joint_ids, param)
        except OmniError as e:
            # logger.error(e.message_text)
            raise e

    @initialized
    def get_default_parameters(self, param):
        """
            Get default parameters.

            :param param: Name of default parameter

            :return: Default parameter
        """
        try:
            return self.__config.get_default_value(param)
        except OmniError as e:
            # logger.error(e.message_text)
            raise e

    # ///////////////////////////////////////////////////////////
    # Context access function declarations
    # ///////////////////////////////////////////////////////////
    @initialized
    def add_monitor_param(self, status):
        """
            Add monitor params.
            Support ["position", "velocity", "current", "fault_status", "buffer_status", "event_status"]
            Default ["position", "fault_status"]

            :param status: Params id.
                 "io_input": 0
        """
        try:
            self.__commander.context.add_monitor_param(status)
        except OmniError as err:
            logger.error(err.message)
            raise err

    @initialized
    def remove_monitor_param(self, status):
        """
            Remove monitor params.
            Support ["position", "velocity", "current", "fault_status", "buffer_status", "event_status"]
            Default ["position", "fault_status"]

            :param status: Params id.
        """
        try:
            self.__commander.context.remove_monitor_param(status)
        except OmniError as err:
            logger.error(err.message)
            raise err

    # ///////////////////////////////////////////////////////////
    # EOAT function declarations
    # ///////////////////////////////////////////////////////////
    @initialized
    def load_EOAT(self, name):
        """
            Load EOAT.

            :param name: Name of EOAT.

            :return:
        """
        # Check kinematics module
        if not self.__kinematics:
            error_message = "There is no kinematic module for this Device(%s), " \
                            "load EOAT keeps kinematics offset disabled" % self.__name
            logger.warning(error_message)

        # Check EOAT module exist
        eoat_path = os.path.normpath(os.path.join(OMNILIBS_EOAT_CONFIG_PATH, name))
        if not os.path.exists(eoat_path):
            error_message = "%s EOAT does not exist" % name
            err = ParamError(XIMAGING_ERROR_PARAMS, error_message)
            logger.error(err.message)
            raise err
        # Check EOAT module config file exist
        eoat_params_path = os.path.join(eoat_path, 'parameters')
        if not os.path.exists(eoat_params_path):
            error_message = "%s EOAT's parameters does not exist" % name
            err = ParamError(XIMAGING_ERROR_PARAMS, error_message)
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
            if self.__kinematics:
                point_offset = Point3D.fromlist([self.__EOAT.config.kinematics["x"],
                                                 self.__EOAT.config.kinematics["y"],
                                                 self.__EOAT.config.kinematics["z"]])
                euler_offset = Euler.fromlist([self.__EOAT.config.kinematics["roll"],
                                               self.__EOAT.config.kinematics["pitch"],
                                               self.__EOAT.config.kinematics["yaw"]])
                self.__kinematics.set_endpos_offset(point_offset, euler_offset)
        except OmniError as err:
            logger.error(err.message)
            raise err

    @initialized
    def emit_EOAT_signal(self, func, args):
        """
            Emit end effector signal.

            :param func: EOAT function name
            :param args: Function arguments

            :return: Function return
        """
        try:
            if self.__EOAT is not None:
                return self.__EOAT.emit_signal(func, args)
        except OmniError as err:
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
                if self.__kinematics:
                    point_offset = Point3D(0.0, 0.0, 0.0)
                    euler_offset = Euler(0.0, 0.0, 0.0)
                    self.__kinematics.set_endpos_offset(point_offset, euler_offset)
        except OmniError as err:
            logger.error(err.message)
            raise err

    # ///////////////////////////////////////////////////////////
    # Assembly function declarations
    # ///////////////////////////////////////////////////////////
    @initialized
    def load_assembly(self, name):
        """
            Load assembly.

            :param name: Name of assembly.

            :return:
        """
        # Check assembly module exist
        assembly_path = os.path.normpath(os.path.join(OMNILIBS_ASSEMBLIES_CONFIG_PATH, name))
        if not os.path.exists(assembly_path):
            error_message = "%s assembly does not exist" % name
            err = ParamError(XIMAGING_ERROR_PARAMS, error_message)
            logger.error(err.message)
            raise err
        # Check assembly module config file exist
        assembly_params_path = os.path.join(assembly_path, 'parameters')
        if not os.path.exists(assembly_params_path):
            error_message = "%s assembly's parameters does not exist" % name
            err = ParamError(XIMAGING_ERROR_PARAMS, error_message)
            logger.error(err.message)
            raise err

        try:
            # Unload previous assembly
            if name in self.__assemblies.keys():
                self.__assemblies[name].unload()
                self.__assemblies.pop(name)
            # Load assembly
            assembly = Assembly()
            assembly.load(name, self.__mode, self.__commander.connections)
            self.__assemblies[name] = assembly
        except OmniError as err:
            logger.error(err.message)
            raise err

    @initialized
    def emit_assembly_signal(self, name, func, args):
        """
            Emit assembly signal.

            :param name: Name of assembly.
            :param func: Assembly function name
            :param args: Function arguments

            :return: Function return
        """
        try:
            if name in self.__assemblies.keys():
                return self.__assemblies[name].emit_signal(func, args)
        except OmniError as err:
            logger.error(err.message)
            raise err

    @initialized
    def unload_assembly(self, name):
        """
            Unload assembly.

            :param name: Name of assembly.

            :return:
        """
        try:
            if name in self.__assemblies.keys():
                self.__assemblies[name].unload()
                self.__assemblies.pop(name)
        except OmniError as err:
            logger.error(err.message)
            raise err

    @initialized
    def set_light_color(self, r, g, b):
        """
            Set color to State Light.

            :param r: Red value
            :param g: Green value
            :param b: Blue value

            :return:
        """
        try:
            if self.__statelight is not None:
                return self.__statelight.set_rgb(r, g, b)
        except OmniError as err:
            logger.error(err.message)
            raise err

    @initialized
    def enable_collision(self, module=None, identification=None):
        """
            Enable Robot collision function

            :param module: Module name. if None, load default collision module
            :param identification: Module identification. if None, load default collision identification

            :return:
        """
        if self.__mode == OFFLINE:
            return

        # Load collision
        if module is None:
            self.__collision_name = self.__config.get_collision()
            self.__collision_identification = self.__config.get_collision_identification()
        else:
            self.__collision_name = module
            self.__collision_identification = identification
        if self.__collision_name is not None:
            try:
                # Create collision module handle
                logger.info("Loading %s Collision module" % self.__collision_name)
                self.__collision = Collision(self.__collision_name)
                # Load collision module
                self.__collision.load({'identification': self.__collision_identification,
                                       'kinematics': self.__kinematics, 'dynamics': self.__dynamics})
                self.__commander.context.add_module_to_judgement("COLLISION_" + self.__collision_name, self.__collision)
            except Exception as err:
                self.__collision = None
                error_message = "Device(%s) failed to load its Collision module with error %s" \
                                % (self.__name, repr(err))
                raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, error_message)
        else:
            error_message = "Device(%s) do not have Collision module" % self.__name
            raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, error_message)

    @initialized
    def collision_identify(self):
        """
            Identify Robot collision

            :return:
        """
        if self.__collision_name is not None and self.__collision is not None:
            identification = self.__collision.identify(self.__commander)
            if identification is None:
                error_message = "Collision module can not be identified"
                raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, error_message)
            self.__collision_identification = identification
            self.__config.set_collision_identification(self.__collision_identification)
        else:
            error_message = "Device(%s) do not have Collision module" % self.__name
            raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, error_message)

    @initialized
    def disable_collision(self):
        """
            Disable Robot collision function

            :return:
        """
        if self.__collision_name is not None and self.__collision is not None:
            self.__commander.context.remove_module_to_judgement("COLLISION_" + self.__collision_name)
            self.__collision_name = None
            self.__collision = None

    @initialized
    def pause_collision(self):
        """
            Pause Robot collision detection

            :return:
        """
        if self.__collision_name is not None and self.__collision is not None:
            self.__commander.context.remove_module_to_judgement("COLLISION_" + self.__collision_name)

    @initialized
    def resume_collision(self):
        """
            Resume Robot collision detection

            :return:
        """
        if self.__collision_name is not None and self.__collision is not None:
            self.__commander.context.add_module_to_judgement("COLLISION_" + self.__collision_name, self.__collision)

    @initialized
    def enable_teaching(self, module=None, identification=None):
        """
            Enable Robot teaching function

            :param module: Module name. if None, load default teaching module
            :param identification: Module identification. if None, load default teaching identification

            :return:
        """
        if self.__mode == OFFLINE:
            return

        # Load teaching
        if module is None:
            self.__teaching_name = self.__config.get_teaching()
            self.__teaching_identification = self.__config.get_teaching_identification()
        else:
            self.__teaching_name = module
            self.__teaching_identification = identification
        if self.__teaching_name is not None:
            try:
                # Create teaching module handle
                logger.info("Loading %s Teaching module" % self.__teaching_name)
                self.__teaching = Teaching(self.__teaching_name)
                # Load teaching module
                self.__teaching.load({'identification': self.__teaching_identification,
                                      'kinematics': self.__kinematics, 'dynamics': self.__dynamics})
                self.__commander.context.add_module_to_judgement("TEACHING_" + self.__teaching_name, self.__teaching)
            except Exception as err:
                self.__teaching = None
                error_message = "Device(%s) failed to load its Teaching module with error %s" \
                                % (self.__name, repr(err))
                raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, error_message)
        else:
            error_message = "Device(%s) do not have Teaching module" % self.__name
            raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, error_message)

    @initialized
    def teaching_identify(self):
        """
            Identify Robot teaching

            :return:
        """
        if self.__teaching_name is not None and self.__teaching is not None:
            identification = self.__teaching.identify(self.__commander)
            if identification is None:
                error_message = "Teaching module can not be identified"
                raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, error_message)
            self.__teaching_identification = identification
            self.__config.set_teaching_identification(self.__teaching_identification)
        else:
            error_message = "Device(%s) do not have Teaching module" % self.__name
            raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, error_message)

    @initialized
    def disable_teaching(self):
        """
            Disable Robot teaching function

            :return:
        """
        if self.__teaching_name is not None and self.__teaching is not None:
            self.__commander.context.remove_module_to_judgement("TEACHING_" + self.__teaching_name)
            self.__teaching_name = None
            self.__teaching = None

    # ///////////////////////////////////////////////////////////
    # Tool function declarations
    # ///////////////////////////////////////////////////////////
    @staticmethod
    def wait(timesecond):
        time.sleep(timesecond)

    # ///////////////////////////////////////////////////////////
    # Test function declarations
    # ///////////////////////////////////////////////////////////
    def move_robot_j(self, joint_ids, target, velocity, acceleration):
        try:
            jmove = Trajectory("joints")
            jmove.load({"joint_ids": self.get_joint_ids()})
            current = self.get_joints(self.get_joint_ids(), indeed=True)
            target_joints = copy.deepcopy(current)
            ids = self.get_joint_ids()
            for i in range(len(ids)):
                for j in range(len(joint_ids)):
                    if str(ids[i]) == str(joint_ids[j]):
                        target_joints[i] = target[j]
            points = [current, target_joints]
            jmove.set(points, velocity, acceleration, PVT_DURATION, 1, False)

            pvts = dict()
            for i in range(len(joint_ids)):
                pvts[joint_ids[i]] = list()
            while True:
                pvt, info = jmove.get()
                if pvt is not None:
                    for i in range(len(ids)):
                        for j in range(len(joint_ids)):
                            if str(ids[i]) == str(joint_ids[j]):
                                pvts[joint_ids[j]].append([pvt[i].position, pvt[i].velocity, PVT_DURATION])
                if not info.success:
                    break
            # print(pvts)
            # Wait for motion stopping
            self.__commander.move_robot_j(joint_ids, pvts)
        except OmniError as e:
            logger.error(e.message_text)
            raise e
        except Exception as err:
            error_message = "Can not generate PVT trajectory with error: %s" % str(err)
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE, error_message)




