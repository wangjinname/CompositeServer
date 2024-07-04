# -*- coding: utf-8 -*-
# Thirdparty
import configparser
import os
import json
import importlib

# Location
from OmniLibs import OMNILIBS_COMPO_PATH, OMNILIBS_ROBOT_CONFIG_PATH, OMNILIBS_EOAT_CONFIG_PATH

# Utils
from OmniLibs.utils.error import *
from OmniLibs.utils.check import CheckTypes
from OmniLibs import logger


# /********************************************************************************************************************/
# /*********************************************      Config Loader      **********************************************/
# /********************************************************************************************************************/
class EOATConfig:
    __CONNECTION = 'CONNECTION'
    __PARAMETERS = 'PARAMETERS'
    __KINEMATICS = 'KINEMATICS'
    __DYNAMICS = 'DYNAMICS'

    @staticmethod
    def read_parameter(config_type, config_parameter, config_file):
        if config_type not in config_file.sections():
            error_message = "Config file %s doesn't contain section %s" % (config_file, config_type)
            raise Exception(error_message)
        if config_parameter not in config_file[config_type]:
            error_message = "Parameter '%s' in [%s] could not be read" % (str(config_parameter), str(config_type))
            raise Exception(error_message)
        return config_file[config_type][config_parameter]

    @staticmethod
    def check_parameter(config_type, config_parameter, config_file):
        if config_type not in config_file:
            return False
        if config_parameter is not None:
            if config_parameter not in config_file[config_type]:
                return False
        return True

    def __init__(self, name):
        # Module name and path
        self.__name = name
        self.__file_path = os.path.join(OMNILIBS_EOAT_CONFIG_PATH, name, 'parameters')
        # Parameters
        self.__bus = None
        self.__connections = dict()
        self.__parameters = dict()
        self.__kinematics = dict()
        self.__dynamics = dict()

    def load(self):
        # Name check
        if not os.path.exists(self.__file_path):
            raise ConfigError(XIMAGING_ERROR_EOAT_CONFIG, "Unknown config file (%s)" % self.__name)
        self.__load_components()
        return self

    def __load_components(self):
        try:
            config_file = configparser.ConfigParser(inline_comment_prefixes=('#', ';'))
            config_file.read(self.__file_path)
            self.__read_connection(config_file)
            self.__read_parameters(config_file)
            self.__read_kinematics(config_file)
            self.__read_dynamics(config_file)
        except Exception as err:
            raise ConfigError(XIMAGING_ERROR_EOAT_CONFIG, "Read base parameters with error: %s" % repr(err))
        except configparser.DuplicateOptionError:
            error_message = "Two parameters in '%s' have the same name" % self.__file_path
            raise ConfigError(XIMAGING_ERROR_EOAT_CONFIG, error_message)
        except configparser.DuplicateSectionError:
            error_message = "Two parameter sections in '%s' have the same name" % self.__file_path
            raise ConfigError(XIMAGING_ERROR_EOAT_CONFIG, error_message)
        except configparser.MissingSectionHeaderError:
            error_message = "A section in '%s' is missing" % self.__file_path
            raise ConfigError(XIMAGING_ERROR_EOAT_CONFIG, error_message)
        return self

    def __read_connection(self, file):
        if 'bus' in file[self.__CONNECTION]:
            self.__bus = self.read_parameter(self.__CONNECTION, 'bus', file)
        self.__connections = json.loads(self.read_parameter(self.__CONNECTION, 'connections', file), strict=False)

    def __read_parameters(self, file):
        if self.check_parameter(self.__PARAMETERS, None, file):
            for key in file[self.__PARAMETERS]:
                self.__parameters[key] = file[self.__PARAMETERS][key]

    def __read_kinematics(self, file):
        x = float(self.read_parameter(self.__KINEMATICS, 'x', file))
        y = float(self.read_parameter(self.__KINEMATICS, 'y', file))
        z = float(self.read_parameter(self.__KINEMATICS, 'z', file))
        roll = float(self.read_parameter(self.__KINEMATICS, 'roll', file))
        pitch = float(self.read_parameter(self.__KINEMATICS, 'pitch', file))
        yaw = float(self.read_parameter(self.__KINEMATICS, 'yaw', file))
        self.__kinematics = {"x": x, "y": y, "z": z, "roll": roll, "pitch": pitch, "yaw": yaw}

    def __read_dynamics(self, file):
        mass = float(self.read_parameter(self.__DYNAMICS, 'mass', file))
        com_x = float(self.read_parameter(self.__DYNAMICS, 'com_x', file))
        com_y = float(self.read_parameter(self.__DYNAMICS, 'com_y', file))
        com_z = float(self.read_parameter(self.__DYNAMICS, 'com_z', file))
        self.__dynamics = {"mass": mass, "com_x": com_x, "com_y": com_y, "com_z": com_z}

    @property
    def bus(self):
        return self.__bus

    @property
    def connections(self):
        return self.__connections

    @property
    def parameters(self):
        return self.__parameters

    @property
    def kinematics(self):
        return self.__kinematics

    @property
    def dynamics(self):
        return self.__dynamics


# /********************************************************************************************************************/
# /**************************************************      EOAT      **************************************************/
# /********************************************************************************************************************/
# Constants used for working mode
OFFLINE = 0
ONLINE = 1


class EOAT:
    def __init__(self):
        # EOAT name
        self.__name = None
        # Connect mode (ONLINE or OFFLINE)
        self.__mode = OFFLINE
        # Communication connection
        self.__connections = None
        # EOAT module
        self.__EOAT = None
        # EOAT config
        self.__config = None

    @property
    def name(self):
        return self.__name

    @property
    def config(self):
        return self.__config

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def load(self, name, mode, connections):
        """
            Load EOAT.

            :param name: name of EOAT.
            :param mode: connect mode (ONLINE or OFFLINE).
            :param connections: Communication connection, using in series type.

            :return:
        """
        if not CheckTypes.is_string(name):
            name = str(name)

        self.__config = EOATConfig(name)
        self.__config.load()

        if mode == ONLINE:
            # Load EOAT
            try:
                package = 'OmniLibs.driver.EOAT.modules'
                module = importlib.import_module(".%s" % name, package=package)
                self.__EOAT = module.load(self.__config.bus, self.__config.connections,
                                          connections, self.__config.parameters)
            except ModuleNotFoundError as err:
                error_message = "Could not find %s EOAT package with error: %s" % (name, repr(err))
                raise ParamError(XIMAGING_ERROR_EOAT_LOAD, error_message)
            except Exception as err:
                error_message = "Load %s EOAT package failed with error: %s" % (name, repr(err))
                raise ParamError(XIMAGING_ERROR_EOAT_LOAD, error_message)

        self.__name = name
        self.__mode = mode
        self.__connections = connections

    def emit_signal(self, func, args):
        """
            Emit EOAT signals
        """
        if self.__mode == ONLINE:
            function = getattr(self.__EOAT, func)
            return function(**args)
        return None

    def unload(self):
        """
            Unload end effector.

            :return:
        """
        if self.__mode == ONLINE:
            self.__EOAT.unload()

        self.__name = None
        self.__mode = OFFLINE
        self.__connections = None
        self.__config = None
