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
# /***********************************************      Trajectory      ***********************************************/
# /********************************************************************************************************************/
class Trajectory:
    def __init__(self, name):
        self.__trajectory_name = name
        self.__trajectory = None

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def load(self, arguments=None):
        """
            Load Trajecotry module

            :return:
        """
        # Check param
        if not CheckTypes.is_string(self.__trajectory_name):
            self.__trajectory_name = str(self.__trajectory_name)

        # Load Trajecotry
        try:
            package = 'OmniLibs.driver.trajectory.modules'
            module = importlib.import_module(".%s" % self.__trajectory_name, package=package)
            self.__trajectory = module.load(arguments)
        except ModuleNotFoundError as err:
            error_message = "Could not find %s trajectory package" % self.__trajectory_name
            raise ParamError(XIMAGING_ERROR_TRAJECTORY_LOAD, error_message)
        except Exception as err:
            error_message = "Load %s trajectory package failed with error: %s" \
                            % (self.__trajectory_name, repr(err))
            raise ParamError(XIMAGING_ERROR_TRAJECTORY_LOAD, error_message)

    def set(self, poses, velocity, acceleration, delta_t, loop, closed):
        """
            Set poses to trajectory generator

            :param poses: Robot poses
            :param velocity: Max velocity for trajectory
            :param acceleration: Max acceleration for trajectory
            :param delta_t: Delta time
            :param loop: Trajectory loops
            :param closed: Trajectory is closed or not

            :return:
        """
        try:
            return self.__trajectory.set(poses, velocity, acceleration, delta_t, loop, closed)
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Trajectory set poses with error: %s" % repr(err)
            raise ExecuteError(XIMAGING_ERROR_TRAJECTORY_EXEC, error_message)

    def add(self, poses, velocity=None):
        """
            Add poses to trajectory generator

            :param poses: Robot poses
            :param velocity: Max velocity for trajectory

            :return:
        """
        try:
            return self.__trajectory.add(poses, velocity)
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Trajectory set poses with error: %s" % repr(err)
            raise ExecuteError(XIMAGING_ERROR_TRAJECTORY_EXEC, error_message)

    def get(self):
        """
            Get PVT point from trajectory generator

            :return: PVT point and info
        """
        try:
            return self.__trajectory.get()
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Trajectory get pvts with error: %s" % repr(err)
            raise ExecuteError(XIMAGING_ERROR_TRAJECTORY_EXEC, error_message)

    def reset(self):
        """
            Reset trajectory generator

            :return:
        """
        try:
            return self.__trajectory.reset()
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Trajectory reset generator with error: %s" % repr(err)
            raise ExecuteError(XIMAGING_ERROR_TRAJECTORY_EXEC, error_message)
