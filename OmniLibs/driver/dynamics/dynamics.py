# -*- coding: utf-8 -*-
# Thirdparty
import importlib
import copy

# Location
from OmniLibs.driver.dynamics.modules.defines import *

# Utils
from OmniLibs.utils.error import *
from OmniLibs.utils.check import CheckTypes
from OmniLibs.utils.unit import *
from OmniLibs import logger


# /********************************************************************************************************************/
# /***********************************************      Kinematics      ***********************************************/
# /********************************************************************************************************************/
class Dynamics:
    def __init__(self, name):
        self.__dynamics_name = name
        self.__dynamics = None
        self.__joint_size = 0
        self.__dynamics_table = dict()

    @property
    def dynamics_name(self):
        return self.__dynamics_name

    @property
    def dyn(self):
        return self.__dynamics_table

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def load(self, dyn_table):
        """
            Load dynamics module

            :param dyn_table: Dynamics params.

            :return:
        """
        # Check param
        if not CheckTypes.is_string(self.__dynamics_name):
            self.__dynamics_name = str(self.__dynamics_name)

        if not CheckTypes.is_dictionary(dyn_table):
            error_message = "Dynamics table is not type of dictionary"
            raise ParamError(XIMAGING_ERROR_DYNAMICS_ILLPARAM, error_message)

        self.__joint_size = 0
        for key in dyn_table.keys():
            if not CheckTypes.is_dictionary(dyn_table[key]):
                error_message = "The %s line of DH table is not type of dictionary" % str(i)
                raise ParamError(XIMAGING_ERROR_DYNAMICS_ILLPARAM, error_message)
            if "joint" in key:
                self.__joint_size += 1
                key_words = ['lower', 'upper', 'flip', 'offset', 'type', 'm', 'com', 'i', 'jm', 'b', 'tc', 'g']
            else:
                key_words = ['alpha', 'a', 'd', 'theta']
            for dh_key in key_words:
                if dh_key not in dyn_table[key]:
                    error_message = "The %s line of dynamics table has unrecognized key (%s)" % (key, dh_key)
                    raise ParamError(XIMAGING_ERROR_DYNAMICS_ILLPARAM, error_message)
        self.__dynamics_table = dyn_table

        # Load dynamics
        try:
            package = 'OmniLibs.driver.dynamics.modules'
            module = importlib.import_module(".%s" % self.__dynamics_name, package=package)
            self.__dynamics = module.load(self.__joint_size, dyn_table)
        except ModuleNotFoundError as err:
            error_message = "Could not find %s dynamics package: %s" % (self.__dynamics_name, repr(err))
            raise ExecuteError(XIMAGING_ERROR_DYNAMICS_LOAD, error_message)
        except Exception as err:
            error_message = "Load %s dynamics package failed with error: %s" \
                            % (self.__dynamics_name, repr(err))
            raise ExecuteError(XIMAGING_ERROR_DYNAMICS_LOAD, error_message)

    def rne(self, joints, velocity, acceleration):
        """
            Inverse dynamics

            :param joints: Joint angles.
            :param velocity: Joint velocity.
            :param acceleration: Joint acceleration.

            :return: Joint torque
        """
        # Check param
        if not CheckTypes.is_list_of_numbers(joints, self.__joint_size):
            error_message = "'joints' must be of type int/float list and " \
                            "The length of 'joints' must be matching length of 'joint_ids'."
            raise ParamError(XIMAGING_ERROR_DYNAMICS_ILLPARAM, error_message)

        if not CheckTypes.is_list_of_numbers(velocity, self.__joint_size):
            error_message = "'velocity' must be of type int/float list and " \
                            "The length of 'joints' must be matching length of 'joint_ids'."
            raise ParamError(XIMAGING_ERROR_DYNAMICS_ILLPARAM, error_message)

        if not CheckTypes.is_list_of_numbers(acceleration, self.__joint_size):
            error_message = "'acceleration' must be of type int/float list and " \
                            "The length of 'joints' must be matching length of 'joint_ids'."
            raise ParamError(XIMAGING_ERROR_DYNAMICS_ILLPARAM, error_message)

        # Inverse dynamics
        try:
            return self.__dynamics.rne(copy.deepcopy(joints), copy.deepcopy(velocity), copy.deepcopy(acceleration))
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Inverse dynamics with error: %s" % repr(err)
            raise ExecuteError(XIMAGING_ERROR_DYNAMICS_EXEC, error_message)
