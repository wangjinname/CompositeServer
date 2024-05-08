# -*- coding: utf-8 -*-
# Thirdparty
import importlib
import copy

# Utils
from OmniLibs.utils.error import *
from OmniLibs.utils.check import CheckTypes
from OmniLibs.utils.unit import *
from OmniLibs import logger


# /********************************************************************************************************************/
# /***********************************************      Collision      ************************************************/
# /********************************************************************************************************************/
class Collision:
    def __init__(self, name):
        self.__collision_name = name
        self.__collision = None

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def load(self, arguments=None):
        """
            Load Collision module

            :return:
        """
        # Check param
        if not CheckTypes.is_string(self.__collision_name):
            self.__collision_name = str(self.__collision_name)

        # Load Collision
        try:
            package = 'OmniLibs.driver.collision.modules'
            module = importlib.import_module(".%s" % self.__collision_name, package=package)
            self.__collision = module.load(arguments)
        except ModuleNotFoundError as err:
            error_message = "Could not find %s collision package with error: %s" \
                            % (self.__collision_name, repr(err))
            raise ParamError(XIMAGING_ERROR_COLLISION_LOAD, error_message)
        except Exception as err:
            error_message = "Load %s collision package failed with error: %s" \
                            % (self.__collision_name, repr(err))
            raise ParamError(XIMAGING_ERROR_COLLISION_LOAD, error_message)

    def judge(self, context):
        """
            Judge Robot is collision or not

            :param context: Robot context

            :return:
        """
        try:
            return self.__collision.judge(context)
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Judge collision with error: %s" % repr(err)
            raise ExecuteError(XIMAGING_ERROR_COLLISION_EXEC, error_message)

    def set_level(self, level):
        """
            Set Robot collision level

            :param level: Collision level

            :return:
        """
        try:
            return self.__collision.set_level(level)
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Set collision level with error: %s" % repr(err)
            raise ExecuteError(XIMAGING_ERROR_COLLISION_EXEC, error_message)

    def identify(self, commander):
        """
            Identify module

            :param commander: Robot commander

            :return:
        """
        try:
            return self.__collision.identify(commander)
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Identify with error: %s" % repr(err)
            raise ExecuteError(XIMAGING_ERROR_COLLISION_EXEC, error_message)

    def recover(self):
        """
            Recover form collision state

            :return:
        """
        try:
            return self.__collision.recover()
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Recover with error: %s" % repr(err)
            raise ExecuteError(XIMAGING_ERROR_COLLISION_EXEC, error_message)
