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
# /***********************************************      Teaching      *************************************************/
# /********************************************************************************************************************/
class Teaching:
    def __init__(self, name):
        self.__teaching_name = name
        self.__teaching = None

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def load(self, arguments=None):
        """
            Load Teaching module

            :return:
        """
        # Check param
        if not CheckTypes.is_string(self.__teaching_name):
            self.__teaching_name = str(self.__teaching_name)

        # Load Teaching
        try:
            package = 'OmniLibs.driver.teaching.modules'
            module = importlib.import_module(".%s" % self.__teaching_name, package=package)
            self.__teaching = module.load(arguments)
        except ModuleNotFoundError as err:
            error_message = "Could not find %s teaching package with error: %s" \
                            % (self.__teaching_name, repr(err))
            raise ParamError(XIMAGING_ERROR_TEACHING_LOAD, error_message)
        except Exception as err:
            error_message = "Load %s teaching package failed with error: %s" \
                            % (self.__teaching_name, repr(err))
            raise ParamError(XIMAGING_ERROR_TEACHING_LOAD, error_message)

    def judge(self, context):
        """
            Judge Robot teaching variables

            :param context: Robot context

            :return:
        """
        try:
            return self.__teaching.judge(context)
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Judge teaching with error: %s" % repr(err)
            raise ExecuteError(XIMAGING_ERROR_TEACHING_EXEC, error_message)

    def identify(self, commander):
        """
            Identify module

            :param commander: Robot commander

            :return:
        """
        try:
            return self.__teaching.identify(commander)
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Identify with error: %s" % repr(err)
            raise ExecuteError(XIMAGING_ERROR_TEACHING_EXEC, error_message)
