import configparser
import os
import time

from .mobile_speech_platform_interface import *


# /********************************************************************************************************************/
# /**********************************************      Confiure Loader      *******************************************/
# /********************************************************************************************************************/
class MyConfigParser(configparser.ConfigParser):
    def __init__(self, *args):
        configparser.ConfigParser.__init__(self, *args)

    def optionxform(self, optionstr):
        return optionstr


class ConfigureLoader(object):
    def __init__(self, name):
        self.__path = os.path.abspath(os.path.join(os.path.dirname(__file__), 'config', 'config.ini'))
        self.__configure_file = MyConfigParser()
        self.__configure_file.read(self.__path)

    @staticmethod
    def __read_parameter(config_type, config_parameter, config_file):
        if config_type not in config_file:
            error_message = "Section '%s' could not be read." % str(config_type)
            raise Exception(error_message)
        if config_parameter not in config_file[config_type]:
            error_message = "Parameter '%s' in ['%s'] could not be read." % (str(config_parameter), str(config_type))
            raise Exception(error_message)
        return config_file[config_type][config_parameter]

    @staticmethod
    def __check_parameter(config_type, config_parameter, config_file):
        if config_type not in config_file:
            return False
        if config_parameter is not None:
            if config_parameter not in config_file[config_type]:
                return False
        return True

    @staticmethod
    def __write_parameter(config_type, config_parameter, config_value, config_file):
        if not config_file.has_section(config_type):
            config_file.add_section(config_type)
        config_file.set(config_type, config_parameter, config_value)

    def get_config(self, section, key):
        try:
            return self.__read_parameter(section, key, self.__configure_file)
        except configparser.DuplicateOptionError:
            error_message = 'Two parameters have the same name.'
            raise Exception(error_message)
        except configparser.DuplicateSectionError:
            error_message = 'Two parameter sections have the same name.'
            raise Exception(error_message)
        except configparser.MissingSectionHeaderError:
            error_message = 'A section is missing.'
            raise Exception(error_message)

    def check_config(self, section, key=None):
        try:
            return self.__check_parameter(section, key, self.__configure_file)
        except configparser.DuplicateOptionError:
            error_message = 'Two parameters have the same name.'
            raise Exception(error_message)
        except configparser.DuplicateSectionError:
            error_message = 'Two parameter sections have the same name.'
            raise Exception(error_message)
        except configparser.MissingSectionHeaderError:
            error_message = 'A section is missing.'
            raise Exception(error_message)

    def set_config(self, section, key, value):
        try:
            self.__write_parameter(section, key, str(value), self.__configure_file)
            with open(self.__path, "w") as file:
                self.__configure_file.write(file)
        except configparser.DuplicateOptionError:
            error_message = 'Two parameters have the same name.'
            raise Exception(error_message)
        except configparser.DuplicateSectionError:
            error_message = 'Two parameter sections have the same name.'
            raise Exception(error_message)
        except configparser.MissingSectionHeaderError:
            error_message = 'A section is missing.'
            raise Exception(error_message)


# /********************************************************************************************************************/
# /************************************      Mobile Speech Platform Application      **********************************/
# /********************************************************************************************************************/
class Application(object):
    def __init__(self):
        print("Load Mobile Speech Platform instance")

    def loop(self, interface):
        # Application manager will execute this function in 100ms
        # Do not block this function for a long time
        print("Mobile Speech Platform loop")
        time.sleep(3)
        return
