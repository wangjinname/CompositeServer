import configparser
import os


class ConfigureLoader(object):
    def __init__(self):
        self.__configure_file = configparser.ConfigParser()
        self.__configure_file.read(os.path.join(os.path.abspath(os.path.dirname(os.path.dirname(__file__))),
                                                "config", "config.ini"))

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


configureloader = ConfigureLoader()
