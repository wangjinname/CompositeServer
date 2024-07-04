# -*- coding: utf-8 -*-
import configparser
import os
import threading

import resources


class ConfigureLoaderSingleton(type):
    """
        Biosen驱动配置加载器单例类
    """
    _instances = {}

    def __call__(cls, *args, **kwargs):
        if cls not in cls._instances:
            cls._instances[cls] = super(ConfigureLoaderSingleton, cls).__call__(*args, **kwargs)
        return cls._instances[cls]


class ConfigureLoader(object, metaclass=ConfigureLoaderSingleton):
    def __init__(self):
        """
            Biosen驱动配置加载器
        """
        self.__configure_file = configparser.ConfigParser(inline_comment_prefixes=('#', ';'))
        self.__configure_file.read(os.path.join(resources.BIOSEN_CONFIG_PATH, "config.ini"))

    @staticmethod
    def __read_parameter(config_type, config_parameter, config_file):
        """
            读配置文件

            :param config_type: 配置类型
            :param config_parameter: 配置参数
            :param config_file: 文件路径
            :return:
        """
        if config_type not in config_file:
            error_message = "Section '%s' could not be read." % str(config_type)
            raise Exception(error_message)
        if config_parameter not in config_file[config_type]:
            error_message = "Parameter '%s' in ['%s'] could not be read." % (str(config_parameter), str(config_type))
            raise Exception(error_message)
        return config_file[config_type][config_parameter]

    @staticmethod
    def __check_parameter(config_type, config_parameter, config_file):
        """
            检查配置文件

            :param config_type: 配置类型
            :param config_parameter: 配置参数
            :param config_file: 文件路径
            :return:
        """
        if config_type not in config_file:
            return False
        if config_parameter is not None:
            if config_parameter not in config_file[config_type]:
                return False
        return True

    @staticmethod
    def __write_parameter(config_type, config_parameter, config_value, config_file):
        """
            写配置文件

            :param config_type: 配置类型
            :param config_parameter: 配置参数
            :param config_value: 配置值
            :param config_file: 文件路径
            :return:
        """
        if not config_file.has_section(config_type):
            config_file.add_section(config_type)
        config_file.set(config_type, config_parameter, config_value)

    def get_config(self, section, key):
        """
            获取配置

            :param section: 配置节
            :param key: 配置关键字
            :return:
        """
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
        """
            检查配置

            :param section: 配置节
            :param key: 配置关键字
            :return:
        """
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
        """
            设置配置

            :param section: 配置节
            :param key: 配置关键字
            :param value: 配置值
            :return:
        """
        try:
            self.__write_parameter(section, key, value, self.__configure_file)
            self.__configure_file.write(open(os.path.join(resources.BIOSEN_CONFIG_PATH, "config.ini"), "w"))
        except configparser.DuplicateOptionError:
            error_message = 'Two parameters have the same name.'
            raise Exception(error_message)
        except configparser.DuplicateSectionError:
            error_message = 'Two parameter sections have the same name.'
            raise Exception(error_message)
        except configparser.MissingSectionHeaderError:
            error_message = 'A section is missing.'
            raise Exception(error_message)
