# -*- coding: utf-8 -*-
# Thirdparty
import os
import importlib
import threading
import time
import ctypes
import inspect

# Utils
import resources

from Utils.error import *
from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('AppManager')


# /********************************************************************************************************************/
# /******************************************      Application Manager      *******************************************/
# /********************************************************************************************************************/
class AppManagerSingleton(type):
    _instances = {}

    def __call__(cls, *args, **kwargs):
        if cls not in cls._instances:
            cls._instances[cls] = super(AppManagerSingleton, cls).__call__(*args, **kwargs)
        return cls._instances[cls]


class AppManager(object, metaclass=AppManagerSingleton):
    def __init__(self, interface):
        self.__interface = interface
        self.__apps = dict()
        self.__app_loops = dict()
        self.__app_threads = dict()
        self.__app_errors = dict()

    @property
    def apps(self):
        return self.__apps

    @property
    def app_names(self):
        return list(self.__apps.keys())

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def initialize(self):
        """
            Load all apps from destination module directory

            :return:
        """
        import sys
        module_directory = resources.APPLICATION_MODULE_PATH
        sys.path.append(module_directory)
        app_names = os.listdir(module_directory)
        app_dirs = dict()
        for app_name in app_names:
            directory = os.path.abspath(os.path.join(module_directory, app_name))
            if os.path.isdir(directory):
                app_dirs[app_name] = directory
        # Load apps
        self.__apps.clear()
        for app_name in app_dirs.keys():
            try:
                module = importlib.import_module(app_name)
                app = module.application.Application()
                self.__apps[app_name] = app
                self.__app_loops[app_name] = False
            except ModuleNotFoundError as err:
                error_message = "Could not find %s app package with error: %s" % (app_name, repr(err))
                logger.warning(error_message)
            except Exception as err:
                error_message = "Load %s app package failed with error: %s" % (app_name, repr(err))
                logger.warning(error_message)

    def start(self, name=None):
        """
            Start applications

            :return:
        """
        if name is None:
            self.__app_threads.clear()
            self.__app_errors.clear()
            for app_name in self.__apps.keys():
                try:
                    app = self.__apps[app_name]
                    t = threading.Thread(target=self.__loop, args=(app_name, app, ))
                    t.start()
                    self.__app_threads[app_name] = t
                except Exception as err:
                    self.__app_errors[app_name] = err
                    error_message = "Start %s app loops with error: %s" % (app_name, repr(err))
                    logger.warning(error_message)
        else:
            if name not in self.__app_threads.keys():
                try:
                    app = self.__apps[name]
                    t = threading.Thread(target=self.__loop, args=(name, app,))
                    t.start()
                    self.__app_threads[name] = t
                except Exception as err:
                    self.__app_errors[name] = err
                    error_message = "Start %s app loops with error: %s" % (name, repr(err))
                    logger.warning(error_message)
                    raise Exception(error_message)
            else:
                error_message = "%s app started already" % name
                logger.warning(error_message)
                raise Exception(error_message)

    def restart(self, name=None):
        """
            Restart application

            :param name: Specific application name

            :return:
        """
        if name is not None:
            if name in self.__app_threads.keys():
                try:
                    thread = self.__app_threads[name]
                    if thread.isAlive():
                        self.stop(name)
                    app = self.__apps[name]
                    t = threading.Thread(target=self.__loop, args=(name, app,))
                    t.start()
                    self.__app_threads[name] = t
                except Exception as err:
                    self.__app_errors[name] = err
                    error_message = "Restart %s app loops with error: %s" % (name, repr(err))
                    logger.warning(error_message)
                    raise Exception(error_message)
            else:
                error_message = "%s app do not start yet" % name
                logger.warning(error_message)
                raise Exception(error_message)
        else:
            for name in self.__app_threads.keys():
                try:
                    thread = self.__app_threads[name]
                    if thread.isAlive():
                        self.stop(thread)
                    app = self.__apps[name]
                    t = threading.Thread(target=self.__loop, args=(name, app,))
                    t.start()
                    self.__app_threads[name] = t
                except Exception as err:
                    self.__app_errors[name] = err
                    error_message = "Restart %s app loops with error: %s" % (name, repr(err))
                    logger.warning(error_message)

    def stop(self, name=None):
        """
            Stop application

            :param name: Specific application name

            :return:
        """
        if name is not None:
            try:
                print("%s app stopped" % name)
                thread = self.__app_threads[name]
                self.__async_raise(thread.ident, SystemExit)
            except Exception as err:
                pass
            finally:
                self.__app_loops[name] = False
                self.__app_threads.pop(name)
        else:
            for name in self.__app_threads.keys():
                try:
                    thread = self.__app_threads[name]
                    self.__async_raise(thread.ident, SystemExit)
                except Exception as err:
                    pass
                finally:
                    self.__app_loops[name] = False
            self.__app_threads.clear()

    def get_app_sate(self, name=None):
        """
            Get application running state

            :param name: Specific application name

            :return: Application running state
        """
        if name is not None:
            if name not in self.__app_loops.keys():
                return self.__app_loops[name]
            else:
                return ""
        else:
            return self.__app_loops

    def get_app_error(self, name=None):
        """
            Get application error

            :param name: Specific application name

            :return: Application error
        """
        if name is not None:
            if name not in self.__app_errors.keys():
                return self.__app_errors[name]
            else:
                return ""
        else:
            return self.__app_errors

    def emit_signal(self, name, func, args):
        """
            Emit signal to application

            :param name: Specific application name
            :param func: Specific application's function
            :param args: Specific application's arguments

            :return: Singal result
        """
        if name is not None:
            if name in self.__apps.keys():
                app = self.__apps[name]
                function = getattr(app, func)
                return function(**args)

    def __loop(self, name, app):
        """
            Loop thread

            :param name: Specific application name
            :param app: Application instance

            :return:
        """
        print("%s app started" % name)
        self.__app_loops[name] = True
        while self.__app_loops[name]:
            try:
                app.loop(self.__interface)
                time.sleep(0.1)
            except Exception as err:
                self.__app_errors[name] = err
                error_message = "%s app loops failed with err: %s" % (name, repr(err))
                logger.warning(error_message)
                break

    @staticmethod
    def __async_raise(tid, exctype):
        """raises the exception, performs cleanup if needed"""
        tid = ctypes.c_long(tid)
        if not inspect.isclass(exctype):
            exctype = type(exctype)
        res = ctypes.pythonapi.PyThreadState_SetAsyncExc(tid, ctypes.py_object(exctype))
        if res == 0:
            raise Exception("The script stopped")
        elif res != 1:
            # """if it returns a number greater than one, you're in trouble,
            # and you should call it again with exc=NULL to revert the effect"""
            ctypes.pythonapi.PyThreadState_SetAsyncExc(tid, None)
            raise Exception("The script stop failed")
