# Thirdparty
import os
import importlib

# Utils
import threading
import time

import resources

from Utils.error import *
from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('AppManager')


# /********************************************************************************************************************/
# /******************************************      Application Manager      *******************************************/
# /********************************************************************************************************************/
class AppManager:
    def __init__(self, interface):
        self.__interface = interface
        self.__apps = dict()
        self.__app_threads = dict()
        self.__app_errors = dict()

    @property
    def apps(self):
        return self.__apps

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def initialize(self):
        """
            Load all apps from destination module directory

            :return:
        """
        module_directory = resources.APPLICATION_MODULE_PATH
        app_names = os.listdir(module_directory)
        app_dirs = dict()
        for app_name in app_names:
            directory = os.path.abspath(os.path.join(module_dictionary, file))
            if os.path.isdir(directory):
                app_dirs[app_name] = directory
        # Load apps
        self.__apps.clear()
        for app_name in app_dicts.keys():
            try:
                module = importlib.import_module(".%s" % app_name, package=app_dirs[app_name])
                app = module.application.Application()
                self.__apps[app_name] = app
            except ModuleNotFoundError as err:
                error_message = "Could not find %s app package" % app_name
                logger.warning(error_message)
            except Exception as err:
                error_message = "Load %s app package failed with error: %s" % (app_name, repr(err))
                logger.warning(error_message)

    def start(self):
        """
            Start all applications

            :return:
        """
        for app_name in self.__apps.keys():
            try:
                app = self.__apps[app_name]
                t = threading.Thread(target=self.__loop, args=(app_name, app, ))
                t.start()
                self.__app_threads[name] = t
            except Exception as err:
                self.__app_errors[name] = err
                error_message = "Start %s app loops with error: %s" % (app_name, repr(err))
                logger.warning(error_message)

    def restart(self, name=None):
        """
            Restart application

            :param name: Specific application name

            :return:
        """
        if name is not None:
            try:
                thread = self.__app_threads[name]
                if thread.isAlive():
                    self.stop(thread)
                t = threading.Thread(target=self.__loop, args=(app_name, app,))
                t.start()
                self.__app_threads[name] = t
            except Exception as err:
                self.__app_errors[name] = err
                error_message = "Start %s app loops with error: %s" % (app_name, repr(err))
                logger.warning(error_message)
        else:
            for name in self.__app_threads.keys():
                try:
                    thread = self.__app_threads[name]
                    if thread.isAlive():
                        self.stop(thread)
                    t = threading.Thread(target=self.__loop, args=(app_name, app,))
                    t.start()
                    self.__app_threads[name] = t
                except Exception as err:
                    self.__app_errors[name] = err
                    error_message = "Start %s app loops with error: %s" % (app_name, repr(err))
                    logger.warning(error_message)

    def stop(self, name=None):
        """
            Stop application

            :param name: Specific application name

            :return:
        """
        if name is not None:
            try:
                thread = self.__app_threads[name]
                self.__async_raise(thread.ident, SystemExit)
            except Exception as err:
                pass
        else:
            for name in self.__app_threads.keys():
                try:
                    thread = self.__app_threads[name]
                    self.__async_raise(thread.ident, SystemExit)
                except Exception as err:
                    pass

    def __loop(self, name, app):
        """
            Loop thread

            :param name: Specific application name
            :param app: Application instance

            :return:
        """
        while True:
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
