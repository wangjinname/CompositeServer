# -*- coding: utf-8 -*-
import os
import threading
import inspect
import ctypes
import ast
import time

from Utils.error import ScriptError, \
    XIMAGING_ERROR_SCRIPT_UNKNOWN, \
    XIMAGING_ERROR_SCRIPT_RUNNING, \
    XIMAGING_ERROR_SCRIPT_FAILED

from .database.project import Project
from resources import WORKSPACE_PATH, DOM_PATH


class ScriptExecSingleton(type):
    """
        脚本执行单例类
    """
    _instances = {}

    def __call__(cls, *args, **kwargs):
        if cls not in cls._instances:
            cls._instances[cls] = super(ScriptExecSingleton, cls).__call__(*args, **kwargs)
        return cls._instances[cls]


class ScriptExec(object, metaclass=ScriptExecSingleton):
    """
        脚本执行
    """
    SCRIPT_PROJECT = 'DefaultScript'

    def __init__(self):
        if not Project().check(self.SCRIPT_PROJECT, WORKSPACE_PATH):
            Project().create(self.SCRIPT_PROJECT, WORKSPACE_PATH)
        self.project = Project().load(self.SCRIPT_PROJECT, WORKSPACE_PATH)

        self.__component = None
        self.__exec = None
        self.__error = None
        self.__is_running = False
        self.__params = None
        self.__returns = dict()

    @property
    def component(self):
        return self.__component

    @property
    def params(self):
        return self.__params

    @property
    def returns(self):
        return self.__returns

    @property
    def is_running(self):
        return self.__exec is not None

    def exec_script_by_name(self, component, name, params, block=True):
        contents = self.project.script.get(name)
        return self.exec_script(component, contents, params, block)

    def exec_script(self, component, contents, params, block=True):
        print("Exec component:{0}, contents:{1}, params:{2}".format(component, contents, params))
        if not self.__is_running:
            if isinstance(params, str):
                params = ast.literal_eval(params)

            if contents is None:
                raise ScriptError(XIMAGING_ERROR_SCRIPT_FAILED, "Content is None")

            self.__component = component
            self.__error = None
            self.__exec = threading.Thread(target=self.__exec_script, args=(contents, params))
            self.__exec.start()
            if block:
                self.__exec.join()
                self.__component = None
                self.__exec = None
                if self.__error:
                    raise ScriptError(XIMAGING_ERROR_SCRIPT_FAILED,
                                      "Execute script error: %s." % repr(self.__error))
            return self.__returns
        else:
            raise ScriptError(XIMAGING_ERROR_SCRIPT_RUNNING, "The script is running")

    def stop(self):
        if self.__is_running:
            try:
                if self.__exec.isAlive():
                    self.__stop_thread(self.__exec)
                self.__component = None
                self.__exec = None
                self.__error = None
            except Exception as err:
                ScriptError(XIMAGING_ERROR_SCRIPT_UNKNOWN, "Unknown script error: %s." % repr(err))
        else:
            raise ScriptError(XIMAGING_ERROR_SCRIPT_RUNNING, "The script is running")

    def get_status(self):
        if self.__error is not None:
            return self.__is_running, str(self.__error)
        else:
            return self.__is_running, ""

    def __async_raise(self, tid, exctype):
        """raises the exception, performs cleanup if needed"""
        tid = ctypes.c_long(tid)
        if not inspect.isclass(exctype):
            exctype = type(exctype)
        res = ctypes.pythonapi.PyThreadState_SetAsyncExc(tid, ctypes.py_object(exctype))
        if res == 0:
            raise ScriptError(XIMAGING_ERROR_SCRIPT_RUNNING, "The script stopped")
        elif res != 1:
            # """if it returns a number greater than one, you're in trouble,
            # and you should call it again with exc=NULL to revert the effect"""
            ctypes.pythonapi.PyThreadState_SetAsyncExc(tid, None)
            raise ScriptError(XIMAGING_ERROR_SCRIPT_RUNNING, "The script stop failed")

    def __stop_thread(self, thread):
        while self.__is_running:
            time.sleep(0.2)
        # try:
        #     self.__async_raise(thread.ident, SystemExit)
        # finally:
        #     self.__is_running = False

    def __exec_script(self, contents, params):
        try:
            self.__is_running = True
            contents = """%s""" % str(contents)
            self.__params = params
            print("**************************************************************************************")
            print("Exec script with params: %s" % params)
            print("--------------------------------------------------------------------------------------")
            print("Executing")
            exec(contents)
            print("--------------------------------------------------------------------------------------")
            print("Exec finish")
            print("**************************************************************************************")
        except Exception as error:
            self.__error = error
        finally:
            self.__is_running = False
            self.__params = None

    # 2024.04.15 nyz add
    def save_program_xml_txt(self, program_name, xml_txt):
        with open(os.path.join(DOM_PATH, program_name), 'w', encoding='utf-8') as file:
            file.write(xml_txt)

    def get_all_program_name(self):
        return os.listdir(DOM_PATH)

    def show_program_by_name(self, program_name):
        with open(os.path.join(DOM_PATH, program_name), 'r', encoding='utf-8') as file:
            content = file.read()
            file.close()
            return content

    def delete_program(self, program_name):
        os.remove(os.path.join(DOM_PATH, program_name))
    # 2024.04.15 nyz update end
