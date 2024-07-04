# -*- coding: utf-8 -*-
import configparser
import os
import pickle
import shutil

from . import *
from .robotdb import RobotDatabase


class DBObject:

    class Get:
        def __init__(self, db):
            self.db = db

        def __call__(self, *args, **kwargs): pass

    class Save:
        def __init__(self, db):
            self.db = db

        def __call__(self, *args, **kwargs): pass

    class Delete:
        def __init__(self, db):
            self.db = db

        def __call__(self, *args, **kwargs): pass

    class List:
        def __init__(self, db):
            self.db = db

        def __call__(self):
            values = self.db.get('name')
            names = []
            for value in values:
                names.append(value['name'])

            return names

    def __init__(self): pass


class Script(DBObject):

    class Get(DBObject.Get):
        def __init__(self, db, dir):
            DBObject.Get.__init__(self, db)
            self.dir = dir

        def __call__(self, name):
            if not isinstance(name, str):
                error_message = "argument 'name' must be type str"
                raise StorageError(XIMAGING_ERROR_PROJ_NAME_TYPE, error_message)

            data = None
            value = self.db.get('id', name=name)
            if len(value) == 0:
                return data
            else:
                file = os.path.join(self.dir, name)
                if not os.path.exists(file):
                    assert len(value) == 1
                    self.db.delete(value[0]['id'])
                    return data

                file = os.path.join(self.dir, name)
                try:
                    with open(file, 'rb') as fw:
                        data = pickle.load(fw)
                        fw.close()
                    return data
                except Exception as e:
                    raise StorageError(XIMAGING_ERROR_PROJ_LOAD, str(e))

    class Save(DBObject.Save):
        def __init__(self, db, dir):
            DBObject.Save.__init__(self, db)
            self.dir = dir

        def __call__(self, name, code):
            if not isinstance(name, str):
                error_message = "argument 'name' must be type str"
                raise StorageError(XIMAGING_ERROR_PROJ_NAME_TYPE, error_message)

            if not isinstance(code, str):
                error_message = "argument 'code' must be type str"
                raise StorageError(XIMAGING_ERROR_PROJ_CONTENT_TYPE, error_message)

            value = self.db.get('id', name=name)
            if len(value) == 0:
                self.db.add(name=name)
            else:
                assert len(value) == 1
                self.db.edit(value[0]['id'])

            file = os.path.join(self.dir, name)
            try:
                with open(file, 'wb') as fw:
                    pickle.dump(code, fw, -1)
                    fw.close()
            except Exception as e:
                raise StorageError(XIMAGING_ERROR_PROJ_DUMP, str(e))

    class Delete(DBObject.Delete):
        def __init__(self, db, dir):
            DBObject.Delete.__init__(self, db)
            self.dir = dir

        def __call__(self, name):
            if not isinstance(name, str):
                error_message = "argument 'name' must be type str"
                raise StorageError(XIMAGING_ERROR_PROJ_NAME_TYPE, error_message)

            value = self.db.get('id', name=name)
            if len(value) == 0:
                error_message = name + ' does not exist in this project'
                raise StorageError(XIMAGING_ERROR_PROJ_NAME_NOT_EXIST, error_message)

            assert len(value) == 1
            self.db.delete(value[0]['id'])
            file = os.path.join(self.dir, name)
            if os.path.exists(file):
                os.remove(file)

    def __init__(self, db, dir):
        DBObject.__init__(self)
        dir = os.path.join(dir, const.SCRIPT_DIR)
        if not (os.path.exists(dir)):
            os.makedirs(dir, exist_ok=True)
        self.get = self.Get(db, dir)
        self.save = self.Save(db, dir)
        self.delete = self.Delete(db, dir)
        self.list = self.List(db)


class Project:

    def __init__(self):
        self._version = None
        self._name = None
        self._database = None

    @property
    def name(self):
        return self._name

    @staticmethod
    def get_project_list(path=None):
        if path is None:
            path = WORKSPACE_PATH

        project_list = []
        if not os.path.exists(path):
            return project_list

        for name in os.listdir(path):
            dir = os.path.join(path, name)
            if os.path.isdir(dir):
                project_list.append(name)

        return project_list

    @staticmethod
    def create(name, path=None):
        if path is None:
            path = WORKSPACE_PATH
        dir = os.path.join(path, name)
        if os.path.exists(dir):
            error_message = 'Project ' + name + ' has existed in ' + path
            raise StorageError(XIMAGING_ERROR_PROJ_NAME_EXIST, error_message)

        os.makedirs(dir)

        # create info file
        info_file = os.path.join(dir, const.INFO_FILE)

        conf = configparser.ConfigParser(inline_comment_prefixes=('#', ';'))  # 实例化
        conf.read(info_file)  # 打开conf
        conf.add_section('INFO')
        conf.set('INFO', 'project', name)
        conf.set('INFO', 'version', '1.0')
        with open(info_file, "w") as fw:
            conf.write(fw)

        # create script directory
        script_dir = os.path.join(dir, const.SCRIPT_DIR)
        os.makedirs(script_dir)

    @staticmethod
    def delete_project(name, path=None):
        if path is None:
            path = WORKSPACE_PATH

        dir = os.path.join(path, name)
        if not os.path.exists(dir):
            error_message = 'Project ' + name + ' does not have existed in ' + path
            raise StorageError(XIMAGING_ERROR_PROJ_NAME_NOT_EXIST, error_message)

        shutil.rmtree(dir)

    def load(self, project_name, path=None):
        if path is None:
            path = WORKSPACE_PATH
        dir = os.path.join(path, project_name)

        def _read_parameter(config_type, config_parameter, config_file):
            if config_parameter not in config_file[config_type]:
                error_message = str(config_parameter) + " could not be read."
                raise StorageError(XIMAGING_ERROR_PROJ_READ_PARAM, error_message)
            return config_file[config_type][config_parameter]

        if not os.path.exists(dir):
            error_message = 'Directory ' + str(dir) + " doesn't exist."
            raise StorageError(XIMAGING_ERROR_PROJ_DIR_NOT_EXIST, error_message)
        if not os.path.isdir(dir):
            error_message = str(dir) + " is not a directory."
            raise StorageError(XIMAGING_ERROR_PROJ_DIR_ILLEGAL, error_message)

        info_file = os.path.join(dir, const.INFO_FILE)
        if not os.path.exists(info_file):
            error_message = const.INFO_FILE + ' is missing in this project'
            raise StorageError(XIMAGING_ERROR_PROJ_NOT_EXIST, error_message)

        info = configparser.ConfigParser(strict=True)
        info.read(info_file)
        self._version = _read_parameter('INFO', 'version', info)
        self._name = _read_parameter('INFO', 'project', info)

        # load database
        sql_file = os.path.join(dir, const.SQL_FILE)
        self._database = RobotDatabase(sql_file)
        self.script = Script(self._database.script, dir)
        return self

    @staticmethod
    def check(project_name, path=None):
        if path is None:
            path = WORKSPACE_PATH
        dir = os.path.join(path, project_name)

        if not os.path.exists(dir):
            return False
        if not os.path.isdir(dir):
            return False

        info_file = os.path.join(dir, const.INFO_FILE)
        if not os.path.exists(info_file):
            return False
        return True





