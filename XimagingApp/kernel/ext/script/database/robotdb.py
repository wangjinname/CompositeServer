# -*- coding: utf-8 -*-
import json
import sqlite3
import time

from . import *


def _handle_database(func):
    '''
    This is a decorator function to open a storage file, save any changes, and close the file.
    The function wrapped by this decorator can not be a static function.
    It prepares self.connection and self.cursor for the use of the wrapped function.
    :param func: wrapped function
    :return: returned value of the wrapped function
    '''

    def _wrapped_func(*args, **kargs):
        _self = args[0]
        if _self.table.database.connection_number == 0:
            _self.table.database.connection = sqlite3.connect(_self.table.database.file_path)
            _self.table.database.cursor = _self.table.database.connection.cursor()
        _self.table.database.connection_number += 1
        try:
            ans = func(*args, **kargs)
        except sqlite3.OperationalError:
            error_message = 'your version of the storage is no longer supported.'
            raise StorageError(XIMAGING_ERROR_DB_VERSION, error_message)
        except sqlite3.ProgrammingError:
            error_message = 'succession of commands was too fast for storage.'
            raise StorageError(XIMAGING_ERROR_DB_FAST_FOR_STORAGE, error_message)

        else:
            _self.table.database.connection.commit()
        finally:
            _self.table.database.connection_number -= 1
            if _self.table.database.connection_number == 0:
                _self.table.database.connection.close()
                _self.table.database.connection = None
                _self.table.database.cursor = None
        return ans

    return _wrapped_func


class Database:
    __qualname__ = 'Database'

    def __init__(self, file_name):
        self.file_path = file_name
        self.connection = None
        self.cursor = None
        self.connection_number = 0


class RobotDatabase(Database):
    __qualname__ = 'RobotDatabase'

    def __init__(self, file_name):
        Database.__init__(self, file_name)
        self.track = Track(self)
        self.path = Path(self)
        self.script = Script(self)
        self.pose = Pose(self)


class Table:
    __qualname__ = 'Table'

    class Get:
        __qualname__ = 'Table.Get'

        def __init__(self, table):
            self.element_id = None
            self.table = table
            self.columns = []
            self.elements = []

        @_handle_database
        def __call__(self, *args, **kargs):
            '''
            retrieve an element from the storage.
            :param element_id: id of the element. if id is None, all elements are retrieved.
            :return: [id, name, joint_angles]
            :rtype: dict or list
            '''
            self.prepare_arguments(*args)
            self.create_sql_and_execute(**kargs)
            self.prepare_elements()
            return self.elements

        def prepare_arguments(self, *args):
            self.__init__(self.table)
            if len(args) == 0:
                self.columns = self.table.columns.copy()
            else:
                if type(args[0]) is int:
                    self.element_id = str(args[0])
                    if len(args) == 1:
                        self.columns = self.table.columns.copy()
                    else:
                        self.columns = list(args)[1:]
                else:
                    self.columns = list(args)
            for column in self.columns:
                if column not in self.table.columns:
                    assertion_message = 'a column "' + column + '" does not exist in table "' + self.table.table_name + '".'
                    raise StorageError(XIMAGING_ERROR_DB_COL_NOT_EXIST, assertion_message)

        def create_sql_and_execute(self, **kargs):
            self.table.database.connection.commit()
            sql_string = 'SELECT '
            sql_string += ', '.join(self.columns)
            sql_string += ' FROM ' + self.table.table_name
            if self.element_id is None:
                if len(kargs) > 0:
                    column_values = kargs.copy()
                    for (key, value) in column_values.items():
                            column_values[key] = str(value)
                    sql_string += ' WHERE '
                    sql_string += ' AND '.join([key + '=:' + key for (key, _) in column_values.items()])
                    self.table.database.cursor.execute(sql_string, column_values)
                else:
                    self.table.database.cursor.execute(sql_string)
            else:
                sql_string += ' WHERE id=:id'
                self.table.database.cursor.execute(sql_string, {'id': self.element_id})

        def prepare_elements(self):
            element_data = self.table.database.cursor.fetchall()
            for i in range(len(element_data)):
                self.elements.append(dict(zip(self.columns, list(element_data[i]))))
            for column in self.columns:
                if self.table.column_types[column] == 'BLOB':
                    for i in range(len(self.elements)):
                        try:
                            self.elements[i][column] = None if self.elements[i][column] is None else json.loads(self.elements[i][column], strict=False)
                        except ValueError:
                            error_message = 'your version of the storage is no longer supported.'
                            raise StorageError(XIMAGING_ERROR_DB_VERSION, error_message)

    class Add:
        __qualname__ = 'Table.Add'

        def __init__(self, table):
            self.table = table
            self.column_values = {}

        @_handle_database
        def __call__(self, **kwargs):
            '''
            add a element to the storage.
            :param name: name of the element.
            :param joint_angles: list of floats representing the angles of each kinematic joint.
            :return: id of last created entry
            '''
            self.prepare_arguments(**kwargs)
            self.check_overwrite()
            self.create_sql_and_execute()

        def prepare_arguments(self, **kwargs):
            self.__init__(self.table)
            self.column_values = kwargs.copy()
            self.column_values['created'] = time.strftime('%Y-%m-%d %H:%M')
            self.column_values['modified'] = time.strftime('%Y-%m-%d %H:%M')
            if len(self.column_values) != len(self.table.columns) - 1:
                assertion_message = 'all columns except id must be defined in order to add an element.'
                raise StorageError(XIMAGING_ERROR_DB_ADD_ELEMENT, assertion_message)
            for column_name in self.column_values:
                if column_name not in self.table.columns:
                    assertion_message = 'a column "' + column_name + '" does not exist.'
                    raise StorageError(XIMAGING_ERROR_DB_COL_NOT_EXIST, assertion_message)

        def check_overwrite(self):
            existing_id = self.table.get(name=self.column_values['name'])
            if len(existing_id) > 0:
                for id in existing_id:
                    self.table.delete(id)

        def create_sql_and_execute(self):
            for column_name in self.column_values:
                if self.table.column_types[column_name] == 'BLOB':
                    self.column_values[column_name] = json.dumps(self.column_values[column_name], ensure_ascii=False)
            sql_string = 'INSERT INTO ' + self.table.table_name + ' VALUES (NULL, :'
            sql_string += ', :'.join(self.table.get_ordered_column_list(self.column_values))
            sql_string += ')'
            self.table.database.cursor.execute(sql_string, self.column_values)
            created_element = self.table.get()[-1]

    class Edit:
        __qualname__ = 'Table.Edit'

        def __init__(self, table):
            self.table = table
            self.column_values = {}
            self.element_id = 0

        @_handle_database
        def __call__(self, element_id, **kwargs):
            '''
            edit a element of the storage.
            :param element_id: id of the element
            :param name: name of the element
            :param joint_angles: list of floats representing the angles of each kinematic joint.
            '''
            self.prepare_arguments(element_id, **kwargs)
            self.check_for_existing()
            self.create_sql_and_execute()

        def prepare_arguments(self, element_id, **kwargs):
            self.__init__(self.table)
            self.column_values = kwargs.copy()
            self.column_values['modified'] = time.strftime('%Y-%m-%d %H:%M')
            for column_name in self.column_values:
                if column_name not in self.table.columns:
                    assertion_message = 'a column "' + column_name + '" does not exist.'
                    raise StorageError(XIMAGING_ERROR_DB_COL_NOT_EXIST, assertion_message)
            self.element_id = element_id

        def check_for_existing(self):
            if 'name' in self.column_values:
                existing_id = self.table.get(name=self.column_values['name'])
                if self.element_id in existing_id:
                    error_message = 'the name that you chose already exists.'
                    raise StorageError(XIMAGING_ERROR_DB_NAME_EXIST, error_message)

        def create_sql_and_execute(self):
            for column_name in self.column_values:
                if self.table.column_types[column_name] == 'BLOB':
                    self.column_values[column_name] = json.dumps(self.column_values[column_name], ensure_ascii=False)
            origin_element = self.table.get(self.element_id)
            ordered_column_list = self.table.get_ordered_column_list(self.column_values)
            sql_string = 'UPDATE ' + self.table.table_name + ' SET '
            sql_string += ', '.join([i + '=:' + j for (i, j) in zip(ordered_column_list, ordered_column_list)])
            sql_string += ' WHERE id=:id'
            self.column_values['id'] = self.element_id
            self.table.database.cursor.execute(sql_string, self.column_values)
            edited_element = self.table.get(self.element_id)

    class Delete:
        __qualname__ = 'Table.Delete'

        def __init__(self, table):
            self.table = table
            self.element_id = 0

        @_handle_database
        def __call__(self, element_id):
            '''
            delete a element of the storage.
            :param element_id: id of the element
            '''
            self.prepare_arguments(element_id)
            self.create_sql_and_execute()

        def prepare_arguments(self, element_id):
            self.__init__(self.table)
            self.table.get(element_id)
            self.element_id = element_id

        def create_sql_and_execute(self):
            sql_string = 'DELETE FROM ' + self.table.table_name + ' WHERE id=:id'
            delete_element = self.table.get(self.element_id)
            self.table.database.cursor.execute(sql_string, {'id': self.element_id})

    class CreateTable:
        __qualname__ = 'Table.CreateTable'

        def __init__(self, table):
            self.table = table

        @_handle_database
        def __call__(self):
            '''
            delete a element of the storage.
            :param element_id: id of the element
            '''
            self.prepare_arguments()
            self.create_sql_and_execute()

        def prepare_arguments(self):
            if 'id' in self.table.columns or 'name' in self.table.columns or 'modified' in self.table.columns or 'created' in self.table.columns:
                assertion_message = 'columns "id", "name", "modified" and "created" are reserved.'
                raise StorageError(XIMAGING_ERROR_DB_RESERVED, assertion_message)
            self.table.columns = ['id', 'name'] + self.table.columns + ['modified', 'created']
            self.table.column_types['id'] = 'INTEGER PRIMARY KEY'
            self.table.column_types['name'] = 'TEXT'
            self.table.column_types['modified'] = 'TEXT'
            self.table.column_types['created'] = 'TEXT'
            for column in self.table.columns:
                if column not in self.table.column_types:
                    assertion_message = 'no column type for column "' + column + '".'
                    raise StorageError(XIMAGING_ERROR_DB_NO_COL_TYPE, assertion_message)

        def create_sql_and_execute(self):
            column_type_list = []
            for column in self.table.columns:
                column_type_list.append(self.table.column_types[column])
            sql_string = 'CREATE TABLE IF NOT EXISTS ' + self.table.table_name + ' ('
            sql_string += ', '.join([i + ' ' + j for (i, j) in zip(self.table.columns, column_type_list)])
            sql_string += ')'
            self.table.database.cursor.execute(sql_string)

    class Alter:
        __qualname__ = 'Table.Alter'

        def __init__(self, table):
            self.table = table

        @_handle_database
        def __call__(self):
            '''
            delete a element of the storage.
            :param element_id: id of the element
            '''
            self.prepare_arguments()
            self.create_sql_and_execute()

        def prepare_arguments(self):
            for column in self.table.columns:
                if column not in self.table.column_types:
                    assertion_message = 'no column type for column "' + column + '".'
                    raise StorageError(XIMAGING_ERROR_DB_NO_COL_TYPE, assertion_message)

        def create_sql_and_execute(self):
            column_type_list = []
            for column in self.table.columns:
                column_type_list.append(self.table.column_types[column])
            sql_string = 'ALTER TABLE ' + self.table.table_name + ' ADD ('
            sql_string += ', '.join([i + ' ' + j for (i, j) in zip(self.table.columns, column_type_list)])
            sql_string += ')'
            self.table.database.cursor.execute(sql_string)

    def __init__(self, database, table_name, columns, column_types):
        self.database = database
        self.table_name = table_name
        self.columns = columns
        self.column_types = column_types
        self.get = self.Get(self)
        self.add = self.Add(self)
        self.edit = self.Edit(self)
        self.delete = self.Delete(self)
        self.create_table = self.CreateTable(self)
        self.create_table()

    def get_ordered_column_list(self, columns):
        column_list = []
        for column in self.columns:
            if column in columns:
                column_list.append(column)
        return column_list


class Pose(Table):
    __qualname__ = 'Pose'

    def __init__(self, database):
        table_name = 'pose'
        columns = ['angles']
        column_types = {'angles': 'BLOB'}
        Table.__init__(self, database, table_name, columns, column_types)


class Path(Table):
    __qualname__ = 'Path'

    def __init__(self, database):
        table_name = 'path'
        columns = []
        column_types = {}
        Table.__init__(self, database, table_name, columns, column_types)


class Script(Table):
    __qualname__ = 'Script'

    def __init__(self, database):
        table_name = 'script'
        columns = []
        column_types = {}
        Table.__init__(self, database, table_name, columns, column_types)


class Track(Table):
    __qualname__ = 'Track'

    def __init__(self, database):
        table_name = 'track'
        columns = []
        column_types = {}
        Table.__init__(self, database, table_name, columns, column_types)

