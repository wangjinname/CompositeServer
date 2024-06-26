# -*- coding: utf-8 -*-
# Thirdparty
import threading
import time

import pymysql
from queue import Queue
from dbutils.pooled_db import PooledDB
from dbutils.persistent_db import PersistentDB

# Utils
from Utils.error import *


class Mysql:
    """
        MySQL工具类
    """
    MAX_SID = 127

    CMD_COMMIT = 0
    CMD_COMMIT_MANY = 1
    CMD_FETCH_ONE = 2
    CMD_FETCH_ALL = 3

    def __init__(self):
        # 处理线程句柄
        self.thread = None
        # 数据队列
        self.queue = Queue()
        # 数据返回池
        self.dpool = dict()
        # MySQL指令ID，自增
        self.sid_cnt = 0
        # 数据库连接池
        self.pool = None
        # 连接句柄
        self.conn = None
        # 数据指针
        self.cursor = None

    @property
    def sid(self):
        self.sid_cnt = (self.sid_cnt + 1) % self.MAX_SID
        return self.sid_cnt

    def initialize(self, host, port, user, password, db, charset):
        """
            初始化数据库

            :param host: 地址
            :param port: 端口
            :param user: 用户名
            :param password: 密码
            :param db: 数据库名称
            :param charset: 字符编码
            :return:
        """
        try:
            if self.pool is None:
                # self.pool = PersistentDB(creator=pymysql,
                #                          user=user, passwd=password, db=db,
                #                          host=host, port=port,
                #                          charset=charset)
                self.pool = pymysql.connect(host=host,
                                            port=port,
                                            user=user,
                                            password=password,
                                            database=db)
                self.conn, self.cursor = self.connect()
                if self.thread is not None:
                    self.stop()
                self.thread = threading.Thread(target=self.run)
                self.thread.setDaemon(True)
                self.thread.start()
        except Exception as err:
            raise ExecuteError(XIMAGING_ERROR_MYSQL_CONN, "Connect MySQL failed with error: " + str(err))

    def connect(self):
        """
            初始化数据库
        """
        # conn = self.pool.connection(shareable=False)
        # cursor = conn.cursor()
        # return conn, cursor
        return self.pool, self.pool.cursor()

    # 提交
    def commit(self, sql, sync=False):
        """
            提交MySQL命令

            :param sql: MySQL命令
            :param sync: 同步交互

            :return:
        """
        if sync:
            # start = time.monotonic()
            data = self.__commit(sql, True)
            # print("Commit sync time: %s" % (time.monotonic() - start))
            return data
        else:
            # start = time.monotonic()
            data = self.access(self.sid, self.CMD_COMMIT, sql, False)
            # print("Commit time: %s" % (time.monotonic() - start))
            return data

    # 提交
    def commit_many(self, sql_list, sync=False):
        """
            提交MySQL命令

            :param sql_list: MySQL命令
            :param sync: 同步交互

            :return:
        """
        if sync:
            # start = time.monotonic()
            data = self.__commit_many(sql_list, True)
            # print("Commit many sync time: %s" % (time.monotonic() - start))
            return data
        else:
            # start = time.monotonic()
            data = self.access(self.sid, self.CMD_COMMIT_MANY, sql_list, False)
            # print("Commit many time: %s" % (time.monotonic() - start))
            return data

    # 返回单条数据
    def fetch_one(self, sql, sync=False):
        """
            获取单条MySQL数据

            :param sql: MySQL命令
            :param sync: 同步交互

            :return:
        """
        if sync:
            # start = time.monotonic()
            data = self.__fetch_one(sql, True)
            # print("Fetch one sync time: %s" % (time.monotonic() - start))
            return data
        else:
            # start = time.monotonic()
            data = self.access(self.sid, self.CMD_FETCH_ONE, sql, False)
            # print("Fetch one time: %s" % (time.monotonic() - start))
            return data

    # 返回多条数据
    def fetch_all(self, sql, sync=False):
        """
            获取所有MySQL数据

            :param sql: MySQL命令
            :param sync: 同步交互

            :return:
        """
        if sync:
            # start = time.monotonic()
            data = self.__fetch_all(sql, True)
            # print("Fetch one sync time: %s" % (time.monotonic() - start))
            return data
        else:
            # start = time.monotonic()
            data = self.access(self.sid, self.CMD_FETCH_ALL, sql, False)
            # print("Fetch all time: %s" % (time.monotonic() - start))
            return data

    # 生成指令
    def access(self, sid, cmd, sql, reconn):
        """
            执行MySQL指令并获取返回

            :param sid: 指令ID
            :param cmd: 指令名称
            :param sql: MySQL命令
            :param reconn: 新建连接

            :return:
        """
        self.queue.put([sid, cmd, sql, reconn])
        while True:
            if sid in self.dpool.keys():
                data = self.dpool[sid]
                self.dpool.pop(sid)
                if isinstance(data, BaseError):
                    raise data
                return data
            time.sleep(0.001)

    def stop(self):
        if self.thread is not None:
            self.queue.put(None)
            self.thread.join()
            self.thread = None

    def close(self, cursor=None, conn=None):
        """
            关闭MySQL

            :return:
        """
        try:
            self.stop()
            if cursor is not None:
                cursor.close()
            else:
                if self.cursor is not None:
                    self.cursor.close()
            if conn is not None:
                conn.close()
            else:
                if self.conn is not None:
                    self.conn.close()
        except Exception as err:
            print(repr(err))

    def run(self):
        while True:
            access = self.queue.get()
            if access is not None:
                sid = access[0]
                cmd = access[1]
                sql = access[2]
                reconn = access[3]
                try:
                    if cmd == self.CMD_COMMIT:
                        data = self.__commit(sql, reconn)
                    elif cmd == self.CMD_COMMIT_MANY:
                        data = self.__commit_many(sql, reconn)
                    elif cmd == self.CMD_FETCH_ONE:
                        data = self.__fetch_one(sql, reconn)
                    elif cmd == self.CMD_FETCH_ALL:
                        data = self.__fetch_all(sql, reconn)
                    else:
                        raise ExecuteError(XIMAGING_ERROR_MYSQL_ACCESS, "Illegal mysql function")
                except BaseError as err:
                    data = err
                self.dpool[sid] = data
            else:
                break
            time.sleep(0.001)

    # 提交
    def __commit(self, sql, reconn=False):
        """
            提交MySQL命令

            :param sql: MySQL命令
            :param reconn: 同步连接
            :return:
        """
        if self.pool is None:
            raise ExecuteError(XIMAGING_ERROR_MYSQL_COMMIT, "Database is not connected")

        if reconn:
            conn, cursor = self.connect()
        else:
            conn = self.conn
            cursor = self.cursor
        try:
            conn.ping(reconnect=True)
            cursor.execute(sql)
            conn.commit()
        except Exception as err:
            try:
                conn.rollback()
            except Exception as rollback_err:
                raise ExecuteError(XIMAGING_ERROR_MYSQL_COMMIT,
                                   "commit %s failed with error: %s, rollback failed with error: %s"
                                   % (sql, repr(err), repr(rollback_err)))
            else:
                raise ExecuteError(XIMAGING_ERROR_MYSQL_COMMIT, "commit %s failed with error: %s" % (sql, repr(err)))
        finally:
            if reconn:
                self.close(conn, cursor)

    # 提交
    def __commit_many(self, sql_list, reconn=False):
        """
            提交MySQL命令

            :param sql_list: MySQL命令
            :param reconn: 同步连接
            :return:
        """
        if not isinstance(sql_list, list):
            raise ParamError(XIMAGING_ERROR_MYSQL_PARAM, "'sql_list' must be type of list")

        if self.pool is None:
            raise ExecuteError(XIMAGING_ERROR_MYSQL_COMMIT, "Database is not connected")

        if reconn:
            conn, cursor = self.connect()
        else:
            conn = self.conn
            cursor = self.cursor
        try:
            conn.ping(reconnect=True)
            for sql in sql_list:
                cursor.execute(sql)
            conn.commit()
        except Exception as err:
            try:
                conn.rollback()
            except Exception as rollback_err:
                raise ExecuteError(XIMAGING_ERROR_MYSQL_COMMIT,
                                   "commit %s failed with error: %s, rollback failed with error: %s"
                                   % (sql_list, repr(err), repr(rollback_err)))
            else:
                raise ExecuteError(XIMAGING_ERROR_MYSQL_COMMIT,
                                   "commit %s failed with error: %s" % (sql_list, repr(err)))
        finally:
            if reconn:
                self.close(conn, cursor)

    # 返回单条数据
    def __fetch_one(self, sql, reconn=False):
        """
            获取单条MySQL数据

            :param sql: MySQL命令
            :param reconn: 同步连接
            :return:
        """
        if self.pool is None:
            raise ExecuteError(XIMAGING_ERROR_MYSQL_FETCH, "Database is not connected")

        if reconn:
            conn, cursor = self.connect()
        else:
            conn = self.conn
            cursor = self.cursor
        try:
            conn.ping(reconnect=True)
            cursor.execute(sql)
            result = cursor.fetchone()
            if result is not None:
                description = cursor.description
                title = [item[0] for item in description]
                return dict(zip(title, result))
            else:
                return None
        except Exception as err:
            raise ExecuteError(XIMAGING_ERROR_MYSQL_FETCH, "fetch one MySQL failed with error: " + repr(err))
        finally:
            if reconn:
                self.close(conn, cursor)

    # 返回多条数据
    def __fetch_all(self, sql, reconn=False):
        """
            获取所有MySQL数据

            :param sql: MySQL命令
            :param reconn: 新建连接
            :return:
        """
        if self.pool is None:
            raise ExecuteError(XIMAGING_ERROR_MYSQL_FETCH, "Database is not connected")

        if reconn:
            conn, cursor = self.connect()
        else:
            conn = self.conn
            cursor = self.cursor
        try:
            conn.ping(reconnect=True)
            cursor.execute(sql)
            result = cursor.fetchall()
            description = cursor.description
            title = [item[0] for item in description]
            data = list()
            for r in result:
                data.append(dict(zip(title, r)))
            if data:
                return data
            else:
                return None
        except Exception as err:
            raise ExecuteError(XIMAGING_ERROR_MYSQL_FETCH, "fetch all MySQL failed with error: " + repr(err))
        finally:
            if reconn:
                self.close(conn, cursor)

