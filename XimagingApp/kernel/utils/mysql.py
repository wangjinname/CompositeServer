import threading
import pymysql
from dbutils.pooled_db import PooledDB
from dbutils.persistent_db import PersistentDB
from Utils.error import *


class Mysql:
    """
        MySQL工具类
    """
    LOCK = threading.Lock()

    def __init__(self):
        self.pool = None    # 数据库连接池
        self.conn = None
        self.cursor = None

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
                # self.pool = PooledDB(creator=pymysql,
                #                      mincached=10, maxcached=0, maxshared=20,
                #                      maxconnections=6, maxusage=20, blocking=True,
                #                      user=user, passwd=password, db=db, host=host, port=port, charset=charset)
                self.pool = PersistentDB(creator=pymysql,
                                         user=user, passwd=password, db=db, host=host, port=port, charset=charset)
                self.conn, self.cursor = self.connect()
        except Exception as err:
            raise ExecuteError(XIMAGING_ERROR_MYSQL_CONN, "Connect MySQL failed with error: " + str(err))

    def connect(self):
        """
            初始化数据库
        """
        conn = self.pool.connection()
        cursor = conn.cursor()
        return conn, cursor

    # 提交
    def commit(self, sql, reconn=False):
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
            self.LOCK.acquire()
            conn = self.conn
            cursor = self.cursor
        try:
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
            else:
                self.LOCK.release()

    # 提交
    def commit_many(self, sql_list, reconn=False):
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
            self.LOCK.acquire()
            conn = self.conn
            cursor = self.cursor
        try:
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
            else:
                self.LOCK.release()

    # 返回单条数据
    def fetch_one(self, sql, reconn=False):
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
            self.LOCK.acquire()
            conn = self.conn
            cursor = self.cursor
        try:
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
            else:
                self.LOCK.release()

    # 返回多条数据
    def fetch_all(self, sql, reconn=False):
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
            self.LOCK.acquire()
            conn = self.conn
            cursor = self.cursor
        try:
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
            else:
                self.LOCK.release()

    def close(self, cursor=None, conn=None):
        """
            关闭MySQL

            :return:
        """
        try:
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


if __name__ == "__main__":
    import datetime
    sql = Mysql()
    sql.initialize("192.168.11.180", 3306, 'root', 'ximaging', 'test_platform', "utf8")
    # print(sql.commit("INSERT INTO t_waypoints SET PoseId='%s', Joints='%s', Pos='%s', Ori='%s', Area='%s', Pose='%s';"
    #                  % (1000 ,"test", "test", "test", "test", "test")))
    sql_time = sql.fetch_one("SELECT MIN(Timestamp) AS timestamp FROM t_logs;")['timestamp']
    print(sql_time)
    current_time = datetime.datetime.now() - datetime.timedelta(days=1)
    print(current_time)
    print((current_time - datetime.timedelta(days=1)) > sql_time)

