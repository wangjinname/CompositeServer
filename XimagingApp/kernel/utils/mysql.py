import pymysql
from dbutils.pooled_db import PooledDB
from dbutils.persistent_db import PersistentDB
from Utils.error import *


class Mysql:
    """
        MySQL工具类
    """
    def __init__(self):
        self.pool = None    # 数据库连接池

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
                self.pool = PooledDB(creator=pymysql,
                                     mincached=10, maxcached=0, maxshared=20,
                                     maxconnections=200, maxusage=20, blocking=True,
                                     user=user, passwd=password, db=db, host=host, port=port, charset=charset)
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
    def commit(self, sql):
        """
            提交MySQL命令

            :param sql: MySQL命令
            :return:
        """
        try:
            if self.pool is None:
                raise Exception("Database is not connected.")

            conn, cursor = self.connect()
            cursor.execute(sql)
            conn.commit()
            self.close()
        except Exception as err:
            raise ExecuteError(XIMAGING_ERROR_MYSQL_COMMIT, "commit MySQL failed with error: " + str(err))

    # 返回单条数据
    def fetch_one(self, sql):
        """
            获取单条MySQL数据

            :param sql: MySQL命令
            :return:
        """
        try:
            if self.pool is None:
                raise Exception("Database is not connected.")

            conn, cursor = self.connect()
            cursor.execute(sql)
            result = cursor.fetchone()
            self.close()
            if result is not None:
                description = cursor.description
                title = [item[0] for item in description]
                return dict(zip(title, result))
            else:
                return None
        except Exception as err:
            raise ExecuteError(XIMAGING_ERROR_MYSQL_FETCH, "fetch one MySQL failed with error: " + str(err))

    # 返回多条数据
    def fetch_all(self, sql):
        """
            获取所有MySQL数据

            :param sql: MySQL命令
            :return:
        """
        try:
            if self.pool is None:
                raise Exception("Database is not connected.")

            conn, cursor = self.connect()
            cursor.execute(sql)
            result = cursor.fetchall()
            description = cursor.description
            title = [item[0] for item in description]
            data = list()
            for r in result:
                data.append(dict(zip(title, r)))
            self.close()
            if data:
                return data
            else:
                return None
        except Exception as err:
            raise ExecuteError(XIMAGING_ERROR_MYSQL_FETCH, "fetch all MySQL failed with error: " + str(err))

    def close(self):
        """
            关闭MySQL

            :return:
        """
        try:
            conn, cursor = self.connect()
            if cursor is not None:
                cursor.close()
            if conn is not None:
                conn.close()
        except Exception as err:
            pass


if __name__ == "__main__":
    sql = Mysql()
    sql.initialize("192.168.11.180", 3306, 'root', 'ximaging', 'test_platform', "utf8")
    sql.commit("UPDATE t_links SET Link='link2' WHERE Link='link1';")
    print(sql.fetch_one("SELECT * FROM t_waypoints WHERE Area='HX_Stack01_R1C1D1';"))
    sql.close()
