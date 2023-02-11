import pymysql

from Utils.error import *


class Mysql:
    """
        MySQL工具类
    """
    def __init__(self):
        self.mysql = None
        self.cursor = None

    def connect(self, host, port, user, password, db, charset):
        """
            连接数据库

            :param host: 地址
            :param port: 端口
            :param user: 用户名
            :param password: 密码
            :param db: 数据库名称
            :param charset: 字符编码
            :return:
        """
        try:
            self.mysql = pymysql.connect(host=host,
                                         port=port,
                                         user=user,
                                         password=password,
                                         db=db,
                                         charset=charset)
            self.cursor = self.mysql.cursor(pymysql.cursors.DictCursor)
        except Exception as err:
            raise ExecuteError(XIMAGING_ERROR_MYSQL_CONN, "Connect MySQL failed with error: " + str(err))

    # 提交
    def commit(self, sql):
        """
            提交MySQL命令

            :param sql: MySQL命令
            :return:
        """
        try:
            if self.cursor is None or self.mysql is None:
                raise Exception("Database is not connected.")

            try:
                self.cursor.execute(sql)
                self.mysql.commit()
            except Exception as err:
                self.mysql.ping(reconnect=True)
                self.cursor.execute(sql)
                self.mysql.commit()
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
            if self.cursor is None or self.mysql is None:
                raise Exception("Database is not connected.")

            try:
                self.cursor.execute(sql)
                return self.cursor.fetchone()
            except Exception as err:
                self.mysql.ping(reconnect=True)
                self.cursor.execute(sql)
                return self.cursor.fetchone()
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
            if self.cursor is None or self.mysql is None:
                raise Exception("Database is not connected.")

            try:
                self.cursor.execute(sql)
                data = self.cursor.fetchall()
                if data:
                    return data
                else:
                    return None
            except Exception as err:
                self.mysql.ping(reconnect=True)
                self.cursor.execute(sql)
                data = self.cursor.fetchall()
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
            if self.cursor is not None:
                self.cursor.close()
            if self.mysql is not None:
                self.mysql.close()
        except Exception as err:
            pass


if __name__ == "__main__":
    sql = Mysql()
    sql.connect("192.168.11.180", 3306, 'root', 'ximaging', 'test_platform', "utf8")
    print(sql.fetch_all("SELECT * FROM t_waypoints WHERE Area='LINK' AND Pose='Pose';"))
    sql.close()
