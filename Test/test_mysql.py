# -*- coding: utf-8 -*-
import platform
import time

from XimagingApp.kernel.utils.mysql import Mysql


if __name__ == "__main__":
    sql = Mysql()
    sql.initialize("192.168.0.100", 3306, 'root', 'ximaging', 'robot', "utf8")

    start = time.monotonic()
    for i in range(100):
        sql.fetch_one("SELECT * FROM t_cache")
    print(time.monotonic() - start)
    time.sleep(1)
    sql.close()
