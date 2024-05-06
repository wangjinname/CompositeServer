# -*- coding: utf-8 -*-
import time

from server.hitbot_server import server

if not server.isAlive:
    server.start()

while True:
    time.sleep(60)
