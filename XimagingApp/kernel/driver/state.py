# -*- coding: utf-8 -*-
# Utils
from Utils.logger import LoggerManager

logger = LoggerManager().getLogger('state')


class State:
    def __init__(self):
        self.state_light = None

    def set_state_light(self, state_light):
        self.state_light = state_light
        try:
            if self.state_light is not None:
                self.state_light.set_state("cease")
        except Exception as err:
            logger.warning(err)

    def Stop(self):
        try:
            if self.state_light is not None:
                self.state_light.set_state("cease")
        except Exception as err:
            logger.warning(err)

    def Cease(self):
        try:
            if self.state_light is not None:
                self.state_light.set_state("cease")
        except Exception as err:
            logger.warning(err)

    def Execute(self):
        try:
            if self.state_light is not None:
                self.state_light.set_state("move")
        except Exception as err:
            logger.warning(err)

    def Error(self, error):
        try:
            if self.state_light is not None:
                self.state_light.set_state("error")
        except Exception as err:
            logger.warning(err)

    def Recover(self):
        try:
            if self.state_light is not None:
                self.state_light.set_state("cease")
        except Exception as err:
            logger.warning(err)
