# -*- coding: utf-8 -*-
from .controller import *


# /********************************************************************************************************************/
# /*************************************************      Import      *************************************************/
# /********************************************************************************************************************/
def load(config):
    robot = JakaRobot7(config)
    if robot.initialize() != RobotErrorType.RobotError_SUCC:
        error_message = "Robot RSHD init failed"
        raise Exception(error_message)
    return robot
