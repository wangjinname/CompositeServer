# -*- coding: utf-8 -*-
from .controller import *


# /********************************************************************************************************************/
# /*************************************************      Import      *************************************************/
# /********************************************************************************************************************/
def load(config):
    robot = Auboi5RobotNew(config)
    # 连接机器人
    if Auboi5RobotNew.initialize() != RobotErrorType.RobotError_SUCC:
        error_message = "Robot RSHD init failed"
        raise Exception(error_message)
    handle = robot.create_context()
    return robot
