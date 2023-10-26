from .controller import *


# /********************************************************************************************************************/
# /*************************************************      Import      *************************************************/
# /********************************************************************************************************************/
def load(config):
    robot = ABBRobot(config)
    if Auboi5Robot.initialize() != RobotErrorType.RobotError_SUCC:
        error_message = "Robot RSHD init failed"
        raise Exception(error_message)
    return robot
