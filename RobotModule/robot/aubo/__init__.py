from .controller import *


# /********************************************************************************************************************/
# /*************************************************      Import      *************************************************/
# /********************************************************************************************************************/
def load(config):
    robot = Auboi5Robot()
    # 连接机器人
    if Auboi5Robot.initialize() != RobotErrorType.RobotError_SUCC:
        error_message = "Robot RSHD init failed"
        raise Exception(error_message)
    handle = aubo.create_context()

    # # 上电
    # tool_dynamics = RobotDefaultParameters.tool_dynamics
    # tool_dynamics["payload"] = config["payload"]
    # tool_dynamics["position"] = config["com"]
    # robot.robot_startup(config["collision"], tool_dynamics)
    # # 设置工具端电源为24V
    # robot.set_tool_power_type(RobotToolPowerType.OUT_24V)
    # # 设置工具端IO_0和IO_1为输出
    # robot.set_tool_io_type(RobotToolIoAddr.TOOL_DIGITAL_IO_0, RobotToolDigitalIoDir.IO_OUT)
    # robot.set_tool_io_type(RobotToolIoAddr.TOOL_DIGITAL_IO_1, RobotToolDigitalIoDir.IO_OUT)
    # # 初始化全局配置文件
    # robot.init_profile()
    return robot
