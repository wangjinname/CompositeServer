# -*- coding: utf-8 -*-
# Thirdparty
import math
import time
import xmltodict
import requests
from requests import Response, Session
from requests.auth import HTTPBasicAuth


requests.packages.urllib3.disable_warnings()

# /********************************************************************************************************************/
# /************************************************      RWSClient      ***********************************************/
# /********************************************************************************************************************/
DEFAULT_TASK = "T_ROB1"


class MastershipDomain(object):
    EDIT = "edit"
    MOTION = "motion"


class RestartMode(object):
    RESTART = "restart"
    ISTART = "istart"
    PSTART = "pstart"
    BSTART = "bstart"


class CtrlState(object):
    MOTORON = "motoron"
    MOTOROFF = "motoroff"


class OPMode(object):
    AUTO = "auto"
    MAN = "man"
    MANF = "manf"
    MANR = "manr"


class OPModeAcknowledge(object):
    AUTO = "auto"
    MANF = "manf"
    COLDET = "coldet"


class OPModeLockState(object):
    LOCKED = "locked"
    UNLOCKED = "unlocked"


class EnableSwitch(object):
    ON = "on"
    OFF = "off"


class EmergencyStop(object):
    ON = "on"
    OFF = "off"


class Mastership(object):
    IMPLICIT = "implicit"
    EXPLICIT = "explicit"


class LoadMode(object):
    ADD = "add"
    REPLACE = "replace"


class RAPIDRegain(object):
    CONTINUE = "continue"
    REGAIN = "regain"
    CLEAR = "clear"


class RAPIDExecmode(object):
    CONTINUE = "continue"
    STEPIN = "stepin"
    STEPOVER = "stepover"
    STEPOUT = "stepout"
    STEPBACK = "stepback"
    STEPLAST = "steplast"
    STEPMOTION = "stepmotion"


class RAPIDCycle(object):
    FOREVER = "forever"
    ASIS = "asis"
    ONCE = "once"


class RAPIDCondition(object):
    NONE = "none"
    CALLCHAIN = "callchain"


class RAPIDStopatbp(object):
    DISABLED = "disabled"
    ENABLED = "enabled"


class RAPIDAlltaskbytsp(object):
    TRUE = "true"
    FALSE = "false"


class RAPIDExecutionState(object):
    STOPPED = "stopped"
    RUNNING = "running"


class RAPIDExecutionStopMode(object):
    CYCLE = "cycle"
    INSTR = "instr"
    STOP = "stop"
    QSTOP = "qstop"


class RAPIDUseTSP(object):
    NORMAL = "normal"
    ALLTSK = "alltsk"


def initialized(func):
    """
        Prior decorator, checking initialized state.
    """
    def _wrapped_func(*args, **kwargs):
        if len(args) < 1 or not isinstance(args[0], RWSClient):
            error_message = 'Functions that use the handle parameter wrapper need "self" as the first statement.'
            raise Exception(error_message)

        _self = args[0]
        if not _self.alive:
            error_message = "RWSClient is not initialized."
            raise Exception(error_message)
        ans = func(*args, **kwargs)
        return ans
    return _wrapped_func


class RWSClient(object):
    # Max http connection times
    MAX_CONNECTION_TIMES = 3
    # Default ABB RWS port
    DEFAULT_RWS_PORT = 443
    # Default user name
    DEFAULT_USER = "Default User"
    # Default password
    DEFAULT_PASSWORD = "robotics"
    # Task for Stop
    T_STOP = "T_STOP"

    def __init__(self):
        # Target IP
        self.__ip = "127.0.0.1"
        # Base URL
        self.__base_url = "https://%s:%s" % (self.__ip, self.DEFAULT_RWS_PORT)
        # Auth
        self.__username = self.DEFAULT_USER
        self.__password = self.DEFAULT_PASSWORD
        # HTTP session
        self.__session = Session()  # create persistent HTTP communication
        # Alive flag
        self.__is_alive = False
        # Global Speed
        self.__speed = None
        # Robot system information
        self.__robot_system_info = None

    @property
    def alive(self):
        return self.__is_alive

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def initialize(self, ip, user=None, password=None):
        """
            Initialize ABB RWS Client.

            :param ip: Target IP
            :param user: User name
            :param password: Password

            :return:
        """
        if not self.__is_alive:
            # Set target IP
            self.__ip = ip
            # Set Base URL
            self.__base_url = "https://%s:%s" % (self.__ip, self.DEFAULT_RWS_PORT)
            # Initialize HTTP session
            self.__session.auth = HTTPBasicAuth(self.__username, self.__password)
            self.__session.headers = {
                "Accept": "application/xhtml+xml;v=2.0",
                "Content-Type": "application/x-www-form-urlencoded;v=2.0",
            }
            self.__session.verify = False
            # Set flag to alive
            self.__is_alive = True

    def shutdown(self):
        """
            Shutdown ABB RWS Client.

            :return:
        """
        # Clear Variable
        # Target IP
        self.__ip = "127.0.0.1"
        # Base URL
        self.__base_url = "https://%s:%s" % (self.__ip, self.DEFAULT_RWS_PORT)
        # Auth
        self.__username = self.DEFAULT_USER
        self.__password = self.DEFAULT_PASSWORD
        # Set flag to not alive
        self.__is_alive = False

    def startup(self):
        """
            Turns the robot's motors on.
            Operation mode has to be AUTO.

            :return:
        """
        # Get Robot System Event
        self.__robot_system_info = self.get_system()
        # Check current Operation mode
        opmode = self.get_panel_op_mode()
        if opmode != OPMode.AUTO:
            raise Exception("Current Operation mode is %s, Operation mode has to be AUTO" % opmode)
            # self.set_panel_op_mode(OPMode.AUTO)
        else:
            ctrlstate = self.get_panel_ctrl_state()
            if ctrlstate != CtrlState.MOTORON:
                self.set_panel_ctrl_state(CtrlState.MOTORON)
                time.sleep(0.5)

    # ///////////////////////////////////////////////////////////
    # Movement function declarations
    # ///////////////////////////////////////////////////////////
    @initialized
    def SetSpeed(self, tcp, ori, leax=None, reax=None):
        """
            Set specify velocity for the robot and external axis.

            :param tcp: The velocity of the tool center point
            :param ori: The reorientation velocity of the tool center point
            :param leax: velocity linear external axis
            :param reax: velocity rotational external axis

            :return:
        """
        speed = [tcp, ori]
        if leax is not None and reax is not None:
            speed.extend([leax, reax])
        else:
            speed.extend([0, 0])
        self.__speed = speed

    @initialized
    def MoveJ(self, joints, vel=None, is_blocking=True):
        """
            Moves the robot by joint movement.

            :param joints: Angle of Joints
            :param vel: Velocity
            :param is_blocking: Wait for motion stopping

            :return:
        """
        state = self.get_rapid_execution_state()
        ctrlexecstate = state["ctrlexecstate"]
        if ctrlexecstate == RAPIDExecutionState.RUNNING:
            raise Exception("Robot is running now")

        if self.get_rapid_load_program() != "MoveJ":
            # Load program to task
            cnt = 0
            while True:
                try:
                    self.rapid_load_program_to_task("home/Program/MoveJ/MoveJ.pgf")
                    time.sleep(0.5)
                    break
                except Exception as err:
                    print(repr(err))
                    cnt += 1
                    if cnt > 3:
                        raise err
        # Check motor on
        self.startup()
        # Reset Program Pointer to Main
        self.rapid_execution_resetpp()
        # Set velocity variable to rapid
        if vel is not None:
            speed = [vel, vel, 0, 0]
        else:
            speed = self.__speed
        self.set_rapid_variable("mainmodule/vel", speed)
        # Set joints variable to rapid
        self.set_rapid_variable("mainmodule/joints", [joints, [0, 0, 0, 0, 0, 0]])
        # Start RAPID
        self.rapid_execution_start()
        # Wait for RAPID execution done
        while is_blocking:
            state = self.get_rapid_execution_state()
            ctrlexecstate = state["ctrlexecstate"]
            if ctrlexecstate == RAPIDExecutionState.STOPPED:
                break
            time.sleep(0.1)

    @initialized
    def MoveL(self, pose, vel=None, is_blocking=True):
        """
            Moves the robot linearly.

            :param pose: Pose of Robot
            :param vel: Velocity
            :param is_blocking: Wait for motion stopping

            :return:
        """
        state = self.get_rapid_execution_state()
        ctrlexecstate = state["ctrlexecstate"]
        if ctrlexecstate == RAPIDExecutionState.RUNNING:
            raise Exception("Robot is running now")

        if self.get_rapid_load_program() != "MoveL":
            # Load program to task
            cnt = 0
            while True:
                try:
                    self.rapid_load_program_to_task("home/Program/MoveL/MoveL.pgf")
                    time.sleep(0.5)
                    break
                except Exception as err:
                    print(repr(err))
                    cnt += 1
                    if cnt > 3:
                        raise err
        # Check motor on
        self.startup()
        # Reset Program Pointer to Main
        self.rapid_execution_resetpp()
        # Set velocity variable to rapid
        if vel is not None:
            speed = [vel, vel, 0, 0]
        else:
            speed = self.__speed
        self.set_rapid_variable("mainmodule/vel", speed)
        # Set pose variable to rapid
        position = pose[:3]
        quatornion = pose[3:]
        self.set_rapid_variable("mainmodule/pose", [position, quatornion,
                                                    [-1, -1, 0, 0], [0, 0, 0, 0, 0, 0]])
        # Start RAPID
        self.rapid_execution_start()
        # Wait for RAPID execution done
        while is_blocking:
            state = self.get_rapid_execution_state()
            ctrlexecstate = state["ctrlexecstate"]
            if ctrlexecstate == RAPIDExecutionState.STOPPED:
                break
            time.sleep(0.1)

    @initialized
    def Movement(self, mode, target, vel=None, is_blocking=True):
        """
            Moves the robot.

            :param mode: Movement mode
            :param target: Pose of Robot
            :param vel: Velocity
            :param is_blocking: Wait for motion stopping

            :return:
        """
        state = self.get_rapid_execution_state()
        ctrlexecstate = state["ctrlexecstate"]
        if ctrlexecstate == RAPIDExecutionState.RUNNING:
            raise Exception("Robot is running now")

        if self.get_rapid_load_program() != "Movement":
            # Load program to task
            cnt = 0
            while True:
                try:
                    self.rapid_load_program_to_task("home/Program/Movement/Movement.pgf")
                    time.sleep(0.5)
                    break
                except Exception as err:
                    print(repr(err))
                    cnt += 1
                    if cnt > 3:
                        raise err
        # Check motor on
        self.startup()
        # Reset Program Pointer to Main
        self.rapid_execution_resetpp()
        # Set velocity variable to rapid
        if vel is not None:
            speed = [vel, vel, 0, 0]
        else:
            speed = self.__speed
        self.set_rapid_variable("mainmodule/vel", speed)
        if mode == "MoveL":
            # Set pose variable to rapid
            position = target[:3]
            quatornion = target[3:]
            self.set_rapid_variable("mainmodule/pose", [position, quatornion,
                                                        [-1, -1, 0, 0], [0, 0, 0, 0, 0, 0]])
        else:
            # Set joints variable to rapid
            self.set_rapid_variable("mainmodule/joints", [target, [0, 0, 0, 0, 0, 0]])
        self.set_rapid_variable("mainmodule/mode", "\"%s\"" % mode)
        # Start RAPID
        self.rapid_execution_start()
        # Wait for RAPID execution done
        while is_blocking:
            state = self.get_rapid_execution_state()
            ctrlexecstate = state["ctrlexecstate"]
            if ctrlexecstate == RAPIDExecutionState.STOPPED:
                break
            time.sleep(0.1)

    @initialized
    def StopMotion(self):
        """
            Stop all movement.

            :return:
        """
        state = self.get_rapid_execution_state()
        ctrlexecstate = state["ctrlexecstate"]
        if ctrlexecstate == RAPIDExecutionState.RUNNING:
            self.rapid_execution_stop()

    @initialized
    def GetMotionState(self):
        """
            Get motion state.

            :return: Motion state
        """
        # RAPID will turn running state when motion started
        state = self.get_rapid_execution_state()
        ctrlexecstate = state["ctrlexecstate"]
        if ctrlexecstate == RAPIDExecutionState.RUNNING:
            return True
        else:
            return False

    @initialized
    def ForwardKinematics(self, j1, j2, j3, j4, j5, j6):
        """
            Forward kinematics.

            :param j1: Angle of 1 Joint
            :param j2: Angle of 2 Joint
            :param j3: Angle of 3 Joint
            :param j4: Angle of 4 Joint
            :param j5: Angle of 5 Joint
            :param j6: Angle of 6 Joint

            :return: The pose of robot base joint angles
        """
        robot_target = self.motionsystem_pose_from_joints("ROB_1", [0, 0, 0], [1.0, 0, 0, 0],
                                                          [math.radians(j1), math.radians(j2),
                                                           math.radians(j3), math.radians(j4),
                                                           math.radians(j5), math.radians(j6)],
                                                          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "FALSE", "FALSE")
        return robot_target[:7]

    @initialized
    def InverseKinematics(self, x, y, z, q1, q2, q3, q4, previews=None, configuration=None):
        """
            Inverse kinematics.

            :param x: Position of X Axis
            :param y: Position of Y Axis
            :param z: Position of Z Axis
            :param q1: W for quatornion
            :param q2: X for quatornion
            :param q3: Y for quatornion
            :param q4: Z for quatornion
            :param previews: joints preview for inverse
            :param configuration: joints configuration

            :return: The joint angles of robot base pose
        """
        if previews is None:
            previews = [0, 0, 0, 0, 0, 0]
        if configuration is None:
            configuration = [-1, 1, 0, 0]
        joint_target = self.motionsystem_joints_from_pose("ROB_1", [x, y, z], [0, 0, 0, 0, 0, 0], [0, 0, 0],
                                                          [q1, q2, q3, q4], [1.0, 0, 0, 0], previews,
                                                          [0, 0, 0, 0, 0, 0], "FALSE", configuration, "FALSE")
        return joint_target[:6]

    @initialized
    def GetCurrentPose(self):
        """
            Get Current pose.

            :return: The pose of robot
        """
        target = self.get_motionsystem_robtarget("ROB_1", "tool0", "wobj0", "Base")
        return target

    @initialized
    def GetCurrentJoints(self):
        """
            Get Current joints.

            :return: The joint angles of robot
        """
        target = self.get_motionsystem_jointtarget("ROB_1")
        return target

    # ///////////////////////////////////////////////////////////
    # System function declarations
    # ///////////////////////////////////////////////////////////
    @initialized
    def get_system_robot_type(self):
        """
            Returns robot type.
            The API supports only ABB standard robots. Positioners, track motion etc. are not supported.
            In case, there is no ABB standard robots, NO_CONTENT will be returned.

            :return: Robot Type
        """
        resp = self.__session.get(
            self.__base_url + "/rw/system/robottype"
        )

        content = xmltodict.parse(resp.content)
        # state = content["html"]["body"]["div"]["ul"]["li"]["span"]["#text"]
        return content

    @initialized
    def get_system_options(self):
        """
            Returns installed system options.

            :return: Options
        """
        resp = self.__session.get(
            self.__base_url + "/rw/system/options"
        )

        content = xmltodict.parse(resp.content)
        # state = content["html"]["body"]["div"]["ul"]["li"]["span"]["#text"]
        return content

    @initialized
    def get_system_energy(self, info=None):
        """
            Returns system energy information.

            The resource can be subscribed (System Energy) using /subscription with resource uri /rw/system/energy
            Sample response for System Energy subscription

            :param info: This URL parameter may be used for filtering change-count value.

            :return: Energy information
        """
        params = {}
        if info is not None:
            params = {"info": info}
        resp = self.__session.get(
            self.__base_url + "/rw/system/energy",
            params=params
        )

        content = xmltodict.parse(resp.content)
        # state = content["html"]["body"]["div"]["ul"]["li"]["span"]["#text"]
        return content

    @initialized
    def reset_system_energy(self):
        """
            Resets system accumulated energy.

            :return:
        """
        resp = self.__session.post(
            self.__base_url + "/rw/system/energy/reset"
        )

    @initialized
    def get_system_license(self):
        """
            Returns robotware system license.

            :return: License
        """
        resp = self.__session.get(
            self.__base_url + "/rw/system/license"
        )

        content = xmltodict.parse(resp.content)
        # state = content["html"]["body"]["div"]["ul"]["li"]["span"]["#text"]
        return content

    @initialized
    def get_system_products(self, name=None):
        """
            Get all Installed Products.
            Specific product version and version name can be filtered
            with the help of optional URL param Response will be NO_CONTENT(204),
            when there is no products installed.
            Supported from RW7.1

            :param name: product-name . This URL parameter may be used for filtering product-name. value

            :return: Installed Products
        """
        params = {}
        if name is not None:
            params = {"name": name}
        resp = self.__session.get(
            self.__base_url + "/rw/system/products",
            params=params
        )

        content = xmltodict.parse(resp.content)
        # state = content["html"]["body"]["div"]["ul"]["li"]["span"]["#text"]
        return content

    @initialized
    def get_system(self):
        """
            Returns system information.

            :return: Information
        """
        resp = self.__session.get(
            self.__base_url + "/rw/system"
        )
        if resp.status_code == 200:
            return xmltodict.parse(resp.content)
        else:
            if resp.content:
                content = xmltodict.parse(resp.content)
                error_code = content["html"]["body"]["div"]["span"][0]["#text"]
                error_message = content["html"]["body"]["div"]["span"][1]["#text"]
                raise Exception("get_system bad RWS request %s: %s, %s" % (resp.status_code, error_code, error_message))
            else:
                raise Exception("get_system bad RWS request %s" % resp.status_code)

    # ///////////////////////////////////////////////////////////
    # Mastership function declarations
    # ///////////////////////////////////////////////////////////
    @initialized
    def mastership_request(self, domain=None):
        """
            Request mastership on domains i.e. Edit and Motion.
            In manual mode, mastership can be gained after getting RMMP.

            :param domain: Specified domain

            :return:
        """
        if domain is None:
            resp = self.__session.post(
                self.__base_url + "/rw/mastership/request"
            )
        else:
            resp = self.__session.post(
                self.__base_url + "/rw/mastership/%s/request" % domain
            )
        if resp.status_code == 200:
            return
        elif resp.status_code == 204:
            return
        else:
            if resp.content:
                content = xmltodict.parse(resp.content)
                error_code = content["html"]["body"]["div"]["span"][0]["#text"]
                error_message = content["html"]["body"]["div"]["span"][1]["#text"]
                raise Exception("mastership_request bad RWS request %s: %s, %s"
                                % (resp.status_code, error_code, error_message))
            else:
                raise Exception("mastership_request bad RWS request %s" % resp.status_code)

    @initialized
    def mastership_release(self, domain=None):
        """
            Release mastership on domains i.e. Edit and Motion.
            In manual mode, mastership can be gained after getting RMMP.

            :param domain: Specified domain

            :return:
        """
        if domain is None:
            resp = self.__session.post(
                self.__base_url + "/rw/mastership/release"
            )
        else:
            resp = self.__session.post(
                self.__base_url + "/rw/mastership/%s/release" % domain
            )
        if resp.status_code == 200:
            return
        elif resp.status_code == 204:
            return
        else:
            if resp.content:
                content = xmltodict.parse(resp.content)
                error_code = content["html"]["body"]["div"]["span"][0]["#text"]
                error_message = content["html"]["body"]["div"]["span"][1]["#text"]
                raise Exception("mastership_request bad RWS request %s: %s, %s"
                                % (resp.status_code, error_code, error_message))
            else:
                raise Exception("mastership_request bad RWS request %s" % resp.status_code)

    @initialized
    def get_mastership(self):
        """
            Get a list of the all resources on which mastership request and release operation can be performed.
            Currently, EDIT and MOTION resources are supported in mastership.

            :return:
        """
        # Get edit mastership
        resp = self.__session.get(
            self.__base_url + "/rw/mastership/%s" % MastershipDomain.EDIT
        )

        content = xmltodict.parse(resp.content)
        spans = content["html"]["body"]["div"]["ul"]["li"]["span"]
        if isinstance(spans, dict):
            edit_state = spans["#text"]
        elif isinstance(spans, list):
            edit_state = spans[3]["#text"]
        else:
            raise Exception("Unknow content")
        # Get motion mastership
        resp = self.__session.get(
            self.__base_url + "/rw/mastership/%s" % MastershipDomain.MOTION
        )

        content = xmltodict.parse(resp.content)
        spans = content["html"]["body"]["div"]["ul"]["li"]["span"]
        if isinstance(spans, dict):
            motion_state = spans["#text"]
        elif isinstance(spans, list):
            motion_state = spans[3]["#text"]
        else:
            raise Exception("Unknow content")
        return {MastershipDomain.EDIT: edit_state, MastershipDomain.MOTION: motion_state}

    # ///////////////////////////////////////////////////////////
    # Panel function declarations
    # ///////////////////////////////////////////////////////////
    @initialized
    def panel_restart(self, mastership, mode):
        """
            Restart the controller.
            Mastership is required for all domains.

            :param mastership: {implicit | explicit} by default mastership is explicit
            :param mode: Restart mode

            :return:
        """
        params = {"mastership": str(mastership)}
        payload = {"restart-mode": str(mode)}
        resp = self.__session.post(
            self.__base_url + "/rw/panel/restart",
            data=payload,
        )

    @initialized
    def set_panel_ctrl_state(self, ctrl_state):
        """
            Set the controller state in either Motors ON or Motors OFF.
            Should be logged in as local client in manual mode

            The resource can be subscribed (controller state changes)
            using /subscription with resource uri /rw/panel/ctrl-state

            -init- The robot is starting up. It will shift to state motors off when it has started.
            -motoroff- The robot is in a standby state where there is no power to the robot's motors.
            The state has to be shifted to motors on before the robot can move.
            -motoron- The robot is ready to move, either by jogging or by running programs.
            -guardstop- The robot is stopped because the safety runchain is opened.
            For instance, a door to the robot's cell might be open.
            -emergencystop- The robot is stopped because emergency stop was activated.
            -emergencystopreset- The robot is ready to leave emergency stop state.
            The emergency stop is no longer activated, but the state transition isn't yet confirmed.
            -sysfail- The robot is in a system failure state. Restart required.

            Sample response for controller state changes subscription

            :param ctrl_state: State

            :return:
        """
        payload = {"ctrl-state": str(ctrl_state)}
        resp = self.__session.post(
            self.__base_url + "/rw/panel/ctrl-state",
            data=payload,
        )
        if resp.status_code == 204:
            return
        else:
            if resp.content:
                content = xmltodict.parse(resp.content)
                error_code = content["html"]["body"]["div"]["span"][0]["#text"]
                error_message = content["html"]["body"]["div"]["span"][1]["#text"]
                raise Exception("set_panel_ctrl_state bad RWS request %s: %s, %s"
                                % (resp.status_code, error_code, error_message))
            else:
                raise Exception("set_panel_ctrl_state bad RWS request %s" % resp.status_code)

    @initialized
    def get_panel_ctrl_state(self):
        """
            Get the controller state.

            :return:
        """
        resp = self.__session.get(
            self.__base_url + "/rw/panel/ctrl-state"
        )
        if resp.status_code == 200:
            content = xmltodict.parse(resp.content)
            ctrlstate = str(content["html"]["body"]["div"]["ul"]["li"]["span"]["#text"]).lower()
            return ctrlstate
        else:
            if resp.content:
                content = xmltodict.parse(resp.content)
                error_code = content["html"]["body"]["div"]["span"][0]["#text"]
                error_message = content["html"]["body"]["div"]["span"][1]["#text"]
                raise Exception("get_panel_ctrl_state bad RWS request %s: %s, %s"
                                % (resp.status_code, error_code, error_message))
            else:
                raise Exception("get_panel_ctrl_state bad RWS request %s" % resp.status_code)

    @initialized
    def get_panel_op_mode(self):
        """
            Get the operation mode of the controller."
            The resource can be subscribed (controller operation Mode change)
            using /subscription with resource uri /rw/panel/opmode
            Sample response for controller operation Mode change subscription

            :return:
        """
        resp = self.__session.get(
            self.__base_url + "/rw/panel/opmode"
        )
        if resp.status_code == 200:
            content = xmltodict.parse(resp.content)
            opmode = str(content["html"]["body"]["div"]["ul"]["li"][0]["span"]["#text"]).lower()
            return opmode
        else:
            if resp.content:
                content = xmltodict.parse(resp.content)
                error_code = content["html"]["body"]["div"]["span"][0]["#text"]
                error_message = content["html"]["body"]["div"]["span"][1]["#text"]
                raise Exception("get_panel_op_mode bad RWS request %s: %s, %s"
                                % (resp.status_code, error_code, error_message))
            else:
                raise Exception("get_panel_op_mode bad RWS request %s" % resp.status_code)

    @initialized
    def set_panel_op_mode(self, opmode):
        """
            Set the Operation Mode of the Controller.
            Client should have Local Client privileges to execute the functionality. Supported from RW7.0.1.

            :param opmode: Operation Mode

            :return:
        """
        payload = {"opmode": str(opmode)}
        resp = self.__session.post(
            self.__base_url + "/rw/panel/opmode",
            data=payload,
        )
        if resp.status_code == 202:
            return
        else:
            if resp.content:
                content = xmltodict.parse(resp.content)
                error_code = content["html"]["body"]["div"]["span"][0]["#text"]
                error_message = content["html"]["body"]["div"]["span"][1]["#text"]
                raise Exception("set_panel_op_mode bad RWS request %s: %s, %s"
                                % (resp.status_code, error_code, error_message))
            else:
                raise Exception("set_panel_op_mode bad RWS request %s" % resp.status_code)

    @initialized
    def set_panel_op_mode_acknowledge(self, opmode_acknowledge):
        """
            Acknowledge the change in the operation mode of the controller.
            Client should have Local Client previliges to execute the functionality.
            Auto acknowledgement option should be deactivated.

            :param opmode_acknowledge: Acknowledge

            :return:
        """
        payload = {"opmode": str(opmode_acknowledge)}
        resp = self.__session.post(
            self.__base_url + "/rw/panel/opmode/acknowledge",
            data=payload,
        )

    @initialized
    def set_panel_op_mode_lock(self, pin, permanent):
        """
            Lock operation mode selection.
            UAS_GRANT "Lock saftey controller config" is needed to lock/unlock.
            For permenant lock/unlock "Key-less mode selector" UAS_GRANT is needed.

            :param pin:
            :param permanent:

            :return:
        """
        payload = {"pin": str(pin), "permanent": str(permanent)}
        resp = self.__session.post(
            self.__base_url + "/rw/panel/opmode/lock",
            data=payload,
        )

    @initialized
    def set_panel_op_mode_unlock(self, pin):
        """
            Unlock operation mode selection.
            UAS_GRANT "Lock saftey controller config" is needed to lock/unlock.
            For permenant lock/unlock "Key-less mode selector" UAS_GRANT is needed.

            :param pin:

            :return:
        """
        payload = {"pin": str(pin)}
        resp = self.__session.post(
            self.__base_url + "/rw/panel/opmode/unlock",
            data=payload,
        )

    @initialized
    def get_panel_op_mode_lock_state(self):
        """
            Get the Mode selector lock state.
            The v=2.1 is supported from RW version 7.7.

            :return: Lock state
        """
        resp = self.__session.get(
            self.__base_url + "/rw/panel/opmode/lock-state"
        )

        content = xmltodict.parse(resp.content)
        state = content["html"]["body"]["div"]["ul"]["li"]["span"]["#text"]
        return state

    @initialized
    def get_panel_speed_ratio(self):
        """
            Get the speed ratio.

            :return: Speed ratio
        """
        resp = self.__session.get(
            self.__base_url + "/rw/panel/speedratio"
        )
        if resp.status_code == 200:
            joints = []
            content = xmltodict.parse(resp.content)
            speedratio = int(content["html"]["body"]["div"]["ul"]["li"]["span"]["#text"])
            return speedratio
        elif resp.status_code == 204:
            return
        else:
            if resp.content:
                content = xmltodict.parse(resp.content)
                error_code = content["html"]["body"]["div"]["span"][0]["#text"]
                error_message = content["html"]["body"]["div"]["span"][1]["#text"]
                raise Exception("get_panel_speed_ratio bad RWS request %s: %s, %s"
                                % (resp.status_code, error_code, error_message))
            else:
                raise Exception("get_panel_speed_ratio bad RWS request %s" % resp.status_code)

    @initialized
    def set_panel_speed_ratio(self, mastership, speed_ratio):
        """
            Set the controller speed ratio. The value should be between 0 and 100.
            Mastership is required.
            Only supported in auto mode."

            The resource can be subscribed (Speed Ratio changes)
            using /subscription with resource uri /rw/panel/speedratio

            :param mastership: Mastership
            :param speed_ratio: Speed ratio

            :return:
        """
        params = {"mastership": str(mastership)}
        payload = {"speed-ratio": str(speed_ratio)}
        resp = self.__session.post(
            self.__base_url + "/rw/panel/speedratio",
            data=payload,
            params=params
        )
        if resp.status_code == 200:
            content = xmltodict.parse(resp.content)
            print(content)
            return
        elif resp.status_code == 204:
            return
        else:
            if resp.content:
                content = xmltodict.parse(resp.content)
                error_code = content["html"]["body"]["div"]["span"][0]["#text"]
                error_message = content["html"]["body"]["div"]["span"][1]["#text"]
                raise Exception("set_panel_speed_ratio bad RWS request %s: %s, %s"
                                % (resp.status_code, error_code, error_message))
            else:
                raise Exception("set_panel_speed_ratio bad RWS request %s" % resp.status_code)

    @initialized
    def get_panel_coldet_state(self):
        """
            Get the collision detection state of the controller.

            :return: Collision detection state
        """
        resp = self.__session.get(
            self.__base_url + "/rw/panel/coldetstate"
        )

        content = xmltodict.parse(resp.content)
        state = content["html"]["body"]["div"]["ul"]["li"]["span"]["#text"]
        return state

    @initialized
    def get_panel_enreq_state(self):
        """
            Get the enabling device required state.

            :return: Enabling device required state
        """
        resp = self.__session.get(
            self.__base_url + "/rw/panel/enreq"
        )

        content = xmltodict.parse(resp.content)
        state = content["html"]["body"]["div"]["ul"]["li"]["span"]["#text"]
        return state

    @initialized
    def set_panel_enable_switch(self, state):
        """
            Set enable switch to either ON or OFF.
            Supported only in VC.

            :param state:

            :return:
        """
        payload = {"state": str(state)}
        resp = self.__session.post(
            self.__base_url + "/rw/panel/enable-switch",
            data=payload,
        )

    @initialized
    def set_panel_emergency_stop(self, state):
        """
            Set emergency stop switch to either ON or OFF.
            Supported only in VC.

            :param state:

            :return:
        """
        payload = {"state": str(state)}
        resp = self.__session.post(
            self.__base_url + "/rw/panel/emergency-stop",
            data=payload,
        )

    # ///////////////////////////////////////////////////////////
    # MotionSystem function declarations
    # ///////////////////////////////////////////////////////////
    @initialized
    def set_motion_system_mechunit_for_jogging(self, mechunit):
        """
            Works in both manual and auto mode.
            In Auto mode, obtain Mastership previleges to execute the function.
            In Manual mode, obtain Local client and mastership previleges to execute the function.

            :param mechunit: Mechunit is case sensitive

            :return:
        """
        resp = self.__session.post(
            self.__base_url + "/rw/motionsystem/%s" % mechunit
        )

    @initialized
    def motion_system_jog(self, axis1, axis2, axis3, axis4, axis5, axis6, ccount, inc_mode):
        """
            Perform Jogging.
            Login as Local client and get mastership followed by actions performed by the client

            :param axis1:
            :param axis2:
            :param axis3:
            :param axis4:
            :param axis5:
            :param axis6:
            :param ccount:
            :param inc_mode:

            :return:
        """
        payload = {"state": str(state)}
        resp = self.__session.post(
            self.__base_url + "/rw/motionsystem/jog",
            data=payload,
        )

    @initialized
    def set_motion_system_position_target(self, pos_x, pos_y, pos_z,
                                          orient_q1, orient_q2, orient_q3, orient_q4,
                                          config_j1, config_j4, config_j6, config_jx,
                                          extjoint_1, extjoint_2, extjoint_3, extjoint_4, extjoint_5, extjoint_6):
        """
            Set Robot Position Target.
            Login as Local client and get mastership followed by actions performed by the client

            :param pos_x:
            :param pos_y:
            :param pos_z:
            :param orient_q1:
            :param orient_q2:
            :param orient_q3:
            :param orient_q4:
            :param config_j1:
            :param config_j4:
            :param config_j6:
            :param config_jx:
            :param extjoint_1:
            :param extjoint_2:
            :param extjoint_3:
            :param extjoint_4:
            :param extjoint_5:
            :param extjoint_6:

            :return:
        """
        payload = {"pos_x": pos_x,
                   "pos_y": pos_y,
                   "pos_z": pos_z,
                   "orient_q1": orient_q1,
                   "orient_q2": orient_q2,
                   "orient_q3": orient_q3,
                   "orient_q4": orient_q4,
                   "config_j1": config_j1,
                   "config_j4": config_j4,
                   "config_j6": config_j6,
                   "config_jx": config_jx,
                   "extjoint_1": extjoint_1,
                   "extjoint_2": extjoint_2,
                   "extjoint_3": extjoint_3,
                   "extjoint_4": extjoint_4,
                   "extjoint_5": extjoint_5,
                   "extjoint_6": extjoint_6}
        resp = self.__session.post(
            self.__base_url + "/rw/motionsystem/position-target",
            data=payload,
        )

    @initialized
    def get_motionsystem_check_change_count(self, changecount):
        """
            Get Check Change Count

            :param changecount: Change count

            :return:
        """
        resp = self.__session.get(
            self.__base_url + "/rw/motionsystem/checkchangecount/%s" % changecount
        )

        content = xmltodict.parse(resp.content)
        state = content["html"]["body"]["div"]["ul"]["li"]["span"]["#text"]
        return state

    @initialized
    def get_motionsystem_error_state(self):
        """
            The resource can be subscribed (Error EventChange)
            using /subscription with resource uri /rw/motionsystem/errorstate;erroreventchange
            Subscribe on error state in motion system, Generates event for any error state in motion system.
            On subscription, an empty initial event will be generated.

            :return:
        """
        resp = self.__session.get(
            self.__base_url + "/rw/motionsystem/errorstate"
        )

        content = xmltodict.parse(resp.content)
        state = content["html"]["body"]["div"]["ul"]["li"]["span"]["#text"]
        return state

    @initialized
    def get_motionsystem_nonmotion_execution(self):
        """
            It returns nonmotion execution mode

            :return: Nonmotion execution mode
        """
        resp = self.__session.get(
            self.__base_url + "/rw/motionsystem/nonmotionexecution"
        )

        content = xmltodict.parse(resp.content)
        state = content["html"]["body"]["div"]["ul"]["li"]["span"]["#text"]
        return state

    @initialized
    def set_motion_system_nonmotion_execution(self, mode):
        """
            It is used to set nonmotion execution mode.
            Mastership needs to be acquired.

            :param mode:

            :return:
        """
        payload = {"mode": str(mode)}
        resp = self.__session.post(
            self.__base_url + "/rw/motionsystem/nonmotionexecution",
            data=payload,
        )

    @initialized
    def set_motion_system_collision_prediction(self, mode):
        """
            Retcode is provided if API fails."
            The resource can be subscribed (collision prediction)
            using /subscription with resource uri /rw/motionsystem/collisionprediction;collpred
            Subscription generate event when collision predicted. The subscription will be supported from RW7.1

            :param mode:

            :return:
        """
        payload = {"mode": str(mode)}
        resp = self.__session.post(
            self.__base_url + "/rw/motionsystem/collisionprediction",
            data=payload,
        )

    @initialized
    def get_motionsystem_collision_prediction(self):
        """
            Get Motion Supervision Collision Prediction Mode

            :return: Motion Supervision Collision Prediction Mode
        """
        resp = self.__session.get(
            self.__base_url + "/rw/motionsystem/collisionprediction"
        )

        content = xmltodict.parse(resp.content)
        state = content["html"]["body"]["div"]["ul"]["li"]["span"]["#text"]
        return state

    @initialized
    def get_motionsystem_path_supervision(self, mechunit):
        """
            It returns path supervision mode and level.

            :param mechunit: Mechunit is case sensitive

            :return: Path supervision mode and level
        """
        resp = self.__session.get(
            self.__base_url + "/rw/motionsystem/mechunits/%s/pathsupervision" % mechunit
        )

        content = xmltodict.parse(resp.content)
        state = content["html"]["body"]["div"]["ul"]["li"]["span"]["#text"]
        return state

    @initialized
    def set_motionsystem_path_supervision_mode(self, mechunit, mode):
        """
            It is used to set path supervision mode.
            Mastership needs to be acquired.

            :param mechunit: Mechunit is case sensitive
            :param mode:

            :return:
        """
        payload = {"mode": str(mode)}
        resp = self.__session.post(
            self.__base_url + "/rw/motionsystem/mechunits/%s/pathsupervision/mode" % mechunit,
            data=payload,
        )

    @initialized
    def set_motionsystem_path_supervision_level(self, mechunit, level):
        """
            It is used to set path supervision level.
            Mastership needs to be acquired.

            :param mechunit: Mechunit is case sensitive
            :param level:

            :return:
        """
        payload = {"level": str(level)}
        resp = self.__session.post(
            self.__base_url + "/rw/motionsystem/mechunits/%s/pathsupervision/level" % mechunit,
            data=payload,
        )

    @initialized
    def get_motionsystem_mechunits(self):
        """
            Get mechunits.

            :return: Mechunits
        """
        resp = self.__session.get(
            self.__base_url + "/rw/motionsystem/mechunits"
        )

        content = xmltodict.parse(resp.content)
        mechunits = []
        ul = content["html"]["body"]["div"]["ul"]
        if isinstance(ul, dict):
            mechunits.append(ul["li"]["@title"])
        elif isinstance(ul, list):
            for mechunit in content["html"]["body"]["div"]["ul"]:
                mechunits.append(mechunit["li"]["@title"])
        return mechunits

    @initialized
    def get_motionsystem_SMB_data(self, mechunit):
        """
            Get SMB data.

            :param mechunit: Mechunit is case sensitive

            :return: Mechunits
        """
        resp = self.__session.get(
            self.__base_url + "/rw/motionsystem/mechunits/%s/smbdata" % mechunit,
        )

        content = xmltodict.parse(resp.content)
        state = content["html"]["body"]["div"]["ul"]["li"]["span"]["#text"]
        return state

    @initialized
    def motionsystem_joints_from_pose(self, mechunit, curr_position, curr_ext_joints, tool_frame_position,
                                      curr_orientation, tool_frame_orientation, old_rob_joints, old_ext_joints,
                                      robot_fixed_object, robot_configuration, elog_at_error):
        """
            Get Joints from Position
            Return code is provided if API fails.

            :param mechunit: Mechunit is case sensitive
            :param curr_position: [x, y, z]
            :param curr_ext_joints: [j1, j2, j3, j4, j5, j6]
            :param tool_frame_position: [x, y, z]
            :param curr_orientation: [u0, u1, u2, u3]
            :param tool_frame_orientation: [u0, u1, u2, u3]
            :param old_rob_joints: [j1, j2, j3, j4, j5, j6]
            :param old_ext_joints: [j1, j2, j3, j4, j5, j6]
            :param robot_fixed_object: {TRUE|FALSE}
            :param robot_configuration: [quarter_rev_j1, quarter_rev_j4, quarter_rev_j6, quarter_rev_jx]
            :param elog_at_error: {TRUE|FALSE}

            :return: Joints
        """
        payload = {"curr_position": str([p / 1000 for p in curr_position]), "curr_ext_joints": str(curr_ext_joints),
                   "tool_frame_position": str(tool_frame_position), "curr_orientation": str(curr_orientation),
                   "tool_frame_orientation": str(tool_frame_orientation),
                   "old_rob_joints": str([math.radians(joint) for joint in old_rob_joints]),
                   "old_ext_joints": str(old_ext_joints), "robot_fixed_object": str(robot_fixed_object),
                   "robot_configuration": str(robot_configuration), "elog_at_error": str(elog_at_error)}
        resp = self.__session.post(
            self.__base_url + "/rw/motionsystem/mechunits/%s/joints-from-cartesian" % mechunit,
            data=payload,
        )
        if resp.status_code == 200:
            joints = []
            content = xmltodict.parse(resp.content)
            spans = content["html"]["body"]["div"]["ul"]["li"]["span"]
            result = {"robotjoint1": float, "robotjoint2": float, "robotjoint3": float,
                      "robotjoint4": float, "robotjoint5": float, "robotjoint6": float,
                      "extjoint1": float, "extjoint2": float, "extjoint3": float,
                      "extjoint4": float, "extjoint5": float, "extjoint6": float}
            for span in spans:
                if span["@class"] in result.keys():
                    if span["@class"] == "robotjoint1" or span["@class"] == "robotjoint2" \
                            or span["@class"] == "robotjoint3" or span["@class"] == "robotjoint4" \
                            or span["@class"] == "robotjoint5" or span["@class"] == "robotjoint6":
                        joints.append(math.degrees(result[span["@class"]](span["#text"])))
                    else:
                        joints.append(result[span["@class"]](span["#text"]))
                else:
                    joints.append(span["#text"])
            return joints
        elif resp.status_code == 204:
            return
        else:
            if resp.content:
                content = xmltodict.parse(resp.content)
                error_code = content["html"]["body"]["div"]["span"][0]["#text"]
                error_message = content["html"]["body"]["div"]["span"][1]["#text"]
                raise Exception("motionsystem_joints_from_pose bad RWS request %s: %s, %s"
                                % (resp.status_code, error_code, error_message))
            else:
                raise Exception("motionsystem_joints_from_pose bad RWS request %s" % resp.status_code)

    @initialized
    def motionsystem_joints_from_cartesian(self, mechunit, curr_position, curr_ext_joints, tool_frame_position,
                                           curr_orientation, tool_frame_orientation, old_rob_joints, old_ext_joints,
                                           robot_fixed_object, robot_configuration, elog_at_error):
        """
            Get Joints from Position
            Return code is provided if API fails.

            :param mechunit: Mechunit is case sensitive
            :param curr_position: [x,y,z]
            :param curr_ext_joints: [j1,j2,j3,j4,j5,j6]
            :param tool_frame_position: [x, y, z]
            :param curr_orientation: [u0, u1, u2, u3]
            :param tool_frame_orientation: [u0, u1, u2, u3]
            :param old_rob_joints: [j1,j2,j3,j4,j5,j6]
            :param old_ext_joints: [j1,j2,j3,j4,j5,j6]
            :param robot_fixed_object: {TRUE|FALSE}
            :param robot_configuration: [quarter_rev_j1, quarter_rev_j4, quarter_rev_j6, quarter_rev_jx]
            :param elog_at_error: {TRUE|FALSE}

            :return: Joints
        """
        payload = {"curr_position": str([p / 1000 for p in curr_position]), "curr_ext_joints": str(curr_ext_joints),
                   "tool_frame_position": str(tool_frame_position), "curr_orientation": str(curr_orientation),
                   "tool_frame_orientation": str(tool_frame_orientation),
                   "old_rob_joints": str([math.radians(joint) for joint in old_rob_joints]),
                   "old_ext_joints": str(old_ext_joints), "robot_fixed_object": str(robot_fixed_object),
                   "robot_configuration": str(robot_configuration), "elog_at_error": str(elog_at_error)}
        resp = self.__session.post(
            self.__base_url + "/rw/motionsystem/mechunits/%s/joints-from-cartesian" % mechunit,
            data=payload,
        )
        if resp.status_code == 200:
            joints = []
            content = xmltodict.parse(resp.content)
            spans = content["html"]["body"]["div"]["ul"]["li"]["span"]
            result = {"robotjoint1": float, "robotjoint2": float, "robotjoint3": float,
                      "robotjoint4": float, "robotjoint5": float, "robotjoint6": float,
                      "extjoint1": float, "extjoint2": float, "extjoint3": float,
                      "extjoint4": float, "extjoint5": float, "extjoint6": float}
            for span in spans:
                if span["@class"] in result.keys():
                    if span["@class"] == "robotjoint1" or span["@class"] == "robotjoint2" \
                            or span["@class"] == "robotjoint3" or span["@class"] == "robotjoint4" \
                            or span["@class"] == "robotjoint5" or span["@class"] == "robotjoint6":
                        joints.append(math.degrees(result[span["@class"]](span["#text"])))
                    else:
                        joints.append(result[span["@class"]](span["#text"]))
                else:
                    joints.append(span["#text"])
            return joints
        elif resp.status_code == 204:
            return
        else:
            if resp.content:
                content = xmltodict.parse(resp.content)
                error_code = content["html"]["body"]["div"]["span"][0]["#text"]
                error_message = content["html"]["body"]["div"]["span"][1]["#text"]
                raise Exception("motionsystem_joints_from_cartesian bad RWS request %s: %s, %s"
                                % (resp.status_code, error_code, error_message))
            else:
                raise Exception("motionsystem_joints_from_cartesian bad RWS request %s" % resp.status_code)

    @initialized
    def motionsystem_pose_from_joints(self, mechunit, tool_frame_position, tool_frame_orientation,
                                      rob_joints, ext_joints, robot_fixed_object, elog_at_error):
        """
            Get Position from Joints
            Return code is provided if API fails.

            :param mechunit: Mechunit is case sensitive
            :param tool_frame_position: [x,y,z]
            :param tool_frame_orientation: [j1,j2,j3,j4,j5,j6]
            :param rob_joints: [x, y, z]
            :param ext_joints: [u0, u1, u2, u3]
            :param robot_fixed_object: {TRUE|FALSE}
            :param elog_at_error: {TRUE|FALSE}

            :return: Joints
        """
        payload = {"tool_frame_position": str(tool_frame_position),
                   "tool_frame_orientation": str(tool_frame_orientation),
                   "rob_joints": str(rob_joints), "ext_joints": str(ext_joints),
                   "robot_fixed_object": str(robot_fixed_object), "elog_at_error": str(elog_at_error)}
        resp = self.__session.post(
            self.__base_url + "/rw/motionsystem/mechunits/%s/pose-from-joints" % mechunit,
            data=payload,
        )
        if resp.status_code == 200:
            pose = []
            content = xmltodict.parse(resp.content)
            spans = content["html"]["body"]["div"]["ul"]["li"]["span"]
            result = {"position-x": float, "position-y": float, "position-z": float,
                      "robtargetorientation-u0": float, "robtargetorientation-u1": float,
                      "robtargetorientation-u2": float, "robtargetorientation-u3": float,
                      "quarter-rev-j1": int, "quarter-rev-j4": int, "quarter-rev-j6": int, "quarter-rev-jx": int,
                      "extjoint1": float, "extjoint2": float, "extjoint3": float,
                      "extjoint4": float, "extjoint5": float, "extjoint6": float}
            for span in spans:
                if span["@class"] in result.keys():
                    if span["@class"] == "position-x" \
                            or span["@class"] == "position-y" \
                            or span["@class"] == "position-z":
                        pose.append(result[span["@class"]](span["#text"]) * 1000)
                    else:
                        pose.append(result[span["@class"]](span["#text"]))
                else:
                    pose.append(span["#text"])
            return pose
        elif resp.status_code == 204:
            return
        else:
            if resp.content:
                content = xmltodict.parse(resp.content)
                error_code = content["html"]["body"]["div"]["span"][0]["#text"]
                error_message = content["html"]["body"]["div"]["span"][1]["#text"]
                raise Exception("motionsystem_pose_from_joints bad RWS request %s: %s, %s"
                                % (resp.status_code, error_code, error_message))
            else:
                raise Exception("motionsystem_pose_from_joints bad RWS request %s" % resp.status_code)

    @initialized
    def motionsystem_all_joints_solution(self, mechunit, curr_position, curr_ext_joints, tool_frame_position,
                                         curr_orientation, tool_frame_orientation,
                                         robot_fixed_object, robot_configuration):
        """
            Get Joints from Position
            Return code is provided if API fails.

            :param mechunit: Mechunit is case sensitive
            :param curr_position: [x,y,z]
            :param curr_ext_joints: [j1,j2,j3,j4,j5,j6]
            :param tool_frame_position: [x, y, z]
            :param curr_orientation: [u0, u1, u2, u3]
            :param tool_frame_orientation: [u0, u1, u2, u3]
            :param robot_fixed_object: {TRUE|FALSE}
            :param robot_configuration: [quarter_rev_j1, quarter_rev_j4, quarter_rev_j6, quarter_rev_jx]

            :return: Joints list
        """
        payload = {"curr_position": str([p / 1000 for p in curr_position]), "curr_ext_joints": str(curr_ext_joints),
                   "tool_frame_position": str(tool_frame_position), "curr_orientation": str(curr_orientation),
                   "tool_frame_orientation": str(tool_frame_orientation), "robot_fixed_object": str(robot_fixed_object),
                   "robot_configuration": str(robot_configuration)}
        resp = self.__session.post(
            self.__base_url + "/rw/motionsystem/mechunits/%s/all-joints-solution" % mechunit,
            data=payload,
        )
        if resp.status_code == 200:
            joints = []
            content = xmltodict.parse(resp.content)
            lis = content["html"]["body"]["div"]["ul"]["li"]
            for li in lis:
                spans = li["span"]
                result = {"robotjoint1": float, "robotjoint2": float, "robotjoint3": float,
                          "robotjoint4": float, "robotjoint5": float, "robotjoint6": float,
                          "extjoint1": float, "extjoint2": float, "extjoint3": float,
                          "extjoint4": float, "extjoint5": float, "extjoint6": float}
                joint = []
                for span in spans:
                    if span["@class"] in result.keys():
                        if span["@class"] == "robotjoint1" or span["@class"] == "robotjoint2" \
                                or span["@class"] == "robotjoint3" or span["@class"] == "robotjoint4" \
                                or span["@class"] == "robotjoint5" or span["@class"] == "robotjoint6":
                            joint.append(math.degrees(result[span["@class"]](span["#text"])))
                        else:
                            joint.append(result[span["@class"]](span["#text"]))
                    else:
                        joint.append(span["#text"])
                print(joint)
                joints.append(joint)
            return joints
        elif resp.status_code == 204:
            return
        else:
            if resp.content:
                content = xmltodict.parse(resp.content)
                error_code = content["html"]["body"]["div"]["span"][0]["#text"]
                error_message = content["html"]["body"]["div"]["span"][1]["#text"]
                raise Exception("motionsystem_all_joints_solution bad RWS request %s: %s, %s"
                                % (resp.status_code, error_code, error_message))
            else:
                raise Exception("motionsystem_all_joints_solution bad RWS request %s" % resp.status_code)

    @initialized
    def get_motionsystem_cartesian(self, mechunit, tool, wobj, coordinate, elog_at_err):
        """
            Get Cartesian value.

            :param mechunit: Mechunit is case sensitive
            :param tool:
            :param wobj:
            :param coordinate:
            :param elog_at_err:

            :return: Cartesian value
        """
        params = {"tool": tool, "wobj": wobj, "coordinate": coordinate, "elog_at_err": elog_at_err}
        resp = self.__session.get(
            self.__base_url + "/rw/motionsystem/mechunits/%s/cartesian" % mechunit,
            params=params
        )
        if resp.status_code == 200:
            cartesian = []
            content = xmltodict.parse(resp.content)
            spans = content["html"]["body"]["div"]["ul"]["li"]["span"]
            result = {"x": float, "y": float, "z": float,
                      "q1": float, "q2": float, "q3": float, "q4": float,
                      "cf1": int, "cf4": int, "cf6": int, "cfx": int}
            for span in spans:
                if span["@class"] in result.keys():
                    cartesian.append(result[span["@class"]](span["#text"]))
                else:
                    cartesian.append(span["#text"])
            return cartesian
        elif resp.status_code == 204:
            return
        else:
            if resp.content:
                content = xmltodict.parse(resp.content)
                error_code = content["html"]["body"]["div"]["span"][0]["#text"]
                error_message = content["html"]["body"]["div"]["span"][1]["#text"]
                raise Exception("get_motionsystem_cartesian bad RWS request %s: %s, %s"
                                % (resp.status_code, error_code, error_message))
            else:
                raise Exception("get_motionsystem_cartesian bad RWS request %s" % resp.status_code)

    @initialized
    def get_motionsystem_robtarget(self, mechunit, tool, wobj, coordinate):
        """
            Get Robot target value.

            :param mechunit: Mechunit is case sensitive
            :param tool:
            :param wobj:
            :param coordinate:

            :return: Robot target value
        """
        params = {"tool": tool, "wobj": wobj, "coordinate": coordinate}
        resp = self.__session.get(
            self.__base_url + "/rw/motionsystem/mechunits/%s/robtarget" % mechunit,
            params=params
        )
        if resp.status_code == 200:
            robtarget = []
            content = xmltodict.parse(resp.content)
            spans = content["html"]["body"]["div"]["ul"]["li"]["span"]
            result = {"x": float, "y": float, "z": float,
                      "q1": float, "q2": float, "q3": float, "q4": float,
                      "cf1": int, "cf4": int, "cf6": int, "cfx": int,
                      "eax_a": float, "eax_b": float, "eax_c": float, "eax_d": float, "eax_e": float, "eax_f": float}
            for span in spans:
                if span["@class"] in result.keys():
                    robtarget.append(result[span["@class"]](span["#text"]))
                else:
                    robtarget.append(span["#text"])
            return robtarget
        elif resp.status_code == 204:
            return
        else:
            if resp.content:
                content = xmltodict.parse(resp.content)
                error_code = content["html"]["body"]["div"]["span"][0]["#text"]
                error_message = content["html"]["body"]["div"]["span"][1]["#text"]
                raise Exception("get_motionsystem_robtarget bad RWS request %s: %s, %s"
                                % (resp.status_code, error_code, error_message))
            else:
                raise Exception("get_motionsystem_robtarget bad RWS request %s" % resp.status_code)

    @initialized
    def get_motionsystem_jointtarget(self, mechunit, ignore=None):
        """
            Get Joint target value.

            :param mechunit: Mechunit is case sensitive
            :param ignore: If present, will get joint target always

            :return: Joint target value
        """
        params = {}
        if ignore is not None:
            params["ignore"] = ignore
        resp = self.__session.get(
            self.__base_url + "/rw/motionsystem/mechunits/%s/jointtarget" % mechunit,
            params=params
        )
        if resp.status_code == 200:
            joints = []
            content = xmltodict.parse(resp.content)
            spans = content["html"]["body"]["div"]["ul"]["li"]["span"]
            result = {"rax_1": float, "rax_2": float, "rax_3": float, "rax_4": float, "rax_5": float, "rax_6": float,
                      "eax_a": float, "eax_b": float, "eax_c": float, "eax_d": float, "eax_e": float, "eax_f": float}
            for span in spans:
                if span["@class"] in result.keys():
                    joints.append(result[span["@class"]](span["#text"]))
                else:
                    joints.append(span["#text"])
            return joints
        elif resp.status_code == 204:
            return
        else:
            if resp.content:
                content = xmltodict.parse(resp.content)
                error_code = content["html"]["body"]["div"]["span"][0]["#text"]
                error_message = content["html"]["body"]["div"]["span"][1]["#text"]
                raise Exception("get_motionsystem_jointtarget bad RWS request %s: %s, %s"
                                % (resp.status_code, error_code, error_message))
            else:
                raise Exception("get_motionsystem_jointtarget bad RWS request %s" % resp.status_code)

    @initialized
    def set_motionsystem_motionsupervision_mode(self, mechunit, mode):
        """
            Set Motion Supervision Mode (Jog Supervision Mode)

            :param mechunit: Mechunit is case sensitive
            :param mode: Activate the motion supervision function during program execution, TRUE or FALSE

            :return:
        """
        payload = {"mode": str(mode)}
        resp = self.__session.post(
            self.__base_url + "/rw/motionsystem/mechunits/%s/motionsupervision/mode" % mechunit,
            data=payload
        )
        if resp.status_code == 204:
            return
        else:
            if resp.content:
                content = xmltodict.parse(resp.content)
                error_code = content["html"]["body"]["div"]["span"][0]["#text"]
                error_message = content["html"]["body"]["div"]["span"][1]["#text"]
                raise Exception("set_motionsystem_motionsupervision_mode bad RWS request %s: %s, %s"
                                % (resp.status_code, error_code, error_message))
            else:
                raise Exception("set_motionsystem_motionsupervision_mode bad RWS request %s" % resp.status_code)

    @initialized
    def set_motionsystem_motionsupervision_level(self, mechunit, level):
        """
            Set Motion Supervision Sensitivity (Jog Supervision Sensitivity)

            :param mechunit: Mechunit is case sensitive
            :param level: Motion supervision sensitivity level in percent (1 - 300%) of systemparameter level.
                        A higher level gives more robust sensitivity. This argument canonly be combined with argument

            :return:
        """
        payload = {"sensitivity": str(level)}
        resp = self.__session.post(
            self.__base_url + "/rw/motionsystem/mechunits/%s/motionsupervision/level" % mechunit,
            data=payload
        )
        if resp.status_code == 204:
            return
        else:
            if resp.content:
                content = xmltodict.parse(resp.content)
                error_code = content["html"]["body"]["div"]["span"][0]["#text"]
                error_message = content["html"]["body"]["div"]["span"][1]["#text"]
                raise Exception("set_motionsystem_motionsupervision_level bad RWS request %s: %s, %s"
                                % (resp.status_code, error_code, error_message))
            else:
                raise Exception("set_motionsystem_motionsupervision_level bad RWS request %s" % resp.status_code)

    @initialized
    def get_motionsystem_motionsupervision(self, mechunit):
        """
            Get Motion Supervision.

            :param mechunit: Mechunit is case sensitive

            :return: variable value
        """
        params = {}
        resp = self.__session.get(
            self.__base_url + "/rw/motionsystem/mechunits/%s/motionsupervision" % mechunit,
            params=params
        )
        if resp.status_code == 200:
            motionsupervision = []
            content = xmltodict.parse(resp.content)
            spans = content["html"]["body"]["div"]["ul"]["li"]["span"]
            result = {"mode-enabled": str, "level": int}
            for span in spans:
                if span["@class"] in result.keys():
                    motionsupervision.append(result[span["@class"]](span["#text"]))
                else:
                    motionsupervision.append(span["#text"])
            return motionsupervision
        elif resp.status_code == 204:
            return
        else:
            if resp.content:
                content = xmltodict.parse(resp.content)
                error_code = content["html"]["body"]["div"]["span"][0]["#text"]
                error_message = content["html"]["body"]["div"]["span"][1]["#text"]
                raise Exception("get_motionsystem_motionsupervision bad RWS request %s: %s, %s"
                                % (resp.status_code, error_code, error_message))
            else:
                raise Exception("get_motionsystem_motionsupervision bad RWS request %s" % resp.status_code)

    # ///////////////////////////////////////////////////////////
    # RAPID function declarations
    # ///////////////////////////////////////////////////////////
    @initialized
    def get_rapid_load_program(self, task=DEFAULT_TASK):
        """
            Returns a list of rapid modules loaded in a rapid task.

            :param task: RAPID task

            :return Rapid program;
        """
        resp = self.__session.get(
            self.__base_url + "/rw/rapid/tasks/%s/program" % task
        )
        if resp.status_code == 200:
            content = xmltodict.parse(resp.content)
            program = content["html"]["body"]["div"]["ul"]["li"][0]["@title"]
            print(program)
            return program
        if resp.status_code == 204:
            return ""
        else:
            if resp.content:
                content = xmltodict.parse(resp.content)
                error_code = content["html"]["body"]["div"]["span"][0]["#text"]
                error_message = content["html"]["body"]["div"]["span"][1]["#text"]
                raise Exception("get_rapid_load_program bad RWS request %s: %s, %s"
                                % (resp.status_code, error_code, error_message))
            else:
                raise Exception("get_rapid_load_program bad RWS request %s" % resp.status_code)

    @initialized
    def rapid_load_program_to_task(self, progpath, mastership=Mastership.IMPLICIT,
                                   task=DEFAULT_TASK, loadmode=LoadMode.REPLACE):
        """
            Load rapid program into a rapid task.
            Location header /progress/{id} will be returned after successful completion of the API.
            Mastership is required.

            The resource can be subscibed to get events with current status of loading RAPID program.
            The resource URI for this subscription will be /progress/{id}, where /progress/{id}
            is the"location header" returned after successful completion of "Load RAPID program" API.

            :param progpath: The local program path
            :param mastership: Mastership
            :param task: RAPID task
            :param loadmode: Loading mode between add/replace

            :return:
        """
        params = {"mastership": mastership}
        payload = {"progpath": str(progpath), "loadmode": str(loadmode)}
        resp = self.__session.post(
            self.__base_url + "/rw/rapid/tasks/%s/program/load" % task,
            data=payload,
            params=params
        )
        if resp.status_code == 202:
            return
        elif resp.status_code == 204:
            return
        else:
            if resp.content:
                content = xmltodict.parse(resp.content)
                error_code = content["html"]["body"]["div"]["span"][0]["#text"]
                error_message = content["html"]["body"]["div"]["span"][1]["#text"]
                raise Exception("rapid_load_program_to_task bad RWS request %s: %s, %s"
                                % (resp.status_code, error_code, error_message))
            else:
                raise Exception("rapid_load_program_to_task bad RWS request %s" % resp.status_code)

    @initialized
    def set_rapid_variable(self, symbolurl, value, mastership=Mastership.IMPLICIT, task=DEFAULT_TASK):
        """
            Update rapid variable.
            When updating a rapid variable, mastership over rapid is required.
            Controller supports UTF-8 character for this API from RW7.1

            The resource can be subscribed (RAPID persistent value)
            using /subscription with resource uri /rw/rapid/symbol/{symbolurl}/data;value
            The event contains a link to the variable that has changed and the new value of the changed variable
            It is possible to subscribe with any subscription priority
            (i.e High, Medium, Low priority) for RAPID persistent variables value.

            :param symbolurl: RAPID variable url
            :param value: new value to assign
            :param mastership: Mastership
            :param task: RAPID task

            :return:
        """
        params = {"mastership": mastership}
        payload = {"value": str(value)}
        resp = self.__session.post(
            self.__base_url + "/rw/rapid/symbol/RAPID/%s/%s/data" % (task, symbolurl),
            data=payload,
            params=params
        )
        if resp.status_code == 204:
            return
        else:
            if resp.content:
                content = xmltodict.parse(resp.content)
                error_code = content["html"]["body"]["div"]["span"][0]["#text"]
                error_message = content["html"]["body"]["div"]["span"][1]["#text"]
                raise Exception("set_rapid_variable bad RWS request %s: %s, %s"
                                % (resp.status_code, error_code, error_message))
            else:
                raise Exception("set_rapid_variable bad RWS request %s" % resp.status_code)

    @initialized
    def get_rapid_variable(self, symbolurl, task=DEFAULT_TASK):
        """
            Gets the raw value of any RAPID variable.

            :param symbolurl: RAPID variable url
            :param task: RAPID task

            :return: variable value
        """
        resp = self.__session.get(
            self.__base_url + "/rw/rapid/symbol/RAPID/T_ROB1/" + symbolurl + "/data?value=1"
        )
        content = xmltodict.parse(resp.content)
        return content

    @initialized
    def rapid_execution_start(self, regain=RAPIDRegain.CONTINUE, execmode=RAPIDExecmode.CONTINUE,
                              cycle=RAPIDCycle.ONCE, condition=RAPIDCondition.NONE,
                              stopatbp=RAPIDStopatbp.DISABLED, alltaskbytsp=RAPIDAlltaskbytsp.FALSE,
                              mastership=Mastership.IMPLICIT):
        """
            Start rapid execution.
            The v=2.1 is supported from RW version 7.2.
            The API with v=2.1 supports mastership as URL parameter.
            Controller supports UTF-8 character for this API from RW7.1
            This API requires mastership on "edit" domain.
            In case of explicit mastership,
            client needs to take the mastership only on "edit" domain before running this API.
            If the client explicitly holds mastership on "motion" domain then the API won't execute successfully.

            :param regain:
            :param execmode:
            :param cycle:
            :param condition:
            :param stopatbp:
            :param alltaskbytsp:
            :param mastership:

            :return:
        """
        params = {"mastership": mastership}
        payload = {
            "regain": regain,
            "execmode": execmode,
            "cycle": cycle,
            "condition": condition,
            "stopatbp": stopatbp,
            "alltaskbytsp": alltaskbytsp,
        }
        resp = self.__session.post(
            self.__base_url + "/rw/rapid/execution/start",
            data=payload,
            params=params
        )
        if resp.status_code == 204:
            return
        else:
            if resp.content:
                content = xmltodict.parse(resp.content)
                error_code = content["html"]["body"]["div"]["span"][0]["#text"]
                error_message = content["html"]["body"]["div"]["span"][1]["#text"]
                raise Exception("rapid_execution_start bad RWS request %s: %s, %s"
                                % (resp.status_code, error_code, error_message))
            else:
                raise Exception("rapid_execution_start bad RWS request %s" % resp.status_code)

    @initialized
    def rapid_execution_stop(self, stopmode=RAPIDExecutionStopMode.STOP, usetsp=RAPIDUseTSP.NORMAL):
        """
            Stop rapid execution.

            :param stopmode: {cycle | instr | stop | qstop} (default: stop)
            :param usetsp: {normal | alltsk} (default: normal)

            :return:
        """
        payload = {
            "stopmode": stopmode,
            "usetsp": usetsp,
        }
        resp = self.__session.post(
            self.__base_url + "/rw/rapid/execution/stop",
            data=payload
        )
        if resp.status_code == 204:
            return
        else:
            if resp.content:
                content = xmltodict.parse(resp.content)
                error_code = content["html"]["body"]["div"]["span"][0]["#text"]
                error_message = content["html"]["body"]["div"]["span"][1]["#text"]
                raise Exception("rapid_execution_stop bad RWS request %s: %s, %s"
                                % (resp.status_code, error_code, error_message))
            else:
                raise Exception("rapid_execution_stop bad RWS request %s" % resp.status_code)

    @initialized
    def rapid_execution_resetpp(self, mastership=Mastership.IMPLICIT):
        """
            Reset rapid program pointer to main.
            Mastership is required.
        """
        params = {"mastership": mastership}
        resp = self.__session.post(
            self.__base_url + "/rw/rapid/execution/resetpp",
            params=params
        )
        if resp.status_code == 204:
            time.sleep(0.2)
            return
        else:
            if resp.content:
                content = xmltodict.parse(resp.content)
                error_code = content["html"]["body"]["div"]["span"][0]["#text"]
                error_message = content["html"]["body"]["div"]["span"][1]["#text"]
                raise Exception("rapid_execution_resetpp bad RWS request %s: %s, %s"
                                % (resp.status_code, error_code, error_message))
            else:
                raise Exception("rapid_execution_resetpp bad RWS request %s" % resp.status_code)

    @initialized
    def rapid_execution_reset_specified_task_pp(self, task=DEFAULT_TASK, mastership=Mastership.IMPLICIT):
        """
            Reset RAPID Program Pointer to Main for specified task. Supported from RW7.2

            :param task: RAPID task
            :param mastership:

            :return:
        """
        params = {"mastership": mastership}
        resp = self.__session.post(
            self.__base_url + "/rw/rapid/tasks/%s/pcp/reset" % task,
            params=params
        )
        if resp.status_code == 204:
            return
        else:
            if resp.content:
                content = xmltodict.parse(resp.content)
                error_code = content["html"]["body"]["div"]["span"][0]["#text"]
                error_message = content["html"]["body"]["div"]["span"][1]["#text"]
                raise Exception("rapid_execution_reset_specified_task_pp bad RWS request %s: %s, %s"
                                % (resp.status_code, error_code, error_message))
            else:
                raise Exception("rapid_execution_reset_specified_task_pp bad RWS request %s" % resp.status_code)

    @initialized
    def get_rapid_execution_state(self, continue_on_err=None):
        """
            Returns the rapid execution state.
            Use /rw/rapid/execution;ctrlexecstate to filter ctrlexecstate value.
        """
        params = {}
        if continue_on_err is not None:
            params["continue_on_err"] = continue_on_err
        resp = self.__session.get(
            self.__base_url + "/rw/rapid/execution",
            params=params
        )
        if resp.status_code == 200:
            state = {}
            content = xmltodict.parse(resp.content)
            if isinstance(content["html"]["body"]["div"], list):
                spans = content["html"]["body"]["div"][1]["ul"]["li"]["span"]
            else:
                spans = content["html"]["body"]["div"]["ul"]["li"]["span"]
            state["ctrlexecstate"] = str(spans[0]["#text"]).lower()
            state["cycle"] = str(spans[1]["#text"]).lower()
            return state
        else:
            if resp.content:
                content = xmltodict.parse(resp.content)
                error_code = content["html"]["body"]["div"]["span"][0]["#text"]
                error_message = content["html"]["body"]["div"]["span"][1]["#text"]
                raise Exception("get_rapid_execution_state bad RWS request %s: %s, %s"
                                % (resp.status_code, error_code, error_message))
            else:
                raise Exception("get_rapid_execution_state bad RWS request %s" % resp.status_code)


if __name__ == "__main__":

    # {'joint': [-3.63304, -0.04233904, -0.07225525, 0.004249105, 1.687074, -0.512858],
    # 'pos': (-0.454601837158203, 0.24279676818847698, 0.7704886474609379),
    # 'ori': (0.002254961034166018, 0.9999374677045231, 0.010949818269038259, -0.0002780490522007041)}

    # joints = [0.00264410022646189, 0.000161242671310902, 0.000189423910342157, -6.866455078125e-05, 0.000111170222226065, -9.90856206044555e-05]
    # joints1 = [2.6501424934064994, -0.04234937543379075, -0.07223905183910476, 0.004263329493357426, 1.6870323894163863, -0.5044236828545926]
    #
    # import math

    # print([math.degrees(joint) for joint in joints1])

    rws_client = RWSClient()
    rws_client.initialize("192.168.19.11")
    # rws_client.startup()
    # print(rws_client.get_motionsystem_cartesian("ROB_1", "tool0", "wobj0", "Base", "FALSE"))
    # print(rws_client.get_motionsystem_robtarget("ROB_1", "tool0", "wobj0", "Base"))
    # print(rws_client.get_motionsystem_jointtarget("ROB_1"))

    # previews = rws_client.GetCurrentJoints()[:6]
    # configuration = rws_client.GetCurrentPose()[7:11]
    # print(rws_client.InverseKinematics(-454.601837158203, 242.79676818847698, 770.4886474609379,
    #                                    0.002254961034166018, 0.9999374677045231, 0.010949818269038259, -0.0002780490522007041,
    #                                    previews=previews, configuration=configuration))

    # print(rws_client.motionsystem_all_joints_solution("ROB_1", [-454.601837158203, 242.79676818847698, 770.4886474609379],
    #                                                [0, 0, 0, 0, 0, 0], [0, 0, 0],
    #                                                [0.002254961034166018, 0.9999374677045231, 0.010949818269038259, -0.0002780490522007041],
    #                                                   [1.0, 0, 0, 0], "FALSE", [-1, 1, 0, 0]))

    # print(rws_client.motionsystem_joints_from_pose("ROB_1", [-454.601837158203, 242.79676818847698, 770.4886474609379],
    #                                                [0, 0, 0, 0, 0, 0], [0, 0, 0],
    #                                                [0.002254961034166018, 0.9999374677045231, 0.010949818269038259, -0.0002780490522007041], [1.0, 0, 0, 0],
    #                                                [math.radians(joint) for joint in joints1],
    #                                                [0, 0, 0, 0, 0, 0], "FALSE", [-1, 1, 0, 0], "FALSE"))
    #
    # print(rws_client.motionsystem_pose_from_joints("ROB_1", [0, 0, 0], [1.0, 0, 0, 0],
    #                                                [math.radians(-40.6077690124512), math.radians(11.7374114990234),
    #                                                 math.radians(25.4089088439941), math.radians(-1.36009883880615),
    #                                                 math.radians(52.6957244873047), math.radians(49.5496559143066)],
    #                                                [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "FALSE", "FALSE"))

    # print(rws_client.get_panel_speed_ratio())
    # print(rws_client.set_panel_speed_ratio("implicit", 100))

    # mastership = rws_client.get_mastership().values()
    # print(mastership)
    # print(rws_client.get_rapid_load_program(task='T_STOP'))
    # print(rws_client.rapid_load_program_to_task("home/Program/MoveJ/MoveJ.pgf"))

    # opmode = rws_client.get_panel_op_mode()
    # print(opmode)
    # if opmode != OPMode.AUTO:
    #     rws_client.mastership_request()
    #     time.sleep(1)
    #     rws_client.set_panel_op_mode(OPMode.AUTO)
    #     time.sleep(1)
    #     rws_client.mastership_release()
    # else:
    #     ctrlstate = rws_client.get_panel_ctrl_state()
    #     print(ctrlstate)
    #     if ctrlstate != CtrlState.MOTORON:
    #         rws_client.set_panel_ctrl_state(CtrlState.MOTORON)

    rws_client.SetSpeed(100, 500)
    print(rws_client.GetCurrentPose())
    print(rws_client.GetCurrentJoints())

    for i in range(1000):
        print(rws_client.Movement("MoveJ", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]))
        print(rws_client.Movement("MoveL", [604.231536388397, -0.000561308922897297, 706.345610618591,
                                            0.573576509952545, 2.21463523075727e-07, 0.819151997566223, -4.76110557201537e-07]))

    #
    #
    # time.sleep(5)
    #
    # print(rws_client.rapid_execution_stop())

    # print(rws_client.mastership_release())
    # rws_client.SetSpeed(20, 20)

    #
    # print(rws_client.ForwardKinematics(-40.6078224182129, 11.7374610900879, 25.4089088439941,
    #                                    -1.36014699935913, 52.6958847045898, 49.5498809814453))
    # print(rws_client.InverseKinematics(463.872222900391, -398.692443847656, 402.813232421875,
    #                                    0.00210908334702253, 0.702958405017853, 0.711166799068451, -0.00931500736624002))

    # print(rws_client.get_rapid_variable("mainmodule/mode"))
    # #
    # print(rws_client.set_rapid_variable("mainmodule/mode", "\"MoveL\""))
    #
    # print(rws_client.get_rapid_variable("mainmodule/mode"))

    # rws_client.mastership_request()
    # time.sleep(1)
    # print(rws_client.set_rapid_variable("mainmodule/joints",
    #                                     [[0.119960978627205, -33.6455535888672, 30.0991897583008,
    #                                       0.157659128308296, 92.7159423828125, -2.23862457275391],
    #                                      [0, 0, 0, 0, 0, 0]]))
    # time.sleep(1)
    # rws_client.mastership_release()

    # # rws_client.mastership_request()
    # time.sleep(1)
    # # rws_client.set_panel_op_mode(OPMode.AUTO)
    # time.sleep(1)
    # rws_client.mastership_release()

    #
    #
    time.sleep(1)
    rws_client.shutdown()


    # get_motionsystem_mechunits
    # get_motionsystem_cartesian
    # get_motionsystem_robtarget
    # get_motionsystem_jointtarget



