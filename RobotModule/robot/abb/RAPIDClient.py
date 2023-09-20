# Thirdparty
import queue
import time
import socket
import threading
import textwrap
import uuid
import copy

# Utils
from Utils.logger import LoggerManager

logger = LoggerManager().getLogger('abb')


# /********************************************************************************************************************/
# /***********************************************      RAPIDClient      **********************************************/
# /********************************************************************************************************************/
TERMINATOR = "#!HxSEP!#"
ORIGIN = "@"
INSTRUCTION = "?"
INSTRUCTION_BACK = "!"
PARAMETER_SPLIT = ","

BUFSIZE = 75  # Do not modify, beacause of the max length of ABB RAPID Server received is 80
DATA_TIMEOUT = 10  # Data command timed out
MOTION_TIMEOUT = 480  # Motion command timed out

# Error Code
RAPID_SERVER_OK = 0x00
RAPID_SERVER_ILLPARAMS = 0x01
RAPID_SERVER_UNKNOWN = 0x02
RAPID_SERVER_ERR_ROBLIMIT = 0x04
RAPID_SERVER_OUTSIDE_REACH = 0x08
RAPID_SERVER_WOBJ_MOVING = 0x10

ERROR_RESPONSE = [RAPID_SERVER_ILLPARAMS,
                  RAPID_SERVER_UNKNOWN,
                  RAPID_SERVER_ERR_ROBLIMIT,
                  RAPID_SERVER_OUTSIDE_REACH,
                  RAPID_SERVER_WOBJ_MOVING]


def initialized(func):
    """
        Prior decorator, checking initialized state.
    """
    def _wrapped_func(*args, **kwargs):
        if len(args) < 1 or not isinstance(args[0], RAPIDClient):
            error_message = 'Functions that use the handle parameter wrapper need "self" as the first statement.'
            raise Exception(error_message)

        _self = args[0]
        if not _self.alive:
            error_message = "RAPIDClient is not initialized."
            raise Exception(error_message)
        ans = func(*args, **kwargs)
        return ans
    return _wrapped_func


class Instruction(object):
    """
        Base define of Custom Instruction Message
    """
    def __init__(self, uuid=None, instruction=None, params=None):
        # Unique
        self.uuid = uuid
        # Instruction Content
        self.instruction = instruction
        self.params = params
        # Is empty instruction or not
        self.empty = False
        if self.uuid is None and self.instruction is None and self.params is None:
            self.empty = True


class RAPIDClient(object):
    MAX_CONNECTION_TIMES = 3    # Max socket connection times

    DEFAULT_DATA_PORT = 5001    # Default ABB RAPID Data Server port
    DEFAULT_MOTION_PORT = 5000  # Default ABB RAPID Motion Server port

    def __init__(self):
        # Target IP
        self.__ip = "127.0.0.1"
        # Sccket Client thread handle for ABB RAPID Server
        self.__data = None
        self.__motion = None
        # Heartbeat thread
        self.__heart = None
        # Socket handle for ABB RAPID Server
        self.__data_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.__motion_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        # Communication request and response for Data Server
        self.__data_queue = queue.Queue()
        self.__data_dpool = dict()
        # Communication request and response for Motion Server
        self.__motion_queue = queue.Queue()
        self.__motion_dpool = dict()
        # Alive flag
        self.__is_alive = False

    @property
    def alive(self):
        return self.__is_alive

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def initialize(self, ip):
        """
            Initialize ABB RAPID Client.

            :param ip: Target IP

            :return:
        """
        if not self.__is_alive:
            logger.info("Start to connect ABB RAPID Server")
            # Set target IP
            self.__ip = ip
            # Connect to ABB RAPID Motion Server
            connection_times = 0
            while True:
                try:
                    self.__motion_socket.connect((self.__ip, self.DEFAULT_MOTION_PORT))
                    self.__motion_queue.queue.clear()
                    self.__motion_dpool.clear()
                    self.__motion = InstructionClient(self.__motion_socket, self.__motion_queue, self.__motion_dpool)
                    break
                except Exception as err:
                    if "Connection refused" in str(err):
                        connection_times += 1
                        if connection_times > MAX_CONNECTION_TIMES:
                            logger.error("ABB RAPID Motion Server Connection refused.")
                            raise Exception("ABB RAPID Motion Server Connection refused.")
                        continue
                    else:
                        raise err

            # Connect to ABB RAPID Data Server
            connection_times = 0
            while True:
                try:
                    self.__data_socket.connect((self.__ip, self.DEFAULT_DATA_PORT))
                    self.__data_queue.queue.clear()
                    self.__data_dpool.clear()
                    self.__data = InstructionClient(self.__data_socket, self.__data_queue, self.__data_dpool)
                    if self.__heart is None:
                        self.__data_socket.settimeout(DATA_TIMEOUT)
                        self.__heart = Heart(self.__data)
                        logger.info("Heart init")
                    break
                except Exception as err:
                    if "Connection refused" in str(err):
                        connection_times += 1
                        if connection_times > MAX_CONNECTION_TIMES:
                            logger.error("ABB RAPID Data Server Connection refused.")
                            raise Exception("ABB RAPID Data Server Connection refused.")
                        continue
                    else:
                        raise err
            self.__is_alive = True
            logger.info("ABB RAPID Server connected.")

    def __reconnect(self):
        """
            Reconnect to ABB RAPID Server.

            :return:
        """
        # Disconnected
        self.shutdown()
        # Connected
        self.initialize(self.__ip)

    def shutdown(self):
        """
            Shutdown ABB RAPID Client.

            :return:
        """
        # Shutdown heart thread
        if self.__heart is not None:
            self.__heart.shutdown()
        # Shutdown motion thread and socket connection
        if self.__motion_socket is not None:
            try:
                self.__motion.shutdown()
                self.__motion_socket.shutdown(2)
            except Exception as err:
                print(err)
            finally:
                self.__motion = None
                self.__motion_socket.close()
                self.__motion_socket = None
                self.__motion_queue.queue.clear()
                self.__motion_dpool.clear()
        # Shutdown data thread and socket connection
        if self.__data_socket is not None:
            try:
                self.__data.shutdown()
                self.__data_socket.shutdown(2)
            except Exception as err:
                print(err)
            finally:
                self.__data = None
                self.__data_socket.close()
                self.__data_socket = None
                self.__data_queue.queue.clear()
                self.__data_dpool.clear()
        self.__is_alive = False

    def startup(self):
        pass

    # ///////////////////////////////////////////////////////////
    # Motion function declarations
    # ///////////////////////////////////////////////////////////
    @initialized
    def MoveL(self, x, y, z, q1, q2, q3, q4):
        """
            Moves the robot linearly.

            :param x: Position of X Axis
            :param y: Position of Y Axis
            :param z: Position of Z Axis
            :param q1: W for quatornion
            :param q2: X for quatornion
            :param q3: Y for quatornion
            :param q4: Z for quatornion

            :return:
        """
        self.__motion.transmit_instruction("MoveL", [round(x, 4), round(y, 4), round(z, 4),
                                                     round(q1, 4), round(q2, 4), round(q3, 4), round(q4, 4)])

    @initialized
    def MoveJ(self, j1, j2, j3, j4, j5, j6):
        """
            Moves the robot by joint movement.

            :param j1: Angle of 1 Joint
            :param j2: Angle of 2 Joint
            :param j3: Angle of 3 Joint
            :param j4: Angle of 4 Joint
            :param j5: Angle of 5 Joint
            :param j6: Angle of 6 Joint

            :return:
        """
        self.__motion.transmit_instruction("MoveJ", [round(j1, 4), round(j2, 4), round(j3, 4),
                                                     round(j4, 4), round(j5, 4), round(j6, 4)])

    @initialized
    def SetTool(self, x, y, z, q1, q2, q3, q4):
        """
            Set kinematics data for end tool of robot.

            :param x: Position of X Axis
            :param y: Position of Y Axis
            :param z: Position of Z Axis
            :param q1: W for quatornion
            :param q2: X for quatornion
            :param q3: Y for quatornion
            :param q4: Z for quatornion

            :return:
        """
        self.__motion.transmit_instruction("SetTool", [round(x, 4), round(y, 4), round(z, 4),
                                                       round(q1, 4), round(q2, 4), round(q3, 4), round(q4, 4)])

    @initialized
    def SetWorkObject(self, x, y, z, q1, q2, q3, q4):
        """
            Set kinematics data for coordinate system.

            :param x: Position of X Axis
            :param y: Position of Y Axis
            :param z: Position of Z Axis
            :param q1: W for quatornion
            :param q2: X for quatornion
            :param q3: Y for quatornion
            :param q4: Z for quatornion

            :return:
        """
        self.__motion.transmit_instruction("SetWorkObject", [round(x, 4), round(y, 4), round(z, 4),
                                                             round(q1, 4), round(q2, 4), round(q3, 4), round(q4, 4)])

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
        self.__motion.transmit_instruction("SetSpeed", speed)

    @initialized
    def SetZoneData(self, finep=True, pzone_tcp=None, pzone_ori=None, zone_ori=None):
        """
            Set zone data for motion.
            How close to the programmed position the axes must be before moving towards the next position

            :param finep: Fine point, defines whether the movement is to terminate as a stop point or as a fly-by point
            :param pzone_tcp: Path zone TCP, The size (the radius) of the TCP zone in mm
            :param pzone_ori: Path zone orientation, The zone size (the radius) for the tool reorientation
            :param zone_ori: Zone orientation, The zone size for the tool reorientation

            :return:
        """
        zone = [int(finep)]
        if not finep:
            zone.extend([pzone_tcp, pzone_ori, zone_ori])
        self.__motion.transmit_instruction("SetZoneData", zone)

    @initialized
    def AddPoseToBuffer(self, x, y, z, q1, q2, q3, q4):
        """
            Add pose to continuous movement buffer

            :param x: Position of X Axis
            :param y: Position of Y Axis
            :param z: Position of Z Axis
            :param q1: W for quatornion
            :param q2: X for quatornion
            :param q3: Y for quatornion
            :param q4: Z for quatornion

            :return:
        """
        self.__motion.transmit_instruction("AddPoseToBuffer", [round(x, 4), round(y, 4), round(z, 4),
                                                               round(q1, 4), round(q2, 4), round(q3, 4), round(q4, 4)])

    @initialized
    def ClearBuffer(self):
        """
            Clear continuous movement buffer

            :return:
        """
        self.__motion.transmit_instruction("ClearBuffer")

    @initialized
    def ExecuteBufferByMoveL(self):
        """
            Start linearly continuous movement by buffer

            :return:
        """
        self.__motion.transmit_instruction("ExecuteBufferByMoveL")

    @initialized
    def MoveExternalAxisJ(self, eax_a, eax_b, eax_c, eax_d, eax_e, eax_f):
        """
            Moves robot external axes to an absolute position defined in axes positions.

            :param eax_a: The position of the A external axis
            :param eax_b: The position of the B external axis
            :param eax_c: The position of the C external axis
            :param eax_d: The position of the D external axis
            :param eax_e: The position of the E external axis
            :param eax_f: The position of the F external axis

            :return:
        """
        self.__motion.transmit_instruction("MoveExternalAxisJ", [round(eax_a, 4), round(eax_b, 4), round(eax_c, 4),
                                                                 round(eax_d, 4), round(eax_e, 4), round(eax_f, 4)])

    @initialized
    def SetCirclePoint(self, x, y, z, q1, q2, q3, q4):
        """
            Set the circle point of the robot.
            The circle point is a position on the circle between the start point and the destination point.

            :param x: Position of X Axis
            :param y: Position of Y Axis
            :param z: Position of Z Axis
            :param q1: W for quatornion
            :param q2: X for quatornion
            :param q3: Y for quatornion
            :param q4: Z for quatornion

            :return:
        """
        self.__motion.transmit_instruction("SetCirclePoint", [round(x, 4), round(y, 4), round(z, 4),
                                                              round(q1, 4), round(q2, 4), round(q3, 4), round(q4, 4)])

    @initialized
    def MoveC(self, x, y, z, q1, q2, q3, q4):
        """
            Moves the robot circularly base on circle point.

            :param x: Position of X Axis
            :param y: Position of Y Axis
            :param z: Position of Z Axis
            :param q1: W for quatornion
            :param q2: X for quatornion
            :param q3: Y for quatornion
            :param q4: Z for quatornion

            :return:
        """
        self.__motion.transmit_instruction("MoveC", [round(x, 4), round(y, 4), round(z, 4),
                                                     round(q1, 4), round(q2, 4), round(q3, 4), round(q4, 4)])

    # ///////////////////////////////////////////////////////////
    # Data function declarations
    # ///////////////////////////////////////////////////////////
    @initialized
    def Stop(self):
        """
            Stop motion.

            :return:
        """
        self.__data.transmit_instruction("Stop")

    @initialized
    def GetMotionState(self):
        """
            Get motion state.

            :return:
        """
        return int(self.__data.transmit_instruction("GetMotionState")[0])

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
        target = self.__data.transmit_instruction("ForwardKinematics", [round(j1, 4), round(j2, 4), round(j3, 4),
                                                                        round(j4, 4), round(j5, 4), round(j6, 4)])
        return [float(i) for i in target]

    @initialized
    def InverseKinematics(self, x, y, z, q1, q2, q3, q4):
        """
            Inverse kinematics.

            :param x: Position of X Axis
            :param y: Position of Y Axis
            :param z: Position of Z Axis
            :param q1: W for quatornion
            :param q2: X for quatornion
            :param q3: Y for quatornion
            :param q4: Z for quatornion

            :return: The joint angles of robot base pose
        """
        target = self.__data.transmit_instruction("InverseKinematics", [round(x, 4), round(y, 4), round(z, 4),
                                                                        round(q1, 4), round(q2, 4),
                                                                        round(q3, 4), round(q4, 4)])
        return [float(i) for i in target]

    @initialized
    def GetCurrentPose(self):
        """
            Get Current pose.

            :return: The pose of robot
        """
        target = self.__data.transmit_instruction("GetCurrentPose")
        return [float(i) for i in target]

    @initialized
    def GetCurrentJoints(self):
        """
            Get Current joints.

            :return: The joint angles of robot
        """
        target = self.__data.transmit_instruction("GetCurrentJoints")
        return [float(i) for i in target]

    @initialized
    def GetExternalAxisPositions(self):
        """
            Get external axis positions.

            :return: The position of external axis
        """
        target = self.__data.transmit_instruction("GetExternalAxisPositions")
        return [float(i) for i in target]

    @initialized
    def GetBufferSize(self):
        """
            Get buffer size of continuous movement.

            :return: The position of external axis
        """
        return int(self.__data.transmit_instruction("GetExternalAxisPositions")[0])

    @initialized
    def GetRobotInfomation(self):
        """
            Get buffer size of continuous movement.

            :return: The position of external axis
        """
        target = self.__data.transmit_instruction("GetExternalAxisPositions")
        return [float(i) for i in target]


# /********************************************************************************************************************/
# /********************************************      InstructionClient      *******************************************/
# /********************************************************************************************************************/
class InstructionClient(threading.Thread):
    def __init__(self, socket, queue, dpool):
        super().__init__()
        self.setDaemon(True)
        self.DATA_ML = threading.Lock()
        # Load cache
        self.__socket = socket
        self.__queue = queue
        self.__dpool = dpool
        # Receive buffer
        self.__buffer = ""
        # Alive Flag
        self.__is_alive = False
        # Start thread
        self.start()

    def shutdown(self):
        self.__is_alive = False
        # Put empty task into send queue
        message = Instruction()
        self.__queue.put(message)
        # Wait for thread stop
        self.join()

    def run(self):
        """
            Main loop

            :return:
        """
        self.__is_alive = True
        while self.__is_alive:
            # Get instruction from queue
            instruction = self.__queue.get()
            assert isinstance(instruction, Instruction)
            # Check data valid
            if instruction.empty:
                self.__is_alive = False
                break
            else:
                try:
                    # Send message and check return
                    message = ORIGIN + instruction.instruction + INSTRUCTION
                    if instruction.params is not None:
                        for i in range(len(instruction.params)):
                            if i < len(instruction.params) - 1:
                                message = message + str(instruction.params[i]) + PARAMETER_SPLIT
                            else:
                                message = message + str(instruction.params[i])
                    message = message + TERMINATOR
                    # ABB Socket can only receive data within 80 characters
                    wraps = textwrap.wrap(message, BUFSIZE)
                    for msg in wraps:
                        msg = msg.encode("utf-8")
                        self.__socket.send(msg)
                    # Wait for receiving message
                    timeout = time.monotonic() + DATA_TIMEOUT
                    while True:
                        if time.monotonic() > timeout:
                            raise Exception("timed out")

                        msg = self.__socket.recv(BUFSIZE)
                        msg = msg.decode('utf-8')
                        if msg == '':
                            raise Exception("Receive empty msg")
                        else:
                            self.__buffer = self.__buffer + msg
                            while not self.__buffer == "":
                                # Find the origin character of message
                                if self.__buffer.startswith(ORIGIN):
                                    # Find the terminator character of message
                                    first_tail = self.__buffer.find(TERMINATOR)
                                    if first_tail == -1:
                                        break
                                    else:
                                        # Split message
                                        target_message = self.__buffer[len(ORIGIN): first_tail]
                                        self.__buffer = self.__buffer[first_tail + len(TERMINATOR):]
                                        # Parse message
                                        part1, part2 = target_message.split(INSTRUCTION_BACK)
                                        response = part2.split(PARAMETER_SPLIT)
                                        error_code = response[0]
                                        data = response[1:]
                                        self.DATA_ML.acquire()
                                        self.__dpool[instruction.uuid] = {"error_code": error_code, "data": data}
                                        self.DATA_ML.release()
                                else:
                                    # Offset to the origin character of message
                                    first_header = self.__buffer.find(ORIGIN)
                                    if first_header == -1:
                                        self.__buffer = ""
                                    else:
                                        self.__buffer = self.__buffer[first_header:]
                            if self.__buffer == "":
                                break
                except Exception as err:
                    self.__dpool[instruction.uuid] = err

    def transmit_instruction(self, instruction, parameters=None):
        """
            Send instruction to the ABB RAPID Server and get response

            :param instruction: Instruction name
            :param parameters: parameters of instruction

            :return:
        """
        # Generate CAN bus message
        instruction_uuid = uuid.uuid1()
        message = Instruction(instruction_uuid, instruction, parameters)
        # Put into send queue
        self.__queue.put(message)
        # Check return
        response = None
        while self.__is_alive:
            if instruction_uuid in self.__dpool:
                # Receive and pop data
                self.DATA_ML.acquire()
                recv = copy.deepcopy(self.__dpool[instruction_uuid])
                self.__dpool.pop(instruction_uuid)
                self.DATA_ML.release()
                # Receive data is response message
                if isinstance(recv, dict):
                    if recv["error_code"] in ERROR_RESPONSE:
                        raise Exception("Transmit instruction with error code: %s" % recv["error_code"])
                    return recv["data"]
                elif isinstance(recv, Exception):
                    raise recv
                else:
                    raise Exception("Unexpected return")
            time.sleep(0.01)


# /********************************************************************************************************************/
# /************************************************      Heart Beat      **********************************************/
# /********************************************************************************************************************/
class Heart(threading.Thread):
    def __init__(self, interface, timeout=9):
        super().__init__()
        self.setDaemon(True)
        # Load cache
        self.__interface = interface
        self.__timeout = timeout
        # Running flag
        self.__is_alive = False
        self.start()

    @property
    def alive(self):
        return self.__is_alive

    def run(self):
        logger.info("Client starts sending heartbeat.")
        self.__is_alive = True
        while self.__is_alive:
            try:
                self.__interface.transmit_instruction("HeartBeat")
            except Exception as err:
                logger.error("Send heartbeat error: {0}".format(str(err)))
            time.sleep(self.__timeout)
        logger.info("Heartbeat stopped.")

    def shutdown(self):
        logger.info("Client stops sending heartbeat.")
        self.__is_alive = False
        self.join()


if __name__ == "__main__":
    rapid_client = RAPIDClient()
    rapid_client.initialize("192.168.193.20")
    start = time.monotonic()
    currpos = rapid_client.GetCurrentPose()
    position = currpos[:3]
    quatornion = currpos[3:]
    print(currpos, position, quatornion)
    print(time.monotonic() - start)
    start = time.monotonic()
    currjoint = rapid_client.GetCurrentJoints()
    print(currjoint)
    print(time.monotonic() - start)

    start = time.monotonic()
    currjoint = rapid_client.InverseKinematics(300.63, -123.0, 486.95, 0.003, 0.015, -1.0, 0.005)
    print(currjoint)
    print(time.monotonic() - start)

    start = time.monotonic()
    currjoint = rapid_client.ForwardKinematics(-22.1, -31.91, 51.49, -0.7, 70.52, -23.59)
    print(currjoint)
    print(time.monotonic() - start)

    rapid_client.MoveJ(-22.1, -31.91, 51.49, -0.7, 70.52, -23.59)

    time.sleep(1)
    rapid_client.shutdown()
