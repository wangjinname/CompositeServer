# -*- coding: utf-8 -*-
# Thirdparty
import threading
import time
import copy

# Location
from OmniLibs.driver.event import *
from OmniLibs.driver.motors.defines import *

# Utils
from OmniLibs.utils.error import OmniError, XIMAGING_OK
from OmniLibs import logger


JUDGE_ACTION_NONE = -1
JUDGE_ACTION_COLLISION = 0
JUDGE_ACTION_STOP = 1
JUDGE_ACTION_HALT = 2
JUDGE_ACTION_RECOVER = 3
JUDGE_ACTION_SET_CURRENT = 4


# /********************************************************************************************************************/
# /************************************************      Context      *************************************************/
# /********************************************************************************************************************/
class Context:
    _ELEMENTS = {"position": 0.0, "velocity": 0.0, "current": 0.0, "torque": 0.0,
                 "fault_status": {}, "buffer_status": 0, "event_status": False,
                 "io_input": 0}

    # 实时更新各项参数
    class ContextDiscoveryModule(threading.Thread):
        report = False

        def __init__(self, context):
            self.context = context
            self.thread_name = "ContextDiscovery"
            threading.Thread.__init__(self, name=self.thread_name)
            self.setDaemon(True)

        def run(self):
            logger.info("Creating discovery context")
            while self.context.active:
                joint_ids = set(self.context.joint_ids)
                if len(joint_ids) > 0:
                    parameters_to_discover = self.context.parameters_to_discover[:]
                    # Update parameters which exist in parameters_to_discover
                    for parameter in parameters_to_discover:
                        try:
                            if not self.context.active:
                                break
                            if parameter == "position":
                                self.context.interface.update_position(joint_ids)
                            elif parameter == "velocity":
                                self.context.interface.update_velocity(joint_ids)
                            elif parameter == "current":
                                self.context.interface.update_current(joint_ids)
                            elif parameter == "torque":
                                self.context.interface.update_torque(joint_ids)
                            elif parameter == "fault_status":
                                fault_status = self.context.interface.update_fault_status(joint_ids)
                                if fault_status is not None:
                                    for aid in fault_status.keys():
                                        status = fault_status[aid]
                                        if "emergency" in status.keys():
                                            if status["emergency"]:
                                                if self.context.event is None:
                                                    self.context.event = Event(EVENT_ESTOP,
                                                                               XIMAGING_ERROR_DRIVER_ESTOP,
                                                                               "The Joint %s emergency stop" % aid)
                                                    self.context.interface.stop()
                                                    self.context.interface.motion_status.Error(
                                                        XIMAGING_ERROR_DRIVER_ESTOP)
                                                    break
                                        elif "collision" in status.keys():
                                            if status["collision"]:
                                                if self.context.event is None:
                                                    self.context.event = Event(EVENT_COLLISION,
                                                                               XIMAGING_ERROR_DRIVER_COLLISION,
                                                                               "The Joint %s collision" % aid)
                                                    self.context.interface.collision()
                                                    break
                                        elif "fault" in status.keys():
                                            if status["fault"]:
                                                if self.context.event is None:
                                                    fault_msg = "Unknown error"
                                                    if "msg" in status.keys():
                                                        fault_msg = status["msg"]
                                                    self.context.event = Event(EVENT_FAULT,
                                                                               XIMAGING_ERROR_DRIVER_FAULT,
                                                                               fault_msg)
                                                    self.context.interface.stop()
                                                    self.context.interface.motion_status.Error(
                                                        XIMAGING_ERROR_DRIVER_FAULT)
                                                    break
                            elif parameter == "buffer_status":
                                self.context.interface.update_buffer_status(joint_ids)
                            elif parameter == "event_status":
                                self.context.interface.update_event_status(joint_ids)
                            elif parameter == "io_input":
                                self.context.interface.update_input(joint_ids)
                        except KeyboardInterrupt:
                            logger.info("Connection has lost, Shutdown context")
                            self.context.active = False
                            break
                        except OmniError as e:
                            logger.warning('Can\'t read parameter "%s": %s %s'
                                           % (parameter, e.message_title, e.message_text))
                        except Exception as e:
                            logger.warning('Can\'t read parameter "%s": %s' % (parameter, str(e)))
                    self.context.interface.check_callback()
                    self.report = True
                time.sleep(0.05)
            logger.info("Stop discovery context")

    # 实时判定各项模型
    class ContextJudgementModule(threading.Thread):
        def __init__(self, context):
            self.context = context
            self.thread_name = "ContextJudgement"
            threading.Thread.__init__(self, name=self.thread_name)
            self.setDaemon(True)

        def run(self):
            logger.info("Creating judgement context")
            while self.context.active:
                modules = copy.deepcopy(list(self.context.module_to_judgement.keys()))
                for name in modules:
                    try:
                        if not self.context.active:
                            break
                        event, msg = self.context.module_to_judgement[name].judge(self.context)
                        if event == JUDGE_ACTION_COLLISION:
                            if not self.context.interface.motion_status.value & ST_BIT0 \
                                    and self.context.interface.motion_status.isReady():
                                self.context.event = Event(EVENT_COLLISION, XIMAGING_ERROR_DRIVER_COLLISION, msg)
                                self.context.interface.collision()
                        if event == JUDGE_ACTION_SET_CURRENT:
                            if not self.context.interface.motion_status.value & ST_BIT0 \
                                    and not self.context.interface.motion_status.isReady():
                                self.context.interface.set_current(self.context.joint_ids, msg)
                    except OmniError as e:
                        logger.warning('%s: %s %s' % (name, e.message_title, e.message_text))
                        self.context.module_to_judgement.pop(name)
                    except Exception as e:
                        logger.warning('%s: %s' % (name, str(e)))
                        self.context.module_to_judgement.pop(name)
                time.sleep(0.05)
            logger.info("Stop judgement context")

    # 实时更新插件状态
    class ContextUpdateExtensionsModule(threading.Thread):
        def __init__(self, context):
            self.context = context
            self.thread_name = "ContextUpdate"
            threading.Thread.__init__(self, name=self.thread_name)
            self.setDaemon(True)

        def run(self):
            logger.info("Creating updating context")
            while self.context.active:
                # Safety IO Update
                try:
                    if self.context.interface.safety_io is not None:
                        io_status = self.context.interface.safety_io.update_input()
                        if io_status is not None:
                            if "emergency" in io_status.keys():
                                if self.context.event is None:
                                    self.context.event = Event(EVENT_ESTOP,
                                                               XIMAGING_ERROR_DRIVER_ESTOP,
                                                               "Safety IO Emergency stop")
                                    self.context.interface.stop()
                                    self.context.interface.motion_status.Error(XIMAGING_ERROR_DRIVER_ESTOP)
                except OmniError as e:
                    logger.warning('Safety IO Update with error: %s %s' % (e.message_title, e.message_text))
                except Exception as e:
                    logger.warning('Safety IO Update with error: %s' % (str(e)))
                time.sleep(0.1)
            logger.info("Stop updating context")

    def __init__(self, interface):
        # Callback handle
        self.callback = None
        # Parent handle
        self.interface = interface
        # Event
        self.cur_event = None
        # Active flag
        self.active = True
        # Initialize param
        self.joint_ids = []
        # Register param to discover
        self.discovery_thread = Context.ContextDiscoveryModule(self)
        self.parameters = {}
        for (element, default) in self._ELEMENTS.items():
            self.parameters[element] = {}
        self.parameters_to_discover = ["position", "fault_status"]
        # Register param to judgement
        self.judgement_thread = Context.ContextJudgementModule(self)
        self.module_to_judgement = {}
        # Register param to extensions updating module
        self.extensions_updating_thread = Context.ContextUpdateExtensionsModule(self)
        # Start thread
        self.discovery_thread.start()
        self.judgement_thread.start()
        self.extensions_updating_thread.start()

    @property
    def event(self):
        return self.cur_event

    @event.setter
    def event(self, event):
        if event is not None:
            if self.cur_event != event:
                self.cur_event = event
                logger.error("Raise event: %s" % event.__dict__)
                if callable(self.callback):
                    try:
                        self.callback(event.__dict__)
                    except Exception as err:
                        error_message = "Callback event with error: %s" % repr(err)
                        logger.warning(error_message)
        else:
            self.cur_event = event

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def set_event_callback(self, callback):
        self.callback = callback

    def add_ids(self, joint_ids):
        """
            Add joint ids in Context

            :param joint_ids: Joint ids

            :return:
        """
        for aid in joint_ids:
            self.joint_ids.append(aid)
            for (element, default) in self._ELEMENTS.items():
                self.parameters[element][aid] = default

        start = time.monotonic()
        while not self.discovery_thread.report:
            time.sleep(0.01)
            if time.monotonic() - start > 3:
                logger.warning("Wait for context startup timed out")
                break

    def remove_ids(self, joint_ids):
        """
            Remove joint ids from Context

            :param joint_ids: Joint ids

            :return:
        """
        for aid in joint_ids:
            for (element, default) in self._ELEMENTS.items():
                self.parameters[element].pop(aid)

    def add_parameters_to_discover(self, parameters):
        """
            Add parameters into discover

            :param parameters: params name

            :return:
        """
        if type(parameters) is str and parameters not in self.parameters_to_discover:
            self.parameters_to_discover.append(parameters)
        if type(parameters) is list:
            for parameter in parameters:
                self.add_parameters_to_discover(parameter)

    def remove_parameters_to_discover(self, parameters):
        """
            Remove parameters from discover

            :param parameters: params name

            :return:
        """
        if type(parameters) is str and parameters in self.parameters_to_discover:
            self.parameters_to_discover.remove(parameters)
        if type(parameters) is list:
            for parameter in parameters:
                self.remove_parameters_to_discover(parameter)

    def add_module_to_judgement(self, name, module):
        """
            Add module into judgement

            :param name: module name
            :param module: module instance

            :return:
        """
        if not self.module_to_judgement.keys():
            self.add_parameters_to_discover(["current", "torque", "velocity"])
            time.sleep(0.5)

        if type(name) is str and name not in self.module_to_judgement.keys():
            self.module_to_judgement[name] = module

    def remove_module_to_judgement(self, name):
        """
            Remove module from judgement

            :param name: module name

            :return:
        """
        if type(name) is str and name in self.module_to_judgement.keys():
            self.module_to_judgement.pop(name)

        if not self.module_to_judgement.keys():
            self.remove_parameters_to_discover(["current", "torque", "velocity"])
            time.sleep(0.5)

    def finalize(self):
        """
            Finalize Context

            :return:
        """
        self.active = False
        self.extensions_updating_thread.join()
        self.judgement_thread.join()
        self.discovery_thread.join()


# /********************************************************************************************************************/
# /*********************************************      Motion Status      **********************************************/
# /********************************************************************************************************************/
#    ready     |             run(6-8)              |                 quiescence(1-5)                     |  emergency
#      9       |     8          7            6     |     5         4         3          2          1     |      0
#  true/false  |  ST_NONE  ST_RUN_MOVE  ST_RUN_PVT |  ST_NONE   ST_PAUSE   ST_STOP   ST_CEASE   ST_HALT  |  true/false
# 可运动/拖拽    | 初始值     梯形运动       PVT运动    | 初始值      暂停        停止打断    运动完成     急停     |  急停/未急停

class MStatus:
    def __init__(self, ready=True, run=ST_NONE, quiescence=ST_CEASE, error=XIMAGING_OK, emergency=False):
        self.ready = ready
        self.run = run
        self.quiescence = quiescence
        self.error = error
        self.emergency = emergency

    def value(self):
        _value = 0
        if self.ready:
            _value |= ST_BIT9
        if self.run == ST_NONE:
            _value |= ST_BIT8
        elif self.run == ST_RUN_MOVE:
            _value |= ST_BIT7
        elif self.run == ST_RUN_PVT:
            _value |= ST_BIT6

        if self.quiescence == ST_NONE:
            _value |= ST_BIT5
        elif self.quiescence == ST_PAUSE:
            _value |= ST_BIT4
        elif self.quiescence == ST_STOP:
            _value |= ST_BIT3
        elif self.quiescence == ST_CEASE:
            _value |= ST_BIT2
        elif self.quiescence == ST_HALT:
            _value |= ST_BIT1

        if self.emergency:
            _value |= ST_BIT0
        return _value


class MotionStatus:
    def __init__(self):
        self.image_status = MStatus()
        self.status = MStatus()
        self.state_light = None
        self.Halt()

    @property
    def value(self):
        return self.status.value()

    def set_state_light(self, state_light):
        self.state_light = state_light
        if not self.status.ready:
            state = 'release'
        elif self.status.run != ST_NONE:
            state = 'move'
        elif self.status.quiescence == ST_PAUSE:
            state = 'pause'
        elif self.status.quiescence == ST_HALT:
            state = 'halt'
        elif self.status.emergency:
            state = 'error'
        else:
            state = 'cease'
        try:
            if self.state_light is not None:
                self.state_light.set_state(state)
        except Exception as err:
            logger.warning(err)

    def isReady(self):
        return self.status.ready

    def Pause(self):
        result = False
        if self.status.run > ST_NONE and self.status.quiescence == ST_NONE:
            self.image_status = copy.copy(self.status)
            self.status.quiescence = ST_PAUSE
            result = True
        try:
            if self.state_light is not None and result:
                self.state_light.set_state("pause")
        except Exception as err:
            logger.warning(err)
        return result

    def Stop(self):
        result = False
        if (self.status.run > ST_NONE and self.status.quiescence == ST_NONE) \
                or self.status.quiescence == ST_PAUSE:
            self.image_status = copy.copy(self.status)
            self.status.quiescence = ST_STOP
            self.status.run = ST_NONE
            result = True
        elif self.status.run == ST_NONE and self.status.quiescence == ST_CEASE:
            self.status.quiescence = ST_STOP
            result = True
        elif self.status.run == ST_NONE and self.status.quiescence == ST_STOP:
            result = True
        try:
            if self.state_light is not None and result:
                self.state_light.set_state("cease")
        except Exception as err:
            logger.warning(err)
        return result

    def Halt(self):
        self.status.run = ST_NONE
        self.status.quiescence = ST_HALT
        try:
            if self.state_light is not None:
                self.state_light.set_state("halt")
        except Exception as err:
            logger.warning(err)
        return True

    def Cease(self):
        result = False
        if self.status.run > ST_NONE and self.status.quiescence == ST_NONE:
            self.image_status = copy.copy(self.status)
            self.status.quiescence = ST_CEASE
            self.status.run = ST_NONE
            result = True
        try:
            if self.state_light is not None and result:
                self.state_light.set_state("cease")
        except Exception as err:
            logger.warning(err)
        return result

    def Resume(self):
        result = False
        if self.status.quiescence == ST_PAUSE and self.image_status.run > ST_NONE:
            self.status.quiescence = ST_NONE
            self.status.run = self.image_status.run
            result = True
        try:
            if self.state_light is not None and result:
                self.state_light.set_state("cease")
        except Exception as err:
            logger.warning(err)
        return result

    def Move_Joint(self):
        if self.status.quiescence == ST_HALT:
            result = False
        else:
            if self.status.run != ST_RUN_PVT:
                result = True
            else:
                result = False
        return result

    def Start_Move_Joint(self):
        if self.status.run == ST_NONE:
            self.image_status = copy.copy(self.status)
        self.status.run = ST_RUN_MOVE
        self.status.quiescence = ST_NONE
        try:
            if self.state_light is not None:
                self.state_light.set_state("move")
        except Exception as err:
            logger.warning(err)

    def Move_PVT(self):
        if self.status.quiescence == ST_HALT:
            result = False
        else:
            if self.status.run == ST_NONE:
                self.image_status = copy.copy(self.status)
                self.status.run = ST_RUN_PVT
                self.status.quiescence = ST_NONE
                result = True
            else:
                result = False
        try:
            if self.state_light is not None and result:
                self.state_light.set_state("move")
        except Exception as err:
            logger.warning(err)
        return result

    def Rollback(self):
        self.status = copy.copy(self.image_status)
        if not self.status.ready:
            state = 'release'
        elif self.status.run != ST_NONE:
            state = 'move'
        elif self.status.quiescence == ST_PAUSE:
            state = 'pause'
        elif self.status.quiescence == ST_HALT:
            state = 'halt'
        elif self.status.emergency:
            state = 'error'
        else:
            state = 'cease'
        try:
            if self.state_light is not None:
                self.state_light.set_state(state)
        except Exception as err:
            logger.warning(err)

    def Error(self, error):
        self.status.run = ST_NONE
        self.status.error = error
        self.status.quiescence = ST_HALT
        self.status.emergency = True
        try:
            if self.state_light is not None:
                self.state_light.set_state("error")
        except Exception as err:
            logger.warning(err)

    def Recover(self):
        result = False
        if self.status.ready and self.status.quiescence == ST_HALT:
            self.status.error = XIMAGING_OK
            self.status.emergency = False
            self.status.run = ST_NONE
            self.status.quiescence = ST_CEASE
            self.image_status = copy.copy(self.status)
            result = True
        try:
            if self.state_light is not None and result:
                self.state_light.set_state("cease")
        except Exception as err:
            logger.warning(err)
        return result

    def Hold(self):
        if not self.status.ready:
            self.status.ready = True
            result = True
        else:
            if self.status.quiescence == ST_CEASE \
                    or self.status.quiescence == ST_STOP \
                    or self.status.quiescence == ST_HALT:
                result = True
            else:
                result = False
        try:
            if self.state_light is not None and result:
                self.state_light.set_state("cease")
        except Exception as err:
            logger.warning(err)
        return result

    def Release(self):
        if not self.status.ready:
            result = True
        else:
            if self.status.quiescence == ST_CEASE \
                    or self.status.quiescence == ST_STOP \
                    or self.status.quiescence == ST_HALT:
                self.status.ready = False
                result = True
            else:
                result = False
        try:
            if self.state_light is not None and result:
                self.state_light.set_state("cease")
        except Exception as err:
            logger.warning(err)
        return result
