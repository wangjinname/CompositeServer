# Thirdparty
import threading
import time

# Utils
from OmniLibs.utils.error import BaseError

from OmniLibs import logger

L = threading.Lock()


# /********************************************************************************************************************/
# /************************************************      Context      *************************************************/
# /********************************************************************************************************************/
class Context:
    _ELEMENTS = {"position": 0.0, "velocity": 0.0, "current": 0.0,
                 "fault_status": 0, "buffer_status": 0, "event_status": False,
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
            global L
            logger.info("Creating context")
            while self.context.active:
                joint_ids = set(self.context.joint_ids)
                if len(joint_ids) > 0:
                    parameters_to_discover = self.context.parameters_to_discover[:]
                    if L.acquire():
                        # Update parameters which exist in parameters_to_discover
                        for parameter in parameters_to_discover:
                            try:
                                if not self.context.active:
                                    break
                                self.context.interface.check_callback()
                                time.sleep(0.01)
                                if parameter == "position":
                                    self.context.interface.update_position(joint_ids)
                                elif parameter == "current":
                                    self.context.interface.update_current(joint_ids)
                                elif parameter == "fault_status":
                                    self.context.interface.update_fault_status(joint_ids)
                                elif parameter == "buffer_status":
                                    self.context.interface.update_buffer_status(joint_ids)
                                elif parameter == "event_status":
                                    self.context.interface.update_event_status(joint_ids)
                                elif parameter == "io_input":
                                    self.context.interface.update_input(joint_ids)
                            except KeyboardInterrupt as e:
                                self.context.active = False
                                break
                            except BaseError as e:
                                logger.warning('Can\'t read parameter "%s": %s %s'
                                               % (parameter, e.message_title, e.message_text))
                            except Exception as e:
                                logger.warning('Can\'t read parameter "%s": %s' % (parameter, str(e)))
                        self.report = True
                        L.release()
                time.sleep(0.01)
            logger.info("Stop context")

    def __init__(self, interface):
        # Parent handle
        self.interface = interface
        # Active flag
        self.active = True
        # Initialize param
        self.discovery_thread = Context.ContextDiscoveryModule(self)
        self.parameters = {}
        self.joint_ids = []
        self.last_position = {}
        self.velocity_estimation_timings = {}
        # Register param to discover
        for (element, default) in self._ELEMENTS.items():
            self.parameters[element] = {}
        self.parameters_to_discover = ["position", "fault_status"]
        self.discovery_thread.start()

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def add_ids(self, joint_ids):
        """
            Add joint ids in Context

            :param joint_ids: Joint ids

            :return:
        """
        for id in joint_ids:
            self.joint_ids.append(id)
            for (element, default) in self._ELEMENTS.items():
                self.parameters[element][id] = default
            self.last_position[id] = 0.0
            self.velocity_estimation_timings[id] = [0, 0]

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
        for id in joint_ids:
            for (element, default) in self._ELEMENTS.items():
                del self.parameters[element][id]
            del self.last_position[id]
            del self.velocity_estimation_timings[id]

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

    def finalize(self):
        """
            Finalize Context

            :return:
        """
        self.active = False
        self.discovery_thread.join()
