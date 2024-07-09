class Check(object):
    def __init__(self):
        self.__init = False
        self.__model = None
        self.__address = None
        self.__map = None
        self.__robot = None

    def is_initialize(self):
        return self.__init

    def initialize(self, model, address):
        if self.__init == False:
            self.__model = model
            self.__address = address
            if self.__model == "RobotIO":
                self.__init = True
            else:
                raise Exception("Unrecognized Check model.")

    def load_map_robot(self, check_map, robot):
        self.__map = check_map
        self.__robot = robot

    def do_check(self, key_name, value):
        if self.__model == "RobotIO":
            if self.__robot is not None:
                io_name = self.get_map_value(key_name)
                get_value = self.__robot.read_io_status(io_name)
        else:
            raise Exception("Unrecognized Check model.")
        if get_value == int(value):
            return True
        else:
            raise Exception("Check value failed.")

    def get_map_value(self, key_name):
        value = self.__map[key_name]
        return value
