import configparser

class ConfigureLoader(object):
    def __init__(self):
        self.config = configparser.ConfigParser()
        self.config.read("C:\Robot\项目数据\config\kernel_config.ini")
        # self.config = {"Base": {}, "ROBOT": {}, "VEHICLE": {}, "CAMERA": {}, "GRIPPER": {}}
        self.config_dict = {section: dict(self.config.items(section)) for section in self.config.sections()}
        print(self.config_dict)

    def get_all_info(self):
        obj = {}
        sections = self.config.sections()
        # 第一层
        for section in sections:
            # if section == "Base":
            #     base = self.config["Base"]
            #     for key in self.config["Base"]:

            print(section)
            # 第二层
            for key in self.config[section]:
                print("{0}.".format(section) + key + " = " + self.config[section][key])

config_loader = ConfigureLoader()
print("-----------")
config_loader.get_all_info()
