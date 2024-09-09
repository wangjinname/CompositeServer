import os

HOME_PATH = os.path.expanduser('~')
WORK_PATH = os.getcwd()

APP_PATH = os.path.abspath(os.path.dirname(__file__))
PRJ_PATH = os.path.abspath(os.path.dirname(os.path.dirname(__file__)))

DIRECT_PATH = os.path.abspath(os.path.join(WORK_PATH, 'direct.properties'))

WORKSPACE_PATH = os.path.abspath(os.path.join(HOME_PATH, 'ximaging', 'workspace'))

MAIN_PATH = os.path.abspath(os.path.join(HOME_PATH, 'ximaging'))
BIOSEN_CONFIG_PATH = os.path.abspath(os.path.join(APP_PATH, 'BiosenServer', 'config'))
KERNEL_CONFIG_PATH = os.path.abspath(os.path.join(APP_PATH, 'XimagingApp', 'kernel', 'config'))
LOG_PATH = os.path.abspath(os.path.join(MAIN_PATH, 'database', 'logs'))     # 弃用
DATA_PATH = os.path.abspath(os.path.join(MAIN_PATH, 'database', 'data'))
DOM_PATH = os.path.abspath(os.path.join(MAIN_PATH, 'database', 'dom'))

# 2023.10.15 sjhuang add
APPLICATION_MODULE_PATH = os.path.abspath(os.path.join(MAIN_PATH, 'Applications'))
# 2023.07.10 sjhuang add
NETPLAN_PATH = os.path.abspath(os.path.join('etc', 'netplay', '01-network-manager-all.yaml'))
# 2024.09.06 sjhuang add
BACKUP_PATH = os.path.abspath(os.path.join(HOME_PATH, 'Backup'))
UPGRADE_PATH = os.path.abspath(os.path.join(HOME_PATH, 'Upgrade'))

try:
    with open(DIRECT_PATH, 'r', encoding='UTF-8') as direct_file:
        content = direct_file.readlines()
        for line in content:
            line = line.strip().strip("\n")
            if len(line) > 0:
                if line[0] != '#':
                    key, value = line.split("=")
                    key = key.strip()
                    value = value.strip()
                    if key == "BIOSEN_CONFIG_PATH":
                        BIOSEN_CONFIG_PATH = value
                    if key == "KERNEL_CONFIG_PATH":
                        KERNEL_CONFIG_PATH = value
                    if key == "APPLICATION_MODULE_PATH":
                        APPLICATION_MODULE_PATH = value
                    if key == "LOG_PATH":
                        LOG_PATH = value
                    if key == "DATA_PATH":
                        DATA_PATH = value
                    if key == "DOM_PATH":
                        DOM_PATH = value
                    # 2023.07.10 sjhuang add
                    if key == "NETPLAN_PATH":
                        NETPLAN_PATH = value
                    # 2024.09.09 sjhuang add
                    if key == "BACKUP_PATH":
                        BACKUP_PATH = value
                    if key == "UPGRADE_PATH":
                        UPGRADE_PATH = value
except Exception as e:
    print(e)

if not os.path.isdir(BIOSEN_CONFIG_PATH):
    os.makedirs(BIOSEN_CONFIG_PATH, exist_ok=True)

if not os.path.isdir(KERNEL_CONFIG_PATH):
    os.makedirs(KERNEL_CONFIG_PATH, exist_ok=True)

if not os.path.isdir(APPLICATION_MODULE_PATH):
    os.makedirs(APPLICATION_MODULE_PATH, exist_ok=True)

if not os.path.isdir(LOG_PATH):
    os.makedirs(LOG_PATH, exist_ok=True)

if not os.path.isdir(DATA_PATH):
    os.makedirs(DATA_PATH, exist_ok=True)

if not os.path.isdir(DOM_PATH):
    os.makedirs(DOM_PATH, exist_ok=True)

if not os.path.isdir(BACKUP_PATH):
    os.makedirs(BACKUP_PATH, exist_ok=True)

if not os.path.isdir(UPGRADE_PATH):
    os.makedirs(UPGRADE_PATH, exist_ok=True)
