# Biosen Server Config

[NETWORK] _# Biosen通讯相关的网络设置_   
ip=0.0.0.0 _# Biosen通讯，设备IP地址，一般设备设置为固定IP，此处一般配置为0.0.0.0_  
port=8500 _# Biosen通讯，设备端口_  
buffer=1024 _# Biosen通讯，设备数据缓冲区大小，单位Byte_  
timeout=20 _# Biosen通讯，设备心跳包超时时间，单位S_  

[DEBUG] _# 调试通讯相关的网络设置_  
ip = 0.0.0.0 _# 调试通讯，设备IP地址，一般设备设置为固定IP，此处一般配置为0.0.0.0_  
port = 8001 _# 调试通讯，设备端口_    
buffer = 1024 _# 调试通讯，设备数据缓冲区大小，单位Byte_  
timeout = 20 _# 调试通讯，设备心跳包超时时间，单位S_  

[DEVICE] _# 设备相关的设置_  
equipment_id = ID9010 _# Biosen通讯，设备ID_  
字段升级内容详见：https://m0l8vkzuws.feishu.cn/docx/FnrvdqOejovYScxUBXpc11vCncV?from=from_copylink  
equipment_name = HelenX-5 _# Biosen通讯，设备名称_  
equipment_manufacturer = X-imaging _# Biosen通讯，设备制造商_  
equipment_model = X-imaging _# Biosen通讯，设备模型名称_  
equipment_type = Robots _# Biosen通讯，设备类型_  
http_uri = http://192.168.80.218:8099/backend/api/upload _# 中控后端数据推送地址地址_  
post_timeout = 3  _# 数据推送超时时间，单位S_  
error_uri = http://192.168.80.218:8099/backend/api/upload  _# 中控错误地址_  


# Kernel Config

[Base] _# 基础设置_  
mode = 1 _# 连接模式 1-ONLINE，0-OFFLINE_  
name = XXXXXX _# 机器人名称  
model = XXXX_XXXX_XXXX _# 机器人型号  
serial = 000027104E20 _# 机器人序列号  
host=localhost _# 数据库地址，一般为localhost_  
port=3306 _# 数据库端口，一般为默认端口3306_  
user=root _# 数据库用户名， 一般默认为root_  
password=ximaging _# 数据库密码，一般默认为ximaging_  
db=test_platform _# 数据库名称，一般根据项目改名_    
charset=utf8 _# 数据库字符格式，一般utf8_    

[ROBOT] _# 上装机械臂设置_  
- AUBO机械臂配置  
model = Aubo_i5 _# 机械臂产品型号_  
address = {'ip': '192.168.193.20', 'port': 0} _# 机械臂通讯参数_  
collision = 7 _# 机械臂碰撞等级_  
payload = 1.0 _# 机械臂末端负载，单位kg_  
com = (0.0, 0.0, 0.0) _# 机械臂末端重心，单位m_  
jvel = 2.0 _# 机械臂关节运动速度，单位rad/s_  
jacc = 2.0 _# 机械臂关节运动速度，单位rad/s2_  
lvel = 1.0 _# 机械臂末端运动速度，单位m/s_  
lacc = 1.0 _# 机械臂末端运动速度，单位m/s_  
advance = 0 _# 机械臂是否提前到位，0 不提前到位；1 提前到位_  

- JAKA机械臂配置
model = jaka_c5 _# 机械臂产品型号_  
address = {'ip': '192.168.193.20', 'port': 8899} _# 机械臂通讯参数_  
collision = 6 _# 机械臂碰撞等级_  
payload = 1.0 _# 机械臂末端负载，单位kg_  
com = (0.0, 0.0, 0.0) _# 机械臂末端重心，单位m_  
jvel = 4.0 _# 机械臂关节运动速度，单位rad/s_  
jacc = 4.0 _# 机械臂关节运动速度，单位rad/s2_  
lvel = 1.5 _# 机械臂末端运动速度，单位m/s_  
lacc = 1.5 _# 机械臂末端运动速度，单位m/s_  
advance = 0 _# 机械臂是否提前到位，0 不提前到位；1 提前到位_  

- RS5机械臂配置
model = RS5 _# 机械臂产品型号_  
address = {'mode': 1, 'parameters': {'CAN': {'channel_name': 'PCAN_USBBUS1', 'interface': 'pcan', 'baud_rate': 1000000, 'canopen': 1}}} _# 机械臂通讯参数_  
collision = 7 _# 机械臂碰撞等级_  
payload = 1.0 _# 机械臂末端负载，单位kg_  
com = (0.0, 0.0, 0.0) _# 机械臂末端重心，单位m_  
jvel = 2.6 _# 机械臂关节运动速度，单位rad/s, !!! 更新v1.20.11版本需要修改配置_  
jacc = 3.5 _# 机械臂关节运动速度，单位rad/s2, !!! 更新v1.20.11版本需要修改配置_  
lvel = 0.18 _# 机械臂末端运动速度，单位m/s, !!! 更新v1.20.11版本需要修改配置_  
lacc = 0.2 _# 机械臂末端运动速度，单位m/s, !!! 更新v1.20.11版本需要修改配置_  
inborn_gripper = JodellEPGCAN _# 机械臂原生抓手，该字段可为空_  
inborn_scan_code = ScanHome _# 机械臂原生扫码器，该字段可为空_  
advance = 0 _# 机械臂是否提前到位，0 不提前到位；1 提前到位_  

- YDKY机械臂配置
model = YDKY _# 机械臂产品型号_  
address = {'mode': 1, 'parameters': {'CAN': {'channel_name': 'PCAN_USBBUS1', 'interface': 'pcan', 'baud_rate': 1000000, 'canopen': 1}}} _# 机械臂通讯参数_  
collision = 7 _# 机械臂碰撞等级_  
payload = 1.0 _# 机械臂末端负载，单位kg_  
com = (0.0, 0.0, 0.0) _# 机械臂末端重心，单位m_  
jvel = 1.0 _# 机械臂关节运动速度，单位rad/s, !!! 更新v1.20.11版本需要修改配置_  
jacc = 1.5 _# 机械臂关节运动速度，单位rad/s2, !!! 更新v1.20.11版本需要修改配置_  
lvel = 0.18 _# 机械臂末端运动速度，单位m/s, !!! 更新v1.20.11版本需要修改配置_  
lacc = 0.18 _# 机械臂末端运动速度，单位m/s, !!! 更新v1.20.11版本需要修改配置_  
inborn_gripper = DHRGICAN _# 机械臂原生抓手，该字段可为空_  
inborn_scan_code = ScanHome _# 机械臂原生扫码器，该字段可为空_  
advance = 0 _# 机械臂是否提前到位，0 不提前到位；1 提前到位_  

- 慧灵机械臂配置
model = Hitbot_zarm2442
address = {"card_number": 48, 'generation': 1, 'z_travel': 210}
collision = 6
payload = 1.0
com = (0.0, 0.0, 0.0)
jvel = 70
jacc = 140
lvel = 70
lacc = 140
advance = 0 _# 机械臂是否提前到位，0 不提前到位；1 提前到位_  

- ABB机械臂配置  
model = abb_gofa5 _# 机械臂产品型号_  
address = {'ip': '192.168.193.20', 'port': 443} _# 机械臂通讯参数_
collision = 7 _# 机械臂碰撞等级_  
payload = 1.0 _# 机械臂末端负载，单位kg_  
com = (0.0, 0.0, 0.0) _# 机械臂末端重心，单位m_  
jvel = 2000.0 _# 机械臂关节运动速度，单位rad/s_  
jacc = 2000.0 _# 机械臂关节运动速度，单位rad/s2_  
lvel = 2000.0 _# 机械臂末端运动速度，单位m/s_  
lacc = 2000.0 _# 机械臂末端运动速度，单位m/s_  
advance = 0 _# 机械臂是否提前到位，0 不提前到位；1 提前到位_  


[VEHICLE] _# 下装移动机构设置_  
enable = 0 _# 下装工具是否使能_  

- 自研导轨模组  
model = PLC _# 模组型号_  
address = {'ip': '192.168.90.6', 'port': 502}  _# 模组通讯地址_  
vel = 50000 _# PLC模组运动速度，单位步数steps_  
acc = 1500 _# PLC模组运动加速度，单位时间-加速时间_  

- 仙工AGV  
model = SEER _# AGV型号_  
needed_to_locate = 1 _# 是否需要定位_  
address = {'ip': '192.168.193.5'} _# AGV通讯地址_  
vel = 0.0 _# AGV运行速度_  
acc = 0.0 _# AGV运行加速度_  
auto_charge = {'enable': 1, 'charge_need': 45, 'charge_only': 20, 'charged_full': 50, 
'charged_ok': 40, 'wait_time': 600, 'charge_point': 'CP19', 'park_point': 'LM9'} _# 自动充电参数_  

- Omni模块  
model = Omni_XXXX _# AGV型号_  
needed_to_locate = 1 _# 是否需要定位_  
address = {'Modbus': {'port': '/dev/ttyVehicle', 'baudrate': 38400, 
'bytesize': 8, 'parity': 'N', 'stopbits': 2, 'timeout': 1}} _# Omni模块通讯地址_  
vel = 100 _# 运动速度，单位mm/s或°/s_  
acc = 100 _# 运动加速度，单位mm/s2或°/s2_  

[CAMERA] _# 摄像头相关设置_  
enable = 0 _# 摄像头是否使能_  
- Realsense摄像头  
model = Realsense _# Realsense型号_  
ranging_address = {'port': '/dev/ttyRanging', 
'baudrate': 115200, 'timeout': 3} _# 测距传感器通讯地址_  
uhubctl = {'location': '3-4', 'port': '3'} _# USB HUB供电控制器端口_  
offset = {'x': -0.125, 'y': -0.033, 'z': 0} _# 相机镜头中心相对于机械臂末端坐标系中心的偏移位置 单位：米_  
rotate = {'rx': 0, 'ry': 0, 'rz': -90} _# 相机安装方向相对于机械臂末端坐标系的欧拉角,xyz顺序 单位：度_  
align = {'times': 10, 'r_range': 0.6, 'p_range': 0.3, 'sleep':2} _# 视觉对准的参数：对准最大次数,旋转允许误差(度),平移允许最大误差(毫米),防抖停滞时间(秒)_  

- DaHeng摄像头  
model = Daheng _# DaHeng摄像头型号_  
ranging_address = {'port': '/dev/ttyRanging', 
'baudrate': 115200, 'timeout': 3} _# 测距传感器通讯地址_   
offset = {'x': -0.125, 'y': -0.033, 'z': 0} _# 相机镜头中心相对于机械臂末端坐标系中心的偏移位置_
rotate = {'rx': 0, 'ry': 0, 'rz': -90} _# 相机安装方向相对于机械臂末端坐标系的欧拉角,xyz顺序_

[GRIPPER] _# 抓手相关设置_  
-普通抓手  
enable = 1 _# 抓手是否使能_  
model = DH485 _# 抓手型号_
address = {'id': 1, 'port': '/dev/ttyGrip', 'baudrate': 115200,
'bytesize': 8, 'parity': 'N', 'stopbits': 1, 'timeout': 3} _# 抓手连接参数_  
force = 20 _# 抓手初始抓握力_  
force_induction = 0 _# 抓手力控检测使能_  
init_velocity = 60 _# 初始化抓手速度，该字段可为空_  
velocity = 100 _# 抓手速度，该字段可为空_  
position = {'HOpen': 1000, 'HClose': 550, 'VOpen': 1000, 'VClose': 0} _# 横竖抓握位置_  
upper = {'Force': 1000, 'Position': 1000} _# 上限_  
lower = {'Force': 1, 'Position': 0} _# 下限_  
offset = {'x': 0, 'y': 0.04326, 'z': 0.0696} _# 末端工具相对于机械臂末端坐标系中心的偏移位置_ 设置后可在前端设置查看工具末端坐标_  
rotate = {'rx': 0, 'ry': 0, 'rz': 0} _# 末端工具相对于机械臂末端坐标系的欧拉角,xyz顺序_ 设置后可在前端设置查看工具末端坐标_  

-旋转抓手
enable = 1 _# 抓手是否使能_  
model = inborn _# 抓手型号_  
type = Rotary _# 抓手类型_  
address = {} _# 抓手连接参数_  
init_velocity = 60 _# 初始化抓手速度，该字段可为空_  
init_velocity_rotary = 5 _# 初始化抓手速度，该字段可为空_  
velocity = 60 _# 抓手速度，该字段可为空_  
velocity_rotary = 5 _# 旋转抓手速度，该字段可为空_  
force = 60 _# 抓手抓握力_  
force_induction = 0 _# 抓手力控检测使能_  
force_rotary = 80 _# 旋转抓手旋转力_  
position = {'HOpen': 1000, 'HClose': 0, 'VOpen': 1000, 'VClose': 0} _# 横竖抓握位置_  
upper = {'Force': 1000, 'Position': 1000, 'Rotary': 5242880} _# 上限_  
lower = {'Force': 1, 'Position': 0, 'Rotary': -5242880} _# 下限_  


[~~ROTARY~~] _# 转板位相关设置_  
~~enable = 1~~ _# 转板位是否使能_  
- ~~PLC运动点对应控制模式~~  
~~model = ModbusTCP-Match~~ _# 转板位控制模式_  
~~ip = 192.168.80.112~~ _# 转板位控制IP_  
~~port = 502~~ _# 转板位控制端口_  
~~timeout = 8~~ _# 转板位动作超时时间_  
~~map = {'Home': 2600, 'HomeDone': 2700, 'Forward0': 2603,
'Forward0Done': 2703, 'Forward90': 2601, 'Forward90Done': 2701, 
'Forward180': 2602, 'Forward180Done': 2702,  
'Forward270': 2604, 'Forward270Done': 2704}~~  _# 转板动作Modbus地址表_  

- ~~PLC动作状态控制模式~~  
~~model = ModbusTCP-Action~~ _# 转板位控制模式_  
~~ip = 10.86.81.91~~ _# 转板位控制IP_  
~~port = 502~~ _# 转板位控制端口_  
~~timeout = 15~~ _# 转板位动作超时时间_  
~~map = {'Action': 46488, 'HomeDone': 2700, 'ActionDone': 2701}~~  _# 转板动作Modbus地址表_  
~~steps = {'Zero': 1, 'Forward0': 11, 'Forward90': 12, 'Forward180': 13, 'Forward270': 14}~~  _# 转板动作写入值_  

- ~~自研嵌入式控制板~~  
~~model = Self-ModbusRTU~~ _# 转板位控制模式_ 
~~port = /dev/ttyRotary~~ _# 转板位控制端口_  
~~baudrate = 115200~~ _# 转板位控制端口波特率_  
~~timeout = 3~~  _# 转板位动作超时时间_  
~~rotary_id = 0~~  _# 转板位设备ID_  
~~rotary_have_lock = 0~~  _# 转板位是否带紧锁装置_  
~~rotary_lock_id = 0~~  _# 转板位是否带紧锁装置ID_  
~~steps = {'Forward0': -250, 'Forward90': 12550, 'Forward180': 25350, 'Forward270': 38150, 
'RotaryLock': 170000, 'RotaryRelease': 0}~~  _# 转板位控制步数表_  

- ~~机械臂IO控制~~

[PERIPHERALS] _# 外围设备设置_  
interfaces = {} _# 外围设备通讯接口定义_  
group = {} _# 外围设备表_  
- 例
```
interfaces = {
                'IF1': {
                            'model': 'Self-ModbusRTU', 'enable': 1,
                            'address': {'port': '/dev/ttyPP1', 'baudrate': 115200, 'timeout': 3}
                        },
                'IF2': {
                            'model': 'Self-ModbusRTU', 'enable': 1,
                            'address': {'port': '/dev/ttyPP2', 'baudrate': 115200, 'timeout': 3}
                        }
             }
             
group = {
            'CCSLIO': {
                        'type': 'Slider', 'interface': 'IF1', 'id': 1, 'timeout': 6, 'have_lock': 1, 'lock_id': 2, 'lock_interface': 'IF2',
                        'steps': {'SliderInput': 1053000, 'SliderOutput': 0, 'SliderLock': 200000, 'SliderRelease': 0}
                      }
        }
```

- 雷赛转台示例
```
interfaces = {
                 'IF1': {
                            'class': 'Peripheral', 'model': 'Omni-Rotary', 'enable': 1,
                            'address': {'port': '/dev/ttyRotary', 'baudrate': 38400, 'timeout': 3}
                }
             }

group = {
            'Rotary': {
                        'type': 'Rotary', 'interface': 'IF1', 'rotary_id': 1, 'timeout': 6,
                        'steps': {'Forward0': 0, 'Forward90': 90, 'Forward180': 180, 'Forward270': 270}
            }
        }
```

- 扫码器示例
```
interfaces = {
                 'IF1': {
                            'class': 'ScanCode', 'model': 'RS232', 'enable': 1, 'working_type': 0,
                            'address': {'port': '/dev/ttyScan', 'baudrate': 115200, 'timeout': 3}
                 }
             }

group = {
            'Scanner': {
                        'type': 'Scanner', 'interface': 'IF1', 'standalone': 1, 'scan_timeout': 4
            }
        }
```

- Check示例
```
interfaces = {
                'IF1': {
                    'class': 'Check',
                    'model': 'RobotIO', 'enable': 1,
                    'address': {}
                }
             }

group = {
            'Check':{
                'type': 'Check', 'interface': 'IF5', 'timeout': 3,
                'map':{
                    'OpenDoorCheck': 'ControlBox_I_0',  # check所需的参数，io check只需要IO端口号即可, 其他的根据开发需要编写
                    'CloseDoorCheck': 'ControlBox_I_1',
                }
            }
        }
```

- 大寰旋转抓手示例
```
interfaces = {
        'IF1': {
            'class': 'DHRGI', 'model': '', 'enable': 1, 'init_velocity': 60, 'init_velocity_rotary': 60,
            'address': {'id': 1, 'port': '/dev/ttyPP1', 'baudrate': 115200, 'bytesize': 8, 
                           'parity': 'N', 'stopbits': 1, 'timeout': 3}
        }
    }

group = {
        'RGI': {
            'type': 'RGI', 'interface': 'IF1', 'velocity': 60, 'velocity_rotary': 60, 'force': 60, 'timeout': 3,
            'steps': {'Open': 1000, 'Close': 0},
            'upper': {'Position': 1000, 'Force': 80, 'Velocity': 100, 'Rotary': 4587380, 'RotaryVelocity': 100},
            'lower': {'Position': 0, 'Force': 20, 'Velocity': 1, 'Rotary': -4587380, 'RotaryVelocity': 1}
        }
    }
```

- 自带扫码器
```
interfaces = {
                 'IF1': {
                            'class': 'InbornScanCode', 'model': '', 'enable': 1, 'working_type': 1,
                            'address': {}
                 }
             }

group = {
            'Scanner': {
                        'type': 'Scanner', 'interface': 'IF1', 'standalone': 1, 'scan_timeout': 4
            }
        }
```

- 大寰旋转抓手，485转TCP示例
```
interfaces = {
        'IF1': {
            'class': 'DHRGITCP', 'model': '', 'enable': 1, 'init_velocity': 60, 'init_velocity_rotary': 60,
            'address': {'id': 1, 'host': '192.168.10.36', 'port': 502, 'timeout': 3}
        }
    }

group = {
        'RGI': {
            'type': 'RGI', 'interface': 'IF1', 'velocity': 60, 'velocity_rotary': 60, 'force': 60, 'timeout': 3,
            'steps': {'Open': 1000, 'Close': 0},
            'upper': {'Position': 1000, 'Force': 80, 'Velocity': 100, 'Rotary': 4587380, 'RotaryVelocity': 100},
            'lower': {'Position': 0, 'Force': 20, 'Velocity': 1, 'Rotary': -4587380, 'RotaryVelocity': 1}
        }
    }
```

[~~SCANNER~~] _# 扫码器设置_  
~~enable = 0~~ _# 扫码器是否使能_  
~~standalone = 1~~ _# 扫码器是否独立放置_ 
- ~~ScanHome扫码器~~  
~~model = RS232~~ _# 扫码器通讯模式_  
~~port = /dev/ttyS0~~ _# 扫码器端口_  
~~baudrate = 115200~~ _# 扫码器波特率_  
~~timeout = 3~~ _# 扫码通讯超时时间_  
~~scan_timeout = 3~~ _# 读码超时时间_  

[STATELIGHT] _# 状态灯设置_  
address = {"id": 1, "port": "/dev/ttyLight", "baudrate": 9600, 
"bytesize": 8, "parity": "N", "stopbits": 1, "timeout": 0.5} _# 状态灯连接信息_  

# Pyarmor-webui Config

## pyarmor server

### For pyton3.x

pyarmor-webui -p 9088 -7 

### For python3.12

~~pyarmor-webui -p 9088~~  

$ cd C:\Users\sjhuang\Data\Software\Python\Python3.12\Scripts  
$ .\pyarmor.exe gen --output C:/Users/sjhuang/Data/Software/Code/GitProject/0-复合机器人/Obfuscated24/Server/Backend --platform linux.x86_64 --exclude *\\Test -r C:/Users/sjhuang/Data/Software/Code/GitProject/0-复合机器人/CompositeServer  

## pyarmor nginx
server{  
  listen            9000;  
  server_name       localhost;  
  index             index.php index.html index.htm;  

  location / {  
    proxy_pass       http://127.0.0.1:9088;  
    proxy_set_header Host $proxy_host;  
    proxy_set_header X-Real-IP $remote_addr;  
    proxy_set_header X-Forwarded-For $proxy_add_x_forwarded_for;  
  }  
}  

## static files dir

/usr/local/lib/python3.6/dist-packages/pyarmor/webui/static  


## 数据库位置

/var/lib/mysql