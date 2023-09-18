# 一、必备前提
## 1.1 版本需求
* RobotWare version 7.2以上

## 1.2 RobotWare选项（option）配置
* RobotWare Add-In
* PC interface选项（目前为默认配置）
* Multitasking选项（目前需要提前选购）
* EGM（Externally Guided Motion）选项（如需用到EGM高级功能则需提前选购）

# 二、硬件连接
## 2.1 网线连接
### 2.1.1 WAN口
Public Network对应的WAN口连接的网络，WAN口最好设置为固定IP上网。
Public Network一般用于RWS连接，RAPID中构建的Socket端口也可经由WAN口对外通讯。
没有ConnectedService选项配置，则无法通过WAN口连接RobotStudio
### 2.1.2 MGMT口
Private Network对应MGMT口连接的网络，LAN口一般固定IP为192.168.125.1，
可对接入的网络客户端进行DHCP地址分配。
Private Network一般用于RobotStudio连接， RAPID中构建的Socket端口也可经由LAN口对外通讯，
RWS也可以通过该LAN口进行连接。

# 三、RobotStudio配置
## 3.1 添加控制器
* 连接MGMT端口
* 下载安装RobotStudio
* 打开RobotStudio
* 点击Controller（控制器）选项
* 点击Add Controller(添加控制器)选项
* 点击One Click Connect(一键连接)选项
* 选择Log in as Default User(默认用户登录)
* 此时将控制器连接到RobotStudio

## 3.2 设置WAN口固定IP上网
* 连接WAN端口 
* 可通过机器人示教器设置
* 或者通过RobotStudio进行WAN口网络配置

## 3.3 权限设置
必须授予当前用户远程启动和停止权限，才能启用控制功能。否则，控制功能将不可用。
执行如下步骤来编辑用户权限：
* 点击Controller（控制器）选项
* 点击Authenticate（用户管理）选项
* 点击Log in as a Different User(以别的用户名登录)选项
* 使用User Name:Admin，Password:robotics进行登录
* 再次点击Authenticate（用户管理）选项
* 点击Edit User Accounts(编辑用户账户)选项
* 将Admin账户和Default User账户的角色，再Roles（角色）中，
对应勾选Remote Start and Stop in Auto（自动中的远程启动和停止）
* 保存应用

## 3.4 防火墙功能配置
### 3.4.1 请求写权限
* 点击Controller（控制器）选项
* 点击Request Write Access（请求写权限）
* 此时弹框表示等待远程操作示教器确认，示教器中会弹出请求提示框，点击Grant完成授权

### 3.4.2 配置防火墙
* 点击Controller（控制器）选项
* 点击Configuration（配置）选项
* 选择Communication选项
* 选择Firewall Manager选项
* 将如下选项都配置为Yes
  * Bonjour
  * RapidSockets
  * RobAPI
  * RobotWebServices
* 点击Controller（控制器）选项
* 点击Restart(重启)选项
* 重启生效
