# -*- coding: utf-8 -*-
import os
import yaml
import subprocess
import platform
import sys

from Utils.tools import *
from Utils.error import *


class Network(object):
    if sys.version_info > (3, 10):
        NETPLANFILE = '/etc/netplan/50-cloud-init.yaml'
    else:
        NETPLANFILE = '/etc/netplan/01-network-manager-all.yaml'

    def __init__(self):
        pass

    # 网络查询指令
    @staticmethod
    def ifconfig():
        """
            ubuntu系统中的ifconfig指令

            :return:
        """
        sysstr = platform.system()
        if sysstr != 'Windows':
            p = subprocess.Popen('ifconfig',
                                 shell=True,
                                 stdout=subprocess.PIPE,
                                 stderr=subprocess.STDOUT,
                                 encoding='utf-8')
            return p.communicate()[0]
        else:
            return None

    # 网络连通指令
    @staticmethod
    def ping(ip):
        """
            ubuntu系统中的ifconfig指令

            :return:
        """
        if not CheckIP(ip):
            raise ParamError(XIMAGING_ERROR_NETWORK_ILLEGAL_IP_FORMAT, "Invalid IP format")

        sysstr = platform.system()
        if sysstr != 'Windows':
            p = subprocess.Popen('ping -c 5 %s' % ip,
                                 shell=True,
                                 stdout=subprocess.PIPE,
                                 stderr=subprocess.STDOUT,
                                 encoding='utf-8')
            return p.communicate()[0]
        else:
            return None

    # 获取网卡信息
    @staticmethod
    def netcards():
        sysstr = platform.system()
        if sysstr != 'Windows':
            key_netcards = dict()
            p = subprocess.Popen('sudo lshw -class network',
                                 shell=True,
                                 stdout=subprocess.PIPE,
                                 stderr=subprocess.STDOUT,
                                 encoding='utf-8')
            output = p.communicate()[0]
            network_info = output.split("*-")
            netcards = dict()
            # 获取网卡信息
            for info in network_info:
                if info.split():
                    lines = info.split('\n')
                    status = lines[0].strip()
                    element = dict()
                    for line in lines[1:]:
                        if line:
                            line = line.strip()
                            comma = line.rfind(":")
                            key = line[:comma].strip()
                            message = line[comma + 1:].strip()
                            element[key] = message
                    element['status'] = False if "DISABLED" in status else True
                    if element['status']:
                        netcards[element['logical name']] = element
            # 读取Netplan
            netplan_path = os.path.abspath(Network.NETPLANFILE)
            with open(netplan_path, 'r', encoding="utf-8") as file:
                file_data = file.read()
                netplan = yaml.safe_load(file_data)
                if 'network' not in netplan:
                    netplan = None
                netplan_network = netplan['network']
                if 'ethernets' not in netplan_network:
                    netplan = None
                netplan_ethernets = netplan_network['ethernets']
                for name in netplan_ethernets.keys():
                    if name not in netcards:
                        netplan = None
                    else:
                        key_netcards[name] = netcards[name]
                        key_netcards[name]['info'] = netplan_ethernets[name]
            if netplan is None:
                raise ExecuteError(XIMAGING_ERROR_NETWORK_ILLEGAL_NETPLAN, "Netplan not set")
            return key_netcards
        else:
            return None

    @staticmethod
    def set_netcard_to_dhcp(netcard):
        sysstr = platform.system()
        if sysstr != 'Windows':
            netplan_path = os.path.abspath(Network.NETPLANFILE)
            with open(netplan_path, 'r', encoding="utf-8") as file:
                file_data = file.read()
                netplan = yaml.safe_load(file_data)
                if 'network' not in netplan:
                    netplan = None
                netplan_network = netplan['network']
                if 'ethernets' not in netplan_network:
                    netplan = None
            if netplan is None:
                raise ExecuteError(XIMAGING_ERROR_NETWORK_ILLEGAL_NETPLAN, "Netplan not set")
            netplan_ethernets = netplan['network']['ethernets']
            if netcard in netplan_ethernets.keys():
                netplan['network']['ethernets'][netcard]['dhcp4'] = True
            else:
                raise ExecuteError(XIMAGING_ERROR_NETWORK_ILLEGAL_NETPLAN, "Unrecognized Netcard: %s" % netcard)
            with open(netplan_path, 'w', encoding="utf-8") as file:
                yaml.dump(netplan, file)
            # 响应netplan
            subprocess.Popen('sudo netplan apply', shell=True, stdout=subprocess.PIPE,
                             stderr=subprocess.STDOUT, encoding='utf-8')

    @staticmethod
    def set_netcard(netcard, ip, mask, gateway):
        if not CheckIP(ip):
            raise ParamError(XIMAGING_ERROR_NETWORK_ILLEGAL_IP_FORMAT, "Invalid IP format for 'ip' param")

        if not CheckIP(mask):
            raise ParamError(XIMAGING_ERROR_NETWORK_ILLEGAL_IP_FORMAT, "Invalid IP format for 'mask' param")

        if not CheckIP(gateway):
            raise ParamError(XIMAGING_ERROR_NETWORK_ILLEGAL_IP_FORMAT, "Invalid IP format for 'gateway' param")

        sysstr = platform.system()
        if sysstr != 'Windows':
            netplan_path = os.path.abspath(Network.NETPLANFILE)
            with open(netplan_path, 'r', encoding="utf-8") as file:
                file_data = file.read()
                netplan = yaml.safe_load(file_data)
                if 'network' not in netplan:
                    netplan = None
                netplan_network = netplan['network']
                if 'ethernets' not in netplan_network:
                    netplan = None
            if netplan is None:
                raise ExecuteError(XIMAGING_ERROR_NETWORK_ILLEGAL_NETPLAN, "Netplan not set")
            netplan_ethernets = netplan['network']['ethernets']
            if netcard in netplan_ethernets.keys():
                addresses = "%s/%s" % (ip, ExchangeMask(mask))
                netplan['network']['ethernets'][netcard]['dhcp4'] = False
                netplan['network']['ethernets'][netcard]['addresses'] = [addresses]
                netplan['network']['ethernets'][netcard]['nameservers']['addresses'] = [gateway,
                                                                                        '8.8.8.8',
                                                                                        '114.114.114.114']
                if sys.version_info > (3, 10):
                    netplan['network']['ethernets'][netcard]['routes'] = [{"to": "default", "via": gateway}]
                else:
                    netplan['network']['ethernets'][netcard]['gateway4'] = gateway
            else:
                raise ExecuteError(XIMAGING_ERROR_NETWORK_ILLEGAL_NETPLAN, "Unrecognized Netcard: %s" % netcard)
            with open(netplan_path, 'w', encoding="utf-8") as file:
                yaml.dump(netplan, file)
            # 响应netplan
            subprocess.Popen('sudo netplan apply', shell=True, stdout=subprocess.PIPE,
                             stderr=subprocess.STDOUT, encoding='utf-8')


if __name__ == '__main__':
    network = Network()
    # print(network.netcards())
    network.set_netcard('enp1s0', '192.168.10.31', '255.255.255.0', '192.168.10.1')
