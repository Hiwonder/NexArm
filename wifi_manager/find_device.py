#!/usr/bin/env python3
import os
import re
import sys
import socket
import importlib

def get_cpu_serial_number():
    device_serial_number = open("/proc/device-tree/serial-number")
    serial_num = device_serial_number.readlines()[0][-10:-1]
    return serial_num

def update_globals(module):
    if module in sys.modules:
        mdl = importlib.reload(sys.modules[module])
    else:
        mdl = importlib.import_module(module)
    if "__all" in mdl.__dict__:
        names = mdl.__dict__["__all__"]
    else:
        names = [x for x in mdl.__dict__ if not x.startswith("_")]
    globals().update({k: getattr(mdl, k) for k in names})

def get_typerc():  
    with open("/home/ubuntu/ros2_ws/.typerc", "r") as f:
        data = f.read()

        machine_match = re.findall(r'export MACHINE_TYPE.*?\n', data)
        machine = machine_match[0].split('=')[1].strip() if machine_match else ''

        chassis_match = re.findall(r'export CHASSIS_TYPE.*?\n', data)
        chassis = chassis_match[0].split('=')[1].strip() if chassis_match else ''
        
        version_match = re.findall(r'export VERSION.*?\n', data)
        app_version = ''
        if version_match:
            parts = version_match[0].split('=')[1].split('|')
            if len(parts) > 2 and len(parts[2]) > 4:
                app_version = parts[2][4:].strip()

        camera_match = re.findall(r'export CAMERA_TYPE.*?\n', data)
        camera_type = camera_match[0].split('=')[1].strip() if camera_match else ''

        f.close()
        
        return machine, chassis, app_version, camera_type

if __name__ == "__main__":
    host = '0.0.0.0'
    port = 9027
    machine_type, chassis_type, APP_VERSION, CAMEAR_TYPE = get_typerc()
    if machine_type == 'NexArm':
        robot_type = 'NexArm'
        if chassis_type == "Mecanum":
            robot_type = "NexArm_Mecanum"
    else:
        robot_type = "Unknown"
    if CAMEAR_TYPE == "usb_cam":
        robot_type += "_usb_cam"
        
    sn = get_cpu_serial_number().ljust(32, '0')
    WIFI_AP_SSID = ''.join(["HW-", sn[0:8]])
    WIFI_STA_SSID = ""

    path = os.path.split(os.path.realpath(__file__))[0]
    config_file_name = "wifi_conf.py"
    external_config_file_dir_path = path
    external_config_file_path = os.path.join(external_config_file_dir_path, config_file_name)
    if os.path.exists(external_config_file_path):
        sys.path.insert(0, external_config_file_dir_path)
        update_globals(os.path.splitext(config_file_name)[0])

    sn = WIFI_AP_SSID[3:].ljust(32, '0')

    udpServer = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udpServer.bind((host, port))
    while True:
        data, addr = udpServer.recvfrom(1024)
        msg = str(data, encoding = 'utf-8')
        print(robot_type +":" + sn, addr)
        if msg == "LOBOT_NET_DISCOVER":
            udpServer.sendto(bytes(robot_type +":" + sn + "\n", encoding='utf-8'), addr)
