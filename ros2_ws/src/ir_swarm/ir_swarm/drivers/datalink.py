#!/usr/bin/env python3
"""MAVLink 数据链驱动 —— 移植自 YOLOv5-Lite/datalink_serial.py，逻辑保持一致。

通过串口（UART）与飞控建立 MAVLink 通信：状态接收（外部定位/相对高度/电池）
与指令下发（解锁/上锁/起飞/降落/相对位移）。串口参数可配置，协议库路径自动解析。
set_pose 返回是否调用发送接口，飞控是否执行需独立确认。

协议模块已包含在机载目录中，查找顺序如下。
  1. 环境变量 IR_SWARM_MAVLINK_DIR 指定的目录
  2. 包内 ir_swarm/mavlink/
  3. ~/YOLOv5-Lite（树莓派上原工程所在位置）
  4. 从本文件位置向上逐级查找 YOLOv5-Lite 目录（工程放在一起时自动命中）
"""

import math
import os
import sys
import threading
import time
from pathlib import Path

import serial


def _resolve_mavlink_dir():
    env = os.environ.get('IR_SWARM_MAVLINK_DIR')
    candidates = []
    if env:
        candidates.append(Path(env))
    here = Path(__file__).resolve()
    # mavlink.py 放在 Python 包根目录 ir_swarm/mavlink/
    candidates.append(here.parent.parent / 'mavlink')
    candidates.append(Path.home() / 'YOLOv5-Lite')
    # 向上逐级找 YOLOv5-Lite（ros2_ws 放在 YOLOv5-Lite 内时命中）
    for parent in here.parents:
        if parent.name == 'YOLOv5-Lite':
            candidates.append(parent)
            break
    for c in candidates:
        if (c / 'mavlink.py').exists() and (c / 'mavcrc.py').exists():
            return c
    raise ImportError(
        '找不到 mavlink.py / mavcrc.py。解决办法（任选一）：\n'
        '  1) 运行 ir_swarm/scripts/copy_mavlink.sh [YOLOv5-Lite路径]\n'
        '  2) export IR_SWARM_MAVLINK_DIR=/path/to/YOLOv5-Lite\n'
        f'  已尝试: {[str(c) for c in candidates]}')


_resolve_mavlink_dir()
# mavlink.py 内部 `from mavcrc import ...`，须保证其所在目录在 sys.path
sys.path.insert(0, str(_resolve_mavlink_dir()))
from mavlink import *  # noqa: E402,F401,F403  (MAVLink 生成库)


class datalink:
    """与原 datalink_serial.datalink 完全同名同接口，行为一致。"""

    def __init__(self, port='/dev/ttyAMA0', baud=460800):
        self.com = serial.Serial(port, baud, timeout=1.0)
        self.f = None
        self.mav_drone = None
        self.message_drone = None
        self.msg_id = None
        self.x = 0  # m
        self.y = 0
        self.z = 0
        self.vx = 0  # m/s
        self.vy = 0
        self.vz = 0
        self.afx = 0  # m/ss
        self.afy = 0
        self.afz = 0
        self.yaw = 0  # rad
        self.yaw_rate = 0  # rad/s
        self.pos_x = 0  # m
        self.pos_y = 0
        self.pos_z = 0
        self.att_roll = 0  # rad
        self.att_pitch = 0
        self.att_yaw = 0
        self.relative_alt = 0  # m
        self.batt_voltage = 0  # V
        self.batt_current = 0  # A
        self.init_xy = False

    # ---- 指令 ----
    def set_arm(self):
        self.mav_drone.set_mode_send(0, MAV_MODE_AUTO_ARMED, 0)

    def set_disarm(self):
        self.mav_drone.set_mode_send(0, MAV_MODE_AUTO_DISARMED, 0)

    def set_takeoff(self):
        self.mav_drone.command_long_send(0, 0, MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, 0)

    def set_land(self):
        self.mav_drone.command_long_send(0, 0, MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0, 0)

    # dx:m  dy:m  d_alt:m  d_yaw:rad
    def set_pose(self, dx, dy, d_alt, d_yaw):
        if (self.pos_x != 0) and (self.pos_y != 0) and (self.att_yaw != 0):
            global_dx = dx * math.cos(self.att_yaw) - dy * math.sin(self.att_yaw)
            global_dy = dx * math.sin(self.att_yaw) + dy * math.cos(self.att_yaw)
            self.x = self.pos_x + global_dx
            self.y = self.pos_y + global_dy
            self.z = 0
            self.yaw = self.att_yaw + d_yaw
            self.mav_drone.set_position_target_local_ned_send(
                0, 0, 0, 0, 0, self.x, self.y, self.z, 0, 0, 0, 0, 0, 0, self.yaw, 0)
            return True
        return False

    # dx:m  dy:m  yaw:rad
    def set_xy_pose(self, dx, dy, yaw):
        if (self.pos_x != 0) and (self.pos_y != 0) and (self.att_yaw != 0):
            global_dx = dx * math.cos(self.att_yaw) - dy * math.sin(self.att_yaw)
            global_dy = dx * math.sin(self.att_yaw) + dy * math.cos(self.att_yaw)
            self.x = self.pos_x + global_dx
            self.y = self.pos_y + global_dy
            self.z = 0
            self.yaw = yaw
            self.mav_drone.set_position_target_local_ned_send(
                0, 0, 0, 0, 0, self.x, self.y, self.z, 0, 0, 0, 0, 0, 0, self.yaw, 0)

    # roll:rad  pitch:rad  yaw:rad  alt:m
    def set_att_alt(self, roll, pitch, yaw, alt):
        self.afx = roll
        self.afy = pitch
        self.yaw = yaw
        self.z = alt
        self.mav_drone.set_position_target_local_ned_send(
            0, 0, 0, MAV_FRAME_BODY_NED, 0, 0, 0, self.z, 0, 0, 0, self.afx, self.afy, 0, self.yaw, 0)

    # ---- 接收线程 ----
    class f_drone(object):
        def __init__(self, file):
            self.file = file
            self.buf = []

        def write(self, data):
            self.file.write(data)

    def drone(self):
        self.f = self.f_drone(self.com)
        self.mav_drone = MAVLink(self.f)
        while True:
            try:
                if self.com.is_open:
                    c = self.com.read(1)
                else:
                    pass
                    continue
            except Exception:
                continue
            if c == b'':
                continue
            try:
                self.message_drone = self.mav_drone.parse_char(c)
                if self.message_drone is not None:
                    self.msg_id = self.message_drone.get_msgId()
                    if self.msg_id == MAVLINK_MSG_ID_GLOBAL_VISION_POSITION_ESTIMATE:
                        self.pos_x = self.message_drone.x / 100
                        self.pos_y = self.message_drone.y / 100
                        self.pos_z = self.message_drone.z / 100
                        self.att_roll = self.message_drone.roll
                        self.att_pitch = self.message_drone.pitch
                        self.att_yaw = self.message_drone.yaw
                    elif self.msg_id == MAVLINK_MSG_ID_GLOBAL_POSITION_INT:
                        self.relative_alt = float(self.message_drone.relative_alt) / 1000
                    elif self.msg_id == MAVLINK_MSG_ID_BATTERY_STATUS:
                        self.batt_voltage = float(self.message_drone.voltages[1]) / 1000
                        self.batt_current = float(self.message_drone.current_battery) / 100
            except Exception:
                self.message_drone = None

    def heartbeat(self):
        # 等 drone() 线程建好 mav_drone 再发（曾出现心跳线程抢跑：mav_drone=None
        # 直接 AttributeError 崩线程→飞控收不到我方心跳→不发遥测，重启才恢复，
        # 表现为"偶尔启动无电压"）
        while getattr(self, 'mav_drone', None) is None:
            time.sleep(0.05)
        while True:
            try:
                self.mav_drone.heartbeat_send(
                    MAV_TYPE_CAMERA, MAV_AUTOPILOT_INVALID,
                    MAV_MODE_FLAG_MANUAL_INPUT_ENABLED, 0, MAV_STATE_STANDBY, 1)
            except Exception:
                pass
            time.sleep(1)

    def close(self):
        try:
            self.com.close()
        except Exception:
            pass
