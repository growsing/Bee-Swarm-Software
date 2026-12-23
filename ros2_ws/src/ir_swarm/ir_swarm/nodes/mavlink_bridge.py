#!/usr/bin/env python3
"""mavlink_bridge 节点：把 datalink 驱动挂上 ROS 话题。

  发布  state/drone_state  DroneState   2Hz（电量/相对高度/外部定位/偏航）
  订阅  cmd/pose           PoseTarget   gather_behavior 的运动指令 → dl.set_pose()
  订阅  mav/cmd            String       arm/disarm/takeoff/land/hover

不用 mavros 的原因：幻思飞控的解锁/起飞走自定义语义（set_mode_send /
MAV_CMD_NAV_TAKEOFF），直接包装自家 datalink 最稳，与原脚本行为零差异。
"""

import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from ir_swarm.drivers.datalink import datalink
from ir_swarm_interfaces.msg import DroneState, PoseTarget


class MavlinkBridgeNode(Node):

    def __init__(self):
        super().__init__('mavlink_bridge')
        self.declare_parameter('port', '/dev/ttyAMA0')
        self.declare_parameter('baud', 460800)
        self.declare_parameter('state_rate', 2.0)

        p = self.get_parameter
        self.dl = None
        try:
            self.dl = datalink(port=str(p('port').value), baud=int(p('baud').value))
            threading.Thread(target=self.dl.drone, daemon=True).start()
            threading.Thread(target=self.dl.heartbeat, daemon=True).start()
            self.get_logger().info(
                f"飞控链路已启动: {p('port').value} @ {p('baud').value}")
        except Exception as e:
            self.get_logger().error(f'飞控串口打开失败: {e}')

        self.pub_state = self.create_publisher(DroneState, 'state/drone_state', 10)
        self.create_subscription(PoseTarget, 'cmd/pose', self._on_pose, 10)
        self.create_subscription(String, 'mav/cmd', self._on_cmd, 10)
        self.create_timer(1.0 / float(p('state_rate').value), self._publish_state)

    def _set_pose(self, *delta):
        if self.dl is None:
            self.get_logger().warn('飞控链路未连接，位姿指令未发出', throttle_duration_sec=5.0)
            return False
        if self.dl.set_pose(*delta) is False:
            self.get_logger().warn('位姿指令未发出，飞控 X、Y 或偏航为零，请核对遥测',
                                   throttle_duration_sec=5.0)
            return False
        return True

    def _on_pose(self, msg):
        try:
            self._set_pose(msg.dx, msg.dy, msg.d_alt, msg.d_yaw)
        except Exception as e:
            self.get_logger().warn(f'set_pose 失败: {e}')

    def _on_cmd(self, msg):
        if self.dl is None:
            self.get_logger().warn('飞控链路未连接，指令被忽略')
            return
        cmd = msg.data.strip().lower()
        actions = {
            'arm': lambda: self.dl.set_arm(),
            'disarm': lambda: self.dl.set_disarm(),
            'takeoff': lambda: self.dl.set_takeoff(),
            'land': lambda: self.dl.set_land(),
            'hover': lambda: self._set_pose(0, 0, 0, 0),
        }
        if cmd in actions:
            try:
                if actions[cmd]() is False:
                    return
                self.get_logger().info(f'已下发: {cmd}')
            except Exception as e:
                self.get_logger().error(f'{cmd} 下发失败: {e}')
        else:
            self.get_logger().warn(f'未知指令: {cmd}（arm/disarm/takeoff/land/hover）')

    def _publish_state(self):
        if self.dl is None:
            return
        msg = DroneState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.battery_voltage = float(self.dl.batt_voltage)
        msg.battery_current = float(self.dl.batt_current)
        msg.relative_alt = float(self.dl.relative_alt)
        msg.pos_x = float(self.dl.pos_x)
        msg.pos_y = float(self.dl.pos_y)
        msg.pos_z = float(self.dl.pos_z)
        msg.yaw = float(self.dl.att_yaw)
        self.pub_state.publish(msg)

    def destroy_node(self):
        if self.dl:
            self.dl.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MavlinkBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
