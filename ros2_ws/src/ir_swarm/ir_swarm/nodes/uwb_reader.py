#!/usr/bin/env python3
"""uwb_reader 节点：LinkTrack UWB 坐标发布（移植自 gather.py uwb_loop）。"""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from ir_swarm.drivers.uwb import UwbReader
from ir_swarm_interfaces.msg import UwbPosition


class UwbReaderNode(Node):

    def __init__(self):
        super().__init__('uwb_reader')
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud', 921600)
        self.declare_parameter('rate', 20.0)

        p = self.get_parameter
        self.reader = UwbReader(port=str(p('port').value), baud=int(p('baud').value))
        try:
            self.reader.start()
        except Exception as e:
            self.get_logger().error(f'UWB 串口打开失败: {e}（节点继续运行，无数据发布）')
            self.reader = None

        self._last_sample = None
        self.pub = self.create_publisher(UwbPosition, 'uwb/position', qos_profile_sensor_data)
        self.create_timer(1.0 / float(p('rate').value), self._tick)

    def _tick(self):
        if self.reader is None:
            return
        pos = self.reader.get()
        # 仅新串口帧可刷新定位时间。静止时新帧的坐标可以完全相同。
        if pos.get('sample_at') == self._last_sample:
            return
        self._last_sample = pos['sample_at']
        msg = UwbPosition()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.valid = bool(pos.get('valid', False))
        msg.x = float(pos.get('x') or 0.0)
        msg.y = float(pos.get('y') or 0.0)
        msg.z = float(pos.get('z') or 0.0)
        self.pub.publish(msg)

    def destroy_node(self):
        if self.reader:
            self.reader.stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = UwbReaderNode()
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
