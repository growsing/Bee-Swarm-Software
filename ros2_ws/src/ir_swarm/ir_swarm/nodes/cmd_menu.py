#!/usr/bin/env python3
"""cmd_menu 节点：终端单键菜单（对齐原 gather.py / detect_control.py 的操作习惯）。

单独运行（需要标准输入，不要放进 launch）：
  ros2 run ir_swarm cmd_menu

命令: a(解锁) d(上锁) t(起飞) l(降落) g(开始聚集) h(悬停并停止聚集) q(退出)
"""

import os
import sys

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class CmdMenuNode(Node):

    def __init__(self):
        super().__init__('cmd_menu')
        self.pub_mav = self.create_publisher(String, 'mav/cmd', 10)
        self.pub_request = self.create_publisher(String, 'gather/request', 10)
        self.panel = bool(os.environ.get('IR_CONSOLE_LOG') and sys.stdin.isatty()
                          and sys.stdout.isatty())
        if not self.panel:
            self.show_keys()

    @staticmethod
    def show_keys():
        print('a解锁 d上锁 t起飞 l降落 g聚集 h停聚集并悬停 q退出并请求悬停\n'
              '1悬停测试 2自旋测试 0恢复聚集  |  输入后回车', flush=True)

    def send_mav(self, cmd):
        msg = String()
        msg.data = cmd
        self.pub_mav.publish(msg)
        if not self.panel:
            self.get_logger().info(f'→ mav/cmd: {cmd}')

    def request(self, mode):
        # 启停和模式走同一可靠话题，避免跨话题乱序。
        self.pub_request.publish(String(data=mode))
        if not self.panel:
            self.get_logger().info(f'→ gather/request: {mode}')

    def run_command(self, key):
        actions = {
            'a': lambda: self.send_mav('arm'),
            'd': lambda: self.send_mav('disarm'),
            't': lambda: self.send_mav('takeoff'),
            'l': lambda: self.send_mav('land'),
            'g': lambda: self.request('gather'),
            '1': lambda: self.request('hover'),
            '2': lambda: self.request('spin'),
            '0': lambda: self.request('resume'),
        }
        if key in ('h', 'q'):
            self.request('stop')
            self.send_mav('hover')
            return key != 'q'
        if key in actions:
            actions[key]()
        else:
            self.get_logger().warn('只接受: a/d/t/l/g/1/2/0/h/q')
        return True


def main(args=None):
    rclpy.init(args=args)
    node = CmdMenuNode()
    try:
        if node.panel:
            from ir_swarm.console import run_panel
            from rclpy.qos import qos_profile_sensor_data
            try:
                run_panel(node, rclpy, String, qos_profile_sensor_data)
                return
            except (OSError, ValueError, ImportError) as exc:
                node.panel = False
                print(f'面板不可用 {exc}，请另查后台日志 {os.environ["IR_CONSOLE_LOG"]}')
                node.show_keys()
        while rclpy.ok():
            key = input('>> ').strip().lower()
            if not key:
                continue
            if not node.run_command(key):
                break
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
