"""全系统启动：红外收发 + UWB + 飞控桥 + 聚集决策。

输出控制：ir_tx/ir_rx/uwb/mavlink_bridge 均设为 WARN 级别（静默），
终端只显示 gather_behavior 的旧版格式状态行。
cmd_menu 需另开终端运行：ros2 run ir_swarm cmd_menu
"""

from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory

import os

QUIET = ['--ros-args', '--log-level', 'WARN']


def generate_launch_description():
    params = os.path.join(get_package_share_directory('ir_swarm'), 'config', 'params.yaml')

    ir_tx = Node(
        package='ir_swarm', executable='ir_tx_node', name='ir_tx',
        parameters=[params], output='screen',
        arguments=QUIET,
        prefix='nice -n -20' if os.geteuid() == 0 else None,
    )
    ir_rx = Node(
        package='ir_swarm', executable='ir_rx_node', name='ir_rx',
        parameters=[params, {'status_line_period': 0.0}],
        output='screen',
        arguments=QUIET,
    )
    uwb = Node(
        package='ir_swarm', executable='uwb_reader', name='uwb_reader',
        parameters=[params], output='screen',
        arguments=QUIET,
    )
    bridge = Node(
        package='ir_swarm', executable='mavlink_bridge', name='mavlink_bridge',
        parameters=[params], output='screen',
        arguments=QUIET,
    )
    # 决策节点延后 5s 启动（3s 底噪校准 + 2s 余量），是唯一有终端输出的节点
    behavior = TimerAction(
        period=5.0,
        actions=[Node(
            package='ir_swarm', executable='gather_behavior', name='gather_behavior',
            parameters=[params], output='screen',
        )])

    return LaunchDescription([
        bridge,
        uwb,
        ir_rx,
        ir_tx,
        behavior,
    ])
