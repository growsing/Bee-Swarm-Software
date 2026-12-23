import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'ir_swarm'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         [f for f in glob('launch/*.launch.py') if os.path.isfile(f)]),
        (os.path.join('share', package_name, 'config'),
         [f for f in glob('config/*.yaml') if os.path.isfile(f)]),
        (os.path.join('share', package_name, 'scripts'),
         [f for f in glob('scripts/*') if os.path.isfile(f)]),
    ],
    install_requires=['setuptools'],
    entry_points={
        'console_scripts': [
            'ir_tx_node = ir_swarm.nodes.ir_tx_node:main',
            'ir_rx_node = ir_swarm.nodes.ir_rx_node:main',
            'uwb_reader = ir_swarm.nodes.uwb_reader:main',
            'mavlink_bridge = ir_swarm.nodes.mavlink_bridge:main',
            'gather_behavior = ir_swarm.nodes.gather_behavior:main',
            'cmd_menu = ir_swarm.nodes.cmd_menu:main',
        ],
    },
)
