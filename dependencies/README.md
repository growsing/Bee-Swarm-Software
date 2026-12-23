# 环境与构建

树莓派 5、64 位 Raspberry Pi OS Bookworm、Docker、Bash 和宿主机 Python 3。需要匹配的红外收发板、飞控串口、LinkTrack、SPI 和 GPIO12 PWM。检查启动脚本与 ir_pwm_setup.sh，后者会修改启动配置。若改变了 overlay，重启后再确认设备。

容器定义内嵌在启动脚本中。基于 ros:jazzy-ros-base，通过 apt 安装 colcon、pip，通过 pip 安装 lgpio、spidev、pyserial。其余 ROS 依赖以两个 package.xml 为准。使用默认软件源，需要可联网的 ARM64 构建环境。

以下步骤仅构建并检查包，不启动飞控节点。

~~~bash
cd ~/ros2_ws
chmod +x ./*.sh
sed -n '/^FROM ros:/,/^DOCKERFILE$/p' start_gather_docker.sh | sed '$d' | docker build -t ir-swarm -
docker run --rm -v "$PWD:/workspace" -w /workspace ir-swarm bash -c 'source /opt/ros/jazzy/setup.bash && colcon build --symlink-install && source install/setup.bash && ros2 pkg executables ir_swarm'
~~~

应列出 ir_tx_node、ir_rx_node、uwb_reader、mavlink_bridge、gather_behavior、cmd_menu。首次构建后再按仓库首页配置机号。更新容器依赖时重新构建镜像。
