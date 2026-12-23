# Bee-Swarm-Software

树莓派 5 机载红外集群工作空间 · v2026.12.22.1 · 精简部署版

只将 ros2_ws 目录复制到机载用户的 ~/ros2_ws。先阅读[环境依赖与首次构建](dependencies/README.md)。不要合并旧版 build、install、log 目录。源码包含 ir_swarm 和 ir_swarm_interfaces，六个节点负责收发、定位、飞控桥、决策和终端菜单。

## 机载配置

1. 在树莓派上检查 SPI、PWM、串口和设备映射。首次构建容器后，在 ~/ros2_ws 运行 ./set_drone.sh 0。每架分配不同的协议 ID，核实实际机身、板号和发射器，勿直接沿用示例登记。机身档案位于 ~/.config/ir_swarm/aircraft.json，不随代码分发。
2. 核对 src/ir_swarm/config/params.yaml。飞控默认 /dev/ttyAMA0，460800 baud。UWB 默认 /dev/ttyACM0，921600 baud。保持 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST 以隔离不同飞机。
3. 台架检查时拆桨，先核对硬件和急停条件。./start_gather_docker.sh 会使用特权容器、挂载设备并启动节点。先检查读数，不要用启动成功代替实飞验证。更新后重新执行本机配置。

## 版本核对

原发布工作空间的指纹为 7cb62b0393c0e411d84d455e08ad7a57ffac559e6326e5884fcc170649262f56。精简版排除了离线测试、旧版拷贝工具、日志和备用启动文件，移除了特定镜像与维护者身份。MAVLink 方言随包保留，校验适配层使用 Python 标准库。release.json 的 code_sha256 对应机载副本，source_code_sha256 对应完整发行源。参数与机身档案不在该源码指纹内。
