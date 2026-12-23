#!/bin/bash
# start_gather_docker.sh — Bookworm + Docker 版一键启动
# 用法: ./start_gather_docker.sh
# 首次运行会自动构建镜像（约3分钟），之后秒启

WS_DIR="$HOME/ros2_ws"
IMAGE_NAME="ir-swarm"
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
# 机身登记在宿主机用户目录，整包更新不会覆盖。IR_RUN 可用于多机共用实验编号。
IR_AIRCRAFT_JSON=""
if [ -r "$HOME/.config/ir_swarm/aircraft.json" ]; then
    IR_AIRCRAFT_JSON=$(cat "$HOME/.config/ir_swarm/aircraft.json")
fi
export IR_AIRCRAFT_JSON

# ═════════════════════════════════════════════════════
# 1. 构建镜像（只在首次或代码变更后执行）
# ═════════════════════════════════════════════════════
if ! docker images -q $IMAGE_NAME | grep -q . || [ "$1" = "--build" ]; then
    echo "═══ 构建镜像（首次约3分钟）═══"
    docker build -t $IMAGE_NAME - << 'DOCKERFILE'
FROM ros:jazzy-ros-base

RUN apt update && apt install -y \
    python3-pip \
    python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

RUN pip install --no-cache-dir --break-system-packages \
        lgpio spidev pyserial

WORKDIR /workspace
DOCKERFILE
    echo "═══ 镜像构建完成 ═══"
fi

# ═════════════════════════════════════════════════════
# 2. 编译工作空间（只在 install 不存在时执行）
# ═════════════════════════════════════════════════════
if [ ! -f "$WS_DIR/install/setup.bash" ]; then
    echo "═══ 编译工作空间 ═══"
    docker run --rm \
        -v "$WS_DIR:/workspace" \
        $IMAGE_NAME \
        bash -c "source /opt/ros/jazzy/setup.bash && cd /workspace && colcon build --symlink-install"
fi

# ═════════════════════════════════════════════════════
# 3. 确保 PWM 权限（宿主机执行；缺失时自动从工作区安装——全新飞机零依赖）
# ═════════════════════════════════════════════════════
if [ ! -f /usr/local/bin/ir_pwm_setup.sh ] && [ -f "$WS_DIR/ir_pwm_setup.sh" ]; then
    sudo cp "$WS_DIR/ir_pwm_setup.sh" /usr/local/bin/ir_pwm_setup.sh
    sudo chmod +x /usr/local/bin/ir_pwm_setup.sh
    echo "═══ 已安装 ir_pwm_setup.sh → /usr/local/bin ═══"
fi
sudo /usr/local/bin/ir_pwm_setup.sh 2>/dev/null

# ═════════════════════════════════════════════════════
# 4. 启动全系统（硬件映射 + 交互菜单）
# ═════════════════════════════════════════════════════
PANEL=0
if [[ -t 0 && -t 1 && "$TERM" != dumb && " $* " != *" --plain "* ]]; then
    PANEL=1
fi
echo "红外聚集  |  正在启动节点与校准底噪，请等待命令提示…"

# ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST：DDS 只走本机回环，禁止 WiFi 组播。
# （Jazzy 写法；旧变量 ROS_LOCALHOST_ONLY 已弃用，会刷一屏黄色警告）
# 不设的后果（README 红线）：多机同 WiFi 时话题互串——一架按 g 全部启动、
# 按 a 全部解锁（飞行事故），且拖慢系统。
docker run -it --rm \
    --network host \
    --privileged \
    -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    -e IR_PANEL="$PANEL" \
    -e IR_AIRCRAFT_JSON -e IR_RUN -e IR_WORKSPACE=/workspace \
    -e NO_COLOR \
    -v "$WS_DIR:/workspace" \
    -v /dev:/dev \
    -v /sys:/sys \
    -w /workspace \
    $IMAGE_NAME \
    bash -c "
        source /opt/ros/jazzy/setup.bash
        source install/setup.bash

        # 前台独占 TTY。旧安装缺少面板模块或日志目录不可写时沿用滚动输出。
        if [ \"\$IR_PANEL\" = 1 ] && [ -t 0 ] && [ -t 1 ] &&
           python3 -c 'from ir_swarm.console import run_panel' &&
           mkdir -p runs && log=runs/console_\$(date +%Y%m%d_%H%M%S)_\$\$.log && touch \"\$log\"; then
            export IR_CONSOLE_LOG=\"\$log\"
            echo \"后台输出  \$log\"
            PYTHONUNBUFFERED=1 ros2 launch ir_swarm gather.launch.py >> \"\$log\" 2>&1 &
        else
            ros2 launch ir_swarm gather.launch.py &
        fi
        LAUNCH_PID=\$!
        sleep 5
        if ! kill -0 \$LAUNCH_PID 2>/dev/null; then
            echo '启动失败，节点进程已退出'
            if [ -n \"\$IR_CONSOLE_LOG\" ]; then tail -n 15 \"\$IR_CONSOLE_LOG\"; fi
            exit 1
        fi

        # 交互菜单（前台）
        IR_LAUNCH_PID=\$LAUNCH_PID ros2 run ir_swarm cmd_menu

        # 用户退出后清理
        kill \$LAUNCH_PID 2>/dev/null
        sleep 1
        pkill -f ir_tx_node 2>/dev/null
        pkill -f ir_rx_node 2>/dev/null
        pkill -f uwb_reader 2>/dev/null
        pkill -f mavlink_bridge 2>/dev/null
        pkill -f gather_behavior 2>/dev/null
        echo '系统已停止'
    "
