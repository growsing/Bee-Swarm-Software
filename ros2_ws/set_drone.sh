#!/bin/bash
# set_drone.sh — 设置本机 drone_id 与协议模式（每次粘贴更新工程后必跑）
#
# 为什么需要：MobaXterm 整包粘贴会用仓库默认的 params.yaml 覆盖本机配置
# （mode 被盖回 nec、drone_id 被盖回 0），粘贴后必须重新指定本机身份。
#
# 用法: ./set_drone.sh <drone_id> [nec]
#        不填第二参 = beacon（默认模式）；切回 NEC 才需要显式给 nec
# 示例: ./set_drone.sh 1          # 123 号机，beacon（最常用）
# 首次登记默认 0=122、1=123、2=100，均为 0.2 X4。已登记的硬件优先。
# 换板或显式登记：./set_drone.sh 0 beacon 122 0.2 X4 [板号] [备注]
#        ./set_drone.sh 0 nec     # 122 号机，临时切 NEC
set -e
ID=${1:?用法: ./set_drone.sh <drone_id> [nec]（默认 beacon）}
MODE=${2:-beacon}
Y="$HOME/ros2_ws/src/ir_swarm/config/params.yaml"
BAK="$Y.bak"

cp "$Y" "$BAK"

# 自愈：旧版脚本的 sed 丢了行首缩进（mode/drone_id 顶格 → yaml 结构破坏，
# 节点启动报 "Cannot have a value before ros__parameters"），先修回来
sed -i "s/^mode:/    mode:/; s/^drone_id:/    drone_id:/" "$Y"

# 保留行首缩进替换（\1 捕获缩进，勿丢）
sed -i "s/^\([[:space:]]*\)drone_id:.*/\1drone_id: ${ID}/" "$Y"
sed -i "s/^\([[:space:]]*\)mode:.*/\1mode: ${MODE}/" "$Y"

# 校验：两个键必须仍带缩进（位于 ir_tx.ros__parameters 之下），失败则还原备份
if ! grep -qE "^[[:space:]]+mode:[[:space:]]*${MODE}([[:space:]]|$)" "$Y" || \
   ! grep -qE "^[[:space:]]+drone_id:[[:space:]]*${ID}([[:space:]]|$)" "$Y"; then
    cp "$BAK" "$Y"
    echo "!!! 校验失败，已还原 $BAK（请检查 params.yaml 结构）" >&2
    exit 1
fi

echo "═══ 已写入 $Y ═══"
grep -nE "^[[:space:]]*(drone_id|mode):" "$Y"

# 顺带补回 SFTP 粘贴丢失的执行权限
chmod +x "$HOME"/ros2_ws/*.sh 2>/dev/null || true

# 同步安装目录（launch 从 install 读 params），并做 ROS 侧 yaml 解析校验
docker run --rm -v "$HOME/ros2_ws:/workspace" ir-swarm \
    bash -c "source /opt/ros/jazzy/setup.bash && cd /workspace && colcon build --symlink-install \
             && python3 -c \"import yaml; yaml.safe_load(open('install/ir_swarm/share/ir_swarm/config/params.yaml'))\"" \
    >/dev/null
echo "═══ 编译+校验完成，./start_gather_docker.sh 重启后生效 ═══"
python3 "$HOME/ros2_ws/src/ir_swarm/ir_swarm/experiment.py" "$ID" "${@:3}"
