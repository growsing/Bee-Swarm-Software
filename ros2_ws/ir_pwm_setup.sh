#!/bin/bash
# ir_pwm_setup.sh — 红外收发硬件 overlay 一次性设置（全新飞机自足脚本）
# 作用：① 确保 PWM + SPI overlay 开启（config.txt，改动需重启一次生效）
#       ② 导出 pwmchip0/pwm0 并放开权限（供 Docker 容器/本机直用）
#       （2026-11-11 补 SPI：100 号返修电脑漏开 SPI，ir_rx 报
#         FileNotFoundError /dev/spidev0.0 崩溃——与 PWM 同类坑）
# 用法：sudo bash ir_pwm_setup.sh
#       start_gather_docker.sh 首次运行会自动把本脚本安装到 /usr/local/bin 并调用，
#       全新飞机无需从其他机器拷贝任何文件。
set -u

CFG=/boot/firmware/config.txt
[ -f "$CFG" ] || CFG=/boot/config.txt

changed=0
if ! grep -qE '^[[:space:]]*dtparam[[:space:]]*=[[:space:]]*pwm[[:space:]]*=[[:space:]]*on' "$CFG"; then
    echo 'dtparam=pwm=on' >> "$CFG"
    echo "[ir_hw] 已在 $CFG 追加 dtparam=pwm=on"
    changed=1
fi
if ! grep -qE '^[[:space:]]*dtparam[[:space:]]*=[[:space:]]*spi[[:space:]]*=[[:space:]]*on' "$CFG"; then
    echo 'dtparam=spi=on' >> "$CFG"
    echo "[ir_hw] 已在 $CFG 追加 dtparam=spi=on"
    changed=1
fi

CH=/sys/class/pwm/pwmchip0
if [ -d "$CH" ]; then
    [ -d "$CH/pwm0" ] || echo 0 > "$CH/export" 2>/dev/null
    chmod 664 "$CH/export" "$CH/unexport" 2>/dev/null
    [ -d "$CH/pwm0" ] && chmod 664 "$CH"/pwm0/* 2>/dev/null
    echo "[ir_hw] pwmchip0/pwm0 就绪"
else
    echo "[ir_hw] 警告: 未找到 /sys/class/pwm/pwmchip0" >&2
    [ $changed -eq 1 ] && echo "[ir_hw] 刚启用了 PWM overlay，请重启本机后再运行一次确认" >&2
fi
exit 0
