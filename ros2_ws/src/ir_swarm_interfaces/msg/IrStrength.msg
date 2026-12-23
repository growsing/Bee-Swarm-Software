# 周期性四通道红外强度（后台连续采样 + 自适应底噪）
# ir_rx 发布，gather_behavior / 调试工具订阅
std_msgs/Header header

float64[4] channels     # 原始 ADC 读数
float64[4] signals      # 扣底噪后信号值
float64[4] noise_floor  # 各通道自适应底噪估计
float64 modulus         # 当前信号模长
