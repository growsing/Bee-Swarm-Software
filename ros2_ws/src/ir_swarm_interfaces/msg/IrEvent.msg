# 一次红外接收事件（NEC 帧解码结果 + 接收期间的强度统计）
# ir_rx 发布，gather_behavior 订阅
std_msgs/Header header

uint32 address          # NEC 地址字段
uint32 command          # NEC 命令字段
bool valid              # 地址/命令反码校验是否通过
bool repeat             # 是否重复码帧

string direction        # 最强通道方向（右/后/左/前）
float64 predicted_angle # 矢量合成预测角 deg（仅展示）
float64 modulus         # 四通道信号模长 sqrt(Σsignal²)
float64[4] strengths    # 扣底噪后各通道信号（帧窗口内最大值）
float64[4] raw_adc      # 各通道原始 ADC 最大值
bool is_self            # 与本机发射时间窗重叠，判定为自收帧（决策层应忽略）
