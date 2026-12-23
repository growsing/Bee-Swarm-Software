# 红外接收链路诊断（1 Hz 增量统计）
# ir_rx 发布，gather_behavior 写入 CSV。
# 目的：让日志本身能区分三种断联假设——
#   n_headers=0            → 没检测到任何帧头（对端未发 / 光没到 / 前端失效）
#   n_headers>0 且 n_invalid 高 → 有光进来但解码不出（时序/误码/干扰）
#   n_self>0 且 n_peer=0   → 只收到自己的回波（相位错 / 对端被聋区盖住）
#   thread_age_ms 很大      → 接收线程卡死（不是通信问题）
std_msgs/Header header

# ---- 1 秒窗口内的增量计数 ----
uint32 n_headers        # 检测到的帧头次数（GPIO 低电平进入，含盲窗内被跳过的）
uint32 n_read           # 实际进入读帧的次数（= n_headers - n_blind_skip）
uint32 n_peer           # 解出的同类帧（非自收、校验通过）
uint32 n_self           # 解出的自收帧（时间窗与自家发射重叠）
uint32 n_invalid        # 解码失败（既非 NEC 也非 beacon：有边沿但引导码对不上）
uint32 n_partial        # 残帧（引导码对但数据位不足）
uint32 n_blind_skip     # 盲窗内跳过、未读的帧头数

# ---- 窗口/瞬时状态 ----
float32 blind_duty      # 本窗口盲窗占空比 0~1（发射聋区占比）
uint32 queue_depth      # 当前待解码帧队列深度（持续增长=解码跟不上）
float32 thread_age_ms   # 接收线程最近一次活动距今 ms（>1000 视为卡死）
