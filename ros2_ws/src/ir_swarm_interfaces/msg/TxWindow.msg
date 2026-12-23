# ir_tx 的发射时间窗（CLOCK_MONOTONIC 秒，跨进程可比）
# ir_rx 用于自收帧判定：接收区间与任一发射窗重叠 → is_self
float64 start
float64 end
