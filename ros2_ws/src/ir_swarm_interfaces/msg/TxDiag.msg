# 红外发射/TDMA 诊断（10 Hz）
# ir_tx 发布，gather_behavior 写入 CSV。
# 目的：判断断联是否与相位有关——
#   steps 在无帧期间增长 → 聋区自解在反复尝试（相位一直没对上）
#   peers_visible=0 但 rx 侧 n_peer>0 → 相位/萤火虫记录的写入路径有问题
std_msgs/Header header

uint32 total_frames     # 累计发射帧数
uint32 total_steps      # 累计聋区相位步进次数（🎲）
uint32 peers_visible    # 最近 2 s 内可见对端数（0~slots-1）
float64 last_delta_ms   # 最近一次相位残差 ms（0=未同步过）
float32 cycle_ms        # TDMA 周期 ms
uint32 slots            # 时槽数

# 同步观测按计算顺序批量传递。五个数组等长，空批次不重复旧值。
int32 last_delta_peer_id   # last_delta_ms 的来源，当前启用周期尚无样本时为 -1
float64 phase_start_s      # 本次启用时刻（本机单调秒），用于识别旧样本
uint64 phase_total         # 本次进程累计观测数，含因队列满而未发出的观测
uint32[] phase_peer_ids
float64[] phase_beacon_s   # 帧头时刻，来自 peer_read
float64[] phase_scan_s     # 本轮同步扫描时刻（本机单调秒）
float64[] phase_delta_ms   # 有符号残差，修正前、折叠后
float64[] phase_gain       # 实际使用的增益，0 表示该次未采用
