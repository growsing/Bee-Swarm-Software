# 机体系相对位置目标，与 datalink.set_pose(dx, dy, d_alt, d_yaw) 参数一一对应
# gather_behavior 发布，mavlink_bridge 订阅
float64 dx      # 前向位移 m
float64 dy      # 右向位移 m
float64 d_alt   # 高度变化 m
float64 d_yaw   # 偏航角变化 rad
