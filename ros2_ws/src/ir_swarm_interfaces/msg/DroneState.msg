# 无人机状态（来自飞控 MAVLink 解析）
# mavlink_bridge 发布
std_msgs/Header header

float64 battery_voltage   # V
float64 battery_current   # A
float64 relative_alt      # m
float64 pos_x             # m（外部定位）
float64 pos_y
float64 pos_z
float64 yaw               # rad
