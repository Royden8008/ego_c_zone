int32 drone_id

int32 order
int64 traj_id
time start_time

float64[] knots
geometry_msgs/Point[] pos_pts

float64[] yaw_pts
float64 yaw_dt

# 完整赛道穿门/穿圈时可固定航向；普通 EGO 轨迹保持自动朝向。
bool use_fixed_yaw
float64 fixed_yaw
