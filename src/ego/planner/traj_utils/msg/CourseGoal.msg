std_msgs/Header header

# 航段编号必须是独立字段。ROS 发布 PoseStamped 时会重写 header.seq。
uint64 generation
uint64 goal_id

# EGO world/camera_init 坐标系中的局部目标。
float64 x
float64 y
float64 z
float64 yaw

# stop 航点以零速度、零加速度结束；pass_through 使用给定穿越速度。
bool stop_at_goal
float64 terminal_velocity_x
float64 terminal_velocity_y
float64 terminal_velocity_z

# 穿门/穿圈航段可固定使用航点记录的 yaw，避免继承上一条轨迹的旧航向。
bool hold_yaw

# pass_through 可把当前点作为必须经过的中间点，并以前方航点作为真正规划终点。
bool has_lookahead
float64 lookahead_x
float64 lookahead_y
float64 lookahead_z
bool lookahead_stop_at_goal
float64 lookahead_terminal_velocity_x
float64 lookahead_terminal_velocity_y
float64 lookahead_terminal_velocity_z
float64 pass_through_tolerance
