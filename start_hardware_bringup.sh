#!/usr/bin/env bash
# =============================================================
# 硬件与定位链路一键启动（机载电脑用）
#   Livox MID360 -> FAST-LIO -> MAVROS/PX4 -> 可切换定位桥
# 注意：本脚本只起【硬件+定位层】，不含 ego_planner / px4ctrl / 比赛任务，
#       默认 px4_input_mode:=legacy，保持原预编译 vision_pose 桥行为。
#       规划与控制请用各自的脚本/launch 另起。
# =============================================================
set -euo pipefail

# --- 叠加各依赖工作空间（--extend 保证互不覆盖；这些包分散在多个 ws）---
source /opt/ros/noetic/setup.bash
source /home/cwkj/ws_livox/devel/setup.bash       --extend   # livox_ros_driver2
source /home/cwkj/fast_lio2_ws/devel/setup.bash   --extend   # fast_lio
source /home/cwkj/cwkj_ws/devel/setup.bash        --extend   # robot_bringup, lidar_to_mavros
source /home/cwkj/competition_ws/devel/setup.bash --extend   # ring_gate_controller

# --- 兜底：即使某个 setup.bash 未正确链接，也能保证搜索路径完整 ---
export ROS_PACKAGE_PATH=/home/cwkj/ws_livox/src:/home/cwkj/fast_lio2_ws/src/FAST_LIO:/home/cwkj/cwkj_ws/src:/home/cwkj/competition_ws/src:${ROS_PACKAGE_PATH:-}
export CMAKE_PREFIX_PATH=/home/cwkj/ws_livox/devel:/home/cwkj/fast_lio2_ws/devel:/home/cwkj/cwkj_ws/devel:/home/cwkj/competition_ws/devel:/opt/ros/noetic:${CMAKE_PREFIX_PATH:-}

# --- 预检 1：5 个包是否都可解析 ---
for pkg in livox_ros_driver2 fast_lio robot_bringup lidar_to_mavros ring_gate_controller; do
  if ! rospack find "$pkg" >/dev/null 2>&1; then
    echo "ERROR: ROS package not found: $pkg" >&2
    exit 1
  fi
done

# --- 预检 2：lidar_to_mavros 节点可执行 ---
# 该包的 add_executable 被注释，运行时用的是包内预编译二进制 lib/lidar_to_mavros，
# 若被清理或丢了执行权限，launch 会在运行中途才失败，这里提前拦截。
if ! python3 -c "import roslib.packages as p, sys; sys.exit(0 if p.find_node('lidar_to_mavros','lidar_to_mavros') else 1)" 2>/dev/null; then
  echo "ERROR: 找不到 lidar_to_mavros 可执行节点" >&2
  echo "       请检查 $(rospack find lidar_to_mavros 2>/dev/null)/lib/lidar_to_mavros 是否存在且有 +x" >&2
  echo "       修复：chmod +x \"\$(rospack find lidar_to_mavros)/lib/lidar_to_mavros\"" >&2
  exit 1
fi

exec roslaunch ring_gate_controller hardware_bringup.launch "$@"
