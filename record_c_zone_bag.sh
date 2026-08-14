#!/usr/bin/env bash
# Record the sensor, planner, and flight topics needed to review a C-zone run.

set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SETUP_FILE="${SCRIPT_DIR}/devel/setup.bash"

usage() {
  cat <<'EOF'
用法:
  ./record_c_zone_bag.sh [--raw] [--output-dir 目录]

选项:
  --raw              额外录制 /livox/lidar 和 /livox/imu，文件会明显增大
  --output-dir DIR   保存目录，默认是工作空间内的 rosbags 目录
  -h, --help         显示帮助

建议顺序:
  1. 启动 start_hardware_bringup.sh
  2. 启动本录包脚本
  3. 启动 c_zone_forest_mission.launch
  4. 飞行结束后在本终端按 Ctrl+C
EOF
}

include_raw=false
output_dir="${C_ZONE_BAG_DIR:-${SCRIPT_DIR}/rosbags}"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --raw)
      include_raw=true
      shift
      ;;
    --output-dir)
      if [[ $# -lt 2 ]]; then
        echo "ERROR: --output-dir 后需要目录。" >&2
        exit 2
      fi
      output_dir="$2"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "ERROR: 未知参数: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

if [[ ! -f "${SETUP_FILE}" ]]; then
  echo "ERROR: 找不到 ${SETUP_FILE}" >&2
  echo "请先编译 /home/cwkj/ego_ws_liuxin。" >&2
  exit 1
fi

# Parse our arguments first so catkin setup does not receive them.
# ROS setup scripts are not guaranteed to be nounset-safe.
source "${SETUP_FILE}"
set -u

if ! command -v rosbag >/dev/null 2>&1; then
  echo "ERROR: 找不到 rosbag 命令。" >&2
  exit 1
fi

if ! rosnode list >/dev/null 2>&1; then
  echo "ERROR: ROS master 未运行，请先启动 start_hardware_bringup.sh。" >&2
  exit 1
fi

required_topics=(
  /Odometry
  /Odometry_velocity_valid
  /cloud_registered
  /cloud_registered_body
  /mavros/local_position/odom
)

if [[ "${include_raw}" == true ]]; then
  required_topics+=(/livox/lidar /livox/imu)
fi

for topic in "${required_topics[@]}"; do
  if ! rostopic type "${topic}" >/dev/null 2>&1; then
    echo "ERROR: 当前没有检测到 ${topic}，请先确认硬件和 FAST-LIO 正常。" >&2
    exit 1
  fi
done

topics=(
  /Odometry
  /Odometry_velocity_valid
  /cloud_registered
  /cloud_registered_body
  /mavros/local_position/odom
  /mavros/local_position/pose
  /mavros/local_position/velocity_local
  /mavros/vision_pose/pose
  /mavros/odometry/in
  /mavros/odometry/out
  /mavros/estimator_status
  /mavros/imu/data
  /mavros/state
  /mavros/setpoint_raw/local
  /move_base_simple/goal
  /course_mission/goal
  /position_cmd
  /drone_0_planning/bspline
  /drone_0_planning/stop
  /drone_0_ego_planner_node/goal_point
  /drone_0_ego_planner_node/global_list
  /drone_0_ego_planner_node/init_list
  /drone_0_ego_planner_node/optimal_list
  /drone_0_ego_planner_node/a_star_list
  /drone_0_ego_planner_node/grid_map/occupancy
  /drone_0_ego_planner_node/grid_map/occupancy_inflate
  /c_zone_mission_manager/state
  /c_zone_mission_manager/done
  /c_zone_mission_manager/failed
  /position_cmd_adapter/active
  /position_cmd_adapter/holding
  /position_cmd_adapter/fault
  /position_cmd_adapter/force_hold
  /fast_lio_mavros_bridge/status
  /fast_lio_mavros_bridge/vision_pose_candidate
  /fast_lio_mavros_bridge/odometry_candidate
  /c_zone_tracking_monitor/diagnostics
  /global_localization/status
  /global_localization/raw_pose
  /global_localization/accepted_pose
  /global_localization/accepted_transform
  /global_localization/global_pose
  /global_localization/map_to_camera_init_candidate
  /global_localization/ground_truth_marker
  /course_mission_manager/state
  /course_mission_manager/current_waypoint
  /course_mission_manager/done
  /course_mission_manager/failed
  /course_mission/flight_height_corridor
  /course_mission/flight_height_corridor_applied
  /course_mission/goal_trajectory_ack
  /position_cmd_adapter/executing_goal
  /course_mission/recognition_trigger
  /course_mission/recognition_result
  /course_mission/recognition_ready
  /course_mission/recognition_status
  /body_frame/path
  /path
  /diagnostics
  /tf
  /tf_static
  /rosout
)

if [[ "${include_raw}" == true ]]; then
  topics+=(/livox/lidar /livox/imu)
fi

mkdir -p "${output_dir}"
timestamp="$(date +%Y%m%d_%H%M%S)"
bag_path="${output_dir}/c_zone_${timestamp}.bag"

echo "C 区录包即将开始"
echo "保存位置: ${bag_path}"
echo "原始 Mid360 数据: ${include_raw}"
echo "请在另一个终端启动 C 区任务或完整赛道任务。"
echo "飞行结束后按 Ctrl+C 停止并写完 bag 索引。"

exec rosbag record \
  --lz4 \
  --min-space=2G \
  -O "${bag_path}" \
  "${topics[@]}"
