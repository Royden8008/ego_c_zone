#!/usr/bin/env bash
# Launch the map-waypoint mission and preserve the complete terminal output.

set -euo pipefail

if [[ $# -lt 5 ]]; then
  echo "Usage: $0 MAP.pcd MAP.metadata.yaml MAP_ID GLOBAL_CONFIG.yaml WAYPOINTS.yaml [roslaunch args...]" >&2
  exit 2
fi

MAP_PATH="$1"
MAP_METADATA_PATH="$2"
MAP_ID="$3"
GLOBAL_CONFIG="$4"
WAYPOINTS_FILE="$5"
shift 5

control_approved=false
for launch_arg in "$@"; do
  if [[ "$launch_arg" == "control_approved:=true" ]]; then
    control_approved=true
    break
  fi
done
if [[ "$control_approved" != true ]]; then
  echo "ERROR: formal course control requires the explicit argument control_approved:=true" >&2
  exit 2
fi

for path in "$MAP_PATH" "$MAP_METADATA_PATH" "$GLOBAL_CONFIG" "$WAYPOINTS_FILE"; do
  if [[ ! -f "$path" ]]; then
    echo "ERROR: file does not exist: $path" >&2
    exit 1
  fi
done

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOG_DIR="${COURSE_FLIGHT_LOG_DIR:-${SCRIPT_DIR}/flight_logs}"

source /opt/ros/noetic/setup.bash
source /home/cwkj/fast_lio_global_ws/devel/setup.bash --extend
source "${SCRIPT_DIR}/devel/setup.bash" --extend

mkdir -p "$LOG_DIR"
timestamp="$(date +%Y%m%d_%H%M%S)"
log_file="${LOG_DIR}/full_course_terminal_${timestamp}.log"

echo "完整赛道任务即将启动"
echo "地图: ${MAP_PATH}"
echo "航点: ${WAYPOINTS_FILE}"
echo "终端日志: ${log_file}"
echo "安全许可: waypoint mission_enabled=true + control_approved:=true"

set +e
roslaunch ego_bringup full_course_mission.launch \
  map_path:="$MAP_PATH" \
  map_metadata_path:="$MAP_METADATA_PATH" \
  expected_map_id:="$MAP_ID" \
  global_localization_config:="$GLOBAL_CONFIG" \
  waypoints_file:="$WAYPOINTS_FILE" \
  "$@" 2>&1 | tee "$log_file"
pipeline_status=("${PIPESTATUS[@]}")
set -e

launch_status=${pipeline_status[0]}
tee_status=${pipeline_status[1]}
if (( tee_status == 0 )); then
  ln -sfn "$(basename "$log_file")" "${LOG_DIR}/latest_full_course.log"
else
  echo "ERROR: failed to save terminal log, tee exit=${tee_status}" >&2
  (( launch_status == 0 )) && launch_status=$tee_status
fi
echo "终端日志已保存: ${log_file}"
exit "$launch_status"
