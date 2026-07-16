#!/usr/bin/env bash
# Launch the C-zone mission and preserve the complete terminal output.

set -o pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SETUP_FILE="${SCRIPT_DIR}/devel/setup.bash"
LOG_DIR="${C_ZONE_FLIGHT_LOG_DIR:-${SCRIPT_DIR}/flight_logs}"

if [[ ! -f "${SETUP_FILE}" ]]; then
  echo "ERROR: 找不到 ${SETUP_FILE}，请先编译工作空间。" >&2
  exit 1
fi

source "${SETUP_FILE}"
set -u
mkdir -p "${LOG_DIR}"

timestamp="$(date +%Y%m%d_%H%M%S)"
log_file="${LOG_DIR}/c_zone_terminal_${timestamp}.log"

echo "C 区任务即将启动"
echo "终端日志: ${log_file}"
echo "roslaunch 参数: ${*:-<默认参数>}"

roslaunch ego_bringup c_zone_forest_mission.launch "$@" 2>&1 \
  | tee "${log_file}"
pipeline_status=("${PIPESTATUS[@]}")
launch_status=${pipeline_status[0]}
tee_status=${pipeline_status[1]}

echo "终端日志已保存: ${log_file}"
if (( tee_status != 0 )); then
  echo "ERROR: tee 写入日志失败，退出码 ${tee_status}。" >&2
  (( launch_status == 0 )) && launch_status=${tee_status}
else
  ln -sfn "$(basename "${log_file}")" "${LOG_DIR}/latest.log"
fi
exit "${launch_status}"
