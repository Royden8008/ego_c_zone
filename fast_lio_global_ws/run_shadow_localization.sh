#!/usr/bin/env bash
set -euo pipefail

if [[ $# -lt 3 || $# -gt 4 ]]; then
  echo "Usage: $0 MAP.pcd MAP.metadata.yaml EXPECTED_MAP_ID [config.yaml]" >&2
  exit 2
fi

MAP_PATH="$1"
MAP_METADATA_PATH="$2"
EXPECTED_MAP_ID="$3"
CONFIG_PATH="${4:-/home/cwkj/fast_lio_global_ws/src/fast_lio_global_localization/config/competition_map.yaml}"

if [[ ! -f "$MAP_PATH" ]]; then
  echo "Map file does not exist: $MAP_PATH" >&2
  exit 1
fi
if [[ ! -f "$MAP_METADATA_PATH" ]]; then
  echo "Map metadata file does not exist: $MAP_METADATA_PATH" >&2
  exit 1
fi
if [[ ! -f "$CONFIG_PATH" ]]; then
  echo "Config file does not exist: $CONFIG_PATH" >&2
  exit 1
fi
if [[ -z "$EXPECTED_MAP_ID" ]]; then
  echo "EXPECTED_MAP_ID must not be empty" >&2
  exit 1
fi

source /opt/ros/noetic/setup.bash
source /home/cwkj/fast_lio_global_ws/devel/setup.bash

exec roslaunch fast_lio_global_localization shadow_localization.launch \
  map_path:="$MAP_PATH" \
  map_metadata_path:="$MAP_METADATA_PATH" \
  expected_map_id:="$EXPECTED_MAP_ID" \
  config:="$CONFIG_PATH"
