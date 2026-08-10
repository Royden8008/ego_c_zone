#!/usr/bin/env bash
set -euo pipefail

if [[ $# -lt 4 || $# -gt 5 ]]; then
  echo "Usage: $0 MAP.pcd MAP.metadata.yaml MAP_ID ORIGIN_DESCRIPTION [FRAME_ID]" >&2
  exit 2
fi

MAP_PATH="$1"
METADATA_PATH="$2"
MAP_ID="$3"
ORIGIN_DESCRIPTION="$4"
FRAME_ID="${5:-map}"

if [[ ! -f "$MAP_PATH" ]]; then
  echo "Map file does not exist: $MAP_PATH" >&2
  exit 1
fi
if [[ -e "$METADATA_PATH" ]]; then
  echo "Refusing to overwrite existing metadata: $METADATA_PATH" >&2
  exit 1
fi
if [[ -z "$MAP_ID" || -z "$ORIGIN_DESCRIPTION" || -z "$FRAME_ID" ]]; then
  echo "MAP_ID, ORIGIN_DESCRIPTION, and FRAME_ID must not be empty" >&2
  exit 1
fi

PCD_SHA256="$(sha256sum "$MAP_PATH" | awk '{print $1}')"
yaml_quote() {
  local value="${1//\'/\'\'}"
  printf "'%s'" "$value"
}

printf '%s\n' \
  "schema_version: 1" \
  "map_id: $(yaml_quote "$MAP_ID")" \
  "pcd_sha256: $PCD_SHA256" \
  "frame_id: $(yaml_quote "$FRAME_ID")" \
  "units: meter" \
  "gravity_aligned: true" \
  "origin_description: $(yaml_quote "$ORIGIN_DESCRIPTION")" \
  > "$METADATA_PATH"

echo "Created map metadata: $METADATA_PATH"
echo "PCD SHA256: $PCD_SHA256"
echo "Verify gravity alignment and origin_description before using this file."
