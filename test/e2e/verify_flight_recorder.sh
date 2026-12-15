#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/lib/host_test_common.sh"
work=$(mktemp -d /tmp/flight-e2e-XXXXXX)
echo "Flight directory: $work"
cat >"$work/overlay.yaml" <<EOF
runtime:
  flight_recorder:
    enabled: true
    capacity: 2048
    post_trigger_frames: 150
    output_dir: "$work"
EOF
start_controller robot:=piper overlay:="$work/overlay.yaml" backend:=mock
/usr/bin/python3 "$lib_dir/flight_recorder_check.py" "$work"
stop_controller
