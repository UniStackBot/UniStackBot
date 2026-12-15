#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/lib/host_test_common.sh"
work=$(mktemp -d /tmp/inline-rt-XXXXXX)
echo "Flight directory $work"
cat >"$work/overlay.yaml" <<EOF
runtime:
  execution_mode: async_worker
  inline_rt_budget_us: 1000
  inline_rt_max_consecutive_overruns: 3
  inline_rt_overrun_policy: latch_hold
  flight_recorder:
    enabled: true
    capacity: 2048
    post_trigger_frames: 100
    output_dir: "$work"
EOF
start_controller robot:=piper overlay:="$work/overlay.yaml" backend:=mock execution_mode:=inline_rt use_supervisor:=true
/usr/bin/python3 "$lib_dir/inline_rt_check.py" "$work"
stop_controller
