#!/usr/bin/env bash
# Source the installed workspace first. Only the localhost UDP fixture is used.
set -eo pipefail
source "$(dirname "$0")/e2e/lib/host_test_common.sh"
fixture="$test_dir/fixtures/real_udp_loopback"
root=$(realpath -m "${1:-/tmp/unistackbot_p28a_work}")
mkdir -p "$root"
run=$(mktemp -d "$root/timing.XXXXXX")
echo "Artifacts $run"
for mode in async_worker inline_rt; do
  work="$run/$mode"
  mkdir "$work"
  read -r peer bind < <(python3 -c 'import socket
with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as a, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as b:
    for s in (a, b):
        s.bind(("127.0.0.1", 0))
    print(a.getsockname()[1], b.getsockname()[1])')
  cat >"$work/ports.yaml" <<EOF_PORTS
runtime:
  execution_mode: $mode
  update_rate_hz: 500
  flight_recorder:
    enabled: true
    capacity: 2048
    post_trigger_frames: 0
    output_dir: "$work"
hardware:
  buses:
    loopback:
      rate_hz: 500
      connection:
        peer_port: $peer
        bind_port: $bind
EOF_PORTS
  # Pure CMake drivers are not indexed by ros2 pkg.
  IFS=: read -ra prefixes <<< "${CMAKE_PREFIX_PATH:-}"
  daemon=
  for prefix in "${prefixes[@]}"; do
    if [[ -x "$prefix/lib/unistackbot_udp_board/fake_board_daemon" ]]; then
      daemon="$prefix/lib/unistackbot_udp_board/fake_board_daemon"
      break
    fi
  done
  [[ -n $daemon ]] || { echo "fake_board_daemon missing from CMAKE_PREFIX_PATH" >&2; exit 1; }
  "$daemon" "$peer" >"$work/daemon.log" 2>&1 &
  daemon_pid=$!
  cleanup_daemon() {
    kill -TERM "$daemon_pid" 2>/dev/null || true
    # Wake recvfrom after SIGTERM so the daemon can exit.
    python3 -c 'import socket, sys
with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
    s.sendto(b"x", ("127.0.0.1", int(sys.argv[1])))' "$peer"
    wait "$daemon_pid" || true
  }
  trap cleanup_daemon EXIT
  for _ in {1..100}; do
    [[ -s "$work/daemon.log" ]] && break
    sleep .02
  done
  kill -0 "$daemon_pid"
  start_controller config:="$fixture/v2/robot.yaml" overlay:="$work/ports.yaml" backend:=real
  trap 'stop_controller || true; cleanup_daemon' EXIT
  /usr/bin/python3 "$test_dir/bench/timing_baseline.py" capture "$work"
  result=0
  stop_controller || result=$?
  cleanup_daemon
  cp "$host_log" "$work/controller.log"
  if ((result)); then exit "$result"; fi
done
/usr/bin/python3 "$test_dir/bench/timing_baseline.py" report "$run" | tee "$run/baseline_500hz.md"
cp "$run/baseline_500hz.md" "$root/"
