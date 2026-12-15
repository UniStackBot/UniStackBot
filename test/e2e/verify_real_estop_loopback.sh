#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/lib/host_test_common.sh"
fixture="$test_dir/fixtures/real_udp_loopback"
work=$(mktemp -d /tmp/real-udp-XXXXXX)
echo "Wire capture: $work/frames"
cp "$fixture"/*.yaml "$work/"
cmake -S "$fixture" -B "$work/build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$work/build" --target board
"$work/build/board" >"$work/frames" &
board_pid=$!
cleanup_board() {
  kill "$board_pid" 2>/dev/null || true
  wait "$board_pid" 2>/dev/null || true
}
trap cleanup_board EXIT
for _ in {1..100}; do
  [[ -s "$work/frames" ]] && break
  sleep .02
done
read -r port <"$work/frames"
local_port=$(python3 -c 'import socket
with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
    sock.bind(("", 0))
    print(sock.getsockname()[1])')
sed "s/127.0.0.1:39001:39002/127.0.0.1:$port:$local_port/" "$fixture/arm.urdf" >"$work/arm.urdf"
if [[ ${1:-} == --supervisor ]]; then
  sed -i '/<param name="bus">/a\      <param name="export_bus_state">true</param>' "$work/arm.urdf"
  echo '  supervisor: true' >>"$work/robot.yaml"
fi
start_controller config:="$work/robot.yaml" backend:=real
trap 'stop_controller || true; cleanup_board' EXIT
/usr/bin/python3 "$lib_dir/real_estop.py" "$work/frames"
if [[ ${1:-} == --supervisor ]]; then
  /usr/bin/python3 "$lib_dir/supervisor_check.py" loopback
fi
result=0
stop_controller || result=$?
cleanup_board
grep -q "admission=2 reason=13 type=0 detail=emergency stop latched" "$host_log" || { echo "No streaming rejection recorded" >&2; exit 1; }
if [[ $result != 0 || ${1:-} == --supervisor ]]; then exit "$result"; fi

# A separate real launch with pure geometry and the installed V2 board daemon.
echo "Phase 2: hardware/2 generated RobotSystem"
if grep -q '<ros2_control' "$fixture/v2/arm.urdf"; then exit 1; fi
read -r peer bind < <(python3 -c 'import socket
with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as a, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as b:
    for s in (a, b):
        s.bind(("127.0.0.1", 0))
    print(a.getsockname()[1], b.getsockname()[1])')
cat >"$work/ports.yaml" <<EOF_PORTS
hardware:
  buses:
    loopback:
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
/usr/bin/python3 "$lib_dir/real_estop.py" --daemon
result=0
stop_controller || result=$?
cleanup_daemon
cat "$work/daemon.log"
grep -q "admission=2 reason=13 type=0 detail=emergency stop latched" "$host_log"
exit "$result"
