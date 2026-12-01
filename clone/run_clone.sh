#!/bin/bash
# The robot clone, end to end: the simulator bridge on the laptop, then inside the clone (ARM Raspbian under QEMU)
# the robot's own ROS master, REST server (port 9090), move state machine and gait generator, and the fake hal that
# drives the simulator. Afterwards the GUI talks to the clone as if it were the robot:
#     python3 scripts/web_gui.py --ip 127.0.0.1 --mode robot
# or any YanAPI/REST client at http://127.0.0.1:9090/v1/.  Ctrl-C stops everything.
#     clone/run_clone.sh            # headless simulator
#     clone/run_clone.sh --viewer   # with the MuJoCo window (also --fixed)
set -e
HERE="$(cd "$(dirname "$0")/.." && pwd)"
LOG="${CLONE_LOG_DIR:-/tmp/yanshee_clone}"; mkdir -p "$LOG"; export CLONE_LOG_DIR="$LOG"
python3 "$HERE/clone/sim_bridge.py" "$@" > "$LOG/clone_bridge.log" 2>&1 &
BRIDGE=$!
trap 'kill $BRIDGE 2>/dev/null; wait $BRIDGE 2>/dev/null; echo "clone stopped"' EXIT INT TERM
for i in $(seq 1 40); do grep -q "listening" "$LOG/clone_bridge.log" 2>/dev/null && break; sleep 0.5; done
grep -q "listening" "$LOG/clone_bridge.log" || { echo "the simulator bridge did not start:"; cat "$LOG/clone_bridge.log"; exit 1; }
echo "simulator bridge up (log $LOG/clone_bridge.log); starting the robot's nodes in the clone ..."
exec "$HERE/clone/enter_clone.sh" bash -c '
  roslaunch /tmp/clone/yanshee_clone.launch > /tmp/log/clone_launch.log 2>&1 &
  for i in $(seq 1 60); do rosservice list 2>/dev/null | grep -q "^/operation_cmd$" && break; sleep 1; done
  echo "robot nodes up: $(rosnode list 2>/dev/null | tr "\n" " ")"
  echo "REST server: http://127.0.0.1:9090/v1/  (battery: curl -s http://127.0.0.1:9090/v1/devices/battery)"
  exec python2 -u /tmp/clone/fake_hal.py'
