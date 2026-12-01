# clone/: the robot's own software on the laptop

README section 18 explains the clone, docs/ARCHITECTURE.md section 7 how it is built, `HAL_COVERAGE.md` what of the
servo driver the fake reproduces. The files:

| File | Runs on | What |
|---|---|---|
| `run_clone.sh` | laptop | Start everything: the simulator bridge, then inside the clone the robot's nodes and the fake hal. `--viewer` for the MuJoCo window, `--fixed`, `--stall`, `--battery N` pass to the bridge. Ctrl-C stops all. |
| `stop_clone.sh` | laptop | Stop whatever is left (the emulated ARM processes, the namespace, the bridge). |
| `enter_clone.sh [cmd]` | laptop | A shell (or one command) inside the clone: ARM Raspbian 9, ROS Kinetic sourced, `rosnode list`, `rosservice call ...`, the robot's Python 2. |
| `sim_bridge.py` | laptop | The simulator side: one `SimRobot`, a TCP server the fake hal talks to, the clone's `.hts` motions, the battery, the stall emulation, the `tip` hook. |
| `inside/fake_hal.py` | inside the clone | The servo driver's stand-in: hal's 27 services and 9 topics, the fall manager, the low-battery lockout, forwarding every command and read to the bridge. |
| `inside/yanshee_clone.launch` | inside the clone | The robot's launch files the clone runs: apollo (REST), gait, move, sysconfig, feedback. |
| `clone_robot.sh [IP]` | laptop | Copy the robot's filesystem over Wi-Fi with rsync into `../robot_clone` (resumable, 1-2 MB/s). |
| `usb_copy_on_robot.sh` | on the robot | The same onto a USB stick plugged into the robot (11 MB/s), plus the SD card's recovery and settings partition images. |
| `watch_usb_copy.sh [IP]` | laptop | Live progress of that copy. |

Logs: `/tmp/yanshee_clone/` (the bridge, the launch output, the fake hal) and the nodes' own logs in
`../robot_clone/root/.ros/log/`. Test hooks: files `battery.json`, `button`, `tip` in `/tmp/yanshee_clone/`.
