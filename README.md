# yanshee_sim

A MuJoCo simulator, a ROS 2 description and sim-to-real tools for the **UBTECH Yanshee** humanoid
(17 servos, Raspberry Pi 3B + STM32, YanAPI REST on port 9090).

What you can do with it:

- **Simulate** the robot with the same servo names, angles and limits as YanAPI, so a motion file or a YanAPI
  script runs unchanged in simulation and on the robot.
- **Drive it from a web page** (laptop or tablet): walk, play built-ins and dances, pose the servos, record
  keyframes, read the IMU, speak, see through the cameras — in **Sim**, **Robot** or **Both** mode, every robot
  command passing a safety gate (limits, self-collision, speed cap, battery, gentle stops).
- **Mirror live** in either direction: the simulator copies the robot, or the robot follows the simulator.
- **Design and check motions** (pose editor, validation, self-collision sweep, free-standing physics), then run
  them on the robot slowly first.
- **Use the robot's own files**: its `.hts` motions load and play, and the sim walks with a tuned gait that
  stops without tipping over.
- **Measure what the sim still lacks** on the real robot with one command per measurement, following
  [docs/ROBOT_SESSION_PLAN.md](docs/ROBOT_SESSION_PLAN.md).

The design of the relay controller, REST client, web server and page is in
[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

![Sample motions in the simulator](docs/motions.png)

---

## Contents

1. [Quick start](#1-quick-start)
2. [Installation](#2-installation)
3. [How it works: the one rule](#3-how-it-works-the-one-rule)
4. [The web GUI](#4-the-web-gui)
5. [Command reference](#5-command-reference)
6. [Live mirroring: simulator ↔ robot](#6-live-mirroring-simulator--robot)
7. [Python API reference](#7-python-api-reference)
8. [Motion files (JSON and the robot's .hts)](#8-motion-files-json-and-the-robots-hts)
9. [Servo reference](#9-servo-reference)
10. [From simulation to the real robot](#10-from-simulation-to-the-real-robot)
11. [ROS 2](#11-ros-2)
12. [Cast a slideshow to a TV](#12-cast-a-slideshow-to-a-tv)
13. [Rebuilding the model](#13-rebuilding-the-model)
14. [Tests](#14-tests)
15. [Accuracy, limits and what the documents say](#15-accuracy-limits-and-what-the-documents-say)
16. [Troubleshooting](#16-troubleshooting)
17. [Repository layout](#17-repository-layout)
18. [The robot clone: the robot's own software on the laptop](#18-the-robot-clone-the-robots-own-software-on-the-laptop)

---

## 1. Quick start

```bash
git lfs install                                   # once per machine: the Webots source model is stored with Git LFS
git clone git@github.com:youssefhindawi-cube/yanshee-sim.git && cd yanshee-sim
pip install -r requirements.txt                   # MuJoCo >= 3.3, numpy, the web GUI's FastAPI stack

python3 scripts/web_gui.py --host 127.0.0.1       # web GUI for the simulator at http://localhost:8080/ (this machine only)
python3 scripts/web_gui.py --viewer               # same, plus the MuJoCo 3D window on this laptop; the page can be a tablet
python3 scripts/view.py --fixed                   # just look at the model, drag joints by hand (torso held in the air)
python3 scripts/play_motion.py motions/wave_right.json   # check a motion file (limits, speed, self-collision) and watch it
python3 scripts/pose_editor.py --out motions/hello.json  # build a motion keyframe by keyframe while watching it
python3 tools/tune_gait.py --check                # 3 s: how fast and how stable the sim's walk is in 11 scenarios
python3 -m pytest -q tests                        # everything (about 5 minutes, headless)
```

With the robot on the same Wi-Fi (its IP is shown in the Yanshee app); nothing extra to install:

```bash
python3 tools/find_robot.py                                 # where is the robot? scans the network for its MAC (IPv4, or IPv6 when it has no lease), checks REST and ssh
python3 tools/find_robot.py --vnc                           # ... and opens its screen in RealVNC Viewer, logged in by itself once a connection was saved (login pi)
python3 scripts/mirror.py from-robot --ip 192.168.3.13      # FIRST on new hardware: the simulator copies the robot
python3 scripts/web_gui.py --ip 192.168.3.13                # GUI connected to the robot; switch to Robot/Both in the page
python3 scripts/play_motion.py motions/wave_right.json --real --ip 192.168.3.13 --speed 0.5   # run a checked motion, slowly
python3 tools/robot_checks.py latency --ip 192.168.3.13     # REST round-trip times (first of the measurements in docs/ROBOT_SESSION_PLAN.md)
```

### The four ways to run it, and what each one tests

The GUI (`scripts/web_gui.py`) is the same program in every case; what differs is **what sits behind it** and therefore
what a test with it proves. Pick one; do not run two of them side by side and expect them to be connected (two
simulators would drift apart within seconds).

| | 1. Simulator | 2. Real robot | 3. The robot clone | 4. Fake REST robot |
|---|---|---|---|---|
| Start | `python3 scripts/web_gui.py --viewer` | `python3 scripts/web_gui.py --ip ROBOT_IP --mode robot` | Two terminals, in this order: `clone/run_clone.sh --viewer` (the robot), wait for "robot nodes up", then `python3 scripts/web_gui.py --ip 127.0.0.1 --mode robot` (the GUI); step by step in [section 18](#18-the-robot-clone-the-robots-own-software-on-the-laptop) | `python3 tests/fake_robot.py --port 9191 &`, then `python3 scripts/web_gui.py --ip 127.0.0.1:9191 --mode robot` |
| Page mode | Sim | Robot (or Both: the simulator mirrors the robot) | Robot | Robot |
| What is behind the GUI | Our Python: the relay controller drives a MuJoCo robot directly | The Yanshee over Wi-Fi: its REST server, move state machine, gait generator, hal driver, servos | UBTECH's own REST server, move state machine and gait generator, run unchanged from the robot's copied filesystem under QEMU on this laptop; our fake hal in place of the servo driver | A small Python server that answers like the robot's REST API, with no physics |
| What moves | The simulated robot, by our own code: the recorded firmware walk played back (`appwalk.py`), our get-ups, our safety gate | The real robot | The simulated robot, by the robot's own software: the real gait frames at 50 Hz, the real state machine's reset and crouch, the robot's own `.hts` motions; joint angles and IMU read back from that same simulator | Nothing: it only replies |
| Good for | Motions, poses, the GUI itself, balance and get-up work, anything that needs physics but not the firmware | The truth, with a catcher | The robot's command path (REST server, state machine, gait node) and the driver's behaviour (fall manager, low battery, limp, stall) without the hardware; our link node, GUI and tools against the real firmware's logic | GUI and controller tests with injected faults (`--battery 20`, `--refuse`, `--slow 5`), fast and deterministic |
| Cannot tell you | How the firmware behaves, real servo and IMU timing, whether it tips on the real floor | Anything without the robot in the room | Real servo/IMU timing (the simulator's delay model stands in), the robot's speed (QEMU differs), camera, voice, Bluetooth, the v2 `.layers` motions, whether it tips on the real floor | Anything about motion or physics |
| Ports used | 8080 | 8080 here, 9090 and ssh on the robot | 8080 (GUI), 9090 (the clone's REST server), 11311 (its ROS master), 17777 (the simulator bridge) | 8080, 9191 |

How to think about 3 versus 1: in the plain simulator the walking you see is our playback of frames once recorded
from the robot; in the clone the frames are produced live by the robot's own gait generator from the robot's own
command path, so a change to that path (or to our link node that drives it) is tested against the real logic. In both,
the physics is the same MuJoCo model with the same servo and IMU delay model (robot.py), so neither replaces a test
on the real floor. Section 18 describes the clone; `clone/HAL_COVERAGE.md` says exactly what of the servo driver the
fake reproduces.

If you start the GUI with `--ip 127.0.0.1` before the clone is up, it cannot reach port 9090 and starts in Sim mode
(method 1), which looks similar on the page but is not the clone: wait for `run_clone.sh` to print "robot nodes up"
first.

---

## 2. Installation

| Need | Install |
|---|---|
| Everything | `pip install -r requirements.txt` |
| Simulator (required) | `mujoco>=3.3` (the code uses the `MjSpec` editing API) and `numpy`; tested with MuJoCo 3.8, Python 3.10. |
| Web GUI | `fastapi`, `uvicorn`, `websockets`, `Pillow` (`httpx` only for the server tests). |
| Real robot | Nothing extra: `RealRobot` talks to the robot's REST API with the standard library (`yanshee_sim/rest.py`). |
| `tools/robot_checks.py inspect` | `paramiko` (ssh into the Pi). The other modes need nothing extra. |
| `RealRobot.api` (optional) | The official `YanAPI.py`, for calls the package does not wrap. Needs `requests`, `nest_asyncio`, `opencv-python` and `export YANAPI_DIR=/folder/with/YanAPI.py` (default: `../yanshee robot/yanshee/yanshee_examples/yanshee_examples/`). |
| ROS 2 (optional) | ROS 2 Humble with `robot_state_publisher`, `joint_state_publisher_gui`, `rviz2`. |
| The model source | `git lfs install` before cloning, or `git lfs pull` afterwards; only needed to *rebuild* the model (`model/` is already generated). |

All commands are run from the repository root. Headless machines: `MUJOCO_GL=egl` for rendering.

---

## 3. How it works: the one rule

> **Simulated joint angle (radians) = real servo angle (degrees) converted to radians.**

- **Joint names:** the YanAPI servo names (`RightShoulderRoll` … `NeckLR`). **Limits:** the YanAPI servo limits.
- **Units in files and code:** servo **degrees**, the exact numbers `YanAPI.set_servos_angles()` takes. Nothing is converted between simulation and hardware.
- **Why it holds:** the model is UBTECH's Webots model of Yanshee; its saved joint positions are the servo angles in radians and reproduce the official reset pose.

The simulator runs physics **in real time in a background thread**, like the robot: `set_servos_angles(..., runtime)`
returns at once while the servos move over `runtime` ms, and `time.sleep()` in your scripts means the same on both.

---

## 4. The web GUI

```bash
python3 scripts/web_gui.py                                  # simulator, served to the whole LAN on port 8080
python3 scripts/web_gui.py --host 127.0.0.1                 # this machine only (recommended when no robot is connected)
python3 scripts/web_gui.py --viewer                         # also open the MuJoCo 3D window next to the server
python3 scripts/web_gui.py --ip 192.168.3.13                # connect the robot at start, stay in Sim mode until switched
python3 scripts/web_gui.py --mode both --ip 192.168.3.13    # start relaying every command to the simulator AND the robot
python3 scripts/web_gui.py --fixed                          # hold the simulated torso in the air (arm work, no falling)
python3 scripts/web_gui.py --motions-dir ~/shows            # keep the GUI's motion files elsewhere
```

| Option | Meaning |
|---|---|
| `--host` | Listen address. Default `0.0.0.0`: **anyone on the network can drive the robot**; `127.0.0.1` keeps it local. |
| `--port` | HTTP port (default 8080). |
| `--mode sim\|robot\|both` | Starting relay mode (default `sim`); `robot`/`both` need `--ip`. |
| `--ip IP[:PORT]` | Robot to connect at start (port 9090 by default). |
| `--viewer` | Also open the MuJoCo viewer window (see below). |
| `--fixed` | Hold the simulated torso in the air. |
| `--motions-dir DIR` | Folder of the GUI's motion files (default `motions/`). |
| `--log-level` | Server log level (default `info`). |

Exit code 2 if the port is busy or `--mode robot|both` cannot reach `--ip`. Ctrl+C stops everything (activity, robot
motions, renderer, simulator) and exits.

**What the page offers.** A **Sim / Robot / Both** switch, a big **STOP** (Esc, works even while a dialog is open),
Reset, Pause/Resume of a playing built-in, and these tabs:

| Tab | Contents |
|---|---|
| **Motion control** | Walk with the D-pad or the keys (hold to walk, release to stop; speed 1–5, side steps, arm swing); under the D-pad, **Rotate** ↺/↻ (hold, or <kbd>Q</kbd>/<kbd>E</kbd>: the simulator pivots slowly, the robot plays its own turn-around motion per press) and **Get up** (after a fall, chosen by the IMU: face down the robot's own Base_GetupF then reset, on its back GetupRear; the simulator plays the same two motions; both end in the reset pose, as the Reset button does: if a leg is left splayed because its foot gripped the floor, it is stepped in, the weight on the other leg, the foot lifted 14° and swung in; if Base_GetupF leaves the hips wide it stands up wide-legged and steps in rather than dragging the planted feet together, which stall-locked both hip rolls on 2 Nov 2026) and **Free stalled servos** (robot: a servo that stalled refuses every command until it is made limp and put back to work; hold the robot first), plus two simulator-only **Tip over** buttons that push the robot over gently (front/back) so the fall detection and Get up can be tried; the robot's built-in actions grouped by category (gestures, locomotion, fight, football, get-up, dances with music, v2 layered, your motion files) with direction, speed and repeat. |
| **Servos & recorder** | 17 sliders by body part with live readback; limp/work per limb group (robot); capture keyframes with runtime and hold, edit and reorder them, preview in sim, play on the target, check report, save/load/delete motion files (JSON and `.hts`). |
| **Settings & sensors** | Volume, chest/eye LEDs, language, fall management, versions, the IMU numbers with a rolling chart (euler/gyro), add-on sensors, sim battery. |
| **Voice & vision** | TTS (the robot speaks; in sim the browser does), vision tasks with result cards (only colour detection works in sim), face entry, photo with resolution. |
| **Log** | The event stream. |

**Live view** (always visible): an MJPEG stream of the simulator from four cameras — *front*, *side*, *free* and
*head* (the robot's own point of view) — and the robot's real head camera in Robot/Both mode, plus LED indicators.

**Keys, from any tab** (not while typing in a field): arrows or <kbd>W</kbd><kbd>A</kbd><kbd>S</kbd><kbd>D</kbd> walk,
<kbd>Q</kbd>/<kbd>E</kbd> rotate, <kbd>Esc</kbd> is STOP. The same keys work in the MuJoCo window when the server runs
with `--viewer` (<kbd>X</kbd> or <kbd>Esc</kbd> there is STOP; the window must have the focus; a held key keeps the
walk alive, releasing it stops the walk within a second).

**Safety in Robot and Both mode.** Every command passes the gate: servo limits, self-collision check, a 90 °/s speed
cap (motion-file frames included), a 30 % battery floor, confirmation before limping leg servos. Walking has a
dead-man: a page that loses the server stops the robot within 1.5 s. Releasing the D-pad **decelerates** the walk
(speeds stepped down before `exit_motion_gait`), because a walk frozen at speed can tip the robot over; only STOP
exits at once. Refusals appear as toasts with their reason. The REST API behind the page is at `/api/docs`.

### Seeing the simulator while you drive it from the web page

The server owns **one** simulation. Two ways to watch it:

1. **In the page itself** — the live view streams the simulator's cameras; pick *front*, *side*, *free* or *head*
   above the video. This works from any device, tablets included.
2. **In the MuJoCo window** — start the server with `--viewer`. The 3D window opens on the machine running the
   server and shows the same physics the page controls, with the same chest and eye LEDs (colour, blink and
   breathing are painted into the shared model, so the window and the page's cameras never differ): drive from
   the tablet or with the keys in the window itself, watch (rotate, zoom, press `3` for collision shapes) on the
   laptop. Don't drag the viewer's Control sliders in this mode: the page owns the servo targets. Add `--fixed`
   to hold the torso in the air while you work on the arms.

`scripts/view.py` is a *separate* simulation and does not follow the page. With a robot connected, the *head*
camera shows the robot's real camera in **Robot** mode (the stream URL `/api/stream/head.mjpg?source=robot|sim` forces
either); in **Both** mode the video stays the simulator's, which follows the robot's readback for what it cannot
emulate (dances, robot-only built-ins).

**Walking: AppWalk, on the robot and in the simulator.** AppWalk is how the Yanshee mobile app walks the robot
(captured from the app on 29 Oct 2026): UBTECH's onboard gait, open-loop (no IMU feedback), with arm swing, turning in
place with its TurnLeft/TurnRight motions resent while the stick is held, and stopping with an all-zero gait command.
Because that gait is open-loop, the same command sends the same servo frames every time, so in Sim mode the
simulator walks the robot's way by playing back frames recorded on the robot (`yanshee_sim/appwalk.py`,
`model/appwalk.json` built by `python3 tools/extract_appwalk.py` from the robot logs): the start, the step cycle
looped while the key is held, the firmware's stop (it finishes its step, winds down and stands up) and its
TurnLeft/TurnRight/ResetSwitch motions. Recorded (2 Nov 2026): forward, backward, left, right and three of the four
diagonals, one walk each at speed 2 (forward five); a direction the table lacks is refused in Sim mode until the
robot has walked it with the GUI connected (then rerun the tool). Every robot walk command is logged (`walk_cmd`
rows) so the tool knows the speed and direction. Measured 2 Nov 2026: the robot walks 7.4 cm/s at speed 2 (45 cm
in 6.1 s); the simulator's playback of the same frames goes 11 cm/s, so Sim mode distances are about 1.5x the
robot's. **SwayStep**, our own gait (`sim_extras.SimGait`), is
archived: on the robot (29 Oct 2026, streamed to `/hal_angles_set` over the robot link) it pitched back and forth more
every step and fell backward in 2 of 4 runs, and the simulator no longer walks with it either (1 Nov 2026)
(`docs/archive/SWAYSTEP_ON_ROBOT.md`; `YANSHEE_ALLOW_SWAY=1` re-enables it for experiments). With a robot connected (Robot or
Both mode) the simulator **mirrors** the real robot: joints from its encoders, body tilt and heading from its IMU,
physics paused; it plays on its own only motions it has a version of. A hidden **shadow simulator**
(`yanshee_sim/shadow.py`) gets the robot's own servo frames while it walks. Two logs per session, one name: the robot
logs its readings **on the robot** with its own clock (`/home/pi/yanshee_logs/robot_<session>.jsonl`: IMU, encoders,
every servo frame with the laptop's send time, hal's monitor, firmware log lines), so the Wi-Fi delay does not distort
them; the laptop logs the simulator side (`robot_dump/sim2real_<session>.jsonl`) and clock pings that line the two up.
The robot's log is copied to `robot_dump/robot_logs/` on disconnect (or `python3 tools/fetch_robot_logs.py --ip IP`);
`python3 tools/sim2real_report.py` merges them and sums up each walk and the link's delay.
A robot walk asked above speed 2 **ramps**: it starts at 2 and goes up by 1 every half second, and steps down again
before the stop (the firmware's own start at speed 5 lurched the robot onto its back 4 times in 9 on 2 Nov 2026;
ramped, 0 in 3); the simulator ramps the same way. Sim mode plays the recorded speed-5 cycle for speeds 4-5 and often tips over, where the ramped robot did not: a known model gap, so test in Sim mode at speeds 1-3. While the link is up the walk, turn and stop commands go **through it** (the robot passes them to its own REST
server: no new connection over the Wi-Fi for each), and the robot has a **watchdog**: if it hears nothing from the
laptop for 1.5 s while walking or turning (the laptop sends a heartbeat 4 times a second) it stops itself the
mobile app's way, so a Wi-Fi drop cannot leave it walking. A link that dies or goes quiet for 5 s is dropped and
opened again by itself (the page shows "link lost, reconnecting"); commands go direct meanwhile. `tools/joystick.py` is a minimal AppWalk page. Falls are counted per method in
`robot_dump/walk_stats.jsonl` (face down, on its back, on a side, with the switch just before each fall);
`python3 tools/walk_stats.py` prints the comparison. Turn on **Auto get-up** to have a real fall recovered by itself
(`yanshee_sim/recovery.py`; a robot laid down by hand is not a fall).

### No robot? Use the fake one

```bash
python3 tests/fake_robot.py --port 9191 &                   # a fake Yanshee REST server (servos, gait, motions, IMU, camera)
python3 scripts/web_gui.py --mode robot --ip 127.0.0.1:9191 # the GUI driving it; try --battery 20, --refuse, --slow 5 on the fake
```

---

## 5. Command reference

### `scripts/view.py` — look at the model

```bash
python3 scripts/view.py            # free-standing robot on the floor, physics running
python3 scripts/view.py --fixed    # torso held 10 cm in the air: move joints without falling
```

In the viewer: **Control** panel → drag a servo (radians; degrees = rad × 57.3); Ctrl + right-drag pushes the robot;
Backspace resets to the standing pose; `3` shows collision shapes (the flat box soles under the feet), `2` toggles
the visual meshes. The chest and eye LEDs are shown in their default state (blue breathing, green eyes).

### `scripts/play_motion.py` — check a motion file and play it

```bash
python3 scripts/play_motion.py motions/wave_right.json              # check, then play in the simulator with a window
python3 scripts/play_motion.py motions/squat.json --headless        # fast check only: exit 1 on a fall or self-collision
python3 scripts/play_motion.py motions/cheer.json --fixed --loop    # torso in the air, repeat until the window closes
python3 scripts/play_motion.py robot_dump/.../walk.hts              # the robot's own .hts files play too
python3 scripts/play_motion.py motions/wave_right.json --real --ip IP --speed 0.5   # on the robot, half speed, only if every check passes
```

Checks every time: servo limits and the 200–4000 ms runtime window (errors block real playback), joints faster than
300 °/s (warning), and a self-collision sweep interpolating eight steps per frame (blocks real playback). On the robot
it also needs battery ≥ 30 % and returns to the reset pose at the end or on Ctrl+C. `--yes` skips the confirmation.

### `scripts/pose_editor.py` — build a motion while watching it

```bash
python3 scripts/pose_editor.py --out motions/hello.json [--fixed]   # an existing file is loaded and extended
```

At the `pose>` prompt: `set NAME DEG [NAME DEG ...]` moves servos · `time MS` sets the runtime for the next moves ·
`add [HOLD_MS]` saves the current pose as a keyframe · `undo` · `play` replays from reset · `reset` · `show` ·
`save` checks (limits, speed, self-collision) and writes the file · `quit`.

### `scripts/mirror.py` — live mirroring

```bash
python3 scripts/mirror.py from-robot --ip IP               # the simulator copies the robot's 17 servos, 4 times a second
python3 scripts/mirror.py from-robot --ip IP --limp-arms   # arms and head go limp: pose them by hand and watch the sim
python3 scripts/mirror.py to-robot                         # dry run: prints what the sliders would send
python3 scripts/mirror.py to-robot --ip IP                 # drag the viewer's sliders, the robot follows (gated)
python3 scripts/mirror.py to-robot --ip IP --max-speed 60 --no-reset   # tighter speed cap; keep the pose on exit
```

Details in [section 6](#6-live-mirroring-simulator--robot).

### `scripts/run_in_sim.py` — run an existing YanAPI script in the simulator, unchanged

```bash
python3 scripts/run_in_sim.py path/to/script.py [script args]          # `import YanAPI` is redirected to the simulator
YANSHEE_SIM_FIXED=1 python3 scripts/run_in_sim.py script.py            # torso held in the air
YANSHEE_SIM_HEADLESS=1 python3 scripts/run_in_sim.py script.py         # no window
```

| YanAPI call | In simulation |
|---|---|
| `yan_api_init`, `set_servos_angles`, `sync_set_servo_rotate`, `get_servos_angles`, `get_servo_angle_value` | Simulated exactly |
| `start_play_motion`, `sync_play_motion`, `stop_play_motion` | `reset` / `Stop` work. Other names play the first file found: `NAME_DIRECTION`, then `NAME`, in `motions/recorded/`, `motions/builtin/` (approximate sim versions of `wave`, `raise`, `bow`, …), then `motions/` (JSON or `.hts`). |
| `get_motion_list_value` | The available motion files |
| `get_robot_battery_value`, `get_robot_battery_info` | 100 % |
| `get_sensors_gyro` | The emulated IMU, in the robot's frame and units ([section 15](#15-accuracy-limits-and-what-the-documents-say)) |
| `sync_do_tts`, `start_voice_tts`, `set_robot_led`, `set_robot_volume`, `start_play_music`, `stop_play_music` | Printed to the terminal |
| Everything else (vision, speech recognition, other sensors) | Not simulated: a failure value of the call's type, with one warning (`-1` for `*_value` calls, `""`/`False`/`[]`/`None` where YanAPI returns those, else `{"code": -1, "msg": "not simulated"}`) |

### `scripts/record_real_motion.py` — copy a built-in motion from the robot

```bash
python3 scripts/record_real_motion.py --ip IP --name wave --direction both     # robot plays it, 17 servos sampled at 5 Hz
python3 scripts/record_real_motion.py --ip IP --name WakaWaka --hz 4 --max-seconds 90
```

Writes `motions/recorded/NAME[_DIRECTION].json`, which `play_motion.py`, `run_in_sim.py` and the GUI replay. Fast
moves come out smoothed (each REST read takes tens of ms). Exact copies are the robot's `.hts` files instead
([section 8](#8-motion-files-json-and-the-robots-hts)).

### `tools/robot_checks.py` — measurements on the real robot (see `docs/ROBOT_SESSION_PLAN.md`)

```bash
python3 tools/robot_checks.py latency --ip IP          # REST round trips: battery, angles, gyro (min/median/max ms)
python3 tools/robot_checks.py inspect --ip IP          # read-only ssh dump of the Pi: versions, services, its .hts motions copied
python3 tools/robot_checks.py imu --ip IP              # IMU in 5 postures (upright, leaning, lying): are the sim's conventions right?
python3 tools/robot_checks.py servo --ip IP            # one arm servo stepped in 200 ms: speed, lag, readback rate
python3 tools/robot_checks.py gait --ip IP --stop-test # built-in gait: gentle vs sudden stop at speed 3, then seconds/step per setting
```

Each mode saves its numbers to `robot_dump/`, to be turned into simulator constants. Nothing is written to the robot.

### `tools/getup_compare.py` — a real get-up next to the simulator's

```bash
python3 tools/getup_compare.py robot_dump/getup_GetupFront_20261029_134112.json        # same .hts in the sim, smooth floor
python3 tools/getup_compare.py robot_dump/getup_GetupFront_20261029_134112.json --mat  # on the play mat
python3 tools/getup_compare.py LOG --torque 1.3 --friction 1.2 --trace                 # what-if servo/floor, both traces
```

Takes a `tools/getup_lab.py` log, lies the simulator down the same way, plays the same `.hts` on time (as the robot's
motion engine does) and prints who stood up and how far the two euler-x traces are apart. `SERVO_TORQUE` and
`MAT_FRICTION` were fitted with it.

### `tools/extract_appwalk.py` — the simulator's copy of the robot's walk

```bash
python3 tools/extract_appwalk.py       # every session with a robot log -> model/appwalk.json
```

Prints per direction how many walks it found, the cycle, where the recorded stops leave it and how far the simulator
walks in 5 s with them. Run it after a session in which the robot walked a new direction or speed. One table per
speed: the most walked speed under the plain name (`forward`, speed 2), the others as `forward@5`, `forward@1`; the
simulator plays the exact speed's table, else the nearest recorded. Walks started by the speed ramp are left out.

### Balance (IMU) on the walk

The page's **Balance** box adds ankle corrections from the torso's lean to AppWalk (`yanshee_sim/balance.py`): in
the simulator its walks and turns at once; on the robot its walks and turns, computed on the robot from its own IMU:
added to the firmware gait's frames, and for turns the robot link's node plays TurnLeft/TurnRight itself (the
robot's own keyframes, in 20 ms frames, then ResetSwitch) with the corrections. On the robot only after this has
checked the ankle and IMU signs (the robot standing, two 3 deg ankle moves):

```bash
python3 tools/robot_checks.py balance --ip IP     # writes robot_dump/balance_<time>.json; the GUI reads the latest
```

What it changed in the simulator, and why the simulator tipped in TurnLeft before (contact friction, now 0.7):
docs/SIM2REAL_FINDINGS.md "Turning and IMU balance".

### `tools/robot_setup.py` — the Raspberry Pi's boot settings for the show

```bash
python3 tools/robot_setup.py --ip IP            # install: Wi-Fi power saving off (at boot and after every reconnection), clock synced at boot
python3 tools/robot_setup.py --ip IP --status   # what is installed, power saving now, clock sync, the boot log line
python3 tools/robot_setup.py --ip IP --remove   # back to how the robot came
```

Installs three files on the Pi (`tools/robot_setup/`): a boot service that waits for the Wi-Fi, switches its power
saving off and restarts the time sync, and a dhcpcd hook that switches power saving off again after every
reconnection (the driver turns it back on). Measured 2 Nov 2026: power saving on doubled the 95 % link delays; the
robot's clock was not synced at all, which is what drifted in the logs. The robot's log now says whether the clock
was synced when a session started.

### `tools/latency_test.py` — how fast and how steady the link to the robot is

```bash
python3 tools/latency_test.py --ip IP --seconds 300 --label baseline   # ping, the link (ssh), REST, Wi-Fi
python3 tools/latency_test.py --ip IP --power-save off                  # the robot's Wi-Fi power saving off first
python3 tools/latency_test.py --ip IP --relay                           # also REST through the robot link
python3 tools/latency_test.py --ip IP --move                            # also command -> servo (moves the left arm 15 deg)
python3 tools/latency_test.py --compare robot_dump/latency_test_*.json       # before and after, side by side
```

Prints median, 95%, 99%, worst and the replies over 100 ms (stalls) for each, the robot's and the laptop's Wi-Fi
(signal, bitrate, channel, power saving) and saves `robot_dump/latency_test_<stamp>.json`. `--move` needs the GUI
disconnected and the robot standing still; it times from the robot's own log, so no network is in that number.
`--relay` (GUI disconnected too: one robot link at a time) also gives the REST server's own time on the robot.

### `tools/find_robot.py` — where is the robot?

```bash
python3 tools/find_robot.py            # the robot's IP by its Wi-Fi MAC: last address, raspberrypi.local, then a ping sweep; REST and ssh checked
python3 tools/find_robot.py --vnc      # ... and its desktop in RealVNC Viewer, logged in by itself once a connection was saved there
python3 tools/find_robot.py --json     # one JSON line for other tools (clone/clone_robot.sh uses it)
```

The address is remembered in `~/.yanshee_robot_ip`. A robot the router gave no IPv4 address (9 Nov 2026: it offered
one another device held) is still found: `raspberrypi.local` answers over IPv6 and the neighbour table confirms the
MAC; ssh and VNC work over that address, the REST server does not (it is IPv4-only). The Desktop launchers *Find
Yanshee Robot* and *Yanshee Robot Screen* (`~/Desktop/yanshee_robot_screen.sh`) run it. The VNC login is `pi` /
`raspberry` (the hostname `raspberrypi` is not the password).

### `tools/record_gait_topics.py` — what the REST server sends the walking program

```bash
python3 tools/record_gait_topics.py --ip IP --walk 2 --seconds 16     # one 4 s walk at speed 2 over REST, the gait node's topics recorded on the robot
python3 tools/record_gait_topics.py --ip 127.0.0.1:19090 --ssh fe80::...%wlo1 --walk 2   # REST through an ssh tunnel, ssh over IPv6
python3 tools/record_gait_topics.py --ip 127.0.0.1 --walk 2 --seconds 16   # the same against the robot clone (section 18)
```

A Python 2 node on the robot logs `/motion_planning_speed`, `/teleopkey`, `/MoveAction/goal` and `/result` and the
gait frames on `/hal_angles_set`; the tool measures the robot-clock offset over ssh first and reports every delay on
the robot's clock (command → goal → first frame). Result of 9 Nov 2026: the gait node is driven by the `/operation_cmd`
service through the `/move` state machine, not by a topic (docs/SIM2REAL_FINDINGS.md, "What the REST server sends the
gait").

### `tools/tune_gait.py` — tune SwayStep (archived)

```bash
python3 tools/tune_gait.py --check     # 3 s: speed, drift, heading and tilt of the current SimGait in 11 scenarios
python3 tools/tune_gait.py --quick     # 1 min: a small sweep of the gait constants
python3 tools/tune_gait.py             # ~10 min: full sweep (hard scenarios, finalists, fine grid); writes tools/gait_tuning.json
```

Copy the winner into `SimGait`'s class attributes (`yanshee_sim/sim_extras.py`) and run `--check` again.

### `python3 -m yanshee_sim.hts` — the robot's motion files

```bash
python3 -m yanshee_sim.hts FILE.hts                # print the frames (move/hold times, 17 angles)
python3 -m yanshee_sim.hts motion.json out.hts     # convert either way, by extension
```

### `tools/build_models.py` — regenerate the models (see [section 13](#13-rebuilding-the-model))

```bash
python3 tools/build_models.py && python3 tests/test_models.py
```

### Tests (see [section 14](#14-tests))

```bash
python3 -m pytest -q tests          # all of them
python3 tests/test_controller.py    # or one file at a time
```

---

## 6. Live mirroring: simulator ↔ robot

### Robot → simulator: always do this first on new hardware

```bash
python3 scripts/mirror.py from-robot --ip 192.168.3.13 --limp-arms
```

- The simulator, torso held in the air, copies the robot's 17 servo angles 4 times per second.
- Play a built-in from the app, or with `--limp-arms` move the arms and head by hand (those 7 servos go into YanAPI's
  limp `program` mode and back to `work` on exit).
- **Check that every joint turns the same way in both.** This is how you confirm the model matches your robot before
  sending it commands. The ankle pitch is the one to watch ([section 15](#15-accuracy-limits-and-what-the-documents-say)).

### Simulator → robot

```bash
python3 scripts/mirror.py to-robot --ip 192.168.3.13
```

1. At start the simulator jumps to the robot's pose, so nothing moves suddenly.
2. Drag a servo slider in the viewer's **Control** panel.
3. Several times per second (`--rate`, default 4) changes of ≥ 1° are checked: clamped to limits, refused on
   self-collision (`NOT sent (self-collision)`), and slowed so no joint exceeds `--max-speed` (default 90 °/s).
4. Safe changes are sent with `set_servos_angles`. On exit the robot returns to reset (`--no-reset` keeps the pose).

The torso is held in the air, so this is for **upper-body and posture** work: a leg move that is safe on a hanging
model can tip a standing robot. Test leg motions with `play_motion.py` (free-standing physics) first.

In code:

```python
from yanshee_sim import SimRobot, RealRobot
from yanshee_sim.mirror import SimToRobot

sim = SimRobot(fixed_base=True, manual=True)     # sliders drive the targets
link = SimToRobot(sim, RealRobot("192.168.3.13"), max_speed_deg_s=60)
link.start()
while sim.is_running():
    print(link.step())                           # ("sent", ...) / ("blocked", ...) / ("idle", None)
    time.sleep(0.25)
```

---

## 7. Python API reference

```python
from yanshee_sim import connect, SimRobot, RealRobot, motion, mirror, NAMES, LIMITS, RESET_POSE
```

### `connect(target="sim", ip=None, **kwargs)`

`connect("sim", viewer=True, fixed_base=False)` or `connect("real", ip="192.168.3.13")` returns a robot.

### Methods on both robots (same names and return shapes as YanAPI)

| Method | Description |
|---|---|
| `set_servos_angles(angles, runtime=200)` | Move `{name: degrees}` over `runtime` ms (200–4000). Returns at once. `ServoCommandError` for unknown names or out-of-range angles. |
| `sync_set_servo_rotate(angles, runtime=200)` | Same, then waits for the move. |
| `get_servos_angles(names=None)` | `{"code": 0, "data": {name: deg}, "msg": "success"}` (all 17 if `names` is omitted). |
| `get_servo_angle_value(name)` | One angle as an int. |
| `reset(runtime=1000)` | Move to the standing reset pose and wait. |
| `set_servos_mode(mode, names)` / `get_servos_mode(names=None)` | `"program"` = limp (sim: zero gain on those actuators), `"work"` = hold. |
| `stop_all()` | Sim: cancel moves, hold the pose. Robot: motion v1+v2, gait, music and speech stopped at once; never raises. |
| `wait(seconds)` | Sleep; with `SimRobot(realtime=False)` it steps the physics instead. |
| `close()` | Stop the sim thread and viewer (no-op on the robot). Both work as context managers. |

### `SimRobot(viewer=True, realtime=True, fixed_base=False, manual=False, scene=SCENE, spec_hook=None)`

| Argument | Meaning |
|---|---|
| `viewer` | Open a MuJoCo window. |
| `realtime` | Physics in a background thread at wall-clock speed; `False` advances only inside `wait()` (fast; tests and sweeps). |
| `fixed_base` | Hold the torso 10 cm above the floor. |
| `manual` | Servo targets come from the viewer's sliders instead of `set_servos_angles`. |
| `spec_hook` | `fn(MjSpec)` edits the model before it is compiled. |

| Extra method / attribute | Description |
|---|---|
| `torso_tilt_deg()` | Angle between the torso and vertical; > 45° means fallen. |
| `torso_lean()` | `(lean about x, lean about y, rate x, rate y)` in deg and deg/s, exact model frame (+x = leaning back, +y = leaning right). What `SimGait` balances on. |
| `get_sensors_gyro()` | The emulated IMU in YanAPI's shape and the robot's frame/units (accel in g, gyro deg/s, euler deg with 90 = upright, ~19 Hz, noise); `imu_noise = False` for clean values. |
| `get_target_angles()` | Current servo targets (the slider positions in manual mode). |
| `jump_to(angles)` | Teleport joints and targets to a pose. |
| `respawn()` | Stand a fallen robot up (back to the reset keyframe). |
| `set_led(type, color, mode)` / `get_led()` / `led` | Chest `button` and eye `camera` LEDs, painted into the model (`paint_leds()`), so the viewer window and the GUI's cameras show them alike. Needs the model built with `spec_hook=sim_extras.add_leds`. |
| `on_key` / `key_callback=` | A function called with the GLFW key code for key presses (and repeats) in the viewer window; the controller maps WASD/arrows, Q/E and X/Esc to walking, turning and STOP. |
| `is_running()` | False once the viewer window is closed. |
| `model`, `data`, `strict` | Raw MuJoCo objects; `strict = False` clamps out-of-range angles instead of raising. |

### `RealRobot(ip, yanapi_dir=None, min_battery=30, timeout=4.0)`

- **On connect:** reachability on port 9090 (3 s) and battery ≥ `min_battery`; `battery` keeps the starting value, `battery_info()` reads it again.
- **`rest`:** a `YansheeRest` client (`yanshee_sim/rest.py`, standard library only, a timeout on every request) wrapping every endpoint the package uses: servos, modes, motions, gait (`gait`, `gait_state`, `gait_exit`, **`gait_decelerate`**), music, TTS, vision, photos, streams, sensors.
- **`play_builtin(name, direction="", speed="normal", repeat=1, version="v1")`:** start a built-in (`"wave"`, `"WakaWaka"`, …); system motions (`Shutdown`, `calibration`, …) are refused unless `allow_system=True`. **`stop()`** stops it.
- **`api`:** the official YanAPI module for anything else, imported on first use (needs the extras in [section 2](#2-installation)).

### `yanshee_sim.controller.Controller` (what the web GUI drives)

```python
from yanshee_sim.controller import Controller
with Controller() as ctl:                                   # mode "sim"
    ctl.gait(5, 0, steps=8); ctl.gait_stop()                # walk; stop gently (sim fades out, robot decelerates)
    ctl.play_action("wave", "right")                        # a built-in (sim: motions/builtin/, robot: its own)
    ctl.connect("192.168.3.13"); ctl.set_mode("both")       # simulator and robot together
    ctl.set_servos({"NeckLR": 60}, runtime=800)             # through the safety gate
    ctl.stop_all()                                          # STOP: everything, at once
```

Also `get_up()`: after a fall, chosen from the IMU (euler-x about 0 face down, about 180 on the back): face down
the robot's own Base_GetupF, then `reset` out of its crouch unless a servo stall-locked (an event says which); on its
back GetupRear. The simulator plays the same motions (`motions/builtin/getup_front.json` / `getup_rear.json`) and
falls back to `respawn()`, with an event, only if it is still down. `state()["sim"]["balance_margin_cm"]` is the capture-point margin (negative = inside the
support circle). `reflex_enabled` (default off) makes an idle, pushed robot take a quick step.

Every method returns `{"ok": ...}` and never raises on robot errors (only `set_mode` raises `ModeError`). Method list,
relay modes and safety rules: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) section 2.

### `yanshee_sim.motion`, `yanshee_sim.hts`

| Function | Description |
|---|---|
| `motion.load(path)` / `motion.save(motion, path)` | JSON, or the robot's `.hts` when the path ends in `.hts`. |
| `motion.validate(motion, start_pose=None)` | `(errors, warnings)`: limits, runtimes, speed. |
| `motion.self_collisions(motion, samples_per_frame=8)` | `(frame, fraction, (body, body))` contacts during the motion. |
| `motion.play(robot, motion, speed=1.0, on_frame=None)` | Run a motion on any robot. |
| `motion.duration_s(motion)`, `motion.CollisionChecker()` | Playing time; a reusable pose checker (`.contacts({name: deg})`, ~0.3 ms). |
| `hts.load(path)`, `hts.save(motion, path)`, `hts.parse(bytes)`, `hts.build(motion)` | The `.hts` format; out-of-limit angles are clamped on load and listed in `motion["clamped"]`. |

### `yanshee_sim.mirror`

`SimToRobot(sim, robot, max_speed_deg_s=90, deadband_deg=1.0, min_runtime_ms=250)` (`.start()`, `.step()` →
`("sent", (angles, runtime))` / `("blocked", pairs)` / `("idle", None)`), `RobotToSim(sim, robot, period_s=0.25)`
(`.step()` reads the robot and drives the sim), `DryRunRobot()` (prints instead of sending).

### `yanshee_sim.servos`

`SERVOS`, `NAMES`, `IDS`, `LIMITS`, `RESET_POSE`, `MIN_RUNTIME_MS`/`MAX_RUNTIME_MS`, `check_angles(angles)`,
`clamp_angles(angles)`, and the official mirror rule `MIRROR` / `mirror_pose(angles)` (180 − x for every left/right
pair except the ankle roll servos, which keep their value).

### `yanshee_sim.sim_extras.SimGait` (SwayStep, archived)

The simulator's walk (`speed_v`/`speed_h` −5..5, `period` 1..5, `steps`, `wave`, `turn` −5..5): a stepping pattern
with ankle balance on `torso_lean()`, slew-limited to `MAX_DEG_S`. A stop fades the stride out over `STOP_S`
(1.5 s) in two stages: the stepping itself keeps its full sway and foot lift until the stride is half gone, and the
ankle balance keeps its full gain through the fade, so the feet keep moving under the torso while its momentum is
absorbed (both feet landing flat under a moving torso was the one cause behind every fall a 6,000-run headless sweep
found; a fall during the final stand-up is now reported as `stopped: ... while standing up`). Every change of
direction is ramped over `RAMP_S` (2 s). Validated after the changes: 0 falls in 192 stop phases across all
directions and turning, 0 in 32 head pushes of 0.3–0.4 N·s during stepping and walking (24 fell before), 0 in 40
real-time chains through the controller with the renderer running at speeds 3 and 5. Momentum is watched through `SimRobot.balance()` (the
capture point, CoM + velocity·√(h/g), against the support circle): beyond `BRAKE_M` the stride is wound down, and
the swing foot is placed towards the capture point (`K_CP`, the stepping reflex). In tests the ramp is what prevents
the falls; the reflex is neutral against hand-sized shoves at the head (≥ 0.5 N·s topples the robot either way),
so expect no miracles from it. `turn` pivots in place (+ anticlockwise) by giving the two legs opposite strides
(`TURN_DEG` 4°) with extra foot lift while turning (`TURN_LIFT` 4°, so the feet pivot instead of dragging): the
robot has no hip-yaw joint, so this is a friction pivot, about 10 °/s in both directions whatever the setting (a
quarter turn in 9 s). Tuning constants are class attributes; override per instance:
`SimGait(sim, sway=10, cycle=0.8).run(params, stop_event)`.
`Controller.gait(..., turn=)` exposes it (simulator only: the robot turns with its built-in "turn around" motion).

### Example

```python
import time
from yanshee_sim import connect, motion

bot = connect("sim")                                   # later: connect("real", ip="...")
bot.set_servos_angles({"NeckLR": 60, "RightShoulderFlex": 30}, runtime=800)
time.sleep(1.0)
print(bot.get_servos_angles(["NeckLR", "RightShoulderFlex"]))

wave = motion.load("motions/wave_right.json")          # or "some_robot_motion.hts"
errors, warnings = motion.validate(wave)
assert not errors and not motion.self_collisions(wave)
motion.play(bot, wave)
bot.close()
```

---

## 8. Motion files (JSON and the robot's .hts)

```json
{
  "name": "wave_right",
  "description": "Raise the right arm and wave",
  "frames": [
    {"angles": {"RightShoulderFlex": 30, "RightElbowFlex": 90}, "runtime": 800, "hold": 100},
    {"angles": {"RightElbowFlex": 130}, "runtime": 300},
    {"angles": {"RightElbowFlex": 80}, "runtime": 300}
  ],
  "end_in_reset": true
}
```

- Each frame is one `set_servos_angles(angles, runtime)`, then a pause of `runtime + hold` ms.
- Servos not named in a frame keep their previous target. `runtime` is 200–4000 ms (YanAPI's range); `hold` is optional.
- `end_in_reset: true` returns to the reset pose at the end.

Included: `wave_right`, `look_around`, `cheer`, `squat`; `motions/builtin/` holds approximate sim versions of the robot's
parametric built-ins (`wave`, `raise`, `stretch`, `come on`, `bend`, `head`, `bow`, `crouch`, `reset`); recorded built-ins go
in `motions/recorded/`.

**The robot's own `.hts` files** (what the app, the robot's motion editor and its firmware store) load everywhere a
motion path is accepted: `motion.load()`, `play_motion.py`, `run_in_sim.py`, the GUI's motion folder. The format —
33-byte records, 20 ms ticks, 0xFF = servo not moved, a checksum per frame — is documented in `yanshee_sim/hts.py`
and was verified against 46 app-made files. There is no REST download of motions: `tools/robot_checks.py inspect`
copies them over ssh, or `scp pi@ROBOT:/home/pi/Documents/motions/NAME.hts .` (uploaded motions; the firmware's
system motions live in `/mnt/1xrobot/res/hts`). App-made files can carry an angle a degree past the documented
limits (LeftHipFB 171): loading clamps it and lists it in `motion["clamped"]`.

---

## 9. Servo reference

| ID | Name | Range (deg) | Reset | What it does (in the model) |
|---|---|---|---|---|
| 1 | RightShoulderRoll | 0–180 | 90 | Arm forward/back: 0 = forward, 180 = back |
| 2 | RightShoulderFlex | 0–180 | 140 | Arm out to the side: 140 ≈ down, 90 = horizontal, 0 = overhead |
| 3 | RightElbowFlex | 0–180 | 165 | Elbow |
| 4 | LeftShoulderRoll | 0–180 | 90 | Mirror of 1: 180 = forward, 0 = back |
| 5 | LeftShoulderFlex | 0–180 | 40 | Mirror of 2: 40 ≈ down, 90 = horizontal, 180 = overhead |
| 6 | LeftElbowFlex | 0–180 | 15 | Elbow |
| 7 | RightHipLR | 0–120 | 90 | Leg sideways (roll) |
| 8 | RightHipFB | 10–180 | 60 | Hip forward/back (pitch) |
| 9 | RightKneeFlex | 0–180 | 76 | Knee (132 ≈ straight) |
| 10 | RightAnkleFB | 0–180 | 110 | Ankle pitch |
| 11 | RightAnkleUD | 65–180 | 90 | Ankle roll |
| 12 | LeftHipLR | 60–180 | 90 | Leg sideways (roll) |
| 13 | LeftHipFB | 0–170 | 120 | Hip pitch |
| 14 | LeftKneeFlex | 0–180 | 104 | Knee (52 ≈ straight) |
| 15 | LeftAnkleFB | 0–180 | 70 | Ankle pitch |
| 16 | LeftAnkleUD | 0–115 | 90 | Ankle roll |
| 17 | NeckLR | 15–165 | 90 | Head turn: below 90 = robot's left, above 90 = robot's right |

- **Frame:** the robot faces +y, its right side is +x, z is up.
- **Reset pose:** the `init` pose of UBTECH's BehaviorEditor robot description, also the first/last frame of app-made `.hts` files.
- **Mirroring:** `180 − angle` for every left/right pair except the ankle rolls (11 ↔ 16), which keep their value (`servos.mirror_pose`).
- **Squat**, tested upright: right leg `HipFB −d, KneeFlex −2d, AnkleFB +d`, left leg the mirror image (`motions/squat.json`, d = 20).
- **Ranges:** YanAPI's; UBTECH's REST schema says `NeckLR` 45–135 and the course sketch 30–150.

---

## 10. From simulation to the real robot

For the first session with a robot follow [docs/ROBOT_SESSION_PLAN.md](docs/ROBOT_SESSION_PLAN.md): in order, the Pi
dump, joint directions and reset pose, IMU conventions, servo speed, gait timing and the gentle-stop test, with
`tools/robot_checks.py` doing each measurement. The everyday loop afterwards:

1. **Safety.** Flat floor away from edges, battery > 30 %, a hand near the red button on the robot's head (the emergency stop), about an hour of continuous use at most.
2. **Connect.** Same 2.4 GHz Wi-Fi; `curl http://IP:9090/v1/devices/battery` answers.
3. **Design** with `pose_editor.py`, the GUI's recorder, or a motion JSON; or take one of the robot's `.hts` files.
4. **Check** in the simulator: `python3 scripts/play_motion.py motions/X.json` — watch for falls and self-collisions.
5. **First real run, slowly:** `python3 scripts/play_motion.py motions/X.json --real --ip IP --speed 0.5`.
6. **Full speed** once it looks right, then into the GUI's motion folder for the show.

Walking on the robot: start with `tools/robot_checks.py gait --ip IP --stop-test` at speed 3. Sudden stops at speed
are what tip it over; the GUI and `gait_stop()` always decelerate first.

---

## 11. ROS 2

```bash
cd ros2_ws && source /opt/ros/humble/setup.bash && colcon build && source install/setup.bash
ros2 launch yanshee_description display.launch.py                 # RViz with joint sliders, starting in the reset pose
ros2 launch yanshee_description display.launch.py gui:=false      # another node publishes /joint_states
ros2 launch yanshee_description display.launch.py rviz:=false
```

- **Frames:** `base_link`, `torso_link` (fixed), one `<ServoName>_link` per servo, plus `head_camera_optical_frame`.
- **`/joint_states`:** servo names, positions in **servo radians** (degrees = rad × 57.2958).
- **Mirroring the real robot in RViz:** publish `get_servos_angles()` converted to radians as `/joint_states` and launch with `gui:=false`.

---

## 12. Cast a slideshow to a TV

The robot can play a slideshow or a video on a DLNA TV on the same network, with the robot as the source
(the laptop is not involved once it is set up). This is the reliable path we use for exhibitions. Full tool
reference and findings are in [tv_cast/README.md](tv_cast/README.md).

**What works, in short.** Pushing a **video** (or an image) to the TV over DLNA is reliable. Screen mirroring
(Miracast) is **not** possible from the test laptop: its Wi-Fi and the TV share no 5 GHz Wi-Fi Direct channel.
The TV's built-in browser cannot be launched remotely on the 2024 model, and its photo viewer can get stuck,
so for anything that must be dependable we send a **video** rather than still images.

### Connect to the TV

- Put the **robot and the TV on the same network** (both were on `192.168.89.x`). The TV must be a DLNA
  renderer (any Samsung Smart TV is). Note its IP; the control port is `9197`.
- Find TVs on the network: run `tv_cast/laptop/scan-tv` (lists each TV's current IP, model and cast command),
  or double-click a desktop launcher made from `tv_cast/laptop/scan-tv.desktop`.
- The robot finds the TV itself: the caster runs with `--tv auto`, so a changed DHCP address does not matter;
  `--wait 120` lets it wait for the TV to appear while it boots.
- The robot can wake the TV (Wake-on-LAN is ignored by this TV, but the remote API works). Pair the robot once
  with `ssh pi@raspberrypi.local 'python3 ~/rcast.py --pair --tv auto'` and approve the prompt on the TV; the
  caster then wakes it from standby automatically before casting. Without a token it waits for a manual power-on.
- No pairing is needed for DLNA. (The separate `tv_cast/laptop/tv-open` tool does pair with the Samsung remote
  API, but browser launch is blocked on this model, so it is not used for the slideshow.)

### One-time setup

1. Build the slideshow **video** on the laptop (needs `ffmpeg`); images order by any leading number in the
   filename (`-30, -15, 0, 15, 30`):

       tv_cast/build/build-slideshow.sh /path/to/images 5     # 5 seconds per slide -> ~/robot-slideshow.mp4

2. Give the laptop key-based SSH to the robot, then deploy the caster and the video and install the service:

       ssh-copy-id pi@192.168.89.80
       tv_cast/deploy/robot-deploy.sh pi@192.168.89.80 192.168.89.9

   This copies `rcast.py` and `robot-slideshow.mp4` to the robot and installs `rcast-slideshow.service`
   (stopped, manual start, not enabled on boot). `rcast.py` is Python-3.5-compatible and standard-library
   only, so **the robot's Python is not changed and nothing is installed on it**.

### Trigger the cast

On the robot (`ssh pi@192.168.89.80`):

```
sudo systemctl start rcast-slideshow     # play the slideshow once, then it stops on its own
sudo systemctl stop  rcast-slideshow     # stop early
systemctl is-active  rcast-slideshow     # check
```

The slideshow **plays once** per start. To start it automatically at power-on, `sudo systemctl enable
rcast-slideshow`; to loop instead of play once, add `--loop` to `ExecStart` in the unit. If the TV shows
nothing, change its source or press Home first (clears a stuck photo app), then start the service again.

---

## 13. Rebuilding the model

`tools/build_models.py` reads `source_model/robot.json` (Git LFS) and writes `model/yanshee.xml`, `model/scene.xml`, `model/scene_mat.xml`,
`model/meshes/*.stl` (MuJoCo) and `ros2_ws/src/yanshee_description/urdf/yanshee.urdf` + `meshes/` (ROS 2). The
MuJoCo "reset" keyframe and the RViz slider start values come from `RESET_POSE`. Edit, then rebuild:

| What | Where |
|---|---|
| Servo limits or reset pose | `yanshee_sim/servos.py` |
| Servo strength, damping or armature | `SERVO_KP`, `SERVO_TORQUE`, `SERVO_DAMPING`, `SERVO_ARMATURE` in `tools/build_models.py` |
| Foot soles (flat contact boxes under the feet) | `SOLE_INSET`, `SOLE_THICKNESS` in `tools/build_models.py` |
| Floor, lights or cameras | `SCENE` in `tools/build_models.py`; the play mat (`model/scene_mat.xml`, `SimRobot(scene=SCENE_MAT)`, `play_motion.py --mat`) is the same scene with floor friction `MAT_FRICTION` |
| The walk (stride, sway, cycle, balance gains, stop fade-out) | `SimGait` class attributes in `yanshee_sim/sim_extras.py`; values from `python3 tools/tune_gait.py` |
| The emulated IMU (rate, upright value, noise) | `IMU_*` in `yanshee_sim/robot.py` |

Then `python3 tools/build_models.py && python3 tests/test_models.py`. Don't edit the generated files by hand.

---

## 14. Tests

| Test | Checks |
|---|---|
| `tests/test_models.py` | Reset pose inside limits; link inertias physical, total mass; the mat scene; URDF and MuJoCo forward kinematics agree (< 1 µm); the robot stands for 3 s and stands still on its box soles; the IMU's fields, units and fall convention; the walk stops at full speed without falling |
| `tests/test_mirror.py` | Sim → robot sends changes with the speed cap, blocks self-collisions, starts aligned; robot → sim follows and clamps |
| `tests/test_motion.py` | Motion validation, playback and cancelling, the self-collision sweep, `play_motion.py` headless and against the fake robot |
| `tests/test_rest.py` | `YansheeRest` against the fake robot: every endpoint, timeouts, refusals, bad replies, the same paths and payloads as the official `YanAPI.py` |
| `tests/test_hts.py` | The `.hts` format: record layout, checksums, 20 ms ticks, clamping, round trips, `motion.load()/save()` dispatch, the CLI, the GUI's motion folder |
| `tests/test_controller.py` | The relay controller in sim, robot and both modes: safety gate, STOP and mode-switch races, walking dead-man and gentle stop, a robot that stops answering, concurrency, a soak (`YANSHEE_SOAK_S` shortens it) |
| `tests/test_server.py` | The web server: every endpoint, bad input, body limits, the WebSocket, MJPEG streams and the robot-camera proxy, a real uvicorn shutdown |
| `tests/test_link.py` | The robot link's node on a fake ROS (`tests/fake_ros/`, Python 3 and 2): REST through the link and the fallback, the robot's watchdog stopping a walk and a looping turn when the laptop goes quiet, the balance's ankle frames on the firmware walk and their fade, the controller bringing a lost link back |
| `tests/test_find_robot.py` | `tools/find_robot.py` without the robot: the laptop's networks (virtual ones skipped, big ones capped), the ARP and IPv6 neighbour parsing, the mDNS reply, the saved RealVNC connection and the viewer config it writes, the CLI |
| `tests/test_robot_setup.py` | `tools/robot_setup.py`: the three files it installs on the Pi parse and carry the marker it uninstalls by |
| `tests/test_latency.py` | `tools/latency_test.py` without the robot: the link echo and REST timing locally, ping, Wi-Fi parsing (`iw` and `iwconfig`), the command -> servo timing from a robot log |
| `tests/test_clone.py` | The robot clone's laptop side without the clone: the simulator bridge (frames, reads, motions by name with repeats, the battery file, the stall emulation, the socket) and the fake hal with ROS stubbed (the 27 services, hal's hex strings and tick units, frames from the gait, sensors and versions, motions and their status, low battery and shutdown, the fall manager, the button hook), the link's clone launcher |
| `tests/test_yanapi_sim.py` | `run_in_sim.py`'s simulated YanAPI (official examples run unchanged), `record_real_motion.py`, `pose_editor.py`, `view.py` |

`python3 -m pytest -q tests` runs all 220 (7 minutes, headless with `MUJOCO_GL=egl`); `python3 tests/test_NAME.py`
runs one file. `tests/fake_robot.py` is the fake Yanshee REST server behind the robot tests; run it by hand for GUI
work without hardware (`--battery 20`, `--refuse`, `--slow 5` inject errors).

---

## 15. Accuracy, limits and what the documents say

**High fidelity**
- **Kinematics:** joint axes, link lengths, meshes and head camera pose come from UBTECH's CAD-derived Webots model; URDF and MuJoCo agree to 1 µm. The course's "straight leg" servo values (knee 128 right / 52 left) match the model's geometry within its own left-right asymmetry (132 / 52).
- **Mass and inertia:** 2.10 kg, link by link from the same model (the real robot is about 2.05 kg; UBTECH's own Webots model, `Yanshee0329.wbo` in its 2022 simulation platform, has the same per-link values). That model adds a lumped rotor term of 1.4e-4 kg·m² on each link's own joint axis; without it the tensors equal a uniform-density integration of each link's mesh (1–5 %), with it 15 of 17 are physically impossible and MuJoCo's `balanceinertia` used to turn them into spheres (an 8 g shoulder bracket with a 78 mm radius of gyration). `build_models.py` takes the term off (`SOURCE_ROTOR_INERTIA`); a rotor belongs in the joint's armature. Uniform density is still an approximation: the servos inside each link are denser than its shell. The ROS URDF of ChancesSon/Yanshee_ROS (and shaoyiwork/yanshee_moveit) is a SolidWorks export with every part filled with plastic at about 1020 kg/m³, servos missing (shoulder-flex link 16 g against 85 g, foot 181 g against 93 g, 2.22 kg in all), so its masses were not used.
- **Reset pose:** UBTECH's own `init` pose (RightElbowFlex 165), confirmed by real `.hts` files.
- **Head camera:** 640×480, field of view from a real calibration.
- **Feet:** flat box soles, level in the reset pose. The mesh sole has pads and sits 1.2° toe-down in the reset pose, so a mesh-on-floor contact made the standing robot rock between 2 and 6 contact points (1–1.5° of hip/ankle chatter, 8 m/s² of IMU noise); the mesh still counts for self-collision.

**Approximate, to be measured on the robot** (the measurements are the session plan)
- **Servo and IMU delay (measured 2 Nov 2026):** every command reaches the simulated servos 60 ms after it is sent (`SERVO_DELAY_S` in `robot.py`: the robot's servos start moving a median 76 ms after a frame and settle at 124 ms, measured through the robot link), and the emulated IMU sample is 20 ms old (`IMU_LATENCY_S`, an assumption) on top of its 19 Hz hold. Without this the simulator approved balance gains that felled the robot; with it, it reproduces the fall, and the retuned gains were chosen on it.
- **Servo torque (fitted 29 Oct 2026):** 1.15 N·m (was 2.0). No Yanshee servo datasheet is published anywhere; UBTECH's Alpha 1 Pro manual gives its servos 8 kg·cm at 6.5 V and 12 kg·cm at 8.5 V, 0.238 / 0.198 s per 60°, about 1.0 N·m and 275 °/s at the 7.3–7.7 V our battery read (it is a 2-cell pack; "DC 9.6V" in UBTECH's simulation manual is the charger). With the robot's own GetupFront replayed in the sim (`tools/getup_compare.py`), torques of 1.05–1.25 N·m reproduce both robot runs (stands up on a smooth floor, falls forward on the mat, friction 1.4); at 2.0 N·m the sim stood up on any floor. Base_GetupF and GetupRear stand up at every torque in that range, as on the robot. The servos get weaker as the battery runs down, so low-battery runs fail first.
- **Servo damping, gear friction and floor friction (fitted 29 Oct 2026):** 0.12 N·m·s/rad, 0.08 N·m and 0.8 (were 0.08, 0.01 and 1.0; the mat stays 1.4). Replaying the robot's own AppWalk servo frames and turn motions from its on-board log (`tools/sim2real_replay.py`), the simulator now falls in the same 16 of 17 walks as the robot (13 before) and its sway is closer (pitch 5.9 deg, roll 3.1 deg RMS, were 7.6 and 4.2); the get-up fits above still hold. Floor friction 0.7 since 1 Nov 2026: 17 of 17 walks agree, and TurnLeft leans up to 21 deg as on the robot instead of falling at about 4 s. `docs/SIM2REAL_FINDINGS.md` has the details.
- **Servo model:** gain 8 N·m/rad, damping and armature are assumptions. UBTECH's own 2018 "walk" keyframes walk in the sim at 400 ms per frame but not at 240 ms, and its "walk back" falls at any gain, so the servo speed/stiffness is where the sim-to-real gap is. Arm choreography and slow poses transfer well; fast balance-critical moves need the measured values first.
- **The walk:** the simulator plays the robot's own AppWalk frames (`yanshee_sim/appwalk.py`), so the joints move as
  the robot's do; how the body responds is the model's (5 s forward walks about 65 cm in the simulator; the robot's
  distance has not been measured). Turning left in place is fragile in the simulator: TurnLeft may tip it, depending
  on the pose it starts from (it turns less far than the robot, see `docs/SIM2REAL_FINDINGS.md`). The archived
  SwayStep (`SimGait`) is a stepping pattern with balance from the torso lean (rate damping and a pitch gain), tuned by `tools/tune_gait.py`: about 19 cm/s at `speed_v 5` with servo targets limited to 300 °/s, upright backward, sideways, diagonally and at every `period` (`tools/gait_tuning.json`). It is not UBTECH's gait (closed source; the only published figure is a vendor's "10 cm/s", the course's example gait uses a 0.8 s sway period), so match `CYCLE`/`STRIDE` to the robot once measured. Stops fade the stride out over `STOP_S` = 1 s: a 0.4 s fade tipped the robot over at full speed, and on the robot the speeds are stepped down `5 → 3 → 1` before `exit_motion_gait`.
- **IMU:** `get_sensors_gyro()` emulates what the robot reports, measured on our robot on 29 Oct 2026: euler-x ≈ 92 upright (90 in the sim; it moved by 3° with an app recalibration), + when leaning back, ≈ 0 face down, ≈ ±180 on the back; euler-y + when leaning right; euler-z + after turning left; accel in g and gyro in °/s on the chip axes right/up/back (+1 g on y upright; a left turn is + on gyro-y, leaning back + on gyro-x, leaning right − on gyro-z), gyro bias as measured at rest; 19 Hz sample-and-hold, noise from a published Allan-variance fit. Still assumed: the compass axes and units (`IMU_*` in `robot.py`).
- **Not simulated:** vision (except colour detection from the rendered head camera), voice, the built-in dances and robot-only built-ins (copy them as `.hts` or record them). The sim's LEDs, built-ins in `motions/builtin/` and the walk are approximations.
- **Getting up (measured on the robot, 29 Oct 2026, `tools/getup_lab.py`):** face down, the firmware's GetupFront pikes to −48° and falls forward on a grippy mat, while on a smooth hard floor it stands the robot up in 13.8 s, following the simulator's trajectory frame for frame; the robot's other front get-up, **Base_GetupF**, stands it up in 6.8 s but ends in a wide crouch, and closing that crouch on a mat stall-locks a hip-roll servo (on a smooth hard floor: no lock, then `reset` stands it straight). On its back **GetupRear** stands it up in 5.5–6.7 s. The simulator reproduces the GetupFront failure with a grippier floor and weaker servos, stands up with the same Base_GetupF and GetupRear (`motions/builtin/getup_front.json`, `getup_rear.json`), and shows the hip rolls at 95–100 % of their torque while the crouch closes (until 1 Nov 2026 its right leg then stayed about 40° out; Get up now steps it in, `recovery.recenter_steps`, and ends within 3° of the reset pose). Fast motions must be played by the robot's own engine (`getup_lab.py --engine`): replayed frame by frame over REST every frame starts about 0.2 s late, and GetupRear then rolls over backwards. The firmware's fall management (automatic get-up) only reacts to real falls, uses GetupFront, and its on/off setting did not reach the hal node on our robot; keep it off and use Get up.

**Open questions only the robot can answer** (`docs/ROBOT_SESSION_PLAN.md` steps 2–5)
- Joint directions, above all the ankle pitch: UBTECH's self-balancing sample corrects a backward lean with `RightAnkleFB −`, `LeftAnkleFB +`, which in the sim leans the torso further back; UBTECH's 2018 walk keyframes agree with the sim's direction. The from-robot mirroring test settles it.
- The reset pose as the robot really reports it (one real file starts with both ankle rolls at 95, not 90).
- The IMU signs above, the servo speed and lag, and the built-in gait's seconds per step and cm per step per setting — nobody has published them.

**What the UBTECH documents and public repos told us** (details in the code comments and `knowledge/`)
- The gait is a closed-source ROS "motion planning" service; `period` 0–5 (0 = stop), `speed_v`/`speed_h` −5..5, `steps` 0 = endless, states 0–8 (8 = idle); no units anywhere. The course teaches static walking (CoM over the support foot) without IMU feedback. The old 2018 firmware's "walk" was 6 open-loop keyframes per stride.
- The `.hts` format and its 20 ms tick; motions are not downloadable over REST; servo offsets (calibration) live in the servos and are reachable only from ROS (`hal_servo_offset_*`) or the app.
- The MPU9250 sits in the chest; the DMP's euler-x is 0 face down and ±180 on the back; the course's fall thresholds are |x| < 20 (front) and > 160 (back), and its "−179.5" screenshot is the robot lying on its back.
- The REST API's default `runtime` is 1000 ms when omitted (YanAPI's is 200); the servo bus counts 0–2048 for 0–180°; servos go limp with a blinking LED when overloaded until a reboot.
- Yanshee-Serenade's RL walker was never trained to a usable policy or deployed; their real walking is an open-loop IK shuffle at 400 ms per step (~3.3 cm/s) steered by IMU yaw, with servo commands over a ROS TCP bridge because REST was too slow.
- Nothing published gives the Yanshee servo's torque, gearing or rotor inertia (only the Alpha 1 Pro's, above), the foot size or the gait's trajectories. No Yanshee CAD (STEP/IGES/SolidWorks) is public on GrabCAD, Thingiverse, Printables, Onshape, Gitee or UBTEDU's GitHub. The sources that exist are downloaded to `external/` (git-ignored, no licences): UBTECH's simulation platform (manual, `.wbo`, `.deb` with the gait headers), Yanshee_ROS, yanshee_moveit's URDF and the Alpha 1 Pro manual.

---

## 16. Troubleshooting

| Problem | Fix |
|---|---|
| `cannot reach IP:9090` | Robot off, wrong IP, or a different Wi-Fi. The IP is in the Yanshee app; `curl http://IP:9090/v1/devices/battery`. |
| `battery N% is below 30%` | Charge. The robot refuses motions near 30 % anyway (`lowbattery`). |
| `ServoCommandError: NAME=X outside A-B` | Outside that servo's range ([section 9](#9-servo-reference)). |
| `refusing to play/send ...` | Fix the reported errors or self-collisions first. For an `.hts` that the robot plays fine, see `motion["clamped"]`. |
| `No module named 'YanAPI'` / `cv2` / `nest_asyncio` (only with `bot.api`) | `export YANAPI_DIR=...`; `pip install opencv-python nest_asyncio requests`. |
| `module 'mujoco' has no attribute 'MjSpec'` | MuJoCo older than 3.3: `pip install -r requirements.txt`. |
| `web_gui.py`: `port 8080 ... is in use` | Another GUI is running; stop it or use `--port 8081`. |
| GUI: "refused: ... cancelled by STOP" | A command was still waiting when STOP or a mode switch came; send it again. |
| GUI: the page can't see the MuJoCo window | It opens on the machine running the server (`--viewer`), not in the browser; the page has the camera streams instead. |
| `robot.json` is ~130 bytes / the converter fails | Git LFS pointer: `git lfs install && git lfs pull`. |
| No window appears | No display: use `--headless`, or `MUJOCO_GL=egl` for rendering. |
| The robot falls in the simulator | The motion is unbalanced. `--fixed` to work on the arms, or adjust the legs; the walk's stop is already gentle. |
| Simulator runs slower than real time | It re-syncs automatically. Close other GPU-heavy apps. |
| `mirror.py to-robot` says `NOT sent (self-collision)` | That slider pose would make two parts of the robot touch. Move it back. |
| `robot_checks.py inspect`: `No module named paramiko` | `pip install paramiko`. |

---

## 17. Repository layout

| Path | Contents |
|---|---|
| `yanshee_sim/` | Python package: `robot.py` (sim and real backends, emulated IMU), `rest.py` (REST client, gentle gait stop), `controller.py` (relay controller and safety gate), `sim_extras.py` (renderer, LEDs, sim built-ins, `SimGait`, sim battery), `motion.py`, `hts.py` (the robot's motion format), `mirror.py`, `servos.py`, `yanapi_sim.py` (fake YanAPI) |
| `yanshee_sim/web/` | Web GUI: `server.py` (FastAPI) and `static/` (`index.html`, `app.js`, `style.css`) |
| `scripts/` | `web_gui.py`, `view.py`, `play_motion.py`, `pose_editor.py`, `mirror.py`, `run_in_sim.py`, `record_real_motion.py` |
| `tools/` | `build_models.py` (Webots JSON → MJCF + URDF + STL), `tune_gait.py` + `gait_tuning.json` (the walk's tuning), `tune_getup.py` (searches the physics for a get-up motion), `robot_checks.py` (measurements on the real robot); `find_robot.py` (the robot on the network, IPv4 or IPv6, its screen in RealVNC), `latency_test.py`, `robot_setup.py` + `robot_setup/` (the Pi's boot settings), `record_gait_topics.py`, `fetch_robot_logs.py`, `sim2real_report.py`, `sim2real_replay.py`, `walk_stats.py`, `getup_lab.py` |
| `model/` | Generated MuJoCo model (`scene.xml` is the entry point) |
| `ros2_ws/src/yanshee_description/` | ROS 2 package: URDF, meshes, launch, RViz config |
| `motions/` | Motion files; `recorded/` for motions copied from the robot, `builtin/` the approximate sim versions of its parametric built-ins |
| `robot_dump/` | Created by the robot tools: measurement JSON files, robot logs, the Pi's `.hts` motions (git-ignored as a whole: it holds photos and UBTECH source) |
| `source_model/robot.json` | Webots Yanshee model (Git LFS) from [Yanshee-Serenade/Yanshee-RL-Unity](https://github.com/Yanshee-Serenade/Yanshee-RL-Unity); that repository has no licence file, so ask its authors before redistributing |
| `tests/` | Tests ([section 14](#14-tests)), `fake_robot.py` (fake Yanshee REST server) and `data/` (the motion list captured from a real robot) |
| `clone/` | The robot clone ([section 18](#18-the-robot-clone-the-robots-own-software-on-the-laptop)): `run_clone.sh`, `stop_clone.sh`, `enter_clone.sh` (the ARM chroot under QEMU), `sim_bridge.py` (the simulator side), `inside/fake_hal.py` (the servo driver's stand-in, run inside) and `inside/yanshee_clone.launch`, `HAL_COVERAGE.md`; the copy scripts `clone_robot.sh` (rsync over Wi-Fi), `usb_copy_on_robot.sh` and `watch_usb_copy.sh` (a USB stick in the robot) |
| `tv_cast/` | Cast images/video/web pages to a DLNA TV, and the robot's slideshow caster ([section 12](#12-cast-a-slideshow-to-a-tv)): `robot/` (Python-3.5 `rcast.py` + systemd unit), `laptop/` (helper tools), `deploy/`, `build/` |
| `knowledge/` | Yanshee knowledge base, course digest and online resources |
| `docs/` | `ARCHITECTURE.md` (design of the controller, REST client, server and page), `ROBOT_SESSION_PLAN.md` (the first session with the robot), images |
| `GIT_GUIDE.md` | How to commit and push to this repo (multi-account setup) |

---

## 18. The robot clone: the robot's own software on the laptop

(The table in section 1, "The four ways to run it", places the clone next to the plain simulator, the real robot and
the fake REST robot.)

`robot_clone/` (next to this repository, not in git: 8.2 GB copied from the robot on 9 Nov 2026, see its
`README_CLONE.md`) is the robot's filesystem. `clone/` runs it on the laptop as an ARM Raspbian under QEMU user-mode
emulation in an unprivileged chroot (no sudo): UBTECH's REST server (`apollo`), move state machine (`move.py`), walk
generator (`gait_node`, a compiled ARM binary), sysconfig and feedback nodes start unchanged from the clone's own
files on the robot's ROS Kinetic. Only the servo driver `hal`, which needs the robot's STM32, is replaced by
`clone/inside/fake_hal.py`: the same 27 services and topics, forwarding every servo command and sensor read to
`clone/sim_bridge.py` on the laptop, which drives a `SimRobot`. The robot's firmware walk then moves the simulated
robot exactly as it moves the real one, and everything that talks to the robot talks to the clone unchanged.

### Running the clone, step by step

The clone has two halves, started in two terminals, in this order. With the real robot the first half is the robot
itself, already running because it is switched on; with the clone it is a program you start.

**Terminal 1: start the robot.**

```bash
clone/run_clone.sh --viewer
```

It starts the simulator bridge (the MuJoCo window is the robot's body), then inside the clone the robot's ROS master,
REST server, move state machine, gait generator, sysconfig and feedback, then the fake hal. Wait about 40 seconds for
these two lines:

```
robot nodes up: /apollo /gait_node /move /rosout /sysconfig /feedback_node
REST server: http://127.0.0.1:9090/v1/  (battery: curl -s http://127.0.0.1:9090/v1/devices/battery)
```

From now on the laptop answers like the robot on port 9090. Leave this terminal running; Ctrl-C there stops the
whole clone.

**Terminal 2: start the GUI and point it at that robot.**

```bash
python3 scripts/web_gui.py --ip 127.0.0.1 --mode robot
```

This is the same command as for the real robot, with the laptop's own address in place of the robot's. Open
`http://localhost:8080/` and use the page in Robot mode: walks, turns, built-in motions, Get up, servos, LEDs. The
GUI's link node is launched inside the clone (the code recognises the local address) instead of over ssh, so the
watchdog, the relay and the logs run as with the robot. Ctrl-C stops the GUI only.

**Instead of the GUI**, any REST or YanAPI client works against `http://127.0.0.1:9090/v1/`, for example
`curl -s http://127.0.0.1:9090/v1/devices/battery` or `python3 tools/record_gait_topics.py --ip 127.0.0.1 --walk 2`.

**Looking inside and stopping.**

```bash
clone/enter_clone.sh                             # a shell inside the clone: rosnode list, rosservice call /hal_battery_read, the robot's Python 2
clone/enter_clone.sh rostopic hz /hal_angles_set # one command inside
clone/stop_clone.sh                              # stop everything the clone started, if Ctrl-C did not
```

**Mistakes that look like success.** Starting terminal 2 before terminal 1 has printed "robot nodes up": the GUI
cannot reach port 9090 and starts in Sim mode, our plain simulator, which looks similar on the page but involves none
of the robot's software. Running `web_gui.py` without `--ip` while the clone is up: two independent simulators side
by side, not connected. Running two clones: the second one fails on the busy ports 9090 and 11311.

**Options of `run_clone.sh`** (passed on to the bridge): `--viewer` the MuJoCo window, `--fixed` the torso held in
the air, `--battery 60` the simulated battery's starting percent, `--stall` hal's servo lock emulated.

Requirements: `qemu-user-static` and `binfmt-support` (Ubuntu packages; `/proc/sys/fs/binfmt_misc/qemu-arm` must
exist), unprivileged user namespaces (Ubuntu 22.04 default), the clone at `../robot_clone` (or `CLONE_DIR`). Logs:
`/tmp/yanshee_clone/` (the clone sees it as `/tmp/log`) and the nodes' own logs in `robot_clone/root/.ros/log/`.

`clone/HAL_COVERAGE.md` lists every service, topic and behaviour of the real hal, who calls it, and what the fake does
(faithful, approximate, or missing: the `.layers` v2 motions, music, the energy-saving mode). Test hooks: `battery.json`,
`button` and `tip` in `/tmp/yanshee_clone/` set the battery, press the button or push the robot over; `sim_bridge.py
--stall` adds hal's servo lock.

What it is for: measuring and shortening the robot's command path (REST server, state machine, gait node: section
"What the REST server sends the gait" in docs/SIM2REAL_FINDINGS.md) without touching the robot, and testing our
link node, GUI and tools against the real firmware's behaviour. What it is not: the servo and IMU timing of the
real robot (those come from the simulator's delay model), the robot's speed (QEMU runs the Python nodes slower than
the Pi in places, faster in others), and the hardware-only nodes (vision, voice, Bluetooth, the STM32).
