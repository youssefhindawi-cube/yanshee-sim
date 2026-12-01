# What the fake hal covers

`clone/inside/fake_hal.py` stands in for UBTECH's servo driver `hal` inside the robot clone. This is the complete
list of what the real hal exposes (read from the robot on 9 Nov 2026, `robot_clone/ROS_RUNTIME_20261109/`, and
from the strings of `/opt/yanshee/lib/hal/hal`), who calls each item in the robot's own code, what the real one was
seen to do, and what the fake does. "Faithful" means the same strings and codes the callers expect, checked against
the callers' parsing code; "approximate" means the behaviour is modelled but the numbers are ours.

## Services (27 of the real hal, plus 2 of nodes the clone does not run)

| Service | Type | Called by | Real behaviour | Fake | Status |
|---|---|---|---|---|---|
| `hal_action` | action | move (hts, gait reset, servos stop), apollo | Plays NAME.hts from `/opt/yanshee/lib/move/hts/` or the user's folder; `stop` ends the current motion; `repeat` (-1 forever); `type` 1 = a `.layers` (v2) motion; `low_power_pass`; refuses on low battery ("Cannot exec action becuase robot is in low battery status!"); returns `total_time` ms | Same, played in the simulator from the clone's own files by the bridge; `stop`, repeat and loop, low-battery refusal, `low_power_pass`, speed levels (very slow 2 .. very fast -2, factors ours). `.layers` motions are refused (binary format, no parser) | faithful; layers missing; speed factors approximate |
| `hal_move_status` | move_status | move (10 places), apollo | `status[]`, `name[]`, `time_stamp[]`: index 0 the .hts motion (`run`/`idle`, its full path), further indexes layers | `["run"]`, `[path]`, `[ms]` while a motion plays, else `["idle"]`, `[""]`, `[0]` | faithful |
| `hal_status_change` | hts_status_change | move | The move node reports its motion state (5 = stop) | 5 stops the current motion; others acknowledged | faithful |
| `hal_servo_set` | servo_write | move (REST servo angles, "adjust posture") | `buf` 17 x 2 hex chars (FF = keep), `time` in 20 ms ticks; result 2 hex chars per servo, 00 ok; refuses in low power | Same; ticks x 20 ms to the simulator; 01 for a locked servo | faithful |
| `hal_new_servo_set` | servo_layer | move (REST v2 servo call) | Layers of ids, angles, runtimes (ticks) | Each layer applied | faithful |
| `hal_servo_read` | servo_read | apollo, sysconfig, our link node | type 0: 17 x 4 hex angles (whole degrees, about 35 ms); type 1: program (limp) mode for the ids in `buf`, 2 hex per servo back; type 2: modes 01 work / 02 program | Same strings and modes, 35 ms pause; a locked servo reads its frozen angle | faithful |
| `hal_servo_active` | servo_active | apollo (work mode) | Work mode for the ids in `buf`; 2 hex per servo back | Same, 00 per servo | faithful |
| `hal_servo_clear` | servo_clear | apollo (before every reset), sysconfig | Clears a servo's self-protection (0 = all) | Clears the lock (bridge `clear`) | faithful |
| `hal_servo_offset_read` | servo_offset_read | our link node, the app | Calibration offset per id (raw units) | The robot's own 17 offsets of 2 Nov 2026 | faithful |
| `hal_servo_offset_write` | servo_offset_write | the app's calibration | Writes an offset | Stored in memory only | faithful (never called on the real robot by us) |
| `hal_servo_calibration` | value_set | the app | Rapid calibration | Acknowledged | stub |
| `hal_battery_read` | battery_read | apollo, sysconfig, upgrade | charging, voltage mV, percent, dc, rc | From the bridge: a `SimBattery` draining with servo effort (`--battery` start percent), or `battery.json` in the log folder | faithful (voltage from a linear fit 7.0-8.1 V) |
| `hal_gyro_read` | gyro_read | apollo, our link node | addr, accel g, gyro deg/s, compass, euler, as arrays [x, y, z] | From the simulator's emulated IMU (the measured axes and conventions of C1-C5) | faithful |
| `hal_board_read` | board_read | our link node | Board temperature | 40 | stub |
| `hal_ext_read` | ext_read | apollo (every add-on sensor endpoint) | slot/addr/type/version/value of add-on sensors | Empty lists, rc 0: this robot has no add-on sensors (H8) | faithful for this robot |
| `hal_sensor_config` | sensor_calibrate_set | apollo | Sensor calibration / configuration | Acknowledged | stub |
| `hal_sensor_report_enable` | sensor_report_enable | apollo (subscriptions) | Enables `/hal_sensor_report` by mask | Mask stored; nothing to report | stub |
| `hal_led_set` | led | apollo, sysconfig, voice, upgrade | type 0 servo / 1 button / 2 camera / 3 mic; mode 0 off, 1 on, 2 breath, 4-6 blink; color 0 white .. 6 cyan | Stored per type | faithful |
| `hal_led_read` | led_reply | apollo | camera and button LED (type, mode, color) | The stored states | faithful |
| `hal_volume_set` | volume_set | sysconfig | Speaker volume | Stored | stub |
| `hal_version_read` | version_read | apollo (versions, gait check), upgrade, our link node | type 0 STM32 "HW1.1_2021082316" (the gait is refused below "HW1.1"), 1 servo firmware "dc.24.4.12", 2 serial number | The robot's own strings; `hal_write_sn` changes type 2 | faithful |
| `hal_write_sn` | string_set | upgrade | Writes the serial number | In memory | faithful (never called on the real robot by us) |
| `hal_upgrade` | i2c_upgrade | upgrade | STM32 / servo firmware upgrade | Acknowledged | stub (never called on the real robot by us) |
| `hal_fallmanager_config` | enable_set | sysconfig (REST fall management on/off) | Enables the fall manager | Enables/disables the fake's fall manager (on by default, as the robot runs) | faithful |
| `hal_robot_fall` | value_get | move (every hts, servos and gait command) | 1 while hal's fall manager is handling a fall, else 0 (a robot merely lying down reads 0) | Same | faithful |
| `hal_robot_shutdown_read` | value_get | move | 1 once a shutdown was ordered | Same | faithful |
| `hal_shutdown_set` | value_set | sysconfig | Powers the robot off after a delay, `/hal_poweroff_signal` | Flag and signal only | approximate |
| `sysconfig_status_get` | value_get | apollo, move | networkconfig's status bits, 0x02 = low battery (REST "lowbattery", code 6) | 0x02 below 30 % off the charger | faithful (other bits unknown) |
| `object_tracking_status` | value_get | apollo | vision: tracking running? | 0 | stub |

## Topics published by hal

| Topic | Type | Subscribers on the robot | Real | Fake |
|---|---|---|---|---|
| `/hal_gyro_report` | gyro_report | apollo, our link node | 19 Hz, addr [104], accel/gyro/compass/euler | Same at 19 Hz from the simulator |
| `/hal_battery_report` | battery_report | upgrade, ubt_crp, device_app, our link node | About every 2 minutes at rest | At start and every 120 s |
| `/action_report` | action_report | apollo, voice, ubt_crp, vision tracking | `name` = the .hts path, `status` start (timestamp 0) / finish (timestamp ms) | Same |
| `/hal_button_info` | Int32 | sysconfig, voice, ubt_crp | Button events | From the test hook file `button` in the log folder |
| `/hal_poweroff_signal` | Int32 | upgrade | On shutdown | On `hal_shutdown_set` |
| `/hal_sensor_report` | sensor_report | apollo, ubt_crp | Add-on sensor readings when enabled | Never (no sensors) |
| `/high_risk_signal` | Int32 | move, apollo, sysconfig, voice | A risky layers motion is playing | Never |
| `/MoveAction/goal` | MoveActionGoal | move | The fall manager's gait "up" goal when a walk is running | The recorded goal text, in the same situation |
| `/feedback_info` | feedback_report | feedback node | Events (robot_poweron, robot_fall, robot_hts_run, robot_servo_run, ...) | The same event names; field contents are ours |

## Topics hal subscribes to

| Topic | Publisher | Real | Fake |
|---|---|---|---|
| `/hal_angles_set` | gait_node (and our link node) | Servo frames: 17 raw units (4096/turn, 65535 = keep), `time` ms; applied whatever the gait status; the neck ignored | Same, straight to the simulator's servo targets |
| `/work_mode` | sysconfig | Energy-saving mode | Stored (the real hal limps the servos in it: not modelled) |
| `/robot_status` | networkconfig | Robot status bits | Stored |
| `/MoveAction/feedback`, `/result`, `/status` | move | hal is an action client for its own goals | Not needed (the fake does not wait for its goal's result) |
| `/hal_mcu_debug` | nobody | MCU debug | Ignored |

## Behaviours

| Behaviour | Evidence | Fake |
|---|---|---|
| Fall manager: fallen posture held 1.0 s, "fall detection, and ready to raise up", `up` goal to the gait if walking, then GetupRear (on the back) or GetupFront (face down), `hal_robot_fall` = 1 meanwhile; no detection while hal plays a motion itself (a get-up starts lying down) | hal log of 9 Nov 2026 19:56:34-44; 29 Oct and 2 Nov sessions; a GetupRear played from standing on the robot does not trigger a second one | Same sequence and timing from the simulator's IMU; quiet during a motion and 2 s after; up to 3 tries 3 s apart; `hal_fallmanager_config` turns it off. Verified on the clone 9 Nov: a 9 N push to the back, GetupRear 2 s later, upright again. "Fall caused by human beings" (picked up) is not distinguished |
| Low battery lockout under 30 %: actions and servo commands refused, status bit 0x02 ("lowbattery") | hal strings; REST code 6 on the robot | Same; ends on the charger |
| Servo self-protection: a servo driven into an obstacle locks (frozen readback, every command false, reset fails) until program mode / `hal_servo_clear` / reset | 29 Oct and 2 Nov (NeckLR, ShoulderFlex, hip rolls) | `sim_bridge.py --stall`: a servo more than 20 deg from its target for 2 s locks; off by default (the simulator's torques differ from the robot's) |
| Encoders read in whole degrees, about 35 ms per read | B4, 29 Oct | Whole degrees, 35 ms pause |
| hal_servo_set runtimes in 20 ms ticks | apollo divides ms by 20; move's "adjust posture" sends 10 | ticks x 20 |
| Frames on `/hal_angles_set` applied from any publisher; neck ignored | 29 Oct (SwayStep through the topic) | Same |
| Versions and serial number | A7, our link logs | The robot's strings |
| Button presses, shutdown | hal strings | Test hook, flag and signal |

## Not covered

- `.layers` (v2) motions: the file format is binary and undocumented; `hal_action` with `type` 1 is refused.
- Music that some motions play (hal_sound), the microphone LED behaviour, the STM32 upgrade path.
- Energy-saving mode's effect on the servos, the "fall caused by a human" exception, servo temperature protection.
- The real servo and IMU timing (76-124 ms servo, 53 ms IMU): the simulator's delay model stands in (robot.py).
- Add-on POGO sensors: none are fitted to this robot, so `hal_ext_read` answers empty and `/hal_sensor_report` is silent.

## Test hooks (files in `/tmp/yanshee_clone/`, the clone's `/tmp/log`)

| File | Effect |
|---|---|
| `battery.json` | `{"percent": 20, "charging": 0}`: the battery every reader sees, until the file is removed (the simulator's draining battery otherwise) |
| `button` | One line with the event number: one `/hal_button_info` message, then the file is removed |
| `tip` | `back`, or `front 1.5 12` (direction, seconds, newtons): a push at the head of the simulated robot; the real one is never pushed |
| `sim_bridge.py --stall` | hal's servo lock emulated; `--battery 60` starts the simulated battery at 60 % |
