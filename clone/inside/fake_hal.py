#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""hal, faked: runs INSIDE the robot clone (Python 2, ROS Kinetic) in place of UBTECH's servo driver.

The real hal (/opt/yanshee/lib/hal/hal, C++) owns the STM32 servo board over /dev/ttyACM0 and the IMU, LEDs,
battery, buttons and add-on sensors over i2c. This stand-in offers the same ROS interface, read from the robot
itself on 9 Nov 2026 (ROS_RUNTIME_20261109/: 27 services, 9 topics published, 7 subscribed) and from the callers in
the robot's own code (the REST server apollo, the move state machine, sysconfig, upgrade, our link node), and it
behaves as the real one was seen to behave (docs/SIM2REAL_FINDINGS.md, the robot's hal log lines, the 9 Nov fall).
Every servo command and sensor read goes to clone/sim_bridge.py on the laptop (TCP 127.0.0.1:17777, one JSON per
line), which drives the MuJoCo simulator. clone/HAL_COVERAGE.md lists every service and topic with what the real one
does, what this one does, and what is approximate.

Started by clone/run_clone.sh after the robot's own nodes:  python2 /tmp/clone/fake_hal.py
Test hooks (files in the clone's /tmp/log, which is /tmp/yanshee_clone on the laptop): `button` holding an event
number is published once on /hal_button_info and removed; the bridge reads `battery.json` and `tip` there.
"""
from __future__ import print_function

import json
import os
import socket
import sys
import threading
import time

import rospy
from std_msgs.msg import Int32
from ubt_msgs.msg import MoveActionGoal, action_report, angles_set, battery_report, gyro_report
from ubt_msgs.srv import (action, actionResponse, battery_read, battery_readResponse, board_read, board_readResponse,
                          enable_set, enable_setResponse, ext_read, ext_readResponse, gyro_read, gyro_readResponse,
                          hts_status_change, hts_status_changeResponse, i2c_upgrade, i2c_upgradeResponse, led,
                          ledResponse, led_reply, led_replyResponse, move_status, move_statusResponse,
                          sensor_calibrate_set, sensor_calibrate_setResponse, sensor_report_enable,
                          sensor_report_enableResponse, servo_active, servo_activeResponse, servo_clear,
                          servo_clearResponse, servo_layer, servo_layerResponse, servo_offset_read,
                          servo_offset_readResponse, servo_offset_write, servo_offset_writeResponse, servo_read,
                          servo_readResponse, servo_write, servo_writeResponse, string_set, string_setResponse,
                          value_get, value_getResponse, value_set, value_setResponse, version_read,
                          version_readResponse, volume_set, volume_setResponse)
try:
    from feedback.msg import feedback_report
except ImportError:  # the feedback package is the robot's; absent only in a test harness
    feedback_report = None

BRIDGE = ("127.0.0.1", 17777)
CONTROL_DIR = "/tmp/log"  # the laptop's /tmp/yanshee_clone, bound into the clone by enter_clone.sh
NAMES = ["RightShoulderRoll", "RightShoulderFlex", "RightElbowFlex", "LeftShoulderRoll", "LeftShoulderFlex",
         "LeftElbowFlex", "RightHipLR", "RightHipFB", "RightKneeFlex", "RightAnkleFB", "RightAnkleUD", "LeftHipLR",
         "LeftHipFB", "LeftKneeFlex", "LeftAnkleFB", "LeftAnkleUD", "NeckLR"]  # hal's servo order, ids 1..17
UNITS_PER_DEG = 4096 / 360.0  # /hal_angles_set: raw units, 65535 = leave the servo alone
KEEP = 65535
TICK_MS = 20  # hal's servo runtimes are in 20 ms ticks (the REST server divides its milliseconds by 20)
GYRO_HZ = 19.0  # measured on the robot (hal: "set gyro report frequency")
BATTERY_REPORT_S = 120.0  # hal logs "Battery status" every 2 minutes at rest (9 Nov 2026); one report at start too
ENCODER_READ_S = 0.035  # hal_servo_read takes about 35 ms on the robot
LOW_BATTERY = 30  # below this hal refuses actions and servo commands ("robot is in low battery status")
# hal_version_read: type 0 the STM32 board (the REST server refuses the gait below "HW1.1"), 1 the servo firmware,
# 2 the serial number (hal_write_sn changes it). The strings are the robot's own (robot_dump/robot_logs, A7).
VERSIONS = {0: "HW1.1_2021082316", 1: "dc.24.4.12", 2: "AAH001UBT60000030"}
# hal_servo_offset_read per servo id: the robot's own calibration offsets (2 Nov 2026, after the app's calibration)
OFFSETS = [55, -72, -45, -10, -103, 89, 31, 192, 96, -16, 25, 48, -19, -65, 135, -40, -121]
# hal_action speed_level, as the REST server sends it: very slow 2, slow 1, normal 0, fast -1, very fast -2.
# The factors are ours (hal's are not documented); the motion files themselves carry the normal timing.
SPEED = {2: 0.5, 1: 0.75, 0: 1.0, -1: 1.25, -2: 1.5}
# the fall manager (hal_dbus.cpp dealRobotFall), as logged on 9 Nov 2026: a fallen posture for 1.0 s, then
# "fall detection, and ready to raise up", a gait "up" goal when a walk is running, then GetupRear or GetupFront
FALL_CONFIRM_S = 1.0
FALL_RETRY_S = 3.0
FALL_MAX_TRIES = 3
UP_GOAL = ('{\n\t"version":\t1,\n\t"controlInfo":\t{\n\t\t"service":\t"gait",\n\t\t"type":\t"hold",\n\t\t"operation":\t"up"\n\t},'
           '\n\t"data":\t{\n\t\t"period":\t1,\n\t\t"speed_v":\t0,\n\t\t"speed_h":\t0,\n\t\t"arm_wave":\tfalse,\n\t\t"steps":\t1\n\t},'
           '\n\t"uuid":\t0\n}')  # hal's own goal text, recorded on /MoveAction/goal
HTS_STOP_STATUS = 5  # hal_status_change: "5 means stop" (move node)
MOTION_SETTLE_S = 2.0  # no fall detection while hal plays a motion and this long after it (a get-up starts lying down)


class BridgeClient(object):
    """One TCP connection to the simulator bridge; reconnects when it drops. request() returns a dict or None."""

    def __init__(self, addr):
        self.addr = addr
        self.sock = None
        self.f = None
        self.lock = threading.Lock()

    def _connect(self):
        s = socket.create_connection(self.addr, timeout=5)
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock, self.f = s, s.makefile("rb")

    def request(self, op, **kw):
        kw["op"] = op
        with self.lock:
            for attempt in (1, 2):
                try:
                    if self.sock is None:
                        self._connect()
                    self.sock.sendall(json.dumps(kw) + "\n")
                    line = self.f.readline()
                    if not line:
                        raise socket.error("bridge closed")
                    return json.loads(line)
                except (socket.error, ValueError) as e:
                    try:
                        if self.sock:
                            self.sock.close()
                    except socket.error:
                        pass
                    self.sock = self.f = None
                    if attempt == 2:
                        rospy.logwarn_throttle(5, "sim bridge unreachable: %s" % e)
        return None


def hex2(v):
    return "%02X" % max(0, min(255, int(round(v))))


def hex4(v):
    return "%04X" % max(0, min(65535, int(round(v))))


class FakeHal(object):
    def __init__(self, bridge=None, control_dir=CONTROL_DIR, start_timers=True):
        self.bridge = bridge or BridgeClient(BRIDGE)
        self.control_dir = control_dir
        self.modes = dict((n, "work") for n in NAMES)
        self.last_angles = dict((n, 90) for n in NAMES)
        self.stalled = set()  # servo names hal has locked (the bridge's stall emulation, --stall)
        self.motion = None  # (hts path, started, total_ms) while a motion plays
        self.battery = {"percent": 80, "voltage": 7700, "charging": 0}
        self.leds = {1: (1, 1, 3), 2: (2, 0, 0), 3: (3, 0, 0), 0: (0, 0, 0)}  # type -> (type, mode, color): button blue on
        self.volume = (True, True, 50, 50)
        self.fall_manager_on = True  # as the robot runs (2 Nov and 9 Nov 2026: hal stood it up by itself)
        self.handling_fall = False  # hal_robot_fall is 1 while the fall manager works
        self.shutdown = 0
        self.report_mask = 0
        self.offsets = list(OFFSETS)
        self.versions = dict(VERSIONS)
        self.work_mode = 0
        self.robot_status = 0
        self.frames = 0
        self.last_frame_t = 0.0
        self.fallen_since = None
        self.fall_tries = 0
        self.motion_ended_t = 0.0  # the fall manager stays quiet while a motion plays and shortly after
        self.lock = threading.Lock()
        # topics the real hal publishes
        self.pub_gyro = rospy.Publisher("/hal_gyro_report", gyro_report, queue_size=10)
        self.pub_batt = rospy.Publisher("/hal_battery_report", battery_report, queue_size=2)
        self.pub_action = rospy.Publisher("/action_report", action_report, queue_size=10)
        self.pub_button = rospy.Publisher("/hal_button_info", Int32, queue_size=5)
        self.pub_poweroff = rospy.Publisher("/hal_poweroff_signal", Int32, queue_size=1)
        self.pub_risk = rospy.Publisher("/high_risk_signal", Int32, queue_size=1)
        self.pub_goal = rospy.Publisher("/MoveAction/goal", MoveActionGoal, queue_size=2)
        self.pub_feedback = rospy.Publisher("/feedback_info", feedback_report, queue_size=10) if feedback_report else None
        # and subscribes to
        rospy.Subscriber("/hal_angles_set", angles_set, self.on_frame, queue_size=200)
        rospy.Subscriber("/work_mode", Int32, self.on_work_mode, queue_size=1)
        rospy.Subscriber("/robot_status", Int32, self.on_robot_status, queue_size=1)
        srv = [("hal_action", action, self.s_action),
               ("hal_battery_read", battery_read, self.s_battery),
               ("hal_board_read", board_read, lambda r: board_readResponse(40, 0)),
               ("hal_ext_read", ext_read, lambda r: ext_readResponse([], [], [], [], [], 0)),  # no add-on sensors fitted
               ("hal_fallmanager_config", enable_set, self.s_fallmanager),
               ("hal_gyro_read", gyro_read, self.s_gyro),
               ("hal_led_read", led_reply, self.s_led_read),
               ("hal_led_set", led, self.s_led_set),
               ("hal_move_status", move_status, self.s_move_status),
               ("hal_new_servo_set", servo_layer, self.s_new_servo_set),
               ("hal_robot_fall", value_get, lambda r: value_getResponse(1 if self.handling_fall else 0)),
               ("hal_robot_shutdown_read", value_get, lambda r: value_getResponse(self.shutdown)),
               ("hal_sensor_config", sensor_calibrate_set, lambda r: sensor_calibrate_setResponse(0)),
               ("hal_sensor_report_enable", sensor_report_enable, self.s_report_enable),
               ("hal_servo_active", servo_active, self.s_servo_active),
               ("hal_servo_calibration", value_set, lambda r: value_setResponse(0)),
               ("hal_servo_clear", servo_clear, self.s_servo_clear),
               ("hal_servo_offset_read", servo_offset_read, self.s_offset_read),
               ("hal_servo_offset_write", servo_offset_write, self.s_offset_write),
               ("hal_servo_read", servo_read, self.s_servo_read),
               ("hal_servo_set", servo_write, self.s_servo_set),
               ("hal_shutdown_set", value_set, self.s_shutdown_set),
               ("hal_status_change", hts_status_change, self.s_status_change),
               ("hal_upgrade", i2c_upgrade, lambda r: i2c_upgradeResponse(0)),
               ("hal_version_read", version_read, self.s_version),
               ("hal_volume_set", volume_set, self.s_volume),
               ("hal_write_sn", string_set, self.s_write_sn),
               # services of robot nodes the clone does not run, that the REST server and move node call first
               ("sysconfig_status_get", value_get, self.s_status_get),  # networkconfig: status bits, 0x02 = low battery
               ("object_tracking_status", value_get, lambda r: value_getResponse(0))]  # vision: nothing tracking
        self.services = [rospy.Service(name, cls, fn) for name, cls, fn in srv]
        if start_timers:
            rospy.Timer(rospy.Duration(1.0 / GYRO_HZ), self.tick_gyro)
            rospy.Timer(rospy.Duration(BATTERY_REPORT_S), self.tick_battery)
            rospy.Timer(rospy.Duration(0.2), self.tick_control)
            rospy.Timer(rospy.Duration(0.2), self.tick_fall)
            threading.Timer(1.0, lambda: self.tick_battery(None)).start()
        self.feedback("robot_poweron", "hal", "fake hal up")
        rospy.loginfo("fake hal up: %d services, gyro at %.0f Hz, battery report every %.0f s, fall manager %s, bridge %s:%d"
                      % (len(srv), GYRO_HZ, BATTERY_REPORT_S, "on" if self.fall_manager_on else "off", BRIDGE[0], BRIDGE[1]))

    # ---- helpers
    def feedback(self, event, kind, info, duration=0):
        """hal's events for the feedback node (the field contents are our reading of the message, not hal's exact text)."""
        if self.pub_feedback:
            try:
                self.pub_feedback.publish(feedback_report(type=kind, event=event, info=str(info), duration=int(duration)))
            except Exception:  # noqa: BLE001
                pass

    @property
    def low_power(self):
        return self.battery["percent"] < LOW_BATTERY and not self.battery["charging"]

    def _angles_now(self):
        rep = self.bridge.request("read")
        if rep and rep.get("ok"):
            self.last_angles.update(dict((k, int(round(v))) for k, v in rep["angles"].items() if k in self.modes))
            self.stalled = set(rep.get("stalled") or [])
        return self.last_angles

    @staticmethod
    def _ids(buf):
        """Servo names from hal's id string: 2 decimal digits per servo, ids 1..17."""
        out = []
        buf = buf or ""
        for i in range(len(buf) // 2):
            try:
                sid = int(buf[2 * i:2 * i + 2])
            except ValueError:
                continue
            if 1 <= sid <= 17:
                out.append(NAMES[sid - 1])
        return out

    def _result(self):
        """Per-servo result string, 2 hex chars each: 00 ok, 01 failed (a locked servo), for all 17."""
        return "".join("01" if n in self.stalled else "00" for n in NAMES)

    # ---- subscriptions
    def on_frame(self, msg):
        """Servo frames from the gait node (and from our link node): raw units, 65535 = keep; hal applies them whatever
        the gait status and ignores the neck on this topic."""
        angles = {}
        for i, raw in enumerate(msg.angles[:17]):
            if raw != KEEP and i != 16:
                angles[NAMES[i]] = raw / UNITS_PER_DEG
        if angles and not self.low_power:
            self.frames += 1
            self.last_frame_t = time.time()
            self.last_angles.update(dict((k, int(round(v))) for k, v in angles.items()))
            self.bridge.request("frame", angles=angles, ms=int(msg.time) or TICK_MS)

    def on_work_mode(self, msg):
        self.work_mode = int(msg.data)  # sysconfig's energy-saving mode; the real hal limps the servos in it

    def on_robot_status(self, msg):
        self.robot_status = int(msg.data)

    # ---- timers
    def tick_gyro(self, _ev):
        rep = self.bridge.request("imu")
        if not rep or not rep.get("ok"):
            return
        g = rep["imu"]
        self.pub_gyro.publish(gyro_report(addr=[104], accel_data=[g["accel-x"], g["accel-y"], g["accel-z"]],
                                          gyro_data=[g["gyro-x"], g["gyro-y"], g["gyro-z"]],
                                          compass_data=[g.get("compass-x", 0.0), g.get("compass-y", 0.0), g.get("compass-z", 0.0)],
                                          euler_data=[g["euler-x"], g["euler-y"], g["euler-z"]]))

    def tick_battery(self, _ev):
        rep = self.bridge.request("battery")
        if rep and rep.get("ok"):
            self.battery = {"percent": int(rep["percent"]), "voltage": int(rep["voltage"]), "charging": int(rep["charging"])}
        b = self.battery
        rospy.loginfo("Battery status: charge(%d),percent(%d),voltage(%dmv)." % (b["charging"], b["percent"], b["voltage"]))
        self.pub_batt.publish(battery_report(charging=b["charging"], voltage=b["voltage"], percent=b["percent"], dc=b["charging"]))

    def tick_control(self, _ev):
        """Test hooks: a file `button` in the control folder is one button event (0 short, 1 double, 2 long press)."""
        p = os.path.join(self.control_dir, "button")
        if os.path.exists(p):
            try:
                with open(p) as f:
                    ev = int((f.read().strip() or "0"))
                os.remove(p)
            except (OSError, ValueError):
                return
            rospy.loginfo("Detected push button event. Action status: %d" % ev)
            self.pub_button.publish(Int32(ev))

    def tick_fall(self, _ev):
        """The fall manager: a fallen posture (the simulator's IMU) held FALL_CONFIRM_S, then the real hal's sequence."""
        if not self.fall_manager_on or self.handling_fall or self.low_power:
            return
        if self.motion is not None or time.time() - self.motion_ended_t < MOTION_SETTLE_S:
            self.fallen_since = None  # a motion hal plays itself (a get-up, a dance on the floor) is not a fall
            return
        rep = self.bridge.request("fallen")
        if not rep or not rep.get("ok"):
            return
        now = time.time()
        if not rep["fallen"]:
            self.fallen_since = None
            self.fall_tries = 0
            return
        if self.fallen_since is None:
            self.fallen_since = now
            rospy.loginfo("start to fall detection")
            return
        if now - self.fallen_since < FALL_CONFIRM_S:
            return
        level = 2 if rep.get("euler_x", 180) > 90 else 1  # 2: on its back (euler-x near 180), 1: face down (near 0)
        rospy.loginfo("fall detection, and ready to raise up !")
        rospy.loginfo("receive fall_level %d" % level)
        self.handling_fall = True
        self.fallen_since = None
        self.feedback("robot_fall", "hal", "fall_level %d" % level)
        threading.Thread(target=self._raise_up, args=(level,)).start()

    def _raise_up(self, level):
        try:
            if time.time() - self.last_frame_t < 1.0:  # a walk is running: ask the gait to stand up first
                rospy.loginfo("dealRobotFall --> request up")
                goal = MoveActionGoal()
                goal.goal.input = UP_GOAL
                self.pub_goal.publish(goal)
                t_end = time.time() + 2.0
                while time.time() < t_end and time.time() - self.last_frame_t < 0.5:
                    time.sleep(0.1)
            name = "GetupRear" if level == 2 else "GetupFront"
            rospy.loginfo("start to raise up!")
            total, rc = self._play(name, 1, 0)
            if rc == 0:
                time.sleep(total / 1000.0 + 1.0)
            else:
                time.sleep(1.0)
            rep = self.bridge.request("fallen")
            self.fall_tries += 1
            if rep and rep.get("ok") and rep["fallen"] and self.fall_tries < FALL_MAX_TRIES:
                time.sleep(FALL_RETRY_S)
                self.handling_fall = False  # the next tick confirms the posture again and tries once more
                return
            if rep and rep.get("ok") and rep["fallen"]:
                rospy.logwarn("fall manager: still down after %d get-ups; giving up (Get up by hand)" % self.fall_tries)
            self.fall_tries = 0
        finally:
            self.handling_fall = False

    # ---- sensors
    def s_gyro(self, req):
        rep = self.bridge.request("imu")
        if not rep or not rep.get("ok"):
            return gyro_readResponse([], [], [], [], [], 1)
        g = rep["imu"]
        return gyro_readResponse([104], [g["accel-x"], g["accel-y"], g["accel-z"]], [g["gyro-x"], g["gyro-y"], g["gyro-z"]],
                                 [g.get("compass-x", 0.0), g.get("compass-y", 0.0), g.get("compass-z", 0.0)],
                                 [g["euler-x"], g["euler-y"], g["euler-z"]], 0)

    def s_battery(self, req):
        rep = self.bridge.request("battery")
        if rep and rep.get("ok"):
            self.battery = {"percent": int(rep["percent"]), "voltage": int(rep["voltage"]), "charging": int(rep["charging"])}
        b = self.battery
        return battery_readResponse(b["charging"], b["voltage"], b["percent"], b["charging"], 0)

    def s_status_get(self, req):
        """networkconfig's sysconfig_status_get: robot status bits; 0x02 = low battery (the REST server and the move
        node refuse walks and motions on it, "lowbattery")."""
        return value_getResponse(0x02 if self.low_power else 0)

    def s_report_enable(self, req):
        self.report_mask = int(req.imask)
        return sensor_report_enableResponse(0)

    # ---- servos. hal's strings: ids as 2 decimal digits, angles as hex, results 2 hex chars (00 = ok)
    def s_servo_read(self, req):
        if req.type == 0:  # angles of all 17 servos, 4 hex chars each; a locked servo reads its frozen value
            time.sleep(ENCODER_READ_S)
            a = self._angles_now()
            return servo_readResponse("".join(hex4(max(0, min(180, a[n]))) for n in NAMES), 0)
        if req.type == 1:  # program (limp) mode for the ids in buf; the answer carries the angles, 2 hex chars each
            names = self._ids(req.buf)
            for n in names:
                self.modes[n] = "program"
            self.stalled -= set(names)  # limp clears a lock (program -> work -> reset freed the robot's servos)
            self.bridge.request("mode", mode="program", names=names)
            a = self._angles_now()
            return servo_readResponse("".join(hex2(max(0, min(180, a[n]))) for n in NAMES), 0)
        if req.type == 2:  # modes, 2 chars each: 01 work, 02 program
            return servo_readResponse("".join("02" if self.modes[n] == "program" else "01" for n in NAMES), 0)
        return servo_readResponse("", 1)

    def s_servo_active(self, req):
        names = self._ids(req.buf)
        for n in names:
            self.modes[n] = "work"
        self.bridge.request("mode", mode="work", names=names)
        return servo_activeResponse(self._result(), 0)

    def s_servo_set(self, req):
        """buf: 17 x 2 hex chars (FF = leave alone), time in 20 ms ticks (the REST server sends ms / 20; the move
        node's "adjust posture" sends 10 = 200 ms)."""
        if self.low_power:
            rospy.logwarn("Cannot control servo because robot is in low power status!")
            return servo_writeResponse("", 1)
        angles = {}
        buf = req.buf or ""
        for i in range(min(len(buf) // 2, 17)):
            h = buf[2 * i:2 * i + 2]
            if h.upper() != "FF":
                try:
                    angles[NAMES[i]] = int(h, 16)
                except ValueError:
                    pass
        ms = max(TICK_MS, int(req.time) * TICK_MS)
        if angles:
            self.last_angles.update(angles)
            self.bridge.request("set", angles=angles, ms=ms)
            self.feedback("robot_servo_run", "hal", json.dumps(angles), ms)
        return servo_writeResponse(self._result(), 0)

    def s_new_servo_set(self, req):
        """The layered servo call (REST v2): each layer names servos, angles and a runtime in ticks."""
        if self.low_power:
            return servo_layerResponse(1)
        for layer in req.layers:
            angles = {}
            for sid, ang in zip(layer.id, layer.angles):
                if 1 <= sid <= 17:
                    angles[NAMES[sid - 1]] = int(ang)
            ticks = int(layer.runtime[0]) if len(layer.runtime) else 10
            if angles:
                self.last_angles.update(angles)
                self.bridge.request("set", angles=angles, ms=max(TICK_MS, ticks * TICK_MS))
        return servo_layerResponse(0)

    def s_servo_clear(self, req):
        """Clear a servo's self-protection (0 = all): the REST server calls it before every reset."""
        if int(req.id) == 0:
            names = list(NAMES)
        else:
            names = [NAMES[int(req.id) - 1]] if 1 <= int(req.id) <= 17 else []
        self.stalled -= set(names)
        self.bridge.request("clear", names=names)
        return servo_clearResponse(0)

    def s_offset_read(self, req):
        sid = int(req.id)
        return servo_offset_readResponse(self.offsets[sid - 1] if 1 <= sid <= 17 else 0, 0 if 1 <= sid <= 17 else 1)

    def s_offset_write(self, req):
        sid = int(req.id)
        if 1 <= sid <= 17:
            self.offsets[sid - 1] = int(req.offset)
            return servo_offset_writeResponse(0)
        return servo_offset_writeResponse(1)

    # ---- motions by name (.hts), played by the bridge from the clone's own motion files
    def _play(self, name, repeat, speed_level):
        rep = self.bridge.request("action", name=name, speed=SPEED.get(int(speed_level), 1.0), repeat=int(repeat))
        if not rep or not rep.get("ok"):
            rospy.logwarn("hal_action %s: %s" % (name, rep and rep.get("error")))
            return 0, 1
        total = int(rep["total_time"])
        path = rep.get("path") or "/opt/yanshee/lib/move/hts/%s.hts" % name
        mine = (path, time.time(), total)
        self.motion = mine
        rospy.loginfo("Publish action[%s] status[start] timestamp[0]" % path)
        self.pub_action.publish(action_report(name=path, current_time=0, total_time=total, status="start", timestamp=0))
        self.feedback("robot_hts_run", "hal", path, total)

        def finish():
            deadline = time.time() + total / 1000.0 + 0.3
            while time.time() < deadline and self.motion is mine:
                st = self.bridge.request("status")
                if st and st.get("ok") and not st.get("running"):
                    break
                time.sleep(0.1)
            if self.motion is mine:
                self.motion = None
            self.motion_ended_t = time.time()
            now = int(time.time() * 1000)
            rospy.loginfo("Publish action[%s] status[finish] timestamp[%d]" % (path, now))
            self.pub_action.publish(action_report(name=path, current_time=total, total_time=total, status="finish", timestamp=now))
        threading.Thread(target=finish).start()
        return total, 0

    def _stop_motion(self):
        m = self.motion
        self.bridge.request("stop")
        self.motion = None
        self.motion_ended_t = time.time()
        if m:
            now = int(time.time() * 1000)
            self.pub_action.publish(action_report(name=m[0], current_time=int((time.time() - m[1]) * 1000), total_time=m[2],
                                                  status="finish", timestamp=now))

    def s_action(self, req):
        """hal_action(name, repeat, blockly_dir, user_name, time_stamp, low_power_pass, type, speed_level).
        name 'stop' ends the current motion; repeat -1 loops until stopped; type 1 is a layers (.layers) motion,
        which the clone cannot play (binary format); low_power_pass lets a motion run on a low battery."""
        if req.name == "stop":
            self._stop_motion()
            return actionResponse(0, 0)
        if self.shutdown:
            return actionResponse(0, 1)
        if self.low_power and not int(req.low_power_pass):
            rospy.logwarn("Cannot exec action becuase robot is in low battery status!")
            return actionResponse(0, 1)
        if int(req.type) == 1:
            rospy.logwarn("hal_action %s: a layers (v2) motion; the clone plays .hts motions only" % req.name)
            return actionResponse(0, 1)
        total, rc = self._play(req.name, req.repeat if req.repeat else 1, req.speed_level)
        return actionResponse(total, rc)

    def s_move_status(self, req):
        """status[], name[], time_stamp[]: index 0 the .hts motion (run/idle, its path), further indexes the layers."""
        m = self.motion
        if m:
            return move_statusResponse(["run"], [m[0]], [int(m[1] * 1000)])
        return move_statusResponse(["idle"], [""], [0])

    def s_status_change(self, req):
        """The move node tells hal about the motion state it drives (5 = stop)."""
        if int(req.next_act_status) == HTS_STOP_STATUS and self.motion:
            self._stop_motion()
        return hts_status_changeResponse(0)

    # ---- the rest of the board
    def s_version(self, req):
        return version_readResponse(self.versions.get(int(req.type), VERSIONS[0]), 0)

    def s_write_sn(self, req):
        self.versions[2] = str(req.data)
        return string_setResponse(0)

    def s_led_set(self, req):
        """type: 0 servo, 1 button, 2 camera, 3 mic; mode: 0 off, 1 on, 2 breath, 4 blink_l, 5 blink, 6 blink_h;
        color: 0 white .. 6 cyan (the REST server's tables)."""
        self.leds[int(req.type)] = (int(req.type), int(req.mode), int(req.color))
        return ledResponse(0)

    def s_led_read(self, req):
        c = self.leds.get(2, (2, 0, 0))
        b = self.leds.get(1, (1, 0, 0))
        return led_replyResponse(c[0], c[1], c[2], b[0], b[1], b[2], 0)

    def s_volume(self, req):
        self.volume = (bool(req.left_ch_en), bool(req.right_ch_en), int(req.left_ch_volume), int(req.right_ch_volume))
        rospy.loginfo("hal write volume : %d" % self.volume[2])
        return volume_setResponse(0)

    def s_fallmanager(self, req):
        self.fall_manager_on = bool(req.enable)
        rospy.loginfo("FallmanagerConfig srv value:%d is received." % int(bool(req.enable)))
        if not self.fall_manager_on:
            rospy.loginfo("Fall manager function is closed.")
        return enable_setResponse(0)

    def s_shutdown_set(self, req):
        """hal_shutdown_set: the robot powers off after a delay; here only the flag and the signal."""
        self.shutdown = 1
        self.pub_poweroff.publish(Int32(int(req.data)))
        return value_setResponse(0)


def main():
    rospy.init_node("hal")
    FakeHal()
    rospy.spin()


if __name__ == "__main__":
    main()
