"""Relay controller: the one object the web GUI drives (see docs/ARCHITECTURE.md sections 1, 2 and 4).

    from yanshee_sim.controller import Controller
    ctl = Controller()                          # mode "sim": commands go to the simulator
    ctl.play_action("wave", "right")
    ctl.connect("192.168.3.13"); ctl.set_mode("both")   # simulator and real robot together
    ctl.set_servos({"NeckLR": 60}, runtime=800)          # through the safety gate
    ctl.stop_all()

Modes: "sim" (simulator only), "robot" (real robot only; the sim shows the robot's servo readback at
4 Hz) and "both" (each command to both; for robot-only built-ins, gait and dances the sim follows the
robot's readback until the activity ends). Every command bound for the robot passes the safety gate:
servo limits (clamp + warning), self-collision along the path from the estimated in-flight pose
(refused), a speed cap (runtime stretched), motion-file validation and sweep from the current pose,
and a 30 % battery floor for motions. Robot errors never raise: methods return {"ok": False, "error"}
and log an event. Long operations run in one cancellable activity thread; a new one cancels the old.

Race rules: every motion command reads the STOP generation together with its targets before it waits for
anything (_snapshot). STOP, a mode switch and a disconnect bump the generation, so a command that was
waiting for the previous activity to end is refused afterwards instead of reaching the old targets; one
that slips past the check is undone (robot stops and holds). Commands that arrive while a STOP or mode
switch is still running are refused.
"""
import atexit
import collections
import itertools
import glob
import json
import logging
import math
import os
import re
import threading
import time
import weakref
from collections import deque

from . import motion as motion_mod
from . import appwalk, recovery, sim_extras
from .walkstats import WalkStats
from . import hts, robot_stream
from .robot_stream import hts_copy
from .shadow import Shadow
from .mirror import SimToRobot
from .rest import SPEEDS, RobotUnreachable
from .robot import LED_COLORS, LED_MODES, ROOT, SERVO_MODES, RealRobot, SimRobot, is_system_motion
from .servos import LIMITS, MAX_RUNTIME_MS, MIN_RUNTIME_MS, NAMES, RESET_POSE, check_angles, clamp_angles

log = logging.getLogger(__name__)

MODES = ("sim", "robot", "both")
MIN_BATTERY = 30  # % below which motions, built-ins and gait are refused (the robot itself says "lowbattery")
FALL_DEG = 45  # torso tilt that counts as fallen
TWIN_PERIOD_S = 0.25  # robot readback -> sim (4 Hz)
ROBOT_LOST_S = 5.0  # a robot activity ends with an error after this long without any answer from the robot
GAIT_LEASE_S = 1.5  # default dead-man lease for open-ended walking from the web GUI (refreshed by keepalives)
LEG_SERVOS = tuple(n for n in NAMES if any(k in n for k in ("Hip", "Knee", "Ankle")))
USER_MOTIONS_DIR = os.path.join(ROOT, "motions")
FALLBACK_MOTION_LIST = os.path.join(ROOT, "tests", "data", "motion_list_real.json")
FALLBACK_FIRST_LAYERED = "Track_TurnR"  # the captured list is hts motions, then layered (v2) ones
NAME_RE = re.compile(r"^[A-Za-z0-9_-]+$")
# playback speed multiplier for the robot's speed words (the robot's own durations scale about like this)
SPEED_FACTOR = {"very slow": 0.5, "slow": 1 / 1.5, "normal": 1.0, "fast": 1 / 0.75, "very fast": 2.0}
SPEED_PERIOD = {"very slow": 5, "slow": 4, "normal": 2, "fast": 1, "very fast": 1}  # sim "walk" -> gait period
DANCES = {"WakaWaka", "LittleApple", "GangnamStyle", "HappyBirthday", "SorrySorry", "WeAreTakingOff",
          "SweetAndSour", "SiegeOfTroy", "CombinationOfSongs"}
# parametric built-ins: name, directions, category
PARAMETRIC = [("raise", ("left", "right", "both"), "gestures"), ("wave", ("left", "right", "both"), "gestures"),
              ("stretch", ("left", "right", "both"), "gestures"), ("come on", ("left", "right", "both"), "gestures"),
              ("bend", ("left", "right"), "gestures"), ("head", ("forward", "left", "right"), "gestures"),
              ("bow", (), "gestures"), ("crouch", (), "gestures"), ("reset", (), "gestures"),
              ("walk", ("forward", "backward", "left", "right"), "locomotion"),
              ("turn around", ("left", "right"), "locomotion")]
PARAM_BY_NAME = {p[0]: p for p in PARAMETRIC}
WALK_PARAMS = {"forward": (3, 0), "backward": (-3, 0), "left": (0, 3), "right": (0, -3)}  # (speed_v, speed_h)
PHOTO_RESOLUTIONS = ("320x240", "640x480", "1280x720", "1920x1080")  # robot camera (YanAPI: max 1920x1080)
VISION_TASKS = {**{f"face:{t}": ("face", t) for t in
                   ("recognition", "quantity", "age", "age_group", "gender", "expression", "mask", "glass")},
                "gesture": ("hand", "gesture"), "color": ("color", "color_detect"),
                "object": ("object", "recognition"), "qr": ("qr", "")}


class ModeError(ValueError):
    """The requested mode needs a connected robot, or is not one of MODES."""


def _num(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


class _NoSim:
    """SimToRobot wants a sim to mirror; the gate is fed by the controller instead."""

    def jump_to(self, angles):
        pass

    def get_target_angles(self):
        return {}


class RobotGate(SimToRobot):
    """SimToRobot used as a command gate: tracks every command sent to the robot so the speed cap and
    the collision sweep start from the estimated in-flight pose. Not thread-safe: the controller locks it."""

    def __init__(self, robot, checker, max_speed_deg_s=90):
        super().__init__(_NoSim(), robot, max_speed_deg_s=max_speed_deg_s, deadband_deg=0.0,
                         min_runtime_ms=MIN_RUNTIME_MS, checker=checker)

    def sync(self, pose):
        """The robot is really at pose with nothing in flight (fresh readback)."""
        self._moves, self.sent = {}, {}
        self._set_sent({**RESET_POSE, **{n: int(round(d)) for n, d in clamp_angles(pose).items()}}, 0, self.clock())

    def busy(self, margin=0.0):
        """A commanded move is (or may still be) in flight. sync()'s zero-length entries are poses, not moves:
        counting them kept busy(margin) true right after every 4 Hz twin sync."""
        now = self.clock()
        return any(dur > 0 and now < t0 + dur + margin for _, _, t0, dur in self._moves.values())

    def note_sent(self, angles, runtime_ms):
        """Record a command sent outside command() (motion-file frames)."""
        self._set_sent({n: int(round(d)) for n, d in angles.items()}, runtime_ms, self.clock())

    def runtime_for(self, angles):
        """Runtime (ms) the speed cap needs to reach angles from the estimated in-flight pose (200-4000)."""
        est = {**self.sent, **self.estimated()}
        dist = max([abs(int(round(v)) - est.get(n, v)) for n, v in angles.items()] + [0])
        return int(min(max(math.ceil(dist / self.max_speed * 1000), MIN_RUNTIME_MS), MAX_RUNTIME_MS))

    def command(self, angles, runtime_ms):
        """Check and send. Returns (status, info, runtime_ms): status "sent", "blocked" (info = pairs) or "error"."""
        goal = {n: int(round(v)) for n, v in angles.items()}
        hits = self.path_contacts(goal)
        if hits:
            return "blocked", sorted(hits), runtime_ms
        est = {**self.sent, **self.estimated()}
        dist = max([abs(v - est.get(n, v)) for n, v in goal.items()] + [0])
        need = math.ceil(dist / self.max_speed * 1000)
        if need > MAX_RUNTIME_MS:
            return "error", f"move of {dist:.0f} deg is too far for {self.max_speed:g} deg/s in 4 s", runtime_ms
        runtime = int(min(max(runtime_ms, need, MIN_RUNTIME_MS), MAX_RUNTIME_MS))
        status, info = self._send(goal, runtime)
        return status, info, runtime


class _Fanout:
    """motion.play() target: each frame goes to the robot (tracked by the gate) and/or the sim.

    Robot-bound frames obey the gate's speed cap: a frame that would move a servo faster than max_speed from its
    estimated in-flight position gets a longer runtime (the sim gets the same one, so both stay in step), and the
    playback waits the extra time, so the motion keeps its shape, only slower."""

    def __init__(self, ctl, sim, robot, stop=None):
        self.ctl, self.sim, self.robot, self.stop = ctl, sim, robot, stop
        self.extra_s, self.stretched = 0.0, []

    def set_servos_angles(self, angles, runtime=200):
        if self.robot is not None:
            if self.ctl.robot is not self.robot:  # disconnected (or reconnected) while playing: stop here
                raise RuntimeError("robot disconnected")
            with self.ctl._gate_lock:
                gate = self.ctl._live_gate(self.robot)
                if gate is None:
                    raise RuntimeError("robot disconnected")
                need = gate.runtime_for(angles)
            if need > runtime:
                self.stretched.append((runtime, need))
                self.extra_s += (need - runtime) / 1000
                runtime = need
            self.robot.set_servos_angles(angles, runtime)  # raises on refusal: the activity stops
            with self.ctl._gate_lock:
                gate = self.ctl._live_gate(self.robot)
                if gate is not None:
                    gate.note_sent(angles, runtime)
        if self.sim is not None:
            self.sim.set_servos_angles(clamp_angles(angles), runtime)
        return {"code": 0}

    def wait(self, seconds):
        seconds, self.extra_s = max(0.0, seconds) + self.extra_s, 0.0
        end = time.monotonic() + seconds
        while (left := end - time.monotonic()) > 0:
            if self.stop is not None and self.stop.is_set():
                return
            time.sleep(min(left, 0.05))


class _Activity:
    def __init__(self, kind, name, target, duration=None, twin=False, detail=""):
        self.kind, self.name, self.target, self.duration, self.twin = kind, name, target, duration, twin
        self.detail, self.params, self.error = detail, {}, None
        self.started, self.mono = time.time(), time.monotonic()
        self.stop, self.done = threading.Event(), threading.Event()
        self.hard = False  # STOP: end a robot walk at once instead of decelerating first
        self.thread, self.gen = None, None
        self.lease_s = self.lease_until = None  # dead-man: stop unless keepalive() is called in time

    def keepalive(self):
        if self.lease_s:
            self.lease_until = time.monotonic() + self.lease_s

    def snapshot(self):
        progress = 0.0
        if self.duration:
            progress = min(1.0, (time.monotonic() - self.mono) / self.duration)
        return {"kind": self.kind, "name": self.name, "target": self.target, "started": round(self.started, 3),
                "progress": round(progress, 3), "detail": self.detail}


def _close_at_exit(obj):
    """Close obj when the interpreter exits (a renderer thread inside EGL at shutdown can crash Python)."""
    ref = weakref.ref(obj)

    def close():
        o = ref()
        if o is not None:
            try:
                o.close()
            except Exception:
                pass
    atexit.register(close)


class Controller:
    """Relay between the simulator and a real Yanshee, with a safety gate. All public methods are thread-safe."""

    def __init__(self, start_mode="sim", sim_viewer=False, fixed_base=False, ip=None, renderer=True,
                 render_size=(640, 480), fps=12, motions_dir=None, max_speed_deg_s=90, robot_timeout=3.0,
                 min_battery=MIN_BATTERY):
        if start_mode not in MODES:
            raise ModeError(f"mode must be one of {MODES}, not {start_mode!r}")
        if not _num(max_speed_deg_s) or max_speed_deg_s < 45:
            raise ValueError("max_speed_deg_s must be >= 45 (a full 180 deg move must fit in 4 s)")
        self.max_speed, self.robot_timeout, self.min_battery = max_speed_deg_s, robot_timeout, min_battery
        self.motions_dir = motions_dir or USER_MOTIONS_DIR
        self.events = deque(maxlen=500)
        self._ids = itertools.count(1)
        self._lock = threading.RLock()  # mode, robot, caches
        self._act_lock = threading.Lock()  # serialises activity starts
        self._gate_lock = threading.RLock()
        self._conn_lock = threading.RLock()  # connect / disconnect / set_mode
        self.mode = "sim"
        self.sim = SimRobot(viewer=sim_viewer, fixed_base=fixed_base, spec_hook=sim_extras.add_leds)
        self.sim.on_key = self._viewer_key  # WASD/arrows, Q/E, X/Esc in the viewer window (when there is one)
        self.checker = motion_mod.CollisionChecker()
        self.renderer = sim_extras.SimRenderer(self.sim, *render_size, fps=fps) if renderer else None
        self.battery = sim_extras.SimBattery()
        self.robot = self.gate = None
        self._robot_info = self._empty_robot_info()
        self._robot_servos, self._robot_read_t, self._robot_motions = None, 0.0, None
        self._twin_stop = None
        self._activity = self._side = self._music = None
        self._stop_gen = 0  # bumped by STOP, mode switches and disconnect (see _snapshot)
        self._stopping = 0  # > 0 while a STOP or mode switch runs: motion commands are refused
        self._gate_stale = False  # the robot moved outside the gate (built-in, gait, failed command): resync first
        self._settings = {"volume": 50, "language": "en", "fall_management": False}
        self._leds = {k: dict(v) for k, v in self.sim.led.items()}
        self._tilt, self._fallen, self._fallen_since = 0.0, False, None
        self._balance_margin = None  # m, from SimRobot.balance() at the monitor's rate
        # sim mode, idle and pushed: take a quick step towards the capture point. Off by default: in tests it did
        # not save the robot from a 0.5 N.s shove at the head (the step starts too late) and once made it worse.
        self.reflex_enabled = False
        self.auto_get_up = False  # stand the real robot up by itself after a real fall (recovery.FallDetector)
        self.balance = False  # IMU balance on AppWalk (yanshee_sim.balance): set_balance
        self._balance_robot = "off"  # the robot side of it: "on", "off" or why it is off
        self._robot_posture, self._recovering = None, False
        # settle gate (AppWalk): when the last stop / turn release was sent, recent IMU samples, the standing lean
        self._robot_stop_t, self._imu_hist, self._stand_ref = None, collections.deque(maxlen=64), None
        self._stats = {}  # walking statistics per method (tools/walk_stats.py): on the robot and in the sim
        self.walk_method = "app"  # the walk: 'app' (AppWalk, UBTECH's firmware gait) or 'sway' (SwayStep, archived)
        self._link = None  # (robot, robot_stream.RobotStream): the robot link (SwayStep, IMU, encoders, hal monitor)
        self._shadow = None  # shadow.Shadow: physics fed the robot's servo frames, logged against the real robot
        self.link_enabled = True  # open the robot link on connect (not for a robot on this machine: the fake robot)
        self.link_enc_hz = 5.0  # encoder reads per second through the link (hal_servo_read, about 35 ms each)
        self.link_watchdog_s = robot_stream.WATCHDOG_S  # the robot stops itself after this long without the laptop
        self._link_lost = False  # the link dropped and _link_keeper is bringing it back
        self._robot_imu, self._heading0, self._s2r, self._s2r_lock = None, None, None, threading.Lock()
        self._link_lock, self._shadow_state = threading.Lock(), None
        self._s2r_stamp = None  # the session name shared by the laptop's and the robot's logs
        self._reflex_at = 0.0
        self._running = True
        self._monitor = threading.Thread(target=self._monitor_loop, name="ctl-monitor", daemon=True)
        self._monitor.start()
        _close_at_exit(self)
        self._event("info", "simulator ready" + (" (fixed base)" if fixed_base else ""))
        if ip:
            res = self.connect(ip)
            if not res["ok"] and start_mode != "sim":
                raise ModeError(res["error"])
        if start_mode != "sim":
            self.set_mode(start_mode)

    # -- events and helpers ---------------------------------------------------------
    def _event(self, level, text):
        ev = {"id": next(self._ids), "t": round(time.time(), 3), "level": level, "text": text}
        self.events.append(ev)
        getattr(log, {"warn": "warning"}.get(level, level), log.info)(text)
        return ev

    def events_since(self, last_id=0):
        """Events with id > last_id (oldest first)."""
        return [e for e in list(self.events) if e["id"] > last_id]

    def _fail(self, text, level="error", **extra):
        self._event(level, text)
        return {"ok": False, "error": text, **extra}

    @staticmethod
    def _empty_robot_info():
        return {"connected": False, "ip": None, "battery": None, "charging": None, "versions": None,
                "online": False}

    def _targets(self):
        """(sim?, robot?) for the current mode, plus the robot object (None when not connected)."""
        with self._lock:
            mode, robot = self.mode, self.robot
        return mode in ("sim", "both"), mode in ("robot", "both") and robot is not None, robot

    def _live_gate(self, robot):
        """The safety gate if robot (from _targets()) is still the connected one, else None: disconnect() may run
        between _targets() and the command. Call with _gate_lock held."""
        gate = self.gate
        return gate if gate is not None and robot is not None and self.robot is robot else None

    @staticmethod
    def _call(what, fn):
        """Run a robot call: (reply, None) on success, (reply or None, error text) otherwise. Never raises."""
        try:
            res = fn()
        except Exception as e:  # robot unreachable, refused, malformed reply, bad argument
            return None, f"{what}: {e}"
        if isinstance(res, dict) and res.get("code", 0) != 0:
            hint = " (low battery: charge the robot)" if res.get("code") == 6 else ""
            return res, f"{what}: robot answered code {res.get('code')} {res.get('msg', '')}{hint}".rstrip()
        return res, None

    def _sim_angles(self):
        return self.sim.get_servos_angles()["data"]

    def _robot_angles(self, fresh=True):
        """Robot servo readback (fresh read, falling back to the twin cache). None if unavailable."""
        _, use_robot, robot = self._targets()
        if robot is None:
            return None
        if fresh:
            res, err = self._call("servo read", lambda: robot.get_servos_angles(NAMES))
            if not err:
                angles = clamp_angles(res["data"])
                with self._lock:
                    self._robot_servos, self._robot_read_t = angles, time.time()
                return dict(angles)
        with self._lock:
            return dict(self._robot_servos) if self._robot_servos else None

    def _current_pose(self):
        """The pose commands start from: robot readback when the robot is a target, else the sim."""
        _, use_robot, _ = self._targets()
        if use_robot:
            pose = self._robot_angles(fresh=True)
            if pose is not None:
                return {**RESET_POSE, **pose}
        return self._sim_angles()

    def _robot_battery(self, max_age=10.0):
        with self._lock:
            info, robot = self._robot_info, self.robot
            stale = time.monotonic() - info.get("_battery_t", 0.0) > max_age
        if robot is not None and stale:
            res, err = self._call("battery", robot.battery_info)
            if not err:
                with self._lock:
                    info.update(battery=res["percent"], charging=res["charging"], _battery_t=time.monotonic())
        return info.get("battery")

    def _battery_refusal(self, use_sim, use_robot):
        """Error text if a motion must be refused for low battery, else None."""
        if use_robot:
            b = self._robot_battery()
            if b is not None and b < self.min_battery:
                return (f"robot battery {b}% is below {self.min_battery}%: charge it (motions are refused; "
                        "servo commands, STOP and settings still work)")
        if use_sim and self.battery.percent < self.min_battery:
            return (f"sim battery {self.battery.percent:.0f}% is below {self.min_battery}%: "
                    "charge it (Settings, sim battery)")
        return None

    # -- background threads ------------------------------------------------------------
    def _monitor_loop(self):
        last = time.monotonic()
        while self._running:
            time.sleep(0.2)
            now = time.monotonic()
            try:
                self.battery.update(self.sim, now - last)
                tilt = self.sim.torso_tilt_deg()
                self._balance_margin = self.sim.balance()["margin_m"]
            except Exception as e:  # never let the monitor die
                log.warning("monitor: %s", e)
                continue
            last = now
            act = self._activity
            if act is not None and act.lease_until is not None and now > act.lease_until and \
                    not act.done.is_set() and not act.stop.is_set():
                act.stop.set()  # the activity thread ends the walk (robot: gait_exit)
                self._event("warn", f"{act.kind} '{act.name}' stopped: no keepalive for {act.lease_s:g} s "
                                    "(controller page closed or connection lost)")
            fallen = tilt > FALL_DEG and not self.sim.fixed_base
            margin = self._balance_margin
            if self.reflex_enabled and margin is not None and margin > self.REFLEX_MARGIN_M and not fallen and \
                    tilt < 30 and not self.sim.fixed_base and self.mode == "sim" and now - self._reflex_at > 2.0 and \
                    (act is None or act.done.is_set()) and not self._stopping:
                self._reflex_at = now  # pushed while standing: a quick step towards where it is falling
                self._event("info", f"balance reflex: stepping to catch {100 * margin:.1f} cm of momentum")
                threading.Thread(target=self.gait, args=(0, 0), kwargs={"steps": 2, "period": 1, "quick": True},
                                 name="ctl-reflex", daemon=True).start()
            if fallen and not self._fallen:
                self._event("warn", "the simulated robot fell over (press Get up)")
                self._fallen_since = now
                if self.mode == "sim" and not self.sim.mirroring and not (act is not None and act.name.startswith("tip over")):
                    try:
                        g = self.sim.get_sensors_gyro()["data"]["gyro"][0]
                        self._stat(f"{self._robot_method_name()} (sim)").fall(recovery.posture(g["euler-x"], g["euler-y"]))
                    except Exception as e:  # noqa: BLE001 - statistics only
                        log.warning("walk stats: %s", e)
            self._tilt, self._fallen = tilt, fallen
            if fallen and self._twin_active() and not self.sim.mirroring and now - (self._fallen_since or now) > 2.0:
                self.sim.respawn()  # a fallen twin is useless: stand it up again
                self._event("info", "the twin fell in the sim and was stood up again")
                self._fallen_since = now

    def _twin_active(self):
        with self._lock:
            act = self._activity
            # the sim mirrors a connected robot: always in Robot mode; in Both mode unless the sim is playing an
            # activity of its own (a motion it has a sim version of)
            return self.robot is not None and (self.mode == "robot" or (
                self.mode == "both" and (act is None or act.done.is_set() or act.twin)))

    def _robot_activity_running(self):
        act = self._activity
        return act is not None and not act.done.is_set() and act.target in ("robot", "both")

    def _twin_loop(self, robot, stop):
        fails, last_poll = 0, time.monotonic()
        while not stop.wait(TWIN_PERIOD_S):
            link = self._link
            stream = link[1] if link is not None and link[0] is robot and link[1].alive else None
            try:
                enc = stream.fresh_encoders() if stream is not None else None
                angles = clamp_angles(enc if enc else robot.get_servos_angles(NAMES)["data"])
            except Exception as e:
                fails += 1
                if fails == 3:
                    self._event("error", f"robot is not answering servo reads ({e})")
                    with self._lock:
                        self._robot_info["online"] = False
                continue
            if fails >= 3:
                self._event("info", "robot is answering again")
            fails = 0
            with self._lock:
                if self.robot is not robot:
                    return
                self._robot_info["online"] = True
                self._robot_servos, self._robot_read_t = angles, time.time()
            imu = self._robot_imu
            li = stream.imu if stream is not None else None
            if li is not None and li["age"] < 0.5:  # the link's IMU: 19 per second instead of the fall loop's 4
                imu = {"ex": li["e"][0], "ey": li["e"][1], "ez": li["e"][2], "g": li["g"], "a": li["a"], "t": time.time()}
            if imu is None:  # no IMU reading yet: the joints from the encoders, the body upright
                imu = {"ex": robot_stream.UPRIGHT_EULER_X, "ey": 0.0, "ez": 0.0, "assumed": True}
            if self._twin_active():
                try:  # the sim shows the real robot: encoders for the joints, the IMU for the body (physics paused)
                    if self._heading0 is None and not imu.get("assumed"):
                        self._heading0 = imu["ez"]
                    self.sim.set_mirror(angles, imu["ex"], imu["ey"], ((imu["ez"] - (self._heading0 or imu["ez"]) + 180) % 360) - 180,
                                        glide_s=TWIN_PERIOD_S + 0.05)
                except Exception as e:
                    log.warning("twin: %s", e)
            elif not self._twin_active() and self.sim.mirroring:
                self.sim.stop_mirror()
            act = self._activity
            self._s2r_write("robot", mode=self.mode, method=self.walk_method, angles=angles, imu=imu,
                            src="link" if stream is not None and enc else "rest",
                            activity=act.name if act is not None and not act.done.is_set() else None,
                            params={k: v for k, v in (act.params or {}).items() if not k.startswith("_")}
                            if act is not None and not act.done.is_set() and act.params else None)
            with self._gate_lock:
                if self.gate is not None and not self.gate.busy(margin=0.5) and not self._robot_activity_running():
                    self.gate.sync(angles)
                    self._gate_stale = False
            if time.monotonic() - last_poll > 10.0:
                last_poll = time.monotonic()
                self._robot_battery(max_age=0)
                music = self._music
                if music and music["target"] != "sim":
                    res, err = self._call("music state", robot.rest.music_state)
                    if not err and (res.get("data") or {}).get("status") == "idle" and \
                            time.time() - music["started"] > 3:
                        self._music = None

    # -- activities ------------------------------------------------------------------------
    def _cancel_activity(self, timeout=6.0):
        act = self._activity
        if act is not None and not act.done.is_set():
            act.stop.set()
            if act.thread is not threading.current_thread():
                act.done.wait(timeout)

    def _launch(self, act, fn, gen):
        """Start fn(act) in the activity thread (caller holds _act_lock and has cancelled the old one).
        Returns None, without starting, if STOP, a mode switch or a disconnect came since _snapshot() gave gen."""
        def run():
            try:
                fn(act)
            except Exception as e:
                act.error = str(e)
                self._event("error", f"{act.kind} '{act.name}' stopped: {e}")
                try:
                    self.sim.stop_all()
                except Exception:
                    pass
            finally:
                act.done.set()
        act.thread, act.gen = threading.Thread(target=run, name=f"activity-{act.kind}", daemon=True), gen
        act.keepalive()
        with self._lock:
            if gen is None or gen != self._stop_gen:
                act.done.set()
                return None
            self._activity = act
            if act.target != "sim" and act.kind != "motion":  # built-ins and gait move the robot outside the gate
                with self._gate_lock:
                    self._gate_stale = True
            act.thread.start()
        return act

    def _target_name(self, use_sim, use_robot):
        return "both" if use_sim and use_robot else ("robot" if use_robot else "sim")

    def _wait_robot_motion(self, act, robot, version, total_s):
        """Poll the robot's motion state until it is idle again. Sends stop if cancelled. True when done."""
        t0 = last_ok = time.monotonic()
        deadline = t0 + (max(total_s, 1.0) + 5.0 if total_s else 600.0)
        seen_run, last_poll = False, t0
        while not act.stop.wait(0.3):
            fn = robot.rest.motion_state if version == "v1" else robot.rest.layer_motion_state
            res, err = self._call("motion state", fn)
            now = time.monotonic()
            if res is not None:  # any answer, even an error code, means the robot is there
                last_ok = now
            elif now - last_ok > ROBOT_LOST_S:
                raise RuntimeError(f"robot stopped answering ({err})")
            if not err:
                data = res.get("data")
                states = [d.get("status") for d in data if isinstance(d, dict)] if isinstance(data, list) else \
                    [(data or {}).get("status")]
                running = "run" in states or "pause" in states
                if "pause" in states:  # a paused motion does not use up its time
                    deadline += now - last_poll
                seen_run = seen_run or running
                if not running and (seen_run or now - t0 > 1.0):
                    return True
            last_poll = now
            if now > deadline:
                return True
        self._call("motion stop", lambda: robot.rest.motion_control("stop", version=version))
        return False

    def _sim_play(self, act, mo, speed):
        ok = motion_mod.play(self.sim, mo, speed=speed, stop_event=act.stop)
        if not ok:
            self.sim.stop_all()
        return ok

    # -- command guard (see the module docstring) ------------------------------------------------
    def _snapshot(self):
        """(gen, use_sim, use_robot, robot), read together before any waiting. gen is None while a STOP or mode
        switch runs (the command must be refused); otherwise pass it to _begin(), _current() and _launch()."""
        with self._lock:
            gen = None if self._stopping else self._stop_gen
            mode, robot = self.mode, self.robot
        return gen, mode in ("sim", "both"), mode in ("robot", "both") and robot is not None, robot

    def _current(self, gen):
        """No STOP, mode switch or disconnect since _snapshot() returned gen (so its targets are still valid)."""
        with self._lock:
            return gen is not None and gen == self._stop_gen

    def _begin(self, gen, robot=None):
        """Cancel the running activity (waiting for it), then None if gen is still current, else why the command
        must be refused (robot: the one the command is aimed at, to name a disconnect). Call with _act_lock held."""
        if gen is None:
            return "refused: STOP or a mode switch is in progress"
        self._cancel_activity()
        if self._current(gen):
            return None
        if robot is not None and self.robot is not robot:
            return "not sent: robot disconnected"
        return "cancelled by STOP (or a mode switch)"

    def _sim_send(self, gen, fn):
        """Run fn() (a sim command) unless gen is stale. Under _lock: a STOP either comes first (refused here)
        or after (and its sim.stop_all() holds the pose)."""
        with self._lock:
            if gen is None or gen != self._stop_gen:
                return False
            fn()
            return True

    def _resync_gate(self, robot):
        """Fresh readback -> gate.sync(); None or the error text. Needed after the robot moved outside the gate."""
        res, err = self._call("servo read", lambda: robot.get_servos_angles(NAMES))
        if err:
            return err
        pose = clamp_angles(res["data"])
        with self._lock:
            if self.robot is robot:
                self._robot_servos, self._robot_read_t = pose, time.time()
        with self._gate_lock:
            gate = self._live_gate(robot)
            if gate is None:
                return "robot disconnected"
            gate.sync(pose)
            self._gate_stale = False
        return None

    def _hold_robot(self, robot, force=False):
        """Stop a servo move in flight on the robot: read the angles and command them over MIN_RUNTIME_MS. Only
        when the gate shows a move in flight, or force. Returns the held pose or None. Never raises."""
        with self._gate_lock:
            gate = self._live_gate(robot)
            busy = gate is not None and gate.busy()
        if not (busy or force) or robot is None:
            return None
        res, err = self._call("servo read", lambda: robot.get_servos_angles(NAMES))
        if err:
            self._event("warn", f"stop: cannot read the servos to hold them ({err})")
            return None
        pose = clamp_angles(res["data"])
        _, err = self._call("hold", lambda: robot.set_servos_angles(pose, MIN_RUNTIME_MS))
        if err:
            self._event("warn", f"stop: cannot hold the servos ({err})")
            return None
        with self._gate_lock:
            gate = self._live_gate(robot)
            if gate is not None:
                gate.sync(pose)
        return pose

    def _undo_robot(self, robot):
        """A command reached the robot after STOP / a mode switch: stop everything there and hold the servos."""
        robot.stop_all()
        self._hold_robot(robot, force=True)

    def _call_start(self, what, fn, undo):
        """_call() for a request that starts something on the robot. A request that timed out (not refused) may
        still reach the robot and run untracked: undo() is sent best-effort, now and again one robot timeout later
        (a delayed start can overtake the first stop), and the error says so."""
        try:
            res = fn()
        except RobotUnreachable as e:
            if "refused" in str(e).lower():
                return None, f"{what}: {e}"

            act0 = self._activity

            def undo_twice():
                self._call(f"{what} undo", undo)
                time.sleep(self.robot_timeout)
                if self._activity is act0:  # not if the user started something new meanwhile
                    self._call(f"{what} undo", undo)
            threading.Thread(target=undo_twice, name="ctl-undo", daemon=True).start()
            return None, f"{what}: {e} (the robot may still have received it: stop sent)"
        except Exception as e:
            return None, f"{what}: {e}"
        if isinstance(res, dict) and res.get("code", 0) != 0:
            hint = " (low battery: charge the robot)" if res.get("code") == 6 else ""
            return res, f"{what}: robot answered code {res.get('code')} {res.get('msg', '')}{hint}".rstrip()
        return res, None

    # -- modes and connection --------------------------------------------------------------
    def set_mode(self, mode):
        """Switch the relay. Stops everything first. Raises ModeError if mode needs a robot that is not connected."""
        if mode not in MODES:
            raise ModeError(f"mode must be one of {MODES}, not {mode!r}")
        with self._conn_lock:
            if mode != "sim" and self.robot is None:
                raise ModeError(f"mode '{mode}' needs a connected robot: connect(ip) first")
            with self._lock:
                self._stopping += 1  # commands are refused until the new mode is in place
            try:
                self.stop_all()
                with self._lock:
                    self.mode = mode
                    self._stop_gen += 1  # commands that read the old targets are refused
            finally:
                with self._lock:
                    self._stopping -= 1
            if mode != "sim":
                pose = self._robot_angles(fresh=True)
                if pose:
                    with self._gate_lock:
                        self.gate.sync(pose)
                    if mode == "both":  # start the sim in the robot's pose, so both run the same commands
                        self.sim.set_servos_angles(pose, 1000)
            self._event("info", f"mode: {mode}")
        return {"ok": True, "mode": mode}

    def connect(self, ip):
        """Connect the real robot (ip or ip:port). Does not change the mode."""
        if not isinstance(ip, str) or not ip.strip():
            return self._fail("connect: give the robot's IP address")
        ip = ip.strip()
        with self._conn_lock:
            if self.robot is not None:
                self.disconnect()
            self._event("info", f"connecting to {ip} ...")
            try:
                robot = RealRobot(ip, min_battery=0, timeout=self.robot_timeout)
            except Exception as e:
                return self._fail(f"cannot connect to {ip}: {e}")
            res, err = self._call("servo read", lambda: robot.get_servos_angles(NAMES))
            if err:
                return self._fail(f"connected to {ip} but cannot read the servos: {err}")
            angles = clamp_angles(res["data"])
            versions = {}
            for t in ("core", "servo", "sn"):
                r, e = self._call(f"version {t}", lambda t=t: robot.rest.versions(t))
                versions[t] = (r.get("data") or {}).get(t) if not e else None
            settings = {}
            for key, fn, field in (("volume", robot.rest.get_volume, "volume"),
                                   ("language", robot.rest.get_language, "language"),
                                   ("fall_management", robot.rest.get_fall_management, "enable")):
                r, e = self._call(key, fn)
                if not e and isinstance(r.get("data"), dict) and field in r["data"]:
                    settings[key] = r["data"][field]
            leds = {}
            r, e = self._call("leds", robot.rest.get_led)
            if not e and isinstance(r.get("data"), list):
                leds = {d["type"]: {"color": d.get("color"), "mode": d.get("mode")} for d in r["data"]
                        if isinstance(d, dict) and d.get("type") in LED_COLORS}
            gate = RobotGate(robot, self.checker, self.max_speed)
            gate.sync(angles)
            stop = threading.Event()
            with self._lock:
                self.robot, self._twin_stop = robot, stop
                with self._gate_lock:
                    self.gate = gate
                self._robot_info = {"connected": True, "ip": ip, "battery": robot.battery, "charging": None,
                                    "versions": versions, "online": True, "_battery_t": time.monotonic()}
                self._robot_servos, self._robot_read_t, self._robot_motions = angles, time.time(), None
                self._settings.update(settings)
                self._leds.update(leds)
            threading.Thread(target=self._twin_loop, args=(robot, stop), name="ctl-twin", daemon=True).start()
            threading.Thread(target=self._robot_fall_loop, args=(robot, stop), name="ctl-fall", daemon=True).start()
            self._s2r_stamp = time.strftime("%Y%m%d_%H%M%S")
            self._robot_stop_t, self._stand_ref = None, None  # a new connection: nothing to settle from yet
            self._imu_hist.clear()
            if self.link_enabled and robot.host not in ("127.0.0.1", "localhost", "::1"):
                threading.Thread(target=self._link_keeper, args=(robot, stop), name="ctl-link", daemon=True).start()
            self._event("info", f"connected to robot at {ip} (battery {robot.battery}%)")
            if robot.battery < self.min_battery:
                self._event("warn", f"robot battery {robot.battery}% is below {self.min_battery}%: "
                                    "motions will be refused until it is charged")
            return {"ok": True, "ip": ip, "battery": robot.battery, "versions": versions}

    def disconnect(self):
        """Forget the robot (switches to sim mode first if needed)."""
        with self._conn_lock:
            if self.robot is None:
                return {"ok": True}
            if self.mode != "sim":
                self.set_mode("sim")
            with self._lock:
                if self._twin_stop is not None:
                    self._twin_stop.set()
                ip = self._robot_info.get("ip")
                self.robot, self._twin_stop, self._robot_servos = None, None, None
                self._stop_gen += 1
                link, self._link, self._robot_imu, self._heading0 = self._link, None, None, None
                self._link_lost = False
                shadow, self._shadow = self._shadow, None
                s2r, self._s2r = self._s2r, None
                with self._gate_lock:
                    self.gate = None
                self._robot_info = self._empty_robot_info()
            if link is not None:
                link[0].rest.relay = None
                link[1].close()
                threading.Thread(target=self._fetch_robot_log, args=(link[1],), name="ctl-fetch", daemon=True).start()
            if shadow is not None:
                shadow.close()
            if s2r is not None:
                s2r.close()
            self.sim.stop_mirror()
            self._event("info", f"disconnected from {ip}")
            return {"ok": True}

    # -- state ------------------------------------------------------------------------------
    def state(self):
        """JSON-serialisable snapshot (ARCHITECTURE.md section 4). Never touches the network."""
        with self._lock:
            robot_info = {k: v for k, v in self._robot_info.items() if not k.startswith("_")}
            robot_info.update(posture=self._robot_posture if self.robot is not None else None, auto_get_up=self.auto_get_up,
                              walk_method=self.walk_method, mirroring=self.sim.mirroring,
                              balance=self.balance, balance_robot=self._balance_robot,
                              link=self._link is not None and self._link[1].alive,
                              link_lost=self._link_lost and self.robot is not None,
                              shadow=dict(self._shadow_state) if self._shadow_state else None)
            robot_servos = dict(self._robot_servos) if self._robot_servos else None
            mode, act, side, music = self.mode, self._activity, self._side, self._music
            settings, leds = dict(self._settings), {k: dict(v) for k, v in self._leds.items()}
        if act is not None and not act.done.is_set():
            activity = act.snapshot()
        elif side is not None:
            activity = dict(side, progress=0.0)
        elif music is not None:
            activity = {"kind": "music", "name": music["name"], "target": music["target"],
                        "started": music["started"], "progress": 0.0, "detail": ""}
        else:
            activity = {"kind": "idle", "name": "", "target": "", "started": 0.0, "progress": 0.0, "detail": ""}
        renderer_error = self.renderer.error if self.renderer is not None else "renderer disabled"
        return {"mode": mode, "robot": robot_info,
                "sim": {"battery": round(self.battery.percent, 1), "tilt_deg": round(self._tilt, 1),
                        "fallen": self._fallen, "fixed_base": self.sim.fixed_base, "renderer_error": renderer_error,
                        "balance_margin_cm": None if self._balance_margin is None else round(100 * self._balance_margin, 1)},
                "servos": {"sim": self._sim_angles(), "robot": robot_servos},
                "activity": activity, "leds": leds, **settings,
                "limits": {n: list(v) for n, v in LIMITS.items()}, "reset_pose": dict(RESET_POSE),
                "events": list(self.events)[-50:]}

    # -- stop and reset -----------------------------------------------------------------------
    def stop_all(self):
        """STOP: cancel the activity, hold the sim pose, and send every stop to the robot (whatever the mode). A servo
        move still in flight on the robot (slider, motion-file frame) is halted by commanding the current readback."""
        with self._lock:
            self._stop_gen += 1
            self._stopping += 1
            act, robot = self._activity, self.robot
            self._music = None
        try:
            if act is not None:
                act.hard = True
                act.stop.set()
            self.sim.stop_all()
            link = self._link
            if link is not None and link[1].alive and link[1].turning:  # the node's own turn: stop it now
                try:
                    link[1].turn("!")
                except RuntimeError:
                    pass
            res = robot.stop_all() if robot is not None else None
            self._cancel_activity(timeout=5.0)
            self.sim.stop_all()
            held = self._hold_robot(robot) if robot is not None else None
        finally:
            with self._lock:
                self._stopping -= 1
        if res is not None and res.get("code") != 0:
            self._event("warn", f"stop: some robot stops failed ({res.get('msg')})")
        else:
            self._event("info", "stopped" + (" (robot servos held where they were)" if held else ""))
        try:  # STOP holds the pose: say so when that pose is a bent one (a halted bow, crouch or squat)
            targets = self.sim.get_target_angles()
            off = max(abs(targets[n] - RESET_POSE[n]) for n in RESET_POSE if "Hip" in n or "Knee" in n or "Ankle" in n)
            if off > 10 or self.sim.torso_tilt_deg() > 10:
                self._event("info", "stopped in a bent pose: press Reset to stand straight")
        except Exception:  # noqa: BLE001 - a hint only
            pass
        return {"ok": True, "robot": res, "held": bool(held)}

    def reset(self):
        """Stand in the reset pose: the sim respawns if it fell, the robot moves through the gate."""
        gen, use_sim, use_robot, robot = self._snapshot()
        with self._act_lock:
            act = self._activity
            robot_was_busy = act is not None and not act.done.is_set() and act.target != "sim"
            why = self._begin(gen, robot if use_robot else None)
            if why:
                return self._fail(f"reset {why}", level="warn")
            warnings = []
            if use_robot:
                warn, err = self._robot_reset_pose(robot, robot_was_busy or self._gate_stale)
                if warn:
                    warnings.append(warn)
                if err:
                    return self._fail(err)
                if not self._current(gen):
                    self._undo_robot(robot)
                    return self._fail("reset cancelled by STOP", level="warn")
            if use_sim:
                if not self._sim_send(gen, self._sim_reset_pose):
                    return self._fail("reset cancelled by STOP", level="warn")
            self._event("info", "reset")
        return {"ok": True, "warnings": warnings}

    RESET_MOVE_S = 1.2  # the reset move (1000 ms) and a little settling
    RECENTER_ROUNDS = 2  # get up: at most this many tries at stepping a splayed leg in
    # Base_GetupF can end with the hips wide (2 Nov 2026: 29 and 117 deg, the robot leaning right). Closing them with
    # both feet planted stalls the hip-roll servos (torque at the limit for seconds in the simulator; on the robot
    # the servos lock until a mode cycle). So when a hip roll is more than HIP_WIDE_DEG out, the get-up stands up
    # WITHOUT closing the hips and steps each leg in with the foot lifted instead of playing the robot's reset.
    HIP_WIDE_DEG = 10.0

    def _wide_hips(self, angles):
        """{hip roll servo: angle} for the hip rolls more than HIP_WIDE_DEG off the reset pose (else {})."""
        wide = {n: angles[n] for n in ("RightHipLR", "LeftHipLR") if n in angles and abs(angles[n] - RESET_POSE[n]) > self.HIP_WIDE_DEG}
        return wide if wide else {}

    def _stand_wide_pose(self, angles):
        """The reset pose with the hip rolls left where they are: standing up without dragging the feet in."""
        pose = dict(RESET_POSE)
        pose.update({n: float(angles[n]) for n in ("RightHipLR", "LeftHipLR") if n in angles})
        return pose
    LEGS = [n for n in NAMES if "Hip" in n or "Knee" in n or "Ankle" in n]

    def _sim_recenter(self, a, rounds=None, slow=None):
        """After a get-up: step a leg left splayed back in (recovery.recenter_steps). True when the hip rolls are
        back at the reset pose. From a wide stance (the hips loaded at their limit) the quick steps, slow=1."""
        rounds = self.RECENTER_ROUNDS if rounds is None else rounds
        slow = recovery.RECENTER_SLOW if slow is None else slow
        for _ in range(rounds + 1):
            sp = recovery.splayed_legs(self.sim._read(self.LEGS))
            if not sp:
                return True
            if _ == rounds or a.stop.is_set() or self.sim.torso_tilt_deg() > 30:
                return False
            for ang, ms, w in recovery.recenter_steps(self.sim._read(self.LEGS), sp[0], slow=slow):
                if a.stop.is_set():
                    return False
                self.sim.set_servos_angles(ang, ms)
                self.sim.wait(w)
        return False

    def _robot_recenter(self, a, robot, rounds=None, slow=None):
        """The robot version of _sim_recenter, through the gate, stopping if it tips. Returns a problem or None."""
        rounds = self.RECENTER_ROUNDS if rounds is None else rounds
        slow = recovery.RECENTER_SLOW if slow is None else slow
        for k in range(rounds + 1):
            res, e = self._call("servo read", lambda: robot.get_servos_angles(self.LEGS))
            if e:
                return f"cannot read the legs ({e})"
            ang = {n: float(v) for n, v in (res.get("data") or {}).items()}
            sp = recovery.splayed_legs(ang, tol=recovery.RECENTER_TOL + 1)  # whole-degree encoders, a degree short
            if not sp:
                return None
            if k == rounds:
                return f"the {sp[0].lower()} leg is still out ({ang[sp[0] + 'HipLR']:.0f} deg hip roll) after {k} tries"
            locked = self._locked_servos(robot)
            if locked:
                return (f"{', '.join(locked)} stall-locked, so the leg cannot be stepped in: lay the robot down, switch "
                        "those servos to program mode, then Reset")
            err = self._resync_gate(robot)  # the gate's estimate starts from where the legs really are
            if err:
                return f"cannot read the robot's pose ({err})"
            self._event("info", f"get up: stepping the {sp[0].lower()} leg in (hip roll {ang[sp[0] + 'HipLR']:.0f} deg)")
            for target, ms, w in recovery.recenter_steps(ang, sp[0], slow=slow):
                if a.stop.is_set():
                    return None
                with self._gate_lock:
                    gate = self._live_gate(robot)
                    status, info, rt = gate.command(target, ms) if gate is not None else ("error", "robot disconnected", ms)
                if status != "sent":
                    return f"stepping the leg in: move not sent ({info})"
                a.stop.wait(max(w, rt / 1000 + 0.1))
                ex, _ = recovery.read_imu(robot.rest)
                if recovery.posture(ex) != "upright":
                    return f"it tipped while stepping the leg in (euler-x {ex:+.0f}): stopped"
        return None

    def _robot_reset_pose(self, robot, resync):
        """The Reset button's robot move: RESET_POSE through the gate in 1 s, or the robot's own reset motion if that
        straight path would collide. resync: read the robot's pose into the gate first (it moved on its own).
        Returns (warning or None, error or None)."""
        if resync:
            err = self._resync_gate(robot)
            if err:
                return None, f"reset: cannot read the robot's pose ({err})"
        with self._gate_lock:
            gate = self._live_gate(robot)
            status, info, rt = (gate.command(dict(RESET_POSE), 1000) if gate is not None
                                else ("error", "robot disconnected", 1000))
        if status == "blocked":  # the straight path collides: let the robot's own reset do it
            res, err = self._call("reset", lambda: robot.play_builtin("reset"))
            with self._gate_lock:
                self._gate_stale = True
            return f"straight path to reset collides ({info}); using the robot's reset motion", err
        if status != "sent":
            with self._gate_lock:
                self._gate_stale = True
            return None, f"reset: {info}"
        return None, None

    def _sim_reset_pose(self):
        """The Reset button's simulator move: RESET_POSE in 1 s, or respawn if it is down."""
        if self._fallen or self.sim.torso_tilt_deg() > FALL_DEG:
            self.sim.respawn()
        else:
            self.sim.set_servos_angles(dict(RESET_POSE), 1000)

    # -- servos ----------------------------------------------------------------------------------
    def set_servos(self, angles, runtime=500):
        """Move servos {name: deg} over runtime ms on the current targets, through the safety gate.
        Returns {"ok", "sent_to", "warnings", "blocked", "runtime"}."""
        if not isinstance(angles, dict) or not angles:
            return self._fail("set_servos: angles must be a non-empty {servo: degrees} object", level="warn")
        bad = [p for p in check_angles(angles) if "outside" not in p]
        if bad:
            return self._fail("set_servos: " + "; ".join(bad), level="warn", sent_to=[], blocked=[])
        if not _num(runtime):
            return self._fail(f"set_servos: runtime {runtime!r} is not a number", level="warn")
        warnings = [f"{p}: clamped" for p in check_angles(angles)]
        target = clamp_angles(angles)
        rt = int(min(max(runtime, MIN_RUNTIME_MS), MAX_RUNTIME_MS))
        if rt != runtime:
            warnings.append(f"runtime {runtime} ms clamped to {rt} ms (YanAPI accepts 200-4000)")
        gen, use_sim, use_robot, robot = self._snapshot()
        sent_to = []
        with self._act_lock:
            act = self._activity
            running = act is not None and not act.done.is_set()
            if running:
                warnings.append(f"cancelled {act.kind} '{act.name}' (manual control takes over)")
            why = self._begin(gen, robot if use_robot else None)
            if why:
                return self._fail(f"set_servos {why}", level="warn", sent_to=[], blocked=[], warnings=warnings)
            if use_robot:
                if (running and act.target != "sim") or self._gate_stale:  # the robot moved outside the gate
                    err = self._resync_gate(robot)
                    if err:
                        return self._fail(f"robot servo command not sent: cannot read the robot's pose ({err})",
                                          blocked=[], sent_to=[], warnings=warnings)
                with self._gate_lock:
                    gate = self._live_gate(robot)
                    status, info, used = (gate.command(target, rt) if gate is not None
                                          else ("error", "robot disconnected", rt))
                    if status == "error":
                        self._gate_stale = True  # a timed-out command may still have moved the robot
                if status == "blocked":
                    text = ", ".join(f"{a} and {b}" for a, b in info)
                    return self._fail(f"refused: self-collision between {text}", level="warn",
                                      blocked=[list(p) for p in info], sent_to=[], warnings=warnings)
                if status != "sent":
                    return self._fail(f"robot servo command failed: {info}", blocked=[], sent_to=[],
                                      warnings=warnings)
                if used > rt:
                    warnings.append(f"runtime stretched from {rt} to {used} ms by the {self.max_speed:g} deg/s "
                                    "speed cap")
                rt = used
                sent_to.append("robot")
                if not self._current(gen):  # STOP or a mode switch while sending: halt it again
                    self._undo_robot(robot)
                    return self._fail("set_servos cancelled by STOP", level="warn", blocked=[], sent_to=[],
                                      warnings=warnings)
            if use_sim:
                if not self._sim_send(gen, lambda: self.sim.set_servos_angles(target, rt)):
                    return self._fail("set_servos cancelled by STOP", level="warn", blocked=[], sent_to=sent_to,
                                      warnings=warnings)
                sent_to.append("sim")
        for w in warnings:
            self._event("warn", w)
        return {"ok": True, "sent_to": sent_to, "warnings": warnings, "blocked": [], "runtime": rt}

    def get_servos(self):
        """{"ok", "sim": {...}, "robot": {...} or None} (robot = the latest readback, at most 0.25 s old)."""
        with self._lock:
            robot = dict(self._robot_servos) if self._robot_servos else None
        return {"ok": True, "sim": self._sim_angles(), "robot": robot}

    def set_servo_mode(self, mode, names=None):
        """PRP: "program" makes the servos limp (pose them by hand), "work" holds where they are."""
        if mode not in SERVO_MODES:
            return self._fail(f"servo mode must be one of {SERVO_MODES}, not {mode!r}", level="warn")
        names = list(NAMES if names is None else ([names] if isinstance(names, str) else names))
        unknown = [n for n in names if n not in LIMITS]
        if unknown:
            return self._fail(f"unknown servos {unknown}", level="warn")
        gen, use_sim, use_robot, robot = self._snapshot()
        warnings = []
        with self._act_lock:
            why = self._begin(gen, robot if use_robot else None)
            if why:
                return self._fail(f"servo mode {why}", level="warn")
            if use_robot:
                res, err = self._call(f"servo mode {mode}", lambda: robot.set_servos_mode(mode, names))
                if err:
                    return self._fail(err)
                legs = [n for n in names if n in LEG_SERVOS]
                if mode == "program" and legs:
                    warnings.append(f"{len(legs)} leg servos are limp on the real robot: it cannot stand "
                                    "(hold it or lay it down; Hold makes them stiff again)")
                if mode == "work":
                    pose = self._robot_angles(fresh=True)
                    if pose:
                        with self._gate_lock:
                            gate = self._live_gate(robot)
                            if gate is not None:
                                gate.sync(pose)
            if use_sim:
                self.sim.set_servos_mode(mode, names)
        self._event("info", f"servos {mode}: {', '.join(names) if len(names) < len(NAMES) else 'all'}")
        for w in warnings:
            self._event("warn", w)
        return {"ok": True, "mode": mode, "names": names, "warnings": warnings}

    # -- built-in actions ------------------------------------------------------------------------
    def _robot_motion_list(self):
        """[(name, layered, music)] from the robot (cached 60 s), or None when not connected / failing."""
        with self._lock:
            robot, cached = self.robot, self._robot_motions
        if robot is None:
            return None
        if cached and time.monotonic() - cached[0] < 60:
            return cached[1]
        res, err = self._call("motion list", robot.rest.motion_list)
        if err or not isinstance(res.get("data"), dict):
            return cached[1] if cached else None
        out = []
        for key, layered in (("system_hts_motions", False), ("system_layers_motions", True),
                             ("user_hts_motions", False), ("user_layers_motions", True)):
            for e in res["data"].get(key) or []:
                if isinstance(e, dict) and isinstance(e.get("name"), str):
                    out.append((os.path.splitext(e["name"])[0], layered, bool(e.get("music"))))
        with self._lock:
            self._robot_motions = (time.monotonic(), out)
        return out

    @staticmethod
    def _fallback_motion_list():
        try:
            with open(FALLBACK_MOTION_LIST, encoding="utf-8") as f:
                names = json.load(f)
        except (OSError, ValueError):
            return []
        k = names.index(FALLBACK_FIRST_LAYERED) if FALLBACK_FIRST_LAYERED in names else len(names)
        return [(n, i >= k, n in DANCES or not n.isascii()) for i, n in enumerate(names)]

    @staticmethod
    def _category(name, layered, music):
        n = name.lower().replace(" ", "")
        if layered:
            return "v2 layered"
        if music or name in DANCES or not name.isascii():
            return "dances"
        if n.startswith(("getup", "base_getup")):
            return "get-up"
        if n.startswith(("football", "goalkeeper", "shoot")) or "tackle" in n:
            return "football"
        if n.startswith(("fight", "knee")) or "punch" in n or "hit" in n:
            return "fight"
        if n.startswith(("forward", "backward", "leftward", "rightward", "turn", "onestep", "base_", "move",
                         "leftmove", "rightmove", "track")):
            return "locomotion"
        return "gestures"

    def list_actions(self):
        """[{name, label, directions, sim_directions, category, sim, robot, music, version, kind, source}].

        Parametric built-ins, then the robot's motion list (or the captured list as robot-only when not
        connected), then the user's motion files. System motions (Shutdown, calibration...) are hidden."""
        out = []
        for name, dirs, cat in PARAMETRIC:
            sim_dirs = [d for d in (dirs or ("",)) if sim_extras.has_builtin(name, d)]
            if name == "walk":
                sim_dirs = list(dirs)
            out.append({"name": name, "label": name.title(), "directions": list(dirs), "sim_directions": sim_dirs,
                        "category": cat, "sim": bool(sim_dirs), "robot": True, "music": False, "version": "v1",
                        "kind": "builtin", "source": "parametric"})
        live = self._robot_motion_list()
        entries, source = (live, "robot") if live is not None else (self._fallback_motion_list(), "fallback")
        seen = set(PARAM_BY_NAME)
        for name, layered, music in entries:
            low = name.lower()
            if low in seen or is_system_motion(name):
                continue
            seen.add(low)
            out.append({"name": name, "label": name.replace("_", " "), "directions": [], "sim_directions": [],
                        "category": self._category(name, layered, music), "sim": False, "robot": True,
                        "music": bool(music or name in DANCES), "version": "v2" if layered else "v1",
                        "kind": "builtin", "source": source})
        for m in self.motion_files():
            if "error" not in m:
                out.append({"name": m["name"], "label": m["name"].replace("_", " "), "directions": [],
                            "sim_directions": [""], "category": "user", "sim": True, "robot": True, "music": False,
                            "version": "v1", "kind": "file", "source": m["dir"]})
        return out

    def play_action(self, name, direction="", speed="normal", repeat=1, version="v1"):
        """Play a built-in (parametric, robot list or a user motion file) on the current targets."""
        if not isinstance(name, str) or not name.strip():
            return self._fail("play_action: give an action name", level="warn")
        name, direction = name.strip(), (direction or "").strip().lower()
        if is_system_motion(name):
            return self._fail(f"'{name}' is a robot system motion (power, calibration, burn-in): not available here",
                              level="warn")
        if speed not in SPEEDS:
            return self._fail(f"speed must be one of {SPEEDS}", level="warn")
        if not isinstance(repeat, int) or isinstance(repeat, bool) or not 1 <= repeat <= 100:
            return self._fail("repeat must be an integer 1-100", level="warn")
        if version not in ("v1", "v2"):
            return self._fail("version must be 'v1' or 'v2'", level="warn")
        param = PARAM_BY_NAME.get(name.lower())
        if param:
            name = param[0]
            if param[1] and direction not in param[1]:
                return self._fail(f"'{name}' needs a direction: one of {list(param[1])}", level="warn")
            if not param[1]:
                direction = ""
        elif NAME_RE.match(name) and self._motion_path(name) and not self._is_robot_motion(name):
            return self.play_motion(name, speed=SPEED_FACTOR[speed])
        gen, use_sim, use_robot, robot = self._snapshot()
        label = f"{name} {direction}".strip()
        sim_motion = sim_extras.load_builtin(name, direction) if param else None
        sim_walk = param is not None and name == "walk"
        if use_sim and not use_robot and sim_motion is None and not sim_walk:
            return self._fail(f"'{label}' is not available in simulation (connect a robot and use Robot or Both)",
                              level="warn")
        if sim_walk and use_sim and not use_robot:
            why = self._sim_walk_refusal(*WALK_PARAMS[direction])
            if why:
                return self._fail(f"'{label}' in the simulator: {why}", level="warn")
        refusal = self._battery_refusal(use_sim and (sim_motion is not None or sim_walk), use_robot)
        if refusal:
            return self._fail(refusal, level="warn")
        if sim_motion is not None and repeat > 1:
            sim_motion = dict(sim_motion, frames=sim_motion["frames"] * repeat)
        if sim_motion is not None and use_sim:
            errors, _ = motion_mod.validate(sim_motion)
            if errors:
                return self._fail(f"sim version of '{label}' is broken: {errors[:3]}")
        target = self._target_name(use_sim, use_robot)
        with self._act_lock:
            why = self._begin(gen, robot if use_robot else None)
            if why:
                return self._fail(f"action '{label}' {why}", level="warn")
            total_s = None
            if use_robot:
                res, err = self._call_start(
                    f"action '{label}'", lambda: robot.play_builtin(name, direction, speed, repeat, version),
                    lambda: robot.rest.motion_control("stop", version=version))
                if err:
                    return self._fail(err)
                if not self._current(gen):
                    self._undo_robot(robot)
                    return self._fail(f"action '{label}' cancelled by STOP", level="warn")
                total_s = ((res.get("data") or {}).get("total_time") or 0) / 1000 or None
            twin = use_robot and use_sim and sim_motion is None
            if use_sim and not use_robot:
                total_s = motion_mod.duration_s(sim_motion, SPEED_FACTOR[speed]) if sim_motion else \
                    4 * repeat * self._sim_cycle_time(SPEED_PERIOD[speed]) / 2
            act = _Activity("action", label, target, duration=total_s, twin=twin,
                            detail="sim follows the robot" if twin else "")
            act.robot_name, act.version = name, version
            sim_job = None
            if use_sim and not twin:
                if sim_walk:
                    v, h = WALK_PARAMS[direction]
                    act.params = {"speed_v": v, "speed_h": h, "steps": 4 * repeat, "period": SPEED_PERIOD[speed]}
                    sim_job = lambda a: self._sim_gait(a)  # noqa: E731
                else:
                    sim_job = lambda a: self._sim_play(a, sim_motion, SPEED_FACTOR[speed])  # noqa: E731

            def run(a):
                if use_robot:
                    t = threading.Thread(target=sim_job, args=(a,), daemon=True) if sim_job else None
                    if t:
                        t.start()
                    self._wait_robot_motion(a, robot, version, total_s or 0)
                    if t:
                        t.join()
                elif sim_job:
                    sim_job(a)
            if self._launch(act, run, gen) is None:
                if use_robot:
                    self._undo_robot(robot)
                return self._fail(f"action '{label}' cancelled by STOP", level="warn")
        self._event("info", f"action {label} ({speed}, x{repeat}) on {target}")
        return {"ok": True, "target": target, "duration_s": total_s, "twin": twin}

    def _pause_resume(self, operation):
        act = self._activity
        if act is None or act.done.is_set() or act.kind != "action" or act.target == "sim":
            return self._fail(f"{operation}: no robot built-in action is playing (pause works for robot built-ins; "
                              "STOP ends anything)", level="warn")
        if act.target == "both" and not act.twin:
            return self._fail(f"{operation}: this action also plays its own sim version, which cannot pause; use STOP",
                              level="warn")
        with self._lock:
            robot = self.robot
        if robot is None:
            return self._fail(f"{operation}: no robot connected", level="warn")
        version = getattr(act, "version", "v1")
        res, err = self._call(f"{operation} '{act.name}'", lambda: robot.rest.motion_control(
            operation, act.robot_name, version=version))
        if err:
            return self._fail(err)
        act.detail = "paused" if operation == "pause" else ("sim follows the robot" if act.twin else "")
        self._event("info", f"{operation}d {act.name}")
        return {"ok": True, "name": act.name}

    def pause_action(self):
        """Pause the robot built-in that is playing (motion_control pause). Robot only; STOP still ends it."""
        return self._pause_resume("pause")

    def resume_action(self):
        """Resume a paused robot built-in."""
        return self._pause_resume("resume")

    def _is_robot_motion(self, name):
        live = self._robot_motion_list() or []
        return any(n.lower() == name.lower() for n, _, _ in live)

    # -- gait -------------------------------------------------------------------------------------
    def _sim_walk_refusal(self, speed_v, speed_h, turn=0):
        """Why the simulator cannot walk this command the robot's way (AppWalk not recorded for it), or None."""
        if self.walk_method != "app":
            return None
        return appwalk.AppWalkSim.unsupported(speed_v, speed_h, turn)

    def _sim_cycle_time(self, period):
        return (appwalk.AppWalkSim if self.walk_method == "app" else sim_extras.SimGait).cycle_time(period)

    def _sim_gait(self, act):
        """The simulator's own walk: AppWalk, the robot's recorded firmware walk played back (appwalk.AppWalkSim);
        SwayStep (sim_extras.SimGait) only when walk_method 'sway' was allowed (archived, YANSHEE_ALLOW_SWAY=1)."""
        gait = (appwalk.AppWalkSim(self.sim, balance=self.balance, ramp=(self.RAMP_START, self.RAMP_STEP_S))
                if self.walk_method == "app" else sim_extras.SimGait(self.sim))

        def text(p):
            return f"sim: {self._robot_method_name()}, " + gait.describe(p.get("speed_v", 0), p.get("speed_h", 0),
                                                                         p.get("turn", 0))
        act.detail = text(act.params)

        def on_step(n):
            act.detail = text(act.params) + f" ({n} steps)"
        status = gait.run(act.params, act.stop, on_step)
        if status.startswith("stopped: torso"):
            self._event("warn", f"sim gait {status}")

    def gait(self, speed_v, speed_h, steps=0, period=1, wave=False, lease_s=None, turn=0, quick=False):
        """Walk. speed_v -5..5 (+ forward), speed_h -5..5 (+ left), steps 0 = until gait_stop(), period 1..5 (0
        stops), turn -5..5 (+ anticlockwise). Calling it while walking changes the command in place.
        The robot walks with AppWalk, the way the Yanshee mobile app drives it (captured 29 Oct 2026): the firmware
        gait for walking, TurnLeft / TurnRight with start_async and repeat 0 for turning (resent while held), and an
        all-zero gait command to stop. The simulator alone plays the same walk back from the robot's recorded frames
        (appwalk.AppWalkSim; directions not recorded yet are refused). With a robot (Robot or Both mode) the sim
        mirrors it and the shadow simulator gets its servo frames. SwayStep, our own gait (walk_method 'sway', in the
        simulator and streamed to the robot), is archived (docs/archive/SWAYSTEP_ON_ROBOT.md).
        lease_s (dead-man, for steps=0): the walk stops unless gait() or gait_keepalive() is called again within
        lease_s seconds. None = no lease (the web server always sets one for steps=0)."""
        vals = (speed_v, speed_h, steps, period, turn)
        if not all(isinstance(v, int) and not isinstance(v, bool) for v in vals) or not (
                -5 <= speed_v <= 5 and -5 <= speed_h <= 5 and 0 <= steps <= 10000 and 0 <= period <= 5
                and -5 <= turn <= 5):
            return self._fail("gait: speed_v, speed_h and turn must be ints -5..5, steps >= 0, period 0..5",
                              level="warn")
        if lease_s is not None and (not _num(lease_s) or lease_s <= 0):
            return self._fail("gait: lease_s must be a number > 0 (or None)", level="warn")
        if period == 0:
            return self.gait_stop()
        wave = bool(wave)
        gen, use_sim, use_robot, robot = self._snapshot()
        params = {"speed_v": speed_v, "speed_h": speed_h, "steps": steps, "period": period, "wave": wave,
                  "turn": turn, "quick": bool(quick)}
        target = self._target_name(use_sim, use_robot)
        lease = lease_s if not steps else None
        if use_sim and not use_robot:
            why = self._sim_walk_refusal(speed_v, speed_h, turn)
            if why:
                return self._fail(f"gait in the simulator: {why}", level="warn")
        with self._act_lock:
            act = self._activity
            if act is not None and act.kind == "gait" and not act.done.is_set() and not act.stop.is_set() and \
                    act.target == target and gen is not None and act.gen == gen:
                # update in place: same targets and no STOP / mode switch since this walk started
                if use_robot and self.walk_method == "app":
                    res, err = self._call("gait", lambda: self._robot_walk_send(robot, act.params, params, False))
                    if err:
                        return self._fail(err)
                    if not self._current(gen) or act.stop.is_set():  # STOP or release while sending
                        self._call("gait exit", robot.rest.gait_exit)
                        return self._fail("gait update cancelled by STOP", level="warn")
                act.params.update(params)
                self._stat_command(use_sim and not use_robot, use_robot, speed_v, speed_h, turn)
                act.name = sim_extras.SimGait.describe(speed_v, speed_h, turn)
                act.lease_s = lease
                act.lease_until = None
                act.keepalive()
                return {"ok": True, "target": target, "updated": True}
            refusal = self._battery_refusal(use_sim and not use_robot, use_robot)
            if refusal:
                return self._fail(refusal, level="warn")
            if use_robot and self._robot_posture not in (None, "upright", "tilted"):
                # 2 Nov 2026: walks were sent to a robot lying on its back and its legs kicked on the floor
                return self._fail(f"gait: the robot is lying {self._robot_posture.replace('_', ' ')}: Get up first "
                                  "(or wait for the auto get-up)", level="warn")
            if use_robot and abs(speed_v) >= self.FAST_WALK_WARN:
                self._event("warn", f"speed {abs(speed_v)} on the robot: on 2 Nov 2026 forward walks at speed 5 fell on "
                                    "their back 4 times out of 6 within 1-2 s (speeds 1-2 never fell); someone ready to catch it")
            why = self._begin(gen, robot if use_robot else None)
            if why:
                return self._fail(f"gait {why}", level="warn")
            if use_robot and self.walk_method == "app" and not self._robot_settled():
                params["_pending"] = True  # too soon after the last stop: the walk's loop starts it once settled
            elif use_robot and self.walk_method == "app":
                res, err = self._call_start("gait", lambda: self._robot_walk_send(robot, {}, params, True),
                                            robot.rest.gait_exit)
                if err:
                    return self._fail(err)
                if not self._current(gen):
                    self._undo_robot(robot)
                    return self._fail("gait cancelled by STOP", level="warn")
            duration = steps * self._sim_cycle_time(period) / 2 if steps else None
            method = self._robot_method_name()
            act = _Activity("gait", sim_extras.SimGait.describe(speed_v, speed_h, turn), target, duration=duration,
                            twin=use_robot, detail=f"robot: {method}" + (", the sim mirrors it" if use_sim or use_robot else ""))
            act.params, act.lease_s = params, lease
            self._stat_command(use_sim and not use_robot, use_robot, speed_v, speed_h, turn)

            def run(a):
                if use_robot:
                    self._shadow_reset()
                if use_robot and self.walk_method == "sway":
                    self._robot_sway(a, robot)
                elif use_robot:
                    self._wait_robot_gait(a, robot)
                else:
                    self._sim_gait(a)
            if self._launch(act, run, gen) is None:
                if use_robot:
                    self._undo_robot(robot)
                return self._fail("gait cancelled by STOP", level="warn")
        self._event("info", f"gait v={speed_v} h={speed_h}{f' turn={turn}' if turn else ''} "
                            f"steps={steps or 'until stopped'} on {target}"
                    + (f" (stops without a keepalive for {lease:g} s)" if lease else ""))
        return {"ok": True, "target": target, "updated": False}

    FAST_WALK_WARN = 4  # a robot walk at this speed or more gets a warning (speed 5 fell 4 of 6 times on 2 Nov 2026)
    # Speed ramp on the robot (2 Nov 2026): the firmware's start at speed 5 lurches the torso 15-20 deg back within
    # 0.8 s and the robot fell on its back 4 times in 9 such starts; starts at speed 1-2 do not lurch. So a walk asked
    # above RAMP_START begins at RAMP_START and steps up by 1 every RAMP_STEP_S (the firmware takes speed changes in
    # place), and on release steps down to RAMP_START every RAMP_DOWN_S before the app's stop. Turns do not ramp.
    RAMP_START = 2
    RAMP_STEP_S = 0.5
    RAMP_DOWN_S = 0.4
    REFLEX_MARGIN_M = 0.015  # capture point this far outside the support circle while standing = about to tip
    APP_TURN_RESEND_S = 0.4  # the mobile app resends its turn about every 0.4 s while the stick is held

    # Settle gate (from the robot's own log, 29 Oct 2026): left alone after an AppWalk stop the robot is back within 3
    # deg of standing in 0.25-1.5 s; walks restarted 0.9-1.5 s after a stop caught it still swinging and leaned it back
    # 11-38 deg, and the one forward-walk fall followed such a restart. A turn's release plays ResetSwitch (1.1 s).
    # So a walk start, a turn start and a walk<->turn switch wait until the robot has settled.
    SETTLE_MIN_S = 1.2   # at least this long after the last stop / turn release
    SETTLE_MAX_S = 2.5   # at most this long: then go anyway
    SETTLE_DEG = 3.0     # pitch and roll within this of the standing lean ...
    SETTLE_HOLD_S = 0.5  # ... for this long

    def _robot_settled(self):
        t = self._robot_stop_t
        if t is None:
            return True
        age = time.monotonic() - t
        if age >= self.SETTLE_MAX_S:
            return True
        if age < self.SETTLE_MIN_S:
            return False
        now = time.monotonic()
        recent = [h for h in list(self._imu_hist) if h[0] >= now - self.SETTLE_HOLD_S]
        if len(recent) < 2:
            return False
        if self._stand_ref is not None:
            rx, ry = self._stand_ref
            return all(abs(ex - rx) < self.SETTLE_DEG and abs(ey - ry) < self.SETTLE_DEG for _, ex, ey, _ in recent)
        xs, ys = [h[1] for h in recent], [h[2] for h in recent]
        return max(xs) - min(xs) < self.SETTLE_DEG and max(ys) - min(ys) < self.SETTLE_DEG

    def _robot_walk_send(self, robot, prev, params, new):
        """One AppWalk command to the robot: the firmware gait, or TurnLeft/TurnRight with start_async and repeat 0
        when only turning (resent at most every APP_TURN_RESEND_S; a running walk gets the app's stop first). The
        robot cannot walk and turn at once: with speeds set, the turn is left to the sim."""
        v, h, t = params["speed_v"], params["speed_h"], params.get("turn", 0)
        if not new and prev.get("_pending"):
            return {"code": 0, "data": {}, "msg": "settling"}  # the walk's loop starts it once the robot has settled
        turning = bool(t and not v and not h)
        was_walking = not new and bool(prev.get("speed_v") or prev.get("speed_h"))
        was_turning = not new and bool(prev.get("_turn"))
        want = ("TurnLeft" if t > 0 else "TurnRight") if turning else None
        if (turning and was_walking) or (not turning and was_turning) or (turning and was_turning and want != prev.get("_turn")):
            # a walk<->turn (or turn direction) switch: the app's stop now, the new movement once settled
            self._s2r_write("walk_cmd", v=0, h=0, turn=0, period=0, wave=params["wave"])
            self._robot_turn_release(robot, prev, params["wave"])
            self._robot_stop_t = time.monotonic()
            params["_turn"], params["_pending"] = None, True
            return {"code": 0, "data": {}, "msg": "settling"}
        if turning:
            name, now = want, time.monotonic()
            node = self._node_turns(robot)
            if node is not None:  # balance on the robot: the robot link's node plays the turn, with the balance
                if not new and prev.get("_turn") == name and prev.get("_turn_node"):
                    return {"code": 0, "data": {}, "msg": "turning"}
                params["_turn"], params["_turn_t"], params["_turn_node"] = name, now, True
                self._s2r_write("walk_cmd", v=0, h=0, turn=t, period=params["period"], wave=params["wave"], node=True)
                node.turn(name)
                return {"code": 0, "data": {}, "msg": "turning (balanced, played on the robot)"}
            if not new and prev.get("_turn") == name and now - prev.get("_turn_t", 0.0) < self.APP_TURN_RESEND_S:
                return {"code": 0, "data": {}, "msg": "turning"}
            params["_turn"], params["_turn_t"], params["_turn_node"] = name, now, False
            self._s2r_write("walk_cmd", v=0, h=0, turn=t, period=params["period"], wave=params["wave"])
            return robot.rest.motion_control("start_async", name, "v1", "left", "normal", 0, int(time.time() * 1000))
        params["_turn"] = None
        cur = None if new else prev.get("_ramp")
        v1, h1 = self._ramp_step(cur, (v, h), self.RAMP_START if cur is None else None)
        params["_ramp"], params["_ramp_t"] = (v1, h1), time.monotonic()
        # which command started each walk, for tools/extract_appwalk.py (the simulator's copy of the robot's walk):
        # with a ramp the walk starts at v1/h1 and reaches target_v/target_h in steps (ramp rows)
        self._s2r_write("walk_cmd", v=v1, h=h1, turn=0, period=params["period"], wave=params["wave"],
                        target_v=v, target_h=h, ramp=(v1, h1) != (v, h))
        return robot.rest.gait(v1, h1, params["steps"], params["period"], params["wave"])

    @classmethod
    def _ramp_step(cls, cur, target, first=None):
        """The next (v, h) toward target: from a standing start (cur None) no more than `first` in size; from cur,
        one step of 1 per component. Signs follow the target; a component already at its target stays."""
        out = []
        for c, t in zip(cur or (None, None), target):
            if c is None:
                out.append(max(-first, min(first, t)) if first is not None else t)
            elif t > c:
                out.append(c + 1)
            elif t < c:
                out.append(c - 1)
            else:
                out.append(c)
        return tuple(out)

    def _ramp_tick(self, act, robot):
        """Called from the walk's loop: the next ramp step when due. Returns an error text or None."""
        p = act.params
        cur, target = p.get("_ramp"), (p.get("speed_v", 0), p.get("speed_h", 0))
        if not cur or tuple(cur) == target or time.monotonic() - p.get("_ramp_t", 0.0) < self.RAMP_STEP_S:
            return None
        nxt = self._ramp_step(cur, target)
        res, err = self._call("gait ramp", lambda: robot.rest.gait(nxt[0], nxt[1], p["steps"], p["period"], p["wave"]))
        if err:
            return err
        p["_ramp"], p["_ramp_t"] = nxt, time.monotonic()
        self._s2r_write("walk_cmd", v=nxt[0], h=nxt[1], turn=0, period=p["period"], wave=p["wave"], target_v=target[0],
                        target_h=target[1], ramp=True)
        act.detail = f"robot: AppWalk at {max(abs(nxt[0]), abs(nxt[1]))} of {max(abs(target[0]), abs(target[1]))}, the sim mirrors it"
        return None

    def _ramp_down(self, act, robot):
        """On release: step the speed down to RAMP_START before the app's stop (a stop from speed 5 is also sudden)."""
        p = act.params
        cur = p.get("_ramp")
        while cur and max(abs(cur[0]), abs(cur[1])) > self.RAMP_START and not act.hard:
            cur = self._ramp_step(cur, (max(-self.RAMP_START, min(self.RAMP_START, cur[0])),
                                        max(-self.RAMP_START, min(self.RAMP_START, cur[1]))))
            self._s2r_write("walk_cmd", v=cur[0], h=cur[1], turn=0, period=p["period"], wave=p["wave"], ramp=True, down=True)
            res, err = self._call("gait ramp down", lambda: robot.rest.gait(cur[0], cur[1], p["steps"], p["period"], p["wave"]))
            if err:
                return
            p["_ramp"] = cur
            time.sleep(self.RAMP_DOWN_S)

    def _node_turns(self, robot):
        """The robot link's stream when turns go through it: the balance runs on the robot and the node has the
        turn motions; else None (hal plays TurnLeft/TurnRight itself, the mobile app's way)."""
        link = self._link
        if (self._balance_robot == "on" and link is not None and link[0] is robot and link[1].alive
                and getattr(link[1], "turns_loaded", False)):
            return link[1]
        return None

    def _robot_turn_release(self, robot, p, wave=False):
        """Release a turn (or stop a walk): the node's own turn ends with its ResetSwitch; otherwise the mobile app's
        stop, a gait command with every value 0 (hal ends its turn with ResetSwitch, a walk winds down)."""
        link = self._link
        if p.get("_turn_node") and p.get("_turn") and link is not None and link[0] is robot and link[1].alive:
            link[1].turn(None)
            return {"code": 0, "data": {}, "msg": "turn released"}
        return robot.rest.gait(0, 0, 0, 0, wave)

    def _robot_method_name(self):
        return "SwayStep" if self.walk_method == "sway" else "AppWalk"

    WALK_METHODS = ("app", "sway")
    # SwayStep on the real robot was tried on 29 Oct 2026 and ARCHIVED: it oscillated in pitch and fell backward in 2 of
    # 4 runs (docs/archive/SWAYSTEP_ON_ROBOT.md); parked in the simulator too on 1 Nov 2026, which now walks the robot's
    # recorded AppWalk. The code stays; robot and simulator walk with AppWalk unless this is set.
    ARCHIVED_ENV = "YANSHEE_ALLOW_SWAY"

    def set_walk_method(self, method):
        """The walk: 'app' = AppWalk (UBTECH's firmware gait, the mobile app's way; the simulator plays the robot's
        recorded frames). 'sway' = SwayStep, our own gait, in the simulator and streamed to the robot (archived:
        refused unless the environment variable YANSHEE_ALLOW_SWAY=1)."""
        if method not in self.WALK_METHODS:
            return self._fail(f"walk method must be one of {list(self.WALK_METHODS)}", level="warn")
        if method == "sway" and os.environ.get(self.ARCHIVED_ENV) != "1":
            return self._fail("SwayStep on the real robot is archived (it oscillated and fell, 29 Oct 2026; see "
                              f"docs/archive/SWAYSTEP_ON_ROBOT.md); set {self.ARCHIVED_ENV}=1 to try it again", level="warn")
        act = self._activity
        if act is not None and act.kind == "gait" and not act.done.is_set():
            return self._fail("stop walking before changing the walk method", level="warn")
        self.walk_method = method
        self._event("info", f"walk method: {self._robot_method_name()}")
        with self._lock:
            robot = self.robot
        if method == "sway" and robot is not None and self._link is None:
            threading.Thread(target=self._robot_link, args=(robot,), name="ctl-link", daemon=True).start()
        return {"ok": True, "walk_method": method}

    def _robot_link(self, robot):
        """The robot link (robot_stream.RobotStream), opened once per connection: SwayStep's servo frames, the IMU and
        encoders for the mirror, hal's monitor and firmware log lines for the sim-to-real log, every servo frame on the
        robot for the shadow simulator."""
        with self._link_lock:
            with self._lock:
                link = self._link
            if link is not None and link[0] is robot and link[1].alive:
                return link[1]
            stream = robot_stream.RobotStream(robot.host, log=lambda kind, **d: self._s2r_write(kind, **d),
                                              on_frame=self._on_robot_frame, enc_hz=self.link_enc_hz,
                                              session=self._s2r_stamp, on_motion=self._on_robot_motion,
                                              watchdog_s=self.link_watchdog_s, on_watchdog=self._on_robot_watchdog)
            with self._lock:
                if self.robot is not robot:
                    stream.close()
                    raise RuntimeError("the robot was disconnected")
                self._link = (robot, stream)
                robot.rest.relay = stream.rest  # AppWalk's commands through the link while it is up
            try:  # the turn motions, for turns with the balance (the node plays them)
                turns = appwalk.load().get("turns") or {}
                if all(n in turns for n in ("TurnLeft", "TurnRight", "ResetSwitch")):
                    stream.load_turns(turns)
                    stream.turns_loaded = True
            except (RuntimeError, OSError, ValueError) as e:
                log.warning("turn motions not sent to the robot: %s", e)
            if self.balance:
                self._apply_robot_balance()  # a new link (a reconnect too) starts without it
                if self._shadow is None:
                    self._shadow = Shadow()
            self._event("info", f"robot link is up: the robot logs its readings on board ({stream.robot_log}, robot "
                                f"clock), the sim side goes to robot_dump/sim2real_{self._s2r_stamp}.jsonl; "
                                "shadow simulator ready")
            return stream

    def _fetch_robot_log(self, stream):
        """Bring the robot's log of this session over (robot_dump/robot_logs/); tools/fetch_robot_logs.py does it later
        if the robot is gone."""
        try:
            path = stream.fetch_log(os.path.join(self._dump_dir(), "robot_logs"))
            self._event("info", f"robot log copied: {os.path.relpath(path, ROOT)}")
        except Exception as e:  # noqa: BLE001
            self._event("warn", f"robot log not copied ({e}): run tools/fetch_robot_logs.py --ip IP")

    def _dump_dir(self):
        return os.environ.get("YANSHEE_DUMP_DIR") or os.path.join(ROOT, "robot_dump")  # tests redirect it

    LINK_SILENT_S = 5.0  # the link counts as lost after this long without a word from the robot (its IMU: 19 per second)
    LINK_RETRY_S = (5.0, 10.0, 20.0, 30.0)  # then a new link is tried after these waits (the last one repeating)
    LINK_CHECK_S = 1.0  # how often a running link is checked

    def _link_keeper(self, robot, stop):
        """The robot link for this connection: opened at connect, dropped when it ends or the robot goes silent (a
        Wi-Fi drop), opened again until it is back. REST needs nothing of this: each call connects anew."""
        delay, tries, shadow = 0.0, 0, False
        while not stop.wait(delay):
            with self._lock:
                if self.robot is not robot:
                    return
                link = self._link
            stream = link[1] if link is not None and link[0] is robot else None
            if stream is not None:
                if stream.alive and stream.silence < self.LINK_SILENT_S:
                    delay = self.LINK_CHECK_S
                    continue
                self._drop_link(robot, stream, "it ended" if not stream.alive else f"no data for {stream.silence:.0f} s")
            try:
                self._robot_link(robot)
            except Exception as e:  # noqa: BLE001 - AppWalk and the REST mirror still work without it
                if not tries:
                    self._event("warn", f"robot link not available ({e}): the shadow simulator and the robot's "
                                        "watchdog are off until it is; trying again")
                delay, tries = self.LINK_RETRY_S[min(tries, len(self.LINK_RETRY_S) - 1)], tries + 1
                continue
            if self._link_lost:
                self._event("info", "robot link is back")
            self._link_lost, tries, delay = False, 0, self.LINK_CHECK_S
            if not shadow:
                shadow = True
                threading.Thread(target=self._shadow_loop, args=(robot, stop), name="ctl-shadow", daemon=True).start()

    def _drop_link(self, robot, stream, why):
        with self._lock:
            if self._link is not None and self._link[1] is stream:
                self._link = None
            if robot.rest.relay == stream.rest:
                robot.rest.relay = None
            self._link_lost = True
            if self.balance:
                self._balance_robot = "off: robot link lost (back on when it reconnects)"
        self._event("warn", f"robot link lost ({why}): reconnecting. Walk commands go direct meanwhile; a robot that "
                            f"hears nothing from the laptop for {self.link_watchdog_s:g} s while walking stops itself")
        self._s2r_write("link_lost", why=why)
        threading.Thread(target=stream.close, name="ctl-link-close", daemon=True).start()

    def _on_robot_watchdog(self, d):
        """The robot's watchdog stopped it: it heard nothing from the laptop while walking or turning."""
        what = "stopped walking" if d.get("wd") == "stop" else "left its gait (still walking 3 s after the stop)"
        self._event("warn", f"the robot {what} by itself: nothing from the laptop for {d.get('silent')} s (Wi-Fi?)")

    def _on_robot_motion(self, path, status, rt=None):
        """hal started or ended an .hts motion (a turn, its ResetSwitch, a get-up): the shadow plays the same file."""
        shadow, link = self._shadow, self._link
        if shadow is None or not shadow.active or link is None:
            return
        off = link[1].clock_offset() if rt is not None else None
        due = None if off is None else rt - off + self.SHADOW_DELAY_S
        if status != "start":
            shadow.stop_motion(due)
            return
        threading.Thread(target=self._shadow_motion, args=(shadow, link[1], path, due), daemon=True).start()

    def _shadow_motion(self, shadow, stream, path, due):
        try:
            local = hts_copy(path, stream.host)
            name = os.path.splitext(os.path.basename(path))[0]
            shadow.play_motion(name, hts.load(local)["frames"], due)
            self._s2r_write("shadow_motion", path=path, frames_from=os.path.relpath(local, ROOT))
        except Exception as e:  # noqa: BLE001 - the shadow just misses this motion
            log.warning("shadow motion %s: %s", path, e)

    SHADOW_DELAY_S = 0.15  # the firmware's frames reach the shadow at the robot's own time plus this (link jitter)

    def _on_robot_frame(self, angles, ms, src, ours, rt=None):
        shadow, link = self._shadow, self._link
        if shadow is None:
            return
        off = link[1].clock_offset() if link is not None and rt is not None else None
        shadow.feed(angles, ms, due=None if off is None else rt - off + self.SHADOW_DELAY_S)

    def _shadow_reset(self):
        """A walk starts on the robot: stand the shadow up in the robot's pose."""
        shadow, link = self._shadow, self._link
        if shadow is None:
            return
        pose = (link[1].fresh_encoders(1.0) if link is not None else None) or self._robot_servos
        if pose:
            try:
                shadow.reset(pose)
                self._s2r_write("shadow_reset", pose=pose, method=self._robot_method_name())
            except Exception as e:  # noqa: BLE001
                log.warning("shadow reset: %s", e)

    SHADOW_PERIOD_S = 0.1

    def _shadow_loop(self, robot, stop):
        was_fallen = False
        while not stop.wait(self.SHADOW_PERIOD_S):
            shadow = self._shadow
            if shadow is None or self.robot is not robot:
                return
            try:
                smp = shadow.sample()
            except Exception as e:  # noqa: BLE001
                log.warning("shadow sample: %s", e)
                continue
            if smp is None or not smp["active"]:
                continue
            self._shadow_state = {k: smp[k] for k in ("tilt", "fallen", "frames")}
            self._s2r_write("shadow", **smp)
            if smp["fallen"] and not was_fallen:
                self._event("info", f"shadow simulator fell ({self._robot_method_name()}, robot posture "
                                    f"{self._robot_posture or 'upright'})")
                self._s2r_write("shadow_fall", method=self._robot_method_name(), robot_posture=self._robot_posture)
            was_fallen = smp["fallen"]

    def _robot_sway(self, act, robot):
        """SwayStep walking the real robot: the simulator's gait code against robot_stream.RobotBody."""
        try:
            stream = self._robot_link(robot)
            pose = stream.fresh_encoders(1.0) or self._robot_servos
            if not pose:
                raise RuntimeError("no servo reading from the robot")
            body = robot_stream.RobotBody(stream, pose)
        except Exception as e:  # noqa: BLE001
            self._event("error", f"SwayStep cannot reach the robot: {e}")
            return
        gait = sim_extras.SimGait(body, max_tilt_deg=35)

        def on_step(n):
            act.detail = f"robot: SwayStep ({n} steps), the sim mirrors it"
        try:
            status = gait.run(act.params, act.stop, on_step)
        except Exception as e:  # noqa: BLE001 - a lost IMU or link: stop sending, say why
            self._event("error", f"SwayStep on the robot stopped: {e}")
            return
        if status.startswith("stopped: torso"):
            self._event("warn", f"SwayStep on the robot {status}")

    def _s2r_write(self, kind, **data):
        """Append to robot_dump/sim2real_<session>.jsonl (laptop clock) while a robot is connected: the sim side (shadow
        simulator, mirror input), the activity, the link's clock pings. The robot's own readings are logged on the robot
        (robot_stream), robot clock, and copied to robot_dump/robot_logs/robot_<session>.jsonl on disconnect."""
        if self.robot is None:
            return
        with self._s2r_lock:
            if self._s2r is None:
                d = self._dump_dir()
                os.makedirs(d, exist_ok=True)
                stamp = self._s2r_stamp or time.strftime("%Y%m%d_%H%M%S")
                self._s2r = open(os.path.join(d, f"sim2real_{stamp}.jsonl"), "a")
            self._s2r.write(json.dumps({"t": round(time.time(), 3), "kind": kind, **data}) + "\n")
            self._s2r.flush()

    def _stat(self, method):
        if method not in self._stats:
            self._stats[method] = WalkStats(method, note=f"web GUI, mode {self.mode}")
        return self._stats[method]

    def _stat_command(self, use_sim, use_robot, v, h, t):
        kind = ("turn_left" if t > 0 else "turn_right") if t and not v and not h else \
            "diag" if v and h else "side" if h else "walk+" if v > 0 else "walk-" if v < 0 else "stop"
        try:
            if use_robot:
                self._stat(self._robot_method_name()).command(kind)
            if use_sim:
                self._stat(f"{self._robot_method_name()} (sim)").command(kind)
        except OSError as e:
            log.warning("walk stats: %s", e)

    # The robot's get-ups that work on our robot (29 Oct 2026, tools/getup_lab.py with its own motion engine): face
    # down Base_GetupF, which ends in a wide crouch and is followed by reset; on its back GetupRear. The firmware's
    # own choice for face down, GetupFront, pikes and falls forward on a grippy mat. Closing Base_GetupF's wide
    # crouch on a grippy mat can stall-lock a hip-roll servo (none on a smooth hard floor), so the servos are
    # checked before the reset: a locked servo would not follow it and the robot would stand lopsided.
    ROBOT_GETUP = {"front": recovery.GETUP["face_down"], "rear": recovery.GETUP["on_back"]}

    def get_up(self):
        """Stand up after a fall, ending where the Reset button ends (RESET_POSE). Robot (robot/both modes):
        ROBOT_GETUP for the posture the robot's own IMU reports (euler-x about 0 face down, about 180 on the back),
        the robot's reset motion after one that ends crouched (unless a servo is stall-locked), then, if it stands,
        the Reset button's move; the twin follows. Sim: motions/builtin/getup_front.json / getup_rear.json (the same
        robot motions), then the reset pose; when the sim is still down 1.5 s after it, respawn() stands it up and
        an event says so."""
        gen, use_sim, use_robot, robot = self._snapshot()
        if use_robot:
            if not self._robot_activity_running() and self._robot_motion_running(robot):
                return self._fail("get up: the robot is still playing a motion (its own fall manager getting it up?): "
                                  "wait for it to finish", level="warn")
            res, err = self._call("gyro", robot.rest.gyro)
            if err:
                return self._fail(f"get up: cannot read the robot's IMU ({err})")
            try:
                ex = float(((res.get("data") or {}).get("gyro") or [{}])[0].get("euler-x", 90))
            except (TypeError, ValueError):
                ex = 90.0
            return self._robot_get_up(gen, use_sim, robot, abs(ex) < 90)
        if self.sim.fixed_base:
            return self._fail("get up: the simulated torso is held in the air (fixed base)", level="warn")
        if self.sim.torso_tilt_deg() < 30:
            return {"ok": True, "target": "sim", "standing": True}
        ex = self.sim.get_sensors_gyro()["data"]["gyro"][0]["euler-x"]
        posture = "front" if abs(ex) < 90 else "rear"
        mo = sim_extras.load_builtin("getup", posture)
        with self._act_lock:
            why = self._begin(gen, None)
            if why:
                return self._fail(f"get up {why}", level="warn")
            act = _Activity("action", f"get up ({posture})", "sim",
                            duration=(motion_mod.duration_s(mo) + 2.0 + self.RESET_MOVE_S + 6.0) if mo else 1.0)

            def run(a):
                if mo is not None:
                    self._sim_play(a, mo, 1.0)
                    if not a.stop.is_set():
                        self.sim.wait(1.5)
                if a.stop.is_set():
                    return
                if self.sim.torso_tilt_deg() > 30:
                    self.sim.respawn()
                    self._event("warn", "the simulated robot could not get up by itself and was stood up"
                                + ("" if mo else f" (no getup_{posture} motion in motions/builtin)"))
                    return
                hips = self._wide_hips(self.sim._read(["RightHipLR", "LeftHipLR"]))
                if hips:  # the crouch is wide: stand up wide, then step the legs in (closing them loaded stalls the hips)
                    self._event("info", "get up: the hips are wide ({}); standing up wide-legged, then stepping the legs in"
                                .format(", ".join(f"{n} {v:.0f}" for n, v in hips.items())))
                    self.sim.set_servos_angles(self._stand_wide_pose(hips), 1200)
                    self.sim.wait(1.4)
                    back = self._sim_recenter(a, rounds=self.RECENTER_ROUNDS + 1, slow=1.0)  # quick: the hips are loaded
                else:
                    self.sim.set_servos_angles(dict(RESET_POSE), 1000)  # end where Reset ends
                    self.sim.wait(self.RESET_MOVE_S)
                    back = self._sim_recenter(a)  # a leg left splayed (the loaded foot gripped the floor): step it in
                self._event("info" if back else "warn",
                            f"the simulated robot got up from lying {'face down' if posture == 'front' else 'on its back'}"
                            + (" and stands in the reset pose" if back else ", but a leg is still splayed: press Reset"))
            if self._launch(act, run, gen) is None:
                return self._fail("get up cancelled by STOP", level="warn")
        return {"ok": True, "target": "sim", "posture": posture, "motion": mo is not None}

    def _robot_get_up(self, gen, use_sim, robot, front):
        motion, then_reset = self.ROBOT_GETUP["front" if front else "rear"]
        refusal = self._battery_refusal(False, True)
        if refusal:
            return self._fail(refusal, level="warn")
        target = self._target_name(use_sim, True)
        with self._act_lock:
            why = self._begin(gen, robot)
            if why:
                return self._fail(f"get up {why}", level="warn")
            res, err = self._call_start(f"get up ({motion})", lambda: robot.play_builtin(motion),
                                        lambda: robot.rest.motion_control("stop"))
            if err:
                return self._fail(err)
            if not self._current(gen):
                self._undo_robot(robot)
                return self._fail("get up cancelled by STOP", level="warn")
            total_s = ((res.get("data") or {}).get("total_time") or 0) / 1000 or None
            act = _Activity("action", f"get up ({motion})", target,
                            duration=(total_s or 8.0) + (2.5 if then_reset else 0.0) + self.RESET_MOVE_S,
                            twin=use_sim, detail="sim follows the robot" if use_sim else "")
            act.robot_name, act.version = motion, "v1"

            def run(a):
                if not self._wait_robot_motion(a, robot, "v1", total_s or 0) or a.stop.is_set():
                    return
                wide = {}
                if then_reset:  # Base_GetupF ends in a crouch, sometimes with the hips wide
                    locked = self._locked_servos(robot)
                    if locked:
                        self._event("warn", f"get up: {', '.join(locked)} stall-locked during {motion}: no reset. Hold the "
                                            "robot and use 'Free stalled servos' (limp, work, reset)")
                        return
                    res_h, e = self._call("servo read", lambda: robot.get_servos_angles(["RightHipLR", "LeftHipLR"]))
                    wide = self._wide_hips({n: float(v) for n, v in (res_h.get("data") or {}).items()}) if not e else {}
                    if wide:  # stand up without closing the hips (closing them loaded stalls the servos, 2 Nov 2026)
                        self._event("info", "get up: the hips are wide ({}); standing up wide-legged, then stepping the "
                                            "legs in".format(", ".join(f"{n} {v:.0f}" for n, v in wide.items())))
                        err = self._resync_gate(robot)
                        if err:
                            self._event("warn", f"get up: cannot read the robot's pose ({err})")
                            return
                        with self._gate_lock:
                            gate = self._live_gate(robot)
                            status, info, rt = (gate.command(self._stand_wide_pose(wide), 1200) if gate is not None
                                                else ("error", "robot disconnected", 1200))
                        if status != "sent":
                            self._event("warn", f"get up: standing up wide-legged not sent ({info})")
                            return
                        a.stop.wait(max(1.4, rt / 1000 + 0.3))
                    else:
                        r, e = self._call("get up reset", lambda: robot.play_builtin("reset"))
                        if e:
                            self._event("warn", e)
                            return
                        if not self._wait_robot_motion(a, robot, "v1", ((r.get("data") or {}).get("total_time") or 1200) / 1000):
                            return
                if a.stop.is_set():
                    return
                res, e = self._call("gyro", robot.rest.gyro)
                try:
                    ex = float(((res.get("data") or {}).get("gyro") or [{}])[0].get("euler-x", 90)) if not e else None
                except (TypeError, ValueError):
                    ex = None
                if ex is not None and recovery.posture(ex) != "upright":
                    self._event("warn", f"get up: {motion} did not stand the robot up (euler-x {ex:+.0f}): no reset move")
                    return
                if wide:  # step the legs in first (each foot lifted), quick: the hips are loaded; ends in the reset pose
                    problem = self._robot_recenter(a, robot, rounds=self.RECENTER_ROUNDS + 1, slow=1.0)
                    if problem:
                        self._event("warn", f"get up: {problem}")
                        return
                # then exactly where the Reset button ends: RESET_POSE through the gate (GetupRear ends a degree or
                # two off it, the reset motion's arms too)
                warn, e = self._robot_reset_pose(robot, True)
                for m in (warn, e):
                    if m:
                        self._event("warn", f"get up: {m}")
                if e:
                    return
                a.stop.wait(self.RESET_MOVE_S)
                if not wide:
                    problem = self._robot_recenter(a, robot)  # a leg left splayed: step it in, then the reset pose
                    if problem:
                        self._event("warn", f"get up: {problem}")
            if self._launch(act, run, gen) is None:
                self._undo_robot(robot)
                return self._fail("get up cancelled by STOP", level="warn")
        self._event("info", f"get up: the robot plays {motion}" + (", its reset" if then_reset else "")
                    + f" and ends in the reset pose (lying {'face down' if front else 'on its back'})")
        return {"ok": True, "target": target, "posture": "front" if front else "rear", "motion": motion}

    @staticmethod
    def _locked_servos(robot):
        """Stall-locked servos (recovery.locked_servos)."""
        return recovery.locked_servos(robot.rest)

    FREE_LIMP_S = 2.0  # how long a stalled servo is left limp before it is put back to work

    def free_stalled_servos(self):
        """Robot: find the stall-locked servos (they refuse a command to their own angle: a hip roll dragged against
        the floor, an arm pinned under the body), make them limp for FREE_LIMP_S, put them back to work and play the
        robot's reset. SOMEONE MUST HOLD THE ROBOT: a limp hip gives way. Used by hand on 2 Nov 2026 after a face-down
        get-up left both hip rolls and a shoulder locked. Returns which servos were freed."""
        gen, use_sim, use_robot, robot = self._snapshot()
        if robot is None:
            return self._fail("free stalled servos: no robot connected", level="warn")
        if self._robot_activity_running():
            return self._fail("free stalled servos: wait for the robot's activity to finish", level="warn")
        locked = self._locked_servos(robot)
        if not locked:
            self._event("info", "free stalled servos: none of the servos is locked")
            return {"ok": True, "freed": [], "locked_after": []}
        self._event("warn", f"free stalled servos: {', '.join(locked)} are locked; making them limp for {self.FREE_LIMP_S:g} s, "
                            "then work mode and the robot's reset. Hold the robot.")
        for mode, pause in (("program", self.FREE_LIMP_S), ("work", 0.5)):
            res, err = self._call(f"servo mode {mode}", lambda m=mode: robot.rest.set_servo_mode(m, locked))
            if err:
                return self._fail(f"free stalled servos: {err}")
            time.sleep(pause)
        res, err = self._call("reset", lambda: robot.play_builtin("reset"))
        if err:
            return self._fail(f"free stalled servos: {err}")
        time.sleep(((res.get("data") or {}).get("total_time") or 1200) / 1000 + 0.5)
        with self._gate_lock:
            self._gate_stale = True
        after = self._locked_servos(robot)
        self._event("info" if not after else "warn", "free stalled servos: " + (f"{', '.join(locked)} freed" if not after else
                    f"{', '.join(after)} still locked: lay the robot down and try again, or power-cycle it"))
        self._s2r_write("servos_freed", locked=locked, still_locked=after)
        return {"ok": True, "freed": [n for n in locked if n not in after], "locked_after": after}

    def set_auto_get_up(self, enable):
        """Stand the real robot up by itself after a real fall (robot/both modes)."""
        self.auto_get_up = bool(enable)
        self._event("info", f"auto get-up {'on' if self.auto_get_up else 'off'} (real robot, after a fall)")
        return {"ok": True, "auto_get_up": self.auto_get_up}

    def set_balance(self, enable):
        """IMU balance (yanshee_sim.balance: ankle corrections from the torso's lean) on AppWalk. In the simulator: its
        walks and turns. On the robot: PARKED (ROBOT_BALANCE_ENV) after the fall of 2 Nov 2026; when allowed, its walk
        (the firmware gait's frames get the corrections on the robot itself, no Wi-Fi in the loop), only through the
        robot link and only after tools/robot_checks.py balance found the ankle and IMU signs as in the simulator. Its turns then go through the robot link's node, which plays TurnLeft/
        TurnRight itself with the balance (hal's own playback of the .hts cannot be corrected)."""
        self.balance = bool(enable)
        robot = self._apply_robot_balance()
        self._event("info", f"balance {'on' if self.balance else 'off'}: simulator {'on' if self.balance else 'off'}, "
                            f"robot {robot}")
        return {"ok": True, "balance": self.balance, "robot": robot}

    def _balance_checked(self):
        """The latest tools/robot_checks.py balance result on this laptop passed."""
        files = sorted(glob.glob(os.path.join(self._dump_dir(), "balance_*.json")))
        try:
            with open(files[-1]) as f:
                return json.load(f).get("ok") is True
        except (IndexError, OSError, ValueError):
            return False

    # The balance on the ROBOT is parked (2 Nov 2026): on its first walk with it the robot fell on its back in 1.5 s.
    # Its log shows why: the robot's servos take 76-124 ms to follow a frame and the IMU adds more, so the ankle
    # correction arrived in phase with the walk's own 2.5 Hz pitch sway and amplified it (lean +5 forward at 0.2 s,
    # the balance pushed back; +9, +14, +24, +36, 85 deg back from 0.5 s with the correction stuck at its +8 deg limit
    # pushing forward). The simulator's servos have no such delay, which is why it never showed this. The simulator
    # keeps its balance; the robot side needs the delay modelled and re-tuning before it is tried again.
    ROBOT_BALANCE_ENV = "YANSHEE_ROBOT_BALANCE"

    def _apply_robot_balance(self):
        link = self._link
        if link is None or not link[1].alive:
            self._balance_robot = "off: no robot link" if self.balance else "off"
            return self._balance_robot
        allowed = os.environ.get(self.ROBOT_BALANCE_ENV) == "1"
        want = self.balance and allowed and self._balance_checked()
        try:
            link[1].set_balance(want)
        except (RuntimeError, OSError, ValueError) as e:
            self._balance_robot = f"off: {e}"
            return self._balance_robot
        if want:
            self._balance_robot = "on"
        elif not self.balance:
            self._balance_robot = "off"
        elif not allowed:
            self._balance_robot = ("off: parked on the robot (it amplified the walk's sway and fell, 2 Nov 2026; "
                                   f"docs/SIM2REAL_FINDINGS.md); set {self.ROBOT_BALANCE_ENV}=1 to try it again")
        else:
            self._balance_robot = "off: run tools/robot_checks.py balance --ip IP first (are the ankle and IMU signs as in the simulator?)"
        return self._balance_robot

    def _robot_fall_loop(self, robot, stop):
        """Watch the real robot's IMU 4 times a second; report falls and, with auto_get_up, recover from them."""
        det = recovery.FallDetector()
        while not stop.wait(0.25):
            try:
                g = ((robot.rest.gyro().get("data") or {}).get("gyro") or [{}])[0]
                ex, ey, ez = float(g["euler-x"]), float(g["euler-y"]), float(g["euler-z"])
                rate = sum(float(g.get(k, 0.0)) ** 2 for k in ("gyro-x", "gyro-y", "gyro-z")) ** 0.5
                self._robot_imu = {"ex": ex, "ey": ey, "ez": ez, "g": [g.get(k) for k in ("gyro-x", "gyro-y", "gyro-z")],
                                   "a": [g.get(k) for k in ("accel-x", "accel-y", "accel-z")], "t": time.time()}
            except Exception:  # noqa: BLE001 - the twin loop reports an unreachable robot
                continue
            self._robot_posture = recovery.posture(ex, ey)
            now = time.monotonic()
            self._imu_hist.append((now, ex, ey, rate))
            if self._robot_posture == "upright" and rate < 5 and not self._robot_activity_running():
                ref = self._stand_ref or (ex, ey)  # the lean it stands at, for the settle gate
                self._stand_ref = (0.9 * ref[0] + 0.1 * ex, 0.9 * ref[1] + 0.1 * ey)
            ev = det.feed(now, ex, rate, ey, active=self._robot_activity_running())
            if ev is None or self._recovering:
                continue
            where = ev["posture"].replace("_", " ")
            if self.mode in ("robot", "both"):
                began = ev.get("up_t") or ev["down_t"]  # when it was last upright: what it was doing then
                down = time.time() - (time.monotonic() - began)
                self._stat(self._robot_method_name()).fall(ev["posture"], ev["fell"], at=down)
            if not ev["fell"]:
                self._event("info", f"the robot is lying {where} (laid down, not a fall: no automatic get-up)")
                continue
            auto = self.auto_get_up and self.robot is robot and self.mode in ("robot", "both") and ev["posture"] in recovery.GETUP
            self._event("warn", f"the robot fell {where}" + (": getting up" if auto else " (press Get up, or turn on Auto get-up)"))
            if auto:
                self._recovering = True
                threading.Thread(target=self._auto_recover, args=(robot,), name="ctl-autogetup", daemon=True).start()

    FIRMWARE_GETUP_WAIT_S = 30.0  # longest the firmware's own get-up may take (GetupFront about 14 s)

    def _robot_motion_running(self, robot):
        """True while the robot plays a motion or hal's fall flag is set (the firmware's fall manager getting it up,
        a turn's ResetSwitch, a built-in): hal's monitor through the robot link when it is up, else REST."""
        link = self._link
        stream = link[1] if link is not None and link[0] is robot and link[1].alive else None
        if stream is not None and stream.turning:  # the node's own turn (and its ResetSwitch)
            return True
        hal = stream.hal if stream is not None else None
        if hal and ((hal.get("fall") or {}).get("data") or "run" in ((hal.get("move") or {}).get("status") or [])):
            return True
        res, err = self._call("motion state", robot.rest.motion_state)
        return not err and isinstance(res.get("data"), dict) and res["data"].get("status") == "run"

    def _wait_firmware_getup(self, robot):
        """With fall management on, hal plays GetupFront/GetupRear by itself on a fall, and our get-up is refused
        meanwhile (motion engine rc 5, seen 29 Oct 2026). Wait for it: True if it stood the robot up."""
        t0, seen = time.monotonic(), False
        while time.monotonic() - t0 < self.FIRMWARE_GETUP_WAIT_S:
            busy = self._robot_motion_running(robot)
            seen = seen or busy
            if not busy and (seen or time.monotonic() - t0 > 3.0):
                break
            time.sleep(0.5)
        if not seen:
            return False
        time.sleep(1.0)
        ex, ey, _ = recovery.read_imu(robot.rest, with_y=True)
        p = recovery.posture(ex, ey)
        if p == "upright":
            self._event("info", "the robot's own fall manager stood it up")
            self._stat(self._robot_method_name()).getup(True, "firmware fall manager")
            return True
        self._event("warn", f"the robot's own get-up left it {p.replace('_', ' ')}: trying ours")
        self._stat(self._robot_method_name()).getup(False, f"firmware fall manager: still {p}")
        return False

    def _auto_recover(self, robot):
        try:
            if self._wait_firmware_getup(robot):
                return
            for attempt in (1, 2):
                r = self.get_up()
                if not r.get("ok"):
                    self._event("warn", f"auto get-up: {r.get('error')}")
                    return
                t0 = time.monotonic()
                while time.monotonic() - t0 < 40 and self._activity is not None and not self._activity.done.is_set():
                    time.sleep(0.3)
                time.sleep(1.0)
                ex, _ = recovery.read_imu(robot.rest)
                if recovery.posture(ex) == "upright":
                    self._event("info", f"auto get-up: standing again (attempt {attempt})")
                    self._stat(self._robot_method_name()).getup(True, f"attempt {attempt}")
                    return
                self._stat(self._robot_method_name()).getup(False, f"attempt {attempt}: still {recovery.posture(ex)}")
            self._event("warn", "auto get-up: still down after two attempts: stand it up by hand")
        except Exception as e:  # noqa: BLE001
            self._event("warn", f"auto get-up failed: {e}")
        finally:
            self._recovering = False

    TIP_DIRECTIONS = {"front": (0.0, 1.0), "back": (0.0, -1.0), "left": (-1.0, 0.0), "right": (1.0, 0.0)}

    def tip_over(self, direction="front", force_n=9.0, seconds=0.5):
        """Simulator only: push the standing robot over gently (a small, sustained force at the head, so it folds
        rather than slams) to test fall detection and get_up(). Refused with a robot connected in robot/both mode."""
        gen, use_sim, use_robot, robot = self._snapshot()
        if use_robot:
            return self._fail("tip over is a simulator test: switch to Sim mode (the real robot is never pushed)", level="warn")
        if direction not in self.TIP_DIRECTIONS:
            return self._fail(f"tip over: direction must be one of {list(self.TIP_DIRECTIONS)}", level="warn")
        if self.sim.fixed_base:
            return self._fail("tip over: the torso is held in the air (fixed base)", level="warn")
        if self.sim.torso_tilt_deg() > 30:
            return {"ok": True, "target": "sim", "already_down": True}
        with self._act_lock:
            why = self._begin(gen, None)
            if why:
                return self._fail(f"tip over {why}", level="warn")
            act = _Activity("action", f"tip over ({direction})", "sim", duration=seconds + 2.0)
            dx, dy = self.TIP_DIRECTIONS[direction]

            def run(a):
                head = self.sim.model.body("NeckLR").id
                try:
                    t_end = time.monotonic() + seconds
                    while time.monotonic() < t_end and not a.stop.is_set():
                        with self.sim._lock:  # re-asserted every few ms: the MuJoCo viewer window clears xfrc_applied on every frame it draws
                            self.sim.data.xfrc_applied[head] = [force_n * dx, force_n * dy, 0, 0, 0, 0]
                        time.sleep(0.002)
                finally:
                    with self.sim._lock:
                        self.sim.data.xfrc_applied[head] = 0
                if not a.stop.is_set():
                    self.sim.wait(2.0)
                    tilt = self.sim.torso_tilt_deg()
                    self._event("info", f"tip over: torso at {tilt:.0f} deg" + (" (fallen: try Get up)" if tilt > 45 else " (it kept its feet)"))
            if self._launch(act, run, gen) is None:
                return self._fail("tip over cancelled by STOP", level="warn")
        self._event("info", f"tipping the simulated robot over {direction} ({force_n:g} N at the head for {seconds:g} s)")
        return {"ok": True, "target": "sim", "direction": direction}

    # keys in the MuJoCo viewer window (GLFW codes): WASD / arrows walk, Q / E turn, X / Esc STOP
    VIEWER_KEYS = {87: (1, 0, 0), 265: (1, 0, 0), 83: (-1, 0, 0), 264: (-1, 0, 0), 65: (0, 1, 0), 263: (0, 1, 0),
                   68: (0, -1, 0), 262: (0, -1, 0), 81: (0, 0, 1), 69: (0, 0, -1)}
    VIEWER_STOP_KEYS = (88, 256)
    VIEWER_SPEED = 3
    VIEWER_LEASE_S = 0.9  # a held key repeats every few tens of ms after about half a second: the walk ends this
    # long after the last repeat, so releasing the key stops it (the viewer reports no key releases)

    def _viewer_key(self, keycode):
        """Drive the walk from the MuJoCo viewer window (SimRobot.on_key). Called on the viewer's thread for every
        key press and repeat: a new direction starts a leased walk, a repeat renews the lease, X or Esc is STOP.
        In robot or both mode Q/E play the robot's turn-around built-in once per press."""
        if keycode in self.VIEWER_STOP_KEYS:
            with self._lock:
                stopping = self._stopping > 0
            if not stopping:  # a held key repeats every few tens of ms: one STOP is enough
                threading.Thread(target=self.stop_all, name="viewer-stop", daemon=True).start()
            return
        vec = self.VIEWER_KEYS.get(keycode)
        if vec is None:
            return
        v, h, t = (x * self.VIEWER_SPEED for x in vec)
        act = self._activity
        wanted = {"speed_v": v, "speed_h": h, "turn": t}
        if act is not None and act.kind == "gait" and not act.done.is_set() and not act.stop.is_set() and \
                all(act.params.get(k, 0) == val for k, val in wanted.items()):
            act.keepalive()
            return
        threading.Thread(target=self.gait, args=(v, h), name="viewer-walk", daemon=True,
                         kwargs={"steps": 0, "period": 1, "lease_s": self.VIEWER_LEASE_S, "turn": t}).start()

    def gait_keepalive(self):
        """Refresh the dead-man lease of the running walk (see gait(lease_s=)). {"ok", "walking"}."""
        act = self._activity
        walking = act is not None and act.kind == "gait" and not act.done.is_set() and not act.stop.is_set()
        if walking:
            act.keepalive()
        return {"ok": True, "walking": walking}

    def _wait_robot_gait(self, act, robot):
        """AppWalk on the robot until stopped. A movement left pending by the settle gate (a start too soon after the
        last stop, a walk<->turn switch) is started here once the robot has settled and no motion (a turn's
        ResetSwitch) is playing."""
        t0, seen = time.monotonic(), False
        last_ok = t0
        while not act.stop.wait(0.3):
            p = act.params
            if p.get("_pending"):
                if not self._robot_settled() or self._robot_motion_running(robot):
                    act.detail = "robot: AppWalk, waiting for it to settle after the last stop"
                    act.keepalive()  # the wait does not use up the lease: a key press still gets its full turn
                    continue
                p["_pending"] = False
                act.keepalive()
                res, err = self._call("gait", lambda: self._robot_walk_send(robot, {}, p, True))
                if err:
                    raise RuntimeError(err)
                act.detail = "robot: AppWalk, the sim mirrors it"
                t0, seen = time.monotonic(), False
                continue
            if p.get("turn") and not p.get("speed_v") and not p.get("speed_h"):
                continue  # turning with TurnLeft/TurnRight (AppWalk): no gait running, wait for the release
            link = self._link
            if link is not None and link[0] is robot and link[1].alive and link[1].silence > self.link_watchdog_s:
                # the link has been quiet longer than the robot's watchdog allows: the robot has stopped (or is about to
                # stop) by itself; a later speed command would restart it at full speed without the ramp (seen 2 Nov
                # 2026), so this walk ends here and a new press starts a new one
                raise RuntimeError(f"the robot link went quiet for {link[1].silence:.1f} s: the robot stops itself, "
                                   "press the key again when it is back")
            err = self._ramp_tick(act, robot)
            if err:
                raise RuntimeError(err)
            res, err = self._call("gait state", robot.rest.gait_state)
            if res is not None:
                last_ok = time.monotonic()
            elif time.monotonic() - last_ok > ROBOT_LOST_S:
                self._call("gait exit", robot.rest.gait_exit)
                raise RuntimeError(f"robot stopped answering ({err})")
            if err:
                continue
            status = (res.get("data") or {}).get("status")
            if status in (0, 1, 2):
                seen = True
            elif status in (3, 5, 7, 8) and (seen or time.monotonic() - t0 > 1.5):
                break
        p = act.params
        if p.get("_pending"):
            return  # nothing was started since the last stop (that stop was already sent)
        if act.stop.is_set() and not act.hard:
            # a normal stop (release, gait_stop, lost lease): down to RAMP_START, then the mobile app's stop, a gait
            # command with every value 0
            if not p.get("_turn"):
                self._ramp_down(act, robot)
            self._s2r_write("walk_cmd", v=0, h=0, turn=0, period=0, wave=p.get("wave", False))
            self._call("gait stop", lambda: self._robot_turn_release(robot, p, p.get("wave", False)))
        else:
            if p.get("_turn_node"):
                self._call("turn stop", lambda: self._link[1].turn("!"))
            self._call("gait exit", robot.rest.gait_exit)
        self._robot_stop_t = time.monotonic()

    def gait_stop(self):
        """Stop walking: the sim finishes its step and stands up as the firmware does (AppWalk), a robot walk stops the mobile app's way (a gait
        command with every value 0). STOP (stop_all) exits at once instead. A connected robot gets gait_exit whatever the mode (a walk may have
        started just before a mode switch)."""
        act = self._activity
        running = act is not None and act.kind == "gait" and not act.done.is_set()
        if running:
            act.stop.set()
        for s in self._stats.values():
            s.command("stop")
        with self._lock:
            robot = self.robot
        if running and robot is not None and act.target != "sim":
            act.done.wait(6.0)  # the activity thread decelerates and sends gait_exit
            return {"ok": True, "decelerated": True}
        if robot is not None:
            res, err = self._call("gait exit", robot.rest.gait_exit)
            if err:
                return self._fail(err)
        if running:
            act.done.wait(5.0)
        return {"ok": True}

    # -- music --------------------------------------------------------------------------------------
    def music_list(self):
        """{"ok", "music": [names], "source": "robot"|"sim"}. The sim has no audio: it lists the dance songs."""
        _, use_robot, robot = self._targets()
        if robot is not None:
            res, err = self._call("music list", robot.rest.music_list)
            if not err:
                data = res.get("data") or {}
                items = data.get("music") if isinstance(data, dict) else data
                names = [m["name"] if isinstance(m, dict) else str(m) for m in items or []]
                return {"ok": True, "music": names, "source": "robot"}
            self._event("warn", err)
        return {"ok": True, "music": sorted(DANCES), "source": "sim"}

    def music_play(self, name):
        if not isinstance(name, str) or not name.strip():
            return self._fail("music_play: give a song name", level="warn")
        use_sim, use_robot, robot = self._targets()
        target = self._target_name(use_sim, use_robot)
        if use_robot:
            res, err = self._call(f"music '{name}'", lambda: robot.rest.music_play(name))
            if err:
                return self._fail(err)
        with self._lock:
            self._music = {"name": name, "target": target, "started": round(time.time(), 3)}
        self._event("info", f"music {name} on {target}" + ("" if use_robot else " (no audio in the simulator)"))
        return {"ok": True, "target": target, "simulated": not use_robot}

    def music_stop(self):
        _, use_robot, robot = self._targets()
        with self._lock:
            self._music = None
        if use_robot:
            res, err = self._call("music stop", robot.rest.music_stop)
            if err:
                return self._fail(err)
        return {"ok": True}

    # -- motion files --------------------------------------------------------------------------------
    def _motion_path(self, name):
        """Existing file for a motion name (user folder, then recorded/; NAME.json, else the robot's NAME.hts), or None."""
        if not isinstance(name, str) or not NAME_RE.match(name):
            return None
        for d in (self.motions_dir, os.path.join(self.motions_dir, "recorded")):
            for ext in (".json", ".hts"):
                p = os.path.join(d, name + ext)
                if os.path.isfile(p):
                    return p
        return None

    def motion_files(self):
        """[{name, dir: "user"|"recorded", format: "json"|"hts", description, frames, duration_s}] (or {name, dir,
        error}). NAME.json and the robot's NAME.hts are both listed; a .hts next to a .json of the same name is skipped."""
        out = []
        for d, kind in ((self.motions_dir, "user"), (os.path.join(self.motions_dir, "recorded"), "recorded")):
            try:
                files = sorted(os.listdir(d))
            except OSError:
                continue
            for fn in files:
                stem, ext = os.path.splitext(fn)
                if ext not in (".json", ".hts") or not NAME_RE.match(stem) or (ext == ".hts" and stem + ".json" in files):
                    continue
                try:
                    mo = motion_mod.load(os.path.join(d, fn))
                    out.append({"name": stem, "dir": kind, "format": ext[1:], "description": mo.get("description", ""),
                                "frames": len(motion_mod._frames(mo)), "duration_s": round(motion_mod.duration_s(mo), 2)})
                except (OSError, ValueError, AttributeError) as e:
                    out.append({"name": stem, "dir": kind, "error": f"unreadable: {e}"})
        return out

    def load_motion(self, name):
        path = self._motion_path(name)
        if path is None:
            return self._fail(f"no motion file named {name!r}", level="warn")
        try:
            mo = motion_mod.load(path)
        except (OSError, ValueError) as e:
            return self._fail(f"cannot read {name}: {e}")
        if isinstance(mo, dict):
            mo["name"] = name
        return {"ok": True, "motion": mo}

    def save_motion(self, name, motion):
        """Write motions/NAME.json (names [A-Za-z0-9_-]+). Refuses malformed motions; returns the check report."""
        if not isinstance(name, str) or not NAME_RE.match(name):
            return self._fail("motion names may only use letters, digits, '_' and '-'", level="warn")
        if not isinstance(motion, dict) or not isinstance(motion.get("frames"), list):
            return self._fail("a motion is an object with a 'frames' list", level="warn")
        errors, warnings = motion_mod.validate(motion)
        if any("is not a number" in e or "must be an object" in e or "must be a list" in e for e in errors):
            return self._fail(f"cannot save {name}: {errors[:3]}", level="warn", errors=errors)
        mo = dict(motion, name=name)
        mo.setdefault("end_in_reset", True)
        path = os.path.join(self.motions_dir, name + ".json")
        try:
            os.makedirs(self.motions_dir, exist_ok=True)
            tmp = path + ".tmp"
            motion_mod.save(mo, tmp)
            os.replace(tmp, path)
        except OSError as e:
            return self._fail(f"cannot save {name}: {e}")
        self._event("info", f"saved motion {name}")
        return {"ok": True, "name": name, "errors": errors, "warnings": warnings}

    def delete_motion(self, name):
        path = self._motion_path(name)
        if path is None:
            return self._fail(f"no motion file named {name!r}", level="warn")
        try:
            os.remove(path)
        except OSError as e:
            return self._fail(f"cannot delete {name}: {e}")
        self._event("info", f"deleted motion {name}")
        return {"ok": True}

    def _resolve_motion(self, name_or_dict):
        if isinstance(name_or_dict, dict):
            return dict(name_or_dict), name_or_dict.get("name") or "unsaved motion"
        res = self.load_motion(name_or_dict)
        return (res["motion"], name_or_dict) if res["ok"] else (None, res["error"])

    def _speed_cap_plan(self, motion, start, speed):
        """Robot playback under the speed cap: (warnings, extra seconds) for the frames _Fanout will stretch."""
        pose, notes, extra = dict(start), [], 0.0
        moves = [(f"frame {i + 1}", motion_mod._angles(fr), motion_mod._times(fr)[0])
                 for i, fr in enumerate(motion_mod._frames(motion))]
        if moves and isinstance(motion, dict) and motion.get("end_in_reset"):
            moves.append(("return to reset", dict(RESET_POSE), motion_mod.RESET_RUNTIME_MS))
        for label, angles, runtime in moves:
            if not angles:
                continue
            eff = motion_mod.effective_runtime_ms(runtime, speed)
            dist = max(abs(d - pose.get(n, d)) for n, d in angles.items())
            need = min(max(math.ceil(dist / self.max_speed * 1000), MIN_RUNTIME_MS), MAX_RUNTIME_MS)
            if need > eff:
                notes.append(f"{label}: runtime {eff:.0f} ms stretched to {need} ms on the robot "
                             f"({dist:.0f} deg at the {self.max_speed:g} deg/s speed cap)")
                extra += (need - eff) / 1000
            pose.update(angles)
        return notes, extra

    def check_motion(self, motion, speed=1.0):
        """{"ok", "safe", "errors", "warnings", "collisions", "duration_s", "start"} starting from the current pose.
        collisions[].frame is 0-based (len(frames) = the end_in_reset return move) and collisions[].label names it
        for people ("frame 1", "return to reset"); "at" is the fraction of that move. With
        the robot as a target, frames faster than the speed cap are reported (they are slowed down on the robot)."""
        if isinstance(motion, str):
            motion, err = self._resolve_motion(motion)
            if motion is None:
                return {"ok": False, "error": err}
        _, use_robot, _ = self._targets()
        start = self._current_pose()
        errors, warnings = motion_mod.validate(motion, start_pose=start, speed=speed)
        cols = []
        if isinstance(motion, dict) and isinstance(motion.get("frames"), list):
            cols = [{"frame": f, "label": self._frame_label(motion, f), "at": s, "bodies": list(p)}
                    for f, s, p in motion_mod.self_collisions(motion, start_pose=start, checker=self.checker)]
        duration = motion_mod.duration_s(motion, speed)
        if use_robot and not errors and _num(speed) and speed > 0:
            notes, extra = self._speed_cap_plan(motion, start, speed)
            warnings += notes
            duration += extra
        return {"ok": True, "safe": not errors and not cols, "errors": errors, "warnings": warnings,
                "collisions": cols, "duration_s": round(duration, 2), "start": "robot" if use_robot else "sim"}

    @staticmethod
    def _frame_label(motion, i):
        return "return to reset" if i >= len(motion_mod._frames(motion)) else f"frame {i + 1}"

    def play_motion(self, name_or_dict, speed=1.0):
        """Play a motion file (name) or dict on the current targets, in the activity thread (cancellable).
        Robot-bound playback is refused on validation errors or self-collisions from the current pose, and frames
        are slowed to the robot speed cap."""
        mo, label = self._resolve_motion(name_or_dict)
        if mo is None:
            return {"ok": False, "error": label}
        if not _num(speed) or speed <= 0:
            return self._fail(f"speed must be a number > 0, not {speed!r}", level="warn")
        gen, use_sim, use_robot, robot = self._snapshot()
        report = self.check_motion(mo, speed)
        if report["errors"]:
            return self._fail(f"refusing to play '{label}': {'; '.join(report['errors'][:3])}", level="warn",
                              **{k: report[k] for k in ("errors", "warnings", "collisions")})
        warnings = list(report["warnings"])
        if report["collisions"]:
            text = "; ".join(f"{self._frame_label(mo, c['frame'])}: {c['bodies'][0]} hits {c['bodies'][1]}"
                             for c in report["collisions"][:3])
            if use_robot:
                return self._fail(f"refusing to send '{label}' to the robot: self-collision ({text})", level="warn",
                                  **{k: report[k] for k in ("errors", "warnings", "collisions")})
            warnings.append(f"self-collision in the sim: {text}")
        refusal = self._battery_refusal(use_sim, use_robot)
        if refusal:
            return self._fail(refusal, level="warn")
        target = self._target_name(use_sim, use_robot)
        with self._act_lock:
            why = self._begin(gen, robot if use_robot else None)
            if why:
                return self._fail(f"motion '{label}' {why}", level="warn")
            if use_robot:
                err = self._resync_gate(robot)
                if err == "robot disconnected":
                    return self._fail(f"'{label}' not played: robot disconnected", level="warn")
            act = _Activity("motion", label, target, duration=report["duration_s"])
            out = _Fanout(self, self.sim if use_sim else None, robot if use_robot else None, stop=act.stop)

            def run(a):
                if not motion_mod.play(out, mo, speed=speed, stop_event=a.stop):
                    self.sim.stop_all()
            if self._launch(act, run, gen) is None:
                return self._fail(f"motion '{label}' cancelled by STOP", level="warn")
        for w in warnings[:3]:
            self._event("warn", w)
        if len(warnings) > 3:
            self._event("warn", f"... and {len(warnings) - 3} more warnings (see check_motion)")
        self._event("info", f"motion {label} (speed {speed:g}) on {target}")
        return {"ok": True, "target": target, "duration_s": report["duration_s"], "warnings": warnings}

    def record_frame(self, runtime=500, hold=0):
        """PRP: capture the current angles as a keyframe (robot readback in robot/both, sim otherwise)."""
        if not _num(runtime) or not MIN_RUNTIME_MS <= runtime <= MAX_RUNTIME_MS:
            return self._fail(f"runtime must be {MIN_RUNTIME_MS}-{MAX_RUNTIME_MS} ms", level="warn")
        if not _num(hold) or hold < 0:
            return self._fail("hold must be a number >= 0", level="warn")
        _, use_robot, _ = self._targets()
        if use_robot:
            angles = self._robot_angles(fresh=True)
            if angles is None:
                return self._fail("cannot read the robot's servos")
        else:
            angles = self._sim_angles()
        frame = {"angles": {n: int(round(angles[n])) for n in NAMES if n in angles}, "runtime": int(runtime)}
        if hold:
            frame["hold"] = int(hold)
        return {"ok": True, "frame": frame, "source": "robot" if use_robot else "sim"}

    # -- device settings ---------------------------------------------------------------------------------
    def _setting(self, what, robot_fn, apply_local):
        _, use_robot, robot = self._targets()
        if use_robot:
            res, err = self._call(what, lambda: robot_fn(robot))
            if err:
                return self._fail(err)
        with self._lock:
            apply_local()
        self._event("info", what)
        return {"ok": True}

    def set_led(self, type, color, mode):
        """Chest ("button") or eye ("camera") LED. The sim always shows it (it is the twin's display too)."""
        if type not in LED_COLORS or color not in LED_COLORS[type] or mode not in LED_MODES[type]:
            return self._fail(f"bad LED setting {type}/{color}/{mode}: {type} colours {LED_COLORS.get(type)}, "
                              f"modes {LED_MODES.get(type)}", level="warn")

        def local():
            self._leds[type] = {"color": color, "mode": mode}
            self.sim.set_led(type, color, mode)
        return self._setting(f"led {type} {color} {mode}", lambda r: r.rest.set_led(type, color, mode), local)

    def set_volume(self, volume):
        if not isinstance(volume, int) or isinstance(volume, bool) or not 0 <= volume <= 100:
            return self._fail("volume must be an integer 0-100", level="warn")
        return self._setting(f"volume {volume}", lambda r: r.rest.set_volume(volume),
                             lambda: self._settings.update(volume=volume))

    def set_language(self, language):
        if language not in ("zh", "en"):
            return self._fail("language must be 'zh' or 'en'", level="warn")
        return self._setting(f"language {language}", lambda r: r.rest.set_language(language),
                             lambda: self._settings.update(language=language))

    def set_fall_management(self, enable):
        enable = bool(enable)
        return self._setting(f"fall management {'on' if enable else 'off'}",
                             lambda r: r.rest.set_fall_management(enable),
                             lambda: self._settings.update(fall_management=enable))

    def charge(self):
        """Refill the simulated battery."""
        self.battery.charge()
        self._event("info", "sim battery charged")
        return {"ok": True, "battery": 100.0}

    # -- info and sensors ----------------------------------------------------------------------------------
    def info(self):
        """Battery, versions and flags per target."""
        import mujoco
        out = {"ok": True, "mode": self.mode,
               "sim": {"battery": round(self.battery.percent, 1), "charging": False, "fixed_base": self.sim.fixed_base,
                       "versions": {"core": f"yanshee_sim (MuJoCo {mujoco.__version__})", "servo": "simulated",
                                    "sn": "SIM"}, "tilt_deg": round(self._tilt, 1), "fallen": self._fallen},
               "robot": None}
        with self._lock:
            robot, info = self.robot, dict(self._robot_info)
        if robot is not None:
            r = {"ip": info["ip"], "online": info["online"], "versions": info["versions"]}
            res, err = self._call("battery", robot.battery_info)
            r.update(res if not err else {"battery_error": err})
            res, err = self._call("mode", robot.rest.mode)
            r["flags"] = res.get("data") if not err else {"error": err}
            out["robot"] = r
        return out

    def sensors(self):
        """IMU per target (euler in degrees) plus the robot's add-on sensors."""
        sim = {"gyro": self.sim.get_sensors_gyro()["data"]["gyro"][0]}
        try:
            with self.sim._lock:
                sim["distance_m"] = {s: round(float(self.sim.data.sensor(f"distance_{s}").data[0]), 3)
                                     for s in ("left", "right")}
        except Exception:
            pass
        out = {"ok": True, "sim": sim, "robot": "not connected"}
        with self._lock:
            robot = self.robot
        if robot is not None:
            r = {}
            res, err = self._call("gyro", robot.rest.gyro)
            r["gyro"] = ((res.get("data") or {}).get("gyro") or [{}])[0] if not err else {"error": err}
            res, err = self._call("sensor list", robot.rest.sensors_list)
            addons = {}
            if not err:
                for s in (res.get("data") or {}).get("sensors") or []:
                    kind = s.get("type") if isinstance(s, dict) else None
                    fn = getattr(robot.rest, kind, None) if kind in (
                        "infrared", "ultrasonic", "touch", "pressure", "environment") else None
                    if fn is None:
                        continue
                    rr, e = self._call(kind, fn)
                    addons[kind] = ((rr.get("data") or {}).get(kind) if not e else {"error": e})
            else:
                addons = {"error": err}
            r["addons"] = addons
            out["robot"] = r
        return out

    # -- voice and vision ------------------------------------------------------------------------------------
    def tts(self, text):
        """Robot: the robot speaks. Sim: returns {"speak_in_browser": text} for the GUI's speechSynthesis."""
        if not isinstance(text, str) or not text.strip():
            return self._fail("tts: give some text", level="warn")
        text = text.strip()[:500]
        _, use_robot, robot = self._targets()
        if not use_robot:
            self._event("info", f"say (browser): {text}")
            return {"ok": True, "target": "sim", "speak_in_browser": text}
        res, err = self._call("tts", lambda: robot.rest.tts(text))
        if err:
            return self._fail(err)
        self._event("info", f"say (robot): {text}")
        return {"ok": True, "target": "robot"}

    def tts_stop(self):
        """Stop speaking: robot TTS (stop_voice_tts) when a robot is connected. Nothing else stops (STOP does)."""
        with self._lock:
            robot = self.robot
        if robot is None:
            return {"ok": True, "target": "sim"}
        res, err = self._call("tts stop", robot.rest.tts_stop)
        if err:
            return self._fail(err)
        return {"ok": True, "target": "robot"}

    def vision(self, task, timeout=8):
        """Run a vision task (VISION_TASKS). Robot: the real one; sim: 'color' from the head camera render."""
        if task not in VISION_TASKS:
            return self._fail(f"unknown vision task {task!r}; use one of {sorted(VISION_TASKS)}", level="warn")
        if not _num(timeout) or timeout <= 0:
            return self._fail("timeout must be a number > 0", level="warn")
        timeout = min(float(timeout), 30.0)
        _, use_robot, robot = self._targets()
        target = "robot" if use_robot else "sim"
        with self._lock:
            self._side = {"kind": "vision", "name": task, "target": target, "started": round(time.time(), 3),
                          "detail": ""}
        try:
            if use_robot:
                option, kind = VISION_TASKS[task]
                fn = (lambda: robot.rest.qr(timeout)) if option == "qr" else \
                    (lambda: robot.rest.vision(option, kind, timeout))
                res, err = self._call(f"vision {task}", fn)
                if err:
                    return self._fail(err, level="warn", task=task, target=target,
                                      data=(res or {}).get("data"))
                return {"ok": True, "task": task, "target": target, "data": res.get("data")}
            if task != "color":
                return self._fail(f"'{task}' is not available in simulation (only 'color'); connect a robot",
                                  level="warn", task=task, target=target)
            rgb = self.renderer.latest_rgb("head_camera", timeout=3.0, max_age=0.5) if self.renderer else None
            if rgb is None:
                return self._fail("no head-camera image from the simulator "
                                  f"({self.renderer.error if self.renderer else 'renderer disabled'})")
            data = sim_extras.detect_colours(rgb)
            self._event("info", f"vision color (sim): {[c['name'] for c in data['color']] or 'nothing'}")
            return {"ok": True, "task": task, "target": target, "data": data}
        finally:
            with self._lock:
                self._side = None

    def face_entry(self, name):
        """Enrol the face in front of the robot's camera under name (robot only)."""
        if not isinstance(name, str) or not name.strip():
            return self._fail("face_entry: give a name", level="warn")
        _, use_robot, robot = self._targets()
        if not use_robot:
            return self._fail("face entry needs the robot (not available in simulation)", level="warn")
        res, err = self._call("face entry", lambda: robot.rest.face_entry(name.strip()))
        if err:
            return self._fail(err)
        self._event("info", f"face entered: {name.strip()}")
        return {"ok": True}

    def photo(self, resolution="640x480"):
        """JPEG bytes from the robot's camera (robot/both, at resolution: PHOTO_RESOLUTIONS) or the sim head camera
        (its render size); {"ok": False, "error"} on failure."""
        if resolution not in PHOTO_RESOLUTIONS:
            return self._fail(f"photo resolution must be one of {PHOTO_RESOLUTIONS}", level="warn")
        _, use_robot, robot = self._targets()
        if use_robot:
            res, err = self._call("photo", lambda: robot.rest.photo(resolution))
            return res if not err else self._fail(err)
        jpeg = self.renderer.latest("head_camera", timeout=3.0, max_age=0.5) if self.renderer else None
        if jpeg is None:
            return self._fail("no head-camera image from the simulator "
                              f"({self.renderer.error if self.renderer else 'renderer disabled'})")
        return jpeg

    def open_robot_stream(self, resolution="640x480"):
        """Start the robot's MJPEG stream; returns {"ok", "url"} (http://IP:8000/stream.mjpg)."""
        with self._lock:
            robot = self.robot
        if robot is None:
            return self._fail("no robot connected", level="warn")
        try:
            res = robot.rest.stream_open(resolution)
        except Exception as e:
            return self._fail(f"stream: {e}")
        if res.get("code") not in (0, 20003):  # 20003: already open
            return self._fail(f"stream: robot answered code {res.get('code')} {res.get('msg', '')}")
        return {"ok": True, "url": robot.rest.stream_url}

    # -- shutdown ------------------------------------------------------------------------------------------
    def close(self):
        """Stop everything and release the simulator, renderer and robot."""
        if not self._running:
            return
        try:
            self.stop_all()
            self.disconnect()
        finally:
            self._running = False
            if self.renderer is not None:
                self.renderer.close()
            self._monitor.join(timeout=1)
            self.sim.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


__all__ = ["Controller", "ModeError", "RobotGate", "MODES", "PARAMETRIC", "VISION_TASKS", "SPEED_FACTOR",
           "GAIT_LEASE_S", "PHOTO_RESOLUTIONS"]
