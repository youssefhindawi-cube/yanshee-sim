#!/usr/bin/env python3
"""The laptop side of the robot clone: the simulator standing in for the robot's servos and IMU.

The clone (robot_clone/, the robot's filesystem run under QEMU, clone/enter_clone.sh) runs UBTECH's own nodes
unchanged: the REST server, the move state machine and the gait generator. Their hardware driver `hal` cannot run
without the robot's STM32, so clone/inside/fake_hal.py takes its place inside the clone and forwards every servo
command and every sensor read to this program over one TCP connection (newline-delimited JSON, 127.0.0.1:17777),
which drives a SimRobot (MuJoCo). The robot's firmware walk then moves the simulated robot exactly as it moves the
real one, and the GUI can talk to the clone's REST server as if it were the robot (web_gui.py --ip 127.0.0.1).

    python3 clone/sim_bridge.py --viewer       # with the MuJoCo window
    python3 clone/sim_bridge.py --fixed        # torso held in the air (servo work without balance)

Requests ("op"): frame/set {angles: {name: deg}, ms} · read -> {angles, stalled} · mode {mode, names} · modes ->
{modes} · imu -> the YanAPI gyro dict · action {name, speed, repeat} -> {total_time, name, path} (plays an .hts from
the clone's motion folders in a thread; repeat -1 loops until stop) · status -> {running, name} · stop · reset ·
battery -> {percent, voltage, charging} (a SimBattery draining with servo effort, or the file battery.json in the
log folder: {"percent": 25, "charging": 0}) · fallen -> {fallen, euler_x} · pose -> {x, y, heading, tilt} ·
clear {names} · stalled -> {stalled}. Every reply carries "ok" (1/0) and, on an error, "error".

Test hooks (files in the log folder, /tmp/yanshee_clone): `battery.json` overrides the battery; `tip` holding
front|back|left|right pushes the standing robot over for 0.5 s (the GUI's Tip over), to exercise the fall manager.
--stall emulates hal's servo lock: a servo kept more than STALL_DEG from its target for STALL_S is locked (it
stops following commands and reads its frozen angle) until program mode, hal_servo_clear or a reset clears it.
"""
import argparse
import glob
import json
import os
import socket
import sys
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from yanshee_sim import hts, motion as motion_mod  # noqa: E402
from yanshee_sim.servos import LIMITS, NAMES  # noqa: E402

PORT = 17777
DEFAULT_CLONE = os.path.join(os.path.dirname(ROOT), "robot_clone")
HTS_DIRS = ("opt/yanshee/lib/move/hts", "home/pi/Documents/motions")  # where hal looks for a motion by name
LOG_DIR = os.environ.get("CLONE_LOG_DIR", "/tmp/yanshee_clone")
TIP_DIRECTIONS = {"front": (0.0, 1.0), "back": (0.0, -1.0), "left": (-1.0, 0.0), "right": (1.0, 0.0)}  # as the GUI
TIP_FORCE_N, TIP_S = 9.0, 1.0  # the GUI's Tip over uses 9 N for 0.5 s; `tip` may say "back 1.5 12" (direction, s, N)
STALL_DEG, STALL_S = 20.0, 2.0  # --stall: hal's servo lock, approximated


def voltage_mv(percent):
    """The robot's battery: about 7.3 V near empty, 8.1 V full (measured 7.6-8.1 V between 50 and 100 %)."""
    return int(7000 + 1100 * max(0.0, min(100.0, percent)) / 100.0)


def clamp(angles):
    """{name: deg} inside each servo's limits (hal clamps too; the simulator refuses out-of-range values)."""
    out = {}
    for name, deg in angles.items():
        if name in LIMITS:
            lo, hi = LIMITS[name]
            out[name] = min(max(float(deg), lo), hi)
    return out


class Bridge:
    def __init__(self, robot, clone_dir, log=print, log_dir=LOG_DIR, battery=None, stall=False):
        self.robot = robot
        self.clone_dir = clone_dir
        self.hts_dirs = [os.path.join(clone_dir, d) for d in HTS_DIRS]
        self.log = log
        self.log_dir = log_dir
        self.lock = threading.Lock()
        self.playing = None  # (name, started, total_ms)
        self.stop_event = threading.Event()
        self.frames = 0
        self.battery = battery  # a sim_extras.SimBattery, or None for a fixed 80 %
        self.charging = 0
        self.stall = stall
        self.targets = {}  # name -> (target deg, since) for the stall emulation
        self.stalled = set()
        self.frozen = {}  # name -> the angle a locked servo reads
        self.tipping = False

    # ---- the battery: the simulator's, unless battery.json in the log folder says otherwise
    def battery_state(self):
        try:
            with open(os.path.join(self.log_dir, "battery.json")) as f:
                d = json.load(f)
            pct = float(d.get("percent", 80))
            return {"percent": int(pct), "voltage": int(d.get("voltage", voltage_mv(pct))), "charging": int(d.get("charging", 0))}
        except (OSError, ValueError):
            pass
        pct = float(self.battery.percent) if self.battery is not None else 80.0
        return {"percent": int(pct), "voltage": voltage_mv(pct), "charging": self.charging}

    # ---- the stall emulation (hal's servo self-protection)
    def _note_targets(self, angles):
        now = time.time()
        for n, d in angles.items():
            if n in self.stalled:
                continue
            old = self.targets.get(n)
            self.targets[n] = (d, now if (old is None or abs(old[0] - d) > 2.0) else old[1])

    def check_stalls(self):
        if not self.stall or not self.targets:
            return
        now = time.time()
        actual = self.robot.get_servos_angles()["data"]
        for n, (target, since) in list(self.targets.items()):
            if n in self.stalled:
                continue
            if abs(actual.get(n, target) - target) > STALL_DEG and now - since > STALL_S:
                self.stalled.add(n)
                self.frozen[n] = actual.get(n, target)
                self.log("servo %s locked: %.0f deg from its target for %.1f s (hal's self-protection; program mode or "
                         "hal_servo_clear frees it)" % (n, abs(actual.get(n, target) - target), now - since))
            elif abs(actual.get(n, target) - target) <= STALL_DEG:
                self.targets[n] = (target, now)

    def _unstall(self, names):
        for n in names:
            self.stalled.discard(n)
            self.frozen.pop(n, None)
            self.targets.pop(n, None)

    # ---- a push for the fall manager tests: the file `tip` in the log folder names the direction
    def check_tip(self):
        p = os.path.join(self.log_dir, "tip")
        if not os.path.exists(p) or self.tipping:
            return
        try:
            with open(p) as f:
                words = (f.read().strip() or "back").split()
            os.remove(p)
        except OSError:
            return
        direction = words[0]
        seconds = float(words[1]) if len(words) > 1 else TIP_S
        force = float(words[2]) if len(words) > 2 else TIP_FORCE_N
        dx, dy = TIP_DIRECTIONS.get(direction, TIP_DIRECTIONS["back"])
        sim = self.robot
        if not hasattr(sim, "model") or not hasattr(sim, "data"):
            return
        self.tipping = True

        def push():
            try:
                head = sim.model.body("NeckLR").id
                t_end = time.time() + seconds
                while time.time() < t_end:  # re-asserted: the MuJoCo viewer window clears xfrc_applied on every frame it draws
                    with sim._lock:
                        sim.data.xfrc_applied[head] = [force * dx, force * dy, 0, 0, 0, 0]
                    time.sleep(0.002)
            finally:
                with sim._lock:
                    sim.data.xfrc_applied[head] = 0
                self.tipping = False
                tilt = sim.torso_tilt_deg() if hasattr(sim, "torso_tilt_deg") else -1
                self.log("pushed the robot to the %s for %.1f s with %.0f N (test hook): torso at %.0f deg" % (direction, seconds, force, tilt))
        threading.Thread(target=push, daemon=True).start()

    def housekeeping(self):
        """Once a second from a thread: battery drain, stall checks, the tip hook."""
        last = time.time()
        while True:
            time.sleep(1.0)
            now = time.time()
            try:
                if self.battery is not None and hasattr(self.robot, "data"):
                    self.battery.update(self.robot, now - last)
                with self.lock:
                    self.check_stalls()
                self.check_tip()
            except Exception as e:  # noqa: BLE001
                self.log("housekeeping: %s" % e)
            last = now

    # ---- motions by name, as hal resolves them
    def find_hts(self, name):
        for d in self.hts_dirs:
            for cand in (name, name.lower(), name.capitalize()):
                p = os.path.join(d, cand + ".hts")
                if os.path.exists(p):
                    return p
            hits = [p for p in glob.glob(os.path.join(d, "*.hts")) if os.path.basename(p)[:-4].lower() == name.lower()]
            if hits:
                return hits[0]
        return None

    def play(self, name, speed=1.0, repeat=1):
        """Play NAME.hts from the clone's motion folders, `repeat` times (-1: until stop); total_time covers the
        repeats, as hal reports it."""
        path = self.find_hts(name)
        if path is None:
            return {"ok": 0, "error": "no motion named %r in %s" % (name, self.hts_dirs)}
        m = hts.load(path)
        once = int(m.get("hts_total_ms") or motion_mod.duration_s(m, speed) * 1000)
        once = int(once / speed) if speed else once
        repeat = int(repeat) if repeat else 1
        total = once * repeat if repeat > 0 else once
        self.stop_event.set()  # one motion at a time, like hal
        time.sleep(0.05)
        self.stop_event = threading.Event()
        ev = self.stop_event
        me = (name, time.time(), total)
        self.playing = me

        def run():
            try:
                n = 0
                while not ev.is_set() and (repeat < 0 or n < repeat):
                    if not motion_mod.play(self.robot, m, speed=speed, stop_event=ev):
                        break
                    n += 1
            except Exception as e:  # noqa: BLE001 - report, never kill the bridge
                self.log("motion %s failed: %s" % (name, e))
            finally:
                if self.playing is me:
                    self.playing = None
        threading.Thread(target=run, daemon=True).start()
        robot_path = "/" + os.path.relpath(path, self.clone_dir)  # the path hal reports: as it is on the robot
        self.log("playing %s (%d ms%s) from %s" % (name, total, " x%d" % repeat if repeat != 1 else "", robot_path))
        return {"ok": 1, "total_time": total, "name": name, "path": robot_path}

    # ---- one request
    def handle(self, req):
        op = req.get("op")
        if op in ("frame", "set"):
            angles = clamp(req.get("angles") or {})
            if self.stall:
                self._note_targets(angles)
                angles = {n: d for n, d in angles.items() if n not in self.stalled}  # a locked servo ignores commands
            ms = int(req.get("ms", 20))
            if angles:
                if ms < 200 and hasattr(self.robot, "_send"):
                    # the gait node's 20 ms frames: straight to the servo targets, as hal applies them. The public
                    # set_servos_angles clamps every move to 200 ms (YanAPI's rule) and would smooth the walk away
                    # into steps on the spot; appwalk.py's Sim-mode playback takes the same shortcut.
                    self.robot._send(angles, ms)
                else:
                    self.robot.set_servos_angles(angles, ms)
            if op == "frame":
                self.frames += 1
                if self.frames % 100 == 1:
                    self.log("frame %d: %s" % (self.frames, ", ".join("%s %.0f" % (k[:12], v) for k, v in sorted(angles.items())[:4])))
            return {"ok": 1}
        if op == "read":
            angles = dict(self.robot.get_servos_angles()["data"])
            angles.update(self.frozen)  # a locked servo reads the angle it froze at
            return {"ok": 1, "angles": angles, "stalled": sorted(self.stalled)}
        if op == "mode":
            names = req.get("names") or NAMES
            self.robot.set_servos_mode(req.get("mode", "work"), names)
            if req.get("mode") == "program":
                self._unstall(names)
            return {"ok": 1}
        if op == "clear":
            self._unstall(req.get("names") or NAMES)
            return {"ok": 1}
        if op == "stalled":
            return {"ok": 1, "stalled": sorted(self.stalled)}
        if op == "pose":
            d = {"ok": 1}
            if hasattr(self.robot, "torso_tilt_deg"):
                d["tilt"] = float(self.robot.torso_tilt_deg())
            if hasattr(self.robot, "data"):
                q = self.robot.data.qpos
                d["x"], d["y"] = float(q[0]), float(q[1])
                d["heading"] = float(self.robot.get_sensors_gyro()["data"]["gyro"][0]["euler-z"])
            return d
        if op == "modes":
            return {"ok": 1, "modes": self.robot.get_servos_mode()["data"]}
        if op == "imu":
            return {"ok": 1, "imu": self.robot.get_sensors_gyro()["data"]["gyro"][0]}
        if op == "fallen":
            ex = self.robot.get_sensors_gyro()["data"]["gyro"][0]["euler-x"]
            return {"ok": 1, "fallen": 1 if (abs(ex) < 20 or abs(ex) > 160) else 0, "euler_x": ex}
        if op == "action":
            return self.play(req.get("name", ""), float(req.get("speed", 1.0)), int(req.get("repeat", 1)))
        if op == "status":
            p = self.playing
            return {"ok": 1, "running": bool(p), "name": p[0] if p else "", "total_time": p[2] if p else 0}
        if op == "stop":
            self.stop_event.set()
            self.playing = None
            return {"ok": 1}
        if op == "reset":
            self._unstall(NAMES)
            self.robot.reset(int(req.get("ms", 1000)))
            return {"ok": 1}
        if op == "battery":
            return dict(self.battery_state(), ok=1)
        if op == "ping":
            return {"ok": 1, "frames": self.frames}
        return {"ok": 0, "error": "unknown op %r" % op}

    # ---- the socket server: one client at a time (the fake hal), newline-delimited JSON
    def serve(self, host="127.0.0.1", port=PORT):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((host, port))
        srv.listen(1)
        self.log("sim bridge listening on %s:%d (the clone's fake hal connects here)" % (host, port))
        while True:
            conn, addr = srv.accept()
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.log("fake hal connected from %s:%d" % addr)
            buf = b""
            try:
                while True:
                    chunk = conn.recv(65536)
                    if not chunk:
                        break
                    buf += chunk
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        if not line.strip():
                            continue
                        try:
                            req = json.loads(line.decode())
                            with self.lock:
                                rep = self.handle(req)
                        except Exception as e:  # noqa: BLE001 - a bad request must not end the session
                            rep = {"ok": 0, "error": str(e)}
                        conn.sendall((json.dumps(rep) + "\n").encode())
            except OSError as e:
                self.log("connection error: %s" % e)
            finally:
                conn.close()
                self.log("fake hal disconnected (%d frames so far)" % self.frames)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--viewer", action="store_true", help="open the MuJoCo window")
    ap.add_argument("--fixed", action="store_true", help="hold the torso in the air")
    ap.add_argument("--port", type=int, default=PORT)
    ap.add_argument("--clone", default=DEFAULT_CLONE, help="the clone's root (for its .hts motions)")
    ap.add_argument("--stall", action="store_true", help="emulate hal's servo lock (a servo %g deg off its target for %g s)" % (STALL_DEG, STALL_S))
    ap.add_argument("--battery", type=float, default=100.0, help="the simulated battery's starting percent (it drains with servo effort)")
    args = ap.parse_args(argv)
    from yanshee_sim.robot import SimRobot
    from yanshee_sim.sim_extras import SimBattery
    robot = SimRobot(viewer=args.viewer, realtime=True, fixed_base=args.fixed)
    bridge = Bridge(robot, args.clone, log=lambda s: print(time.strftime("%H:%M:%S"), s, flush=True),
                    battery=SimBattery(args.battery), stall=args.stall)
    threading.Thread(target=bridge.housekeeping, daemon=True).start()
    try:
        bridge.serve(port=args.port)
    except KeyboardInterrupt:
        pass
    finally:
        robot.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
