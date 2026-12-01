"""The robot clone's laptop side without the clone itself: the simulator bridge's protocol on a stub robot, the fake
hal's behaviour (hal's hex conventions, the fall manager, low battery, motions, hooks) with ROS stubbed out, and the
link's clone launcher.
Run: python3 -m pytest tests/test_clone.py -q"""
import importlib
import json
import os
import socket
import sys
import threading
import time
import types

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "clone"))
import sim_bridge  # noqa: E402
from yanshee_sim import robot_stream  # noqa: E402
from yanshee_sim.servos import NAMES, RESET_POSE  # noqa: E402


class StubRobot:
    """What the bridge needs from a SimRobot, recorded. Servos in `stuck` never reach their target."""

    def __init__(self):
        self.angles = dict(RESET_POSE)
        self.modes = {n: "work" for n in NAMES}
        self.calls = []
        self.euler_x = 90.0
        self.stuck = set()

    def set_servos_angles(self, angles, runtime=200):
        self.calls.append(("set", dict(angles), max(runtime, 200)))  # the public call clamps to 200 ms like YanAPI
        self.angles.update({n: d for n, d in angles.items() if n not in self.stuck})
        return {"code": 0}

    def _send(self, angles, runtime):
        self.calls.append(("send", dict(angles), runtime))  # the raw path SimRobot and appwalk use for 20 ms frames
        self.angles.update({n: d for n, d in angles.items() if n not in self.stuck})

    def get_servos_angles(self, names=None):
        return {"code": 0, "data": dict(self.angles)}

    def set_servos_mode(self, mode, names):
        for n in names:
            self.modes[n] = mode

    def get_servos_mode(self, names=None):
        return {"code": 0, "data": dict(self.modes)}

    def get_sensors_gyro(self):
        return {"code": 0, "data": {"gyro": [{"accel-x": 0.0, "accel-y": 1.0, "accel-z": 0.0, "gyro-x": 0.0, "gyro-y": 0.0,
                                               "gyro-z": 0.0, "euler-x": self.euler_x, "euler-y": 0.0, "euler-z": 0.0}]}}

    def reset(self, runtime=1000):
        self.calls.append(("reset", runtime))
        self.angles = dict(RESET_POSE)

    def wait(self, seconds):
        time.sleep(min(seconds, 0.01))


@pytest.fixture
def bridge(tmp_path):
    robot = StubRobot()
    hts_dir = tmp_path / "opt" / "yanshee" / "lib" / "move" / "hts"
    hts_dir.mkdir(parents=True)
    from yanshee_sim import hts
    m = {"name": "Reset", "frames": [{"angles": dict(RESET_POSE), "runtime": 200, "hold": 0}], "end_in_reset": False}
    hts.save(m, str(hts_dir / "Reset.hts"))
    log_dir = tmp_path / "log"
    log_dir.mkdir()
    return sim_bridge.Bridge(robot, str(tmp_path), log=lambda s: None, log_dir=str(log_dir)), robot


def test_bridge_frames_and_reads(bridge):
    b, robot = bridge
    assert b.handle({"op": "frame", "angles": {"LeftKneeFlex": 120.5, "RightKneeFlex": 400}, "ms": 20}) == {"ok": 1}
    assert robot.calls[-1][0] == "send" and robot.calls[-1][2] == 20  # a 20 ms gait frame is not clamped to 200 ms
    assert robot.calls[-1][1]["RightKneeFlex"] == 180  # clamped to the servo's limit, as hal does
    assert b.handle({"op": "set", "angles": {"NeckLR": 100}, "ms": 500}) == {"ok": 1} and robot.calls[-1] == ("set", {"NeckLR": 100.0}, 500)
    assert b.handle({"op": "read"})["angles"]["LeftKneeFlex"] == 120.5
    assert b.handle({"op": "imu"})["imu"]["euler-x"] == 90.0
    assert b.handle({"op": "fallen"})["fallen"] == 0
    robot.euler_x = 175.0
    assert b.handle({"op": "fallen"}) == {"ok": 1, "fallen": 1, "euler_x": 175.0}
    assert b.handle({"op": "battery"})["percent"] == 80  # no SimBattery given: a fixed 80 %
    assert b.handle({"op": "mode", "mode": "program", "names": ["NeckLR"]})["ok"] == 1 and robot.modes["NeckLR"] == "program"
    assert b.handle({"op": "pose"})["ok"] == 1  # a stub without a MuJoCo body: no position, still an answer
    assert b.handle({"op": "nonsense"})["ok"] == 0
    assert b.frames == 1


def test_bridge_battery_file_and_voltage(bridge):
    b, _ = bridge
    with open(os.path.join(b.log_dir, "battery.json"), "w") as f:
        json.dump({"percent": 25, "charging": 0}, f)
    st = b.battery_state()
    assert st["percent"] == 25 and st["charging"] == 0 and 7200 < st["voltage"] < 7400
    assert sim_bridge.voltage_mv(100) == 8100 and sim_bridge.voltage_mv(0) == 7000


def test_bridge_plays_a_motion_by_name_like_hal(bridge):
    b, robot = bridge
    assert b.find_hts("reset").endswith("Reset.hts") and b.find_hts("RESET") and b.find_hts("nothing") is None
    rep = b.handle({"op": "action", "name": "reset", "speed": 1.0})
    assert rep["ok"] == 1 and rep["total_time"] > 0 and rep["name"] == "reset" and rep["path"] == "/opt/yanshee/lib/move/hts/Reset.hts"
    assert b.handle({"op": "status"})["running"] is True
    for _ in range(100):
        if not b.handle({"op": "status"})["running"]:
            break
        time.sleep(0.02)
    assert any(c[0] == "set" for c in robot.calls)
    assert b.handle({"op": "action", "name": "nothing"})["ok"] == 0
    # repeats multiply the reported time; -1 loops until stop
    once = rep["total_time"]
    assert b.handle({"op": "action", "name": "reset", "repeat": 3})["total_time"] == 3 * once
    b.handle({"op": "stop"})
    rep = b.handle({"op": "action", "name": "reset", "repeat": -1})
    assert rep["total_time"] == once
    time.sleep(0.05)
    assert b.handle({"op": "status"})["running"] is True
    b.handle({"op": "stop"})
    time.sleep(0.05)
    assert b.handle({"op": "status"})["running"] is False


def test_bridge_stall_emulation(bridge):
    b, robot = bridge
    b.stall = True
    robot.stuck.add("LeftHipLR")
    b.handle({"op": "set", "angles": {"LeftHipLR": 140, "NeckLR": 90}, "ms": 500})
    b.check_stalls()
    assert b.stalled == set()  # not yet: it has to stay off target for STALL_S
    b.targets["LeftHipLR"] = (140.0, time.time() - sim_bridge.STALL_S - 1)
    b.check_stalls()
    assert b.stalled == {"LeftHipLR"} and b.handle({"op": "stalled"})["stalled"] == ["LeftHipLR"]
    rd = b.handle({"op": "read"})
    assert rd["stalled"] == ["LeftHipLR"] and rd["angles"]["LeftHipLR"] == RESET_POSE["LeftHipLR"]  # frozen where it stuck
    n = len(robot.calls)
    b.handle({"op": "frame", "angles": {"LeftHipLR": 100, "RightHipLR": 100}, "ms": 20})
    assert robot.calls[n][1] == {"RightHipLR": 100.0}  # the locked servo ignores commands
    b.handle({"op": "mode", "mode": "program", "names": ["LeftHipLR"]})
    assert b.stalled == set()  # limp frees it, as program -> work -> reset did on the robot
    b.stalled.add("NeckLR")
    b.handle({"op": "clear", "names": ["NeckLR"]})
    assert b.stalled == set()


def test_bridge_over_a_socket(bridge):
    b, robot = bridge
    srv = socket.socket()
    srv.bind(("127.0.0.1", 0))
    port = srv.getsockname()[1]
    srv.close()
    threading.Thread(target=b.serve, kwargs={"port": port}, daemon=True).start()
    for _ in range(50):
        try:
            c = socket.create_connection(("127.0.0.1", port), timeout=1)
            break
        except OSError:
            time.sleep(0.05)
    f = c.makefile("rb")
    c.sendall((json.dumps({"op": "frame", "angles": {"NeckLR": 100}, "ms": 20}) + "\n").encode())
    assert json.loads(f.readline()) == {"ok": 1}
    c.sendall(b"not json\n")
    assert json.loads(f.readline())["ok"] == 0
    c.sendall((json.dumps({"op": "ping"}) + "\n").encode())
    assert json.loads(f.readline())["frames"] == 1
    c.close()


# ---------------------------------------------------------------- the fake hal with ROS stubbed out
class _Msg:
    """Any ROS message or service class: keeps what it was built with."""

    def __init__(self, *a, **k):
        self.args, self.kw = a, k
        self.goal = types.SimpleNamespace()
        for key, v in k.items():
            setattr(self, key, v)


class _Pub:
    def __init__(self, topic, *a, **k):
        self.topic, self.msgs = topic, []

    def publish(self, m):
        self.msgs.append(m)


def _fake_hal_module():
    """clone/inside/fake_hal.py imported with rospy and the robot's message modules stubbed."""
    stubs = {}

    def mod(name, **attrs):
        m = types.ModuleType(name)
        for k, v in attrs.items():
            setattr(m, k, v)
        stubs[name] = m
        return m

    logs = []
    rospy = mod("rospy", Publisher=_Pub, Subscriber=lambda *a, **k: None, Service=lambda *a, **k: (a[0], a[1]),
                Timer=lambda *a, **k: None, Duration=lambda s: s, loginfo=lambda *a: logs.append(("info", a[0])),
                logwarn=lambda *a: logs.append(("warn", a[0])), logwarn_throttle=lambda *a: None,
                init_node=lambda *a, **k: None, spin=lambda: None)
    rospy._logs = logs
    mod("std_msgs"), mod("std_msgs.msg", Int32=_Msg)
    msg_names = ["MoveActionGoal", "action_report", "angles_set", "battery_report", "gyro_report"]
    srv_names = ["action", "battery_read", "board_read", "enable_set", "ext_read", "gyro_read", "hts_status_change", "i2c_upgrade",
                 "led", "led_reply", "move_status", "sensor_calibrate_set", "sensor_report_enable", "servo_active", "servo_clear",
                 "servo_layer", "servo_offset_read", "servo_offset_write", "servo_read", "servo_write", "string_set", "value_get",
                 "value_set", "version_read", "volume_set"]
    mod("ubt_msgs"), mod("ubt_msgs.msg", **{n: _Msg for n in msg_names})
    mod("ubt_msgs.srv", **{n: _Msg for n in srv_names}, **{n + "Response": _Msg for n in srv_names})
    mod("feedback"), mod("feedback.msg", feedback_report=_Msg)
    saved = {k: sys.modules.get(k) for k in stubs}
    sys.modules.update(stubs)
    try:
        spec = importlib.util.spec_from_file_location("fake_hal", os.path.join(ROOT, "clone", "inside", "fake_hal.py"))
        fh = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(fh)
    finally:
        for k, v in saved.items():
            if v is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = v
    return fh, rospy


class FakeBridge:
    """The bridge as the fake hal sees it: canned replies, every request recorded."""

    def __init__(self):
        self.sent = []
        self.replies = {"read": {"ok": 1, "angles": {n: 90 for n in NAMES}, "stalled": []},
                        "imu": {"ok": 1, "imu": {"accel-x": 0, "accel-y": 1, "accel-z": 0, "gyro-x": 0, "gyro-y": 0, "gyro-z": 0,
                                                 "euler-x": 91.0, "euler-y": 0, "euler-z": 0}},
                        "fallen": {"ok": 1, "fallen": 0, "euler_x": 91.0},
                        "battery": {"ok": 1, "percent": 80, "voltage": 7700, "charging": 0},
                        "action": {"ok": 1, "total_time": 1020, "path": "/opt/yanshee/lib/move/hts/Reset.hts"},
                        "status": {"ok": 1, "running": False}}

    def request(self, op, **kw):
        self.sent.append((op, kw))
        return dict(self.replies.get(op, {"ok": 1}))

    def last(self, op):
        return [kw for o, kw in self.sent if o == op][-1]


@pytest.fixture
def hal(tmp_path):
    fh, rospy = _fake_hal_module()
    fh.ENCODER_READ_S = 0.0
    br = FakeBridge()
    h = fh.FakeHal(bridge=br, control_dir=str(tmp_path), start_timers=False)
    return fh, h, br, rospy


def R(**kw):
    return types.SimpleNamespace(**kw)


def test_fake_hal_offers_the_real_hals_services(hal):
    fh, h, br, _ = hal
    names = sorted(n for n, _ in h.services)
    expected = ["hal_action", "hal_battery_read", "hal_board_read", "hal_ext_read", "hal_fallmanager_config", "hal_gyro_read",
                "hal_led_read", "hal_led_set", "hal_move_status", "hal_new_servo_set", "hal_robot_fall", "hal_robot_shutdown_read",
                "hal_sensor_config", "hal_sensor_report_enable", "hal_servo_active", "hal_servo_calibration", "hal_servo_clear",
                "hal_servo_offset_read", "hal_servo_offset_write", "hal_servo_read", "hal_servo_set", "hal_shutdown_set",
                "hal_status_change", "hal_upgrade", "hal_version_read", "hal_volume_set", "hal_write_sn"]  # the robot's 27
    assert [n for n in names if n.startswith("hal_")] == expected
    assert "sysconfig_status_get" in names and "object_tracking_status" in names
    assert [p.topic for p in (h.pub_gyro, h.pub_batt, h.pub_action, h.pub_button, h.pub_poweroff, h.pub_risk, h.pub_goal)] == \
        ["/hal_gyro_report", "/hal_battery_report", "/action_report", "/hal_button_info", "/hal_poweroff_signal", "/high_risk_signal",
         "/MoveAction/goal"]


def test_fake_hal_servo_strings(hal):
    fh, h, br, _ = hal
    # angles: 4 hex chars per servo in hal's order (the REST server reads them with re.findall('.{4}'))
    r = h.s_servo_read(R(type=0, buf="0109"))
    assert r.args == ("005A" * 17, 0)
    # type 1 puts the ids in buf into program (limp) mode and answers 2 hex chars per servo; type 2 lists the modes
    h.s_servo_read(R(type=1, buf="1712"))
    assert h.modes["NeckLR"] == "program" and h.modes["LeftHipLR"] == "program" and br.last("mode") == {"mode": "program", "names": ["NeckLR", "LeftHipLR"]}
    assert h.s_servo_read(R(type=2, buf="")).args[0] == "01" * 11 + "02" + "01" * 4 + "02"
    assert h.s_servo_active(R(buf="17")).args == ("00" * 17, 0) and h.modes["NeckLR"] == "work"
    # hal_servo_set: 2 hex chars per servo, FF = leave alone, time in 20 ms ticks; the result is 00 per servo
    r = h.s_servo_set(R(buf="FFFFFFFFFFFF5AFFFFFF5A5AFFFFFF5AFF", time=10))
    assert r.args == ("00" * 17, 0)
    assert br.last("set") == {"angles": {"RightHipLR": 90, "RightAnkleUD": 90, "LeftHipLR": 90, "LeftAnkleUD": 90}, "ms": 200}
    h.s_servo_set(R(buf="5A" + "FF" * 16, time=25))
    assert br.last("set")["ms"] == 500  # the REST server's 500 ms default arrives as 25 ticks
    # the layered call: runtimes in ticks too
    layer = R(id=[9, 14], angles=[100, 100], runtime=[15], isNeedBessel=[0, 0])
    assert h.s_new_servo_set(R(layers=[layer])).args == (0,) and br.last("set") == {"angles": {"RightKneeFlex": 100, "LeftKneeFlex": 100}, "ms": 300}
    # a locked servo answers 01 and reads its frozen angle
    br.replies["read"] = {"ok": 1, "angles": {n: 90 for n in NAMES}, "stalled": ["LeftHipLR"]}
    h.s_servo_read(R(type=0, buf=""))
    assert h.s_servo_set(R(buf="FF" * 17, time=10)).args[0] == "00" * 11 + "01" + "00" * 5
    h.s_servo_clear(R(id=0))
    assert br.last("clear") == {"names": list(NAMES)} and h.stalled == set()
    # offsets: the robot's own calibration
    assert h.s_offset_read(R(id=1)).args == (55, 0) and h.s_offset_read(R(id=17)).args == (-121, 0) and h.s_offset_read(R(id=18)).args == (0, 1)
    h.s_offset_write(R(id=3, offset=7))
    assert h.s_offset_read(R(id=3)).args == (7, 0)


def test_fake_hal_frames_from_the_gait(hal):
    fh, h, br, _ = hal
    raw = [fh.KEEP] * 17
    raw[8] = 1024  # RightKneeFlex 90 deg
    raw[16] = 2048  # NeckLR: ignored, as hal does on this topic
    h.on_frame(R(angles=raw, time=20))
    assert br.last("frame") == {"angles": {"RightKneeFlex": 90.0}, "ms": 20} and h.frames == 1
    h.on_frame(R(angles=[fh.KEEP] * 17, time=20))
    assert h.frames == 1  # nothing to move


def test_fake_hal_sensors_and_board(hal):
    fh, h, br, _ = hal
    g = h.s_gyro(R(msg="dummy string"))
    assert g.args[0] == [104] and g.args[1] == [0, 1, 0] and g.args[4] == [91.0, 0, 0] and g.args[5] == 0
    h.tick_gyro(None)
    assert h.pub_gyro.msgs[-1].kw["euler_data"] == [91.0, 0, 0] and h.pub_gyro.msgs[-1].kw["addr"] == [104]
    assert h.s_battery(None).args == (0, 7700, 80, 0, 0)
    h.tick_battery(None)
    assert h.pub_batt.msgs[-1].kw == {"charging": 0, "voltage": 7700, "percent": 80, "dc": 0}
    assert h.s_version(R(type=0)).args == ("HW1.1_2021082316", 0)  # >= "HW1.1": the REST server lets the gait run
    assert h.s_version(R(type=1)).args[0] == "dc.24.4.12" and h.s_version(R(type=2)).args[0] == "AAH001UBT60000030"
    h.s_write_sn(R(data="TEST0001"))
    assert h.s_version(R(type=2)).args[0] == "TEST0001"
    h.s_led_set(R(type=2, mode=2, color=3))  # camera LED breathing blue
    assert h.s_led_read(None).args == (2, 2, 3, 1, 1, 3, 0)  # camera, then the button LED (blue, on)
    h.s_volume(R(left_ch_en=True, right_ch_en=True, left_ch_volume=70, right_ch_volume=70))
    assert h.volume == (True, True, 70, 70)
    assert h.s_status_get(None).args == (0,) and h.s_report_enable(R(imask=0x04)).args == (0,) and h.report_mask == 4


def test_fake_hal_motions(hal):
    fh, h, br, rospy = hal
    br.replies["status"] = {"ok": 1, "running": True}  # the bridge keeps playing until told otherwise
    r = h.s_action(R(name="reset", repeat=1, blockly_dir="empty", user_name="pi", time_stamp=0, low_power_pass=1, type=0, speed_level=0))
    assert r.args == (1020, 0) and br.last("action") == {"name": "reset", "speed": 1.0, "repeat": 1}
    st = h.s_move_status(None).args
    assert st[0] == ["run"] and st[1] == ["/opt/yanshee/lib/move/hts/Reset.hts"]  # the REST server wants the .hts path
    assert h.pub_action.msgs[-1].kw["status"] == "start" and h.pub_action.msgs[-1].kw["timestamp"] == 0
    assert any(m.kw.get("event") == "robot_hts_run" for m in h.pub_feedback.msgs)
    # the move node's stop (hal_status_change 5) and hal_action 'stop' both end it
    h.s_status_change(R(next_act_status=5, name="", type=0))
    assert h.s_move_status(None).args[0] == ["idle"] and br.sent[-1][0] == "stop"
    assert h.pub_action.msgs[-1].kw["status"] == "finish"
    h.s_action(R(name="reset", repeat=1, blockly_dir="", user_name="pi", time_stamp=0, low_power_pass=0, type=0, speed_level=1))
    assert br.last("action")["speed"] == 0.75
    assert h.s_action(R(name="stop", repeat=1, blockly_dir="", user_name="pi", time_stamp=0, low_power_pass=0, type=0, speed_level=0)).args == (0, 0)
    # a layers (v2) motion is refused: the clone plays .hts motions only
    assert h.s_action(R(name="H_wave", repeat=1, blockly_dir="", user_name="pi", time_stamp=0, low_power_pass=0, type=1, speed_level=0)).args == (0, 1)
    # a missing motion is refused like hal's
    br.replies["action"] = {"ok": 0, "error": "no motion named 'x'"}
    assert h.s_action(R(name="x", repeat=1, blockly_dir="", user_name="pi", time_stamp=0, low_power_pass=0, type=0, speed_level=0)).args == (0, 1)
    time.sleep(0.05)  # the finish threads of the motions above


def test_fake_hal_low_battery_and_shutdown(hal):
    fh, h, br, rospy = hal
    br.replies["battery"] = {"ok": 1, "percent": 20, "voltage": 7200, "charging": 0}
    h.tick_battery(None)
    assert h.low_power and h.s_status_get(None).args == (0x02,)  # the REST server turns this into "lowbattery"
    assert h.s_servo_set(R(buf="5A" + "FF" * 16, time=10)).args == ("", 1)
    assert h.s_action(R(name="reset", repeat=1, blockly_dir="", user_name="pi", time_stamp=0, low_power_pass=0, type=0, speed_level=0)).args == (0, 1)
    assert h.s_action(R(name="reset", repeat=1, blockly_dir="", user_name="pi", time_stamp=0, low_power_pass=1, type=0, speed_level=0)).args[1] == 0
    h.on_frame(R(angles=[1024] + [fh.KEEP] * 16, time=20))
    assert h.frames == 0  # frames are dropped in low power, as the robot refuses servo control
    br.replies["battery"] = {"ok": 1, "percent": 20, "voltage": 7200, "charging": 1}
    h.tick_battery(None)
    assert not h.low_power  # on the charger the lockout ends
    h.s_shutdown_set(R(data=1))
    assert h.shutdown == 1 and h.pub_poweroff.msgs[-1].args == (1,)
    assert h.s_action(R(name="reset", repeat=1, blockly_dir="", user_name="pi", time_stamp=0, low_power_pass=1, type=0, speed_level=0)).args == (0, 1)
    time.sleep(0.05)


def test_fake_hal_fall_manager(hal):
    fh, h, br, rospy = hal
    fh.FALL_CONFIRM_S = 0.0
    br.replies["fallen"] = {"ok": 1, "fallen": 1, "euler_x": 178.0}
    br.replies["action"] = {"ok": 1, "total_time": 10, "path": "/opt/yanshee/lib/move/hts/GetupRear.hts"}
    h.last_frame_t = time.time()  # a walk is running: hal asks the gait to stand up first
    got_up = {"done": False}
    real_request = br.request

    def request(op, **kw):
        if op == "action":
            br.replies["fallen"] = {"ok": 1, "fallen": 0, "euler_x": 91.0}  # the get-up worked
            got_up["done"] = True
        if op == "status":
            return {"ok": 1, "running": not got_up["done"]}
        return real_request(op, **kw)
    br.request = request
    h.tick_fall(None)  # first sight of the fallen posture: "start to fall detection"
    assert h.fallen_since is not None and not h.handling_fall
    h.tick_fall(None)  # confirmed (FALL_CONFIRM_S is 0 here): the fall manager acts
    assert h.handling_fall is True
    for _ in range(200):
        if not h.handling_fall:
            break
        time.sleep(0.02)
    assert not h.handling_fall and got_up["done"]
    assert h.pub_goal.msgs and h.pub_goal.msgs[-1].goal.input == fh.UP_GOAL  # hal's own "up" goal text
    assert br.last("action")["name"] == "GetupRear"  # on its back (euler-x near 180)
    assert [m.kw["status"] for m in h.pub_action.msgs][-2:] == ["start", "finish"]
    assert any(e == "robot_fall" for e in (m.kw.get("event") for m in h.pub_feedback.msgs))
    # face down picks GetupFront; a disabled fall manager does nothing
    br.replies["fallen"] = {"ok": 1, "fallen": 1, "euler_x": 2.0}
    got_up["done"] = False
    h.motion_ended_t = 0.0  # past the settle time after the first get-up
    h.tick_fall(None)
    h.tick_fall(None)
    for _ in range(200):
        if not h.handling_fall:
            break
        time.sleep(0.02)
    assert br.last("action")["name"] == "GetupFront"
    h.s_fallmanager(R(enable=False))
    br.replies["fallen"] = {"ok": 1, "fallen": 1, "euler_x": 178.0}
    h.motion_ended_t = 0.0
    n = len(br.sent)
    h.tick_fall(None)
    h.tick_fall(None)
    assert len(br.sent) == n and not h.handling_fall
    assert ("info", "Fall manager function is closed.") in rospy._logs


def test_fake_hal_fall_manager_ignores_its_own_motions(hal):
    """A get-up starts lying down and a dance may roll on the floor: no fall detection while hal plays a motion or
    for MOTION_SETTLE_S after it (on the robot a GetupRear played from standing does not trigger a second one)."""
    fh, h, br, rospy = hal
    fh.FALL_CONFIRM_S = 0.0
    br.replies["status"] = {"ok": 1, "running": True}
    br.replies["fallen"] = {"ok": 1, "fallen": 1, "euler_x": 178.0}
    h.s_action(R(name="GetupRear", repeat=1, blockly_dir="", user_name="pi", time_stamp=0, low_power_pass=0, type=0, speed_level=0))
    n = len(br.sent)
    h.tick_fall(None)
    h.tick_fall(None)
    assert not h.handling_fall and len(br.sent) == n  # not even a "fallen" query while the motion plays
    h.s_status_change(R(next_act_status=5, name="", type=0))  # the motion ends
    h.tick_fall(None)
    assert not h.handling_fall  # still inside the settle time
    h.motion_ended_t = time.time() - fh.MOTION_SETTLE_S - 1
    h.tick_fall(None)
    assert h.fallen_since is not None  # now the posture counts again
    time.sleep(0.05)


def test_fake_hal_button_hook(hal, tmp_path):
    fh, h, br, _ = hal
    (tmp_path / "button").write_text("2\n")
    h.tick_control(None)
    assert h.pub_button.msgs[-1].args == (2,) and not (tmp_path / "button").exists()
    h.tick_control(None)
    assert len(h.pub_button.msgs) == 1


def test_clone_launcher_runs_the_node_inside_the_clone(tmp_path, monkeypatch):
    launch = robot_stream.clone_launcher(log_dir=str(tmp_path))
    cmd = launch(["5.0", "s", "/home/pi/yanshee_logs", "9090", "1.5"])
    assert cmd[0].endswith("clone/enter_clone.sh") and cmd[1:3] == ["bash", "-c"]
    assert "python2 -u /tmp/log/yanshee_stream.py 5.0 s /home/pi/yanshee_logs 9090 1.5" in cmd[3]
    assert (tmp_path / "yanshee_stream.py").read_text().startswith(open(os.path.join(ROOT, "yanshee_sim", "balance.py")).read()[:200])
    assert os.access(cmd[0], os.X_OK)
    for h in ("127.0.0.1", "localhost"):
        assert h in robot_stream.LOCAL_HOSTS
