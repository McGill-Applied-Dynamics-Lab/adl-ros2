"""Tests of the blind gripper demo (wg_gripper_demo_blind.py) and the camera recorder (camera.py): no robot, no
camera, no Teensy.

    pixi run -e wg pytest experiments/waveguide/tests/test_gripper_blind.py
"""

import csv
import sys
import threading
import time
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from camera import CameraConfig, D435Recorder  # noqa: E402

blind = pytest.importorskip("wg_gripper_demo_blind")  # Needs scipy, pywg (wg environment)
from wg_gripper_demo import Grasp, StopRequested  # noqa: E402
from wg_gripper_demo_blind import (  # noqa: E402
    BlindConfig,
    BlindGrasper,
    GraspObject,
    load_blind_settings,
)

DOWN = Rotation.from_quat([1.0, 0.0, 0.0, 0.0])
CUBE = GraspObject(xy=(0.5, 0.0), size=0.05, top=0.2)
FAST = BlindConfig(move_speed=10.0, descend_speed=10.0, min_move_s=0.001, settle_s=0.0, hold_s=0.0, quiet_s=0.02,
                   start_quiet_s=0.02, server_timeout_s=0.05, server_fresh_s=0.05, server_wait_s=2.0)


class Done:
    """A finished gripper action (like GripperActionFuture)."""

    def __init__(self, ok):
        self.ok = ok

    def done(self):
        return True

    def result(self):
        return self.ok


class Never:
    """A gripper action that never ends (the server is gone)."""

    def done(self):
        return False

    def result(self):
        raise RuntimeError("not done")


class FakeRobot:
    def __init__(self):
        from arm_client.robot import Pose

        self.Pose, self.pose, self.goals = Pose, Pose(np.array([0.3, 0.0, 0.4]), DOWN), []
        self.controller_switcher_client = SimpleNamespace(switch_controller=lambda name: None)
        self.fr3_pose_controller_parameters_client = SimpleNamespace(
            load_param_config=lambda file_path: None, set_parameters=lambda params: None
        )

    def set_target_streaming(self, enabled):
        pass

    @property
    def end_effector_pose(self):
        return self.pose.copy()

    def publish_target(self, pose):
        self.goals.append(pose.position.copy())
        self.pose = self.Pose(pose.position.copy(), pose.orientation)


class FakeGripper:
    """Grasps stop on the cube if the fingers are around it (below its top, over it), else close fully (a miss)."""

    min_width, max_width = 0.0, 0.08

    def __init__(self, robot, cube):
        self.robot, self.cube, self.value, self.grasps = robot, cube, 0.08, []

    def set_target(self, width, speed=None, block=True):
        self.value = width
        return True if block else Done(True)

    def grasp(self, width, force=None, speed=None, epsilon_inner=None, epsilon_outer=None, block=True):
        self.grasps.append((width, force, speed, epsilon_inner))
        p = self.robot.pose.position
        around = p[2] < self.cube.top and np.all(np.abs(p[:2] - self.cube.xy) <= self.cube.size)
        self.value = width if around else 0.0
        return around if block else Done(around)


class Events:
    def __init__(self):
        self.events, self.trials = [], []

    def event(self, phase, message, **data):
        self.events.append((phase, data))

    def trial(self, values):
        self.trials.append(values)


class Backgrounds:
    def __init__(self):
        self.reasons = []

    def record_background(self, reason=""):
        self.reasons.append(reason)


@pytest.fixture
def grasper():
    pytest.importorskip("arm_client.robot")
    robot = FakeRobot()
    gripper = FakeGripper(robot, CUBE)
    events, touch = Events(), Backgrounds()
    return BlindGrasper(robot, gripper, CUBE, FAST, touch, events), robot, gripper, events, touch


def test_blind_sequence(grasper):
    g, robot, gripper, events, touch = grasper
    grasps = (Grasp("center", depth=0.02), Grasp("edges", depth=0.02, yaw_deg=45.0), Grasp("above", depth=-0.01))
    trials = g.run(grasps, repetitions=2)

    assert [t.status for t in trials] == ["ok", "ok", "missed"] * 2  # "above": the fingers close over the cube
    center, edges = trials[0], trials[1]
    np.testing.assert_allclose(center.position, [0.5, 0.0, 0.18])
    assert gripper.grasps[0] == (pytest.approx(0.05), FAST.grasp_force, FAST.grasp_speed, FAST.grasp_epsilon)
    assert gripper.grasps[1][0] == pytest.approx(0.05 * np.sqrt(2))  # The diagonal
    assert edges.object_width == pytest.approx(0.05 * np.sqrt(2)) and edges.grasped_width == pytest.approx(edges.object_width)
    assert center.object == "cube" and events.trials[0]["object"] == "cube"
    assert center.grasped_width == pytest.approx(0.05)
    assert center.t_quiet[0] < center.t_quiet[1] <= center.t_close <= center.t_closed <= center.t_open
    assert touch.reasons == ["start"] + [f"above grasp {k}" for k in range(6)]  # A background per quiet window
    phases = [p for p, _ in events.events]
    assert phases[:3] == ["start", "quiet", "quiet_end"] and phases[-1] == "done"
    assert len(events.trials) == 6 and events.trials[2]["status"] == "missed"
    assert gripper.value == pytest.approx(0.08)  # Released


def test_move_mode_closes_to_the_width_minus_the_squeeze(grasper):
    g, robot, gripper, events, touch = grasper
    g.cfg = replace(FAST, grasp_mode="move", squeeze=0.003)
    trials = g.run((Grasp("center", depth=0.02), Grasp("edges", depth=0.02, yaw_deg=45.0)), repetitions=1)
    assert [t.status for t in trials] == ["ok", "ok"] and gripper.grasps == []  # The move action, not the grasp
    assert trials[0].close_target == pytest.approx(0.047) and trials[0].grasped_width == pytest.approx(0.047)
    assert trials[1].close_target == pytest.approx(0.05 * np.sqrt(2) - 0.003)
    close = [d for p, d in events.events if p == "grasp_close"]
    assert close[0]["mode"] == "move" and close[0]["target"] == pytest.approx(0.047)
    with pytest.raises(ValueError, match="grasp_mode"):
        BlindConfig(grasp_mode="pinch")


def test_blind_needs_the_object_top():
    pytest.importorskip("arm_client.robot")
    with pytest.raises(ValueError, match="objects.cube.top is not set"):
        BlindGrasper(FakeRobot(), None, replace(CUBE, top=None), FAST)


def test_object_widths():
    box, round_ = GraspObject(size=0.04), GraspObject(size=0.04, shape="round")
    straight, turned = Grasp("a", depth=0.01), Grasp("b", depth=0.01, yaw_deg=45)
    assert box.width(straight) == pytest.approx(0.04) and box.width(turned) == pytest.approx(0.04 * np.sqrt(2))
    assert round_.width(turned) == pytest.approx(0.04)  # Round: the same at any yaw
    assert box.width(Grasp("c", depth=0.01, width=0.03)) == 0.03  # Given: wins
    with pytest.raises(ValueError, match="shape"):
        GraspObject(shape="cone")


def test_blind_stops_on_request(grasper):
    g, *_ = grasper
    g.stop_requested.set()
    with pytest.raises(StopRequested):
        g.run((Grasp("center", depth=0.02),), repetitions=1)


def test_blind_settings_from_yaml(tmp_path):
    path = tmp_path / "blind.yaml"
    path.write_text(
        """
objects:
  cube: {top: 0.21, size: 0.04}
  cylinder:
    xy: [0.4, 0.1]
    size: 0.03
    top: 0.19
    shape: round
    grasps: [{name: low, depth: 0.02}, {name: high, depth: 0.005, width: 0.032}]
blind: {object: cylinder, grasp_force: 15}
repetitions: 1
"""
    )
    s = load_blind_settings(path)
    assert sorted(s.objects) == ["cube", "cylinder"] and s.repetitions == 1
    cube, cyl = s.objects["cube"], s.objects["cylinder"]
    assert cube.top == 0.21 and cube.size == 0.04 and [g.name for g in cube.grasps] == [g.name for g in GraspObject().grasps]
    assert s.selected is cyl and cyl.xy == (0.4, 0.1) and cyl.shape == "round"
    assert [g.name for g in cyl.grasps] == ["low", "high"] and cyl.width(cyl.grasps[1]) == 0.032
    assert s.blind.grasp_force == 15 and s.blind.hold_s == BlindConfig().hold_s
    assert s.sensor.processing == "pc" and not s.sensor.teensy_maps  # The blind defaults


@pytest.mark.parametrize(
    "text, message",
    [
        ("blind: {object: sphere}\n", "blind.object 'sphere' is not in objects"),
        ("cube: {top: 0.2}\n", "unknown sections"),  # The old layout
        ("objects: {cube: {sise: 0.04}}\n", "unknown keys"),
        ("objects: {cube: {shape: cone}}\n", "shape"),
        ("objects: {cube: {grasps: [{name: a}]}}\n", "needs at least a name and a depth"),
        ("objects: []\n", "must map names"),
    ],
)
def test_blind_settings_reject_mistakes(tmp_path, text, message):
    path = tmp_path / "bad.yaml"
    path.write_text(text)
    with pytest.raises(ValueError, match=message):
        load_blind_settings(path)


def test_example_blind_config_loads():
    path = Path(blind.__file__).parent / "configs" / "gripper_demo_blind.yaml"
    s = load_blind_settings(path)
    assert s.blind.object in s.objects and s.selected.top is not None and s.selected.grasps


def test_object_option_and_dump(tmp_path):
    import subprocess

    import yaml

    path = tmp_path / "blind.yaml"
    path.write_text("objects:\n  cube: {top: 0.2}\n  cyl: {top: 0.18, shape: round, grasps: [{name: g1, depth: 0.01}]}\n")
    script = Path(blind.__file__)
    run = lambda *extra: subprocess.run(  # noqa: E731
        [sys.executable, str(script), "--config", str(path), *extra, "--dump-config"],
        capture_output=True, text=True, timeout=60, cwd=script.parent,
    )
    out = run("--object", "cyl", "--top", "0.17")
    assert out.returncode == 0, out.stderr
    dumped = yaml.safe_load(out.stdout)
    assert dumped["blind"]["object"] == "cyl" and dumped["objects"]["cyl"]["top"] == 0.17
    assert dumped["objects"]["cube"]["top"] == 0.2  # The other objects kept, unchanged
    assert run("--object", "sphere").returncode == 1


# --- franka-server lost during a grasp
class LiveRobot(FakeRobot):
    """A FakeRobot whose state streams stop while `alive` is False; counts the controller activations."""

    def __init__(self):
        super().__init__()
        self.alive, self.switches = True, 0

        def switch(name):
            self.switches += 1

        self.controller_switcher_client = SimpleNamespace(switch_controller=switch)

    def get_state_update_times(self):
        t = time.time() - (0.0 if self.alive else 10.0)
        return {"pose": t, "joint": t, "twist": None, "wrench": None}


class DyingGripper(FakeGripper):
    """The server stops during the grasps listed in `die_on` (their action never ends)."""

    def __init__(self, robot, cube, die_on=(0,)):
        super().__init__(robot, cube)
        self.die_on, self.calls = set(die_on), 0

    def grasp(self, width, **kwargs):
        call, self.calls = self.calls, self.calls + 1
        if call in self.die_on:
            self.robot.alive = False
            return Never()
        return super().grasp(width, **kwargs)


def _grasper_with_server(answer):
    pytest.importorskip("arm_client.robot")
    robot = LiveRobot()
    gripper = DyingGripper(robot, CUBE)
    events, asked = Events(), []

    def ask(message):  # The user restarts the server (or not), then answers
        asked.append(message)
        robot.alive = True
        return answer

    return BlindGrasper(robot, gripper, CUBE, FAST, None, events, ask=ask), robot, events, asked


def test_server_lost_then_continue():
    g, robot, events, asked = _grasper_with_server(True)
    trials = g.run((Grasp("center", depth=0.02), Grasp("low", depth=0.03)), repetitions=1)
    assert [(t.index, t.name, t.attempt) for t in trials] == [(0, "center", 0), (0, "center", 1), (1, "low", 0)]
    assert trials[0].status.startswith("server lost: no data from franka-server") and trials[1].status == "ok"
    assert len(asked) == 1 and "grasp 0 (center)" in asked[0]
    phases = [p for p, _ in events.events]
    for phase in ("server_lost", "server_continue", "server_back", "recover"):
        assert phase in phases
    assert robot.switches == 2  # Activated at the start, and again after the restart
    assert [t["status"][:11] for t in events.trials] == ["server lost", "ok", "ok"]
    assert events.events[-1][0] == "done" and g.last_message == "Done: 2/2 grasps held the cube"  # Grasps, not tries


def test_server_lost_then_save_and_stop():
    g, robot, events, asked = _grasper_with_server(False)
    with pytest.raises(StopRequested, match="franka-server"):
        g.run((Grasp("center", depth=0.02), Grasp("low", depth=0.03)), repetitions=1)
    assert len(events.trials) == 1 and events.trials[0]["status"].startswith("server lost")
    assert "server_stop" in [p for p, _ in events.events]


def test_a_miss_with_the_server_alive_is_a_miss():
    g, robot, events, asked = _grasper_with_server(True)
    g.gripper.die_on = set()
    trials = g.run((Grasp("above", depth=-0.01),), repetitions=1)
    assert trials[0].status == "missed" and not asked


def test_server_watch_and_ask():
    from server_watch import ServerLost, ServerWatch, ask_continue

    pytest.importorskip("arm_client.robot")
    robot = LiveRobot()
    gripper = SimpleNamespace(joint_state_age=0.01)
    watch = ServerWatch(robot, gripper, timeout_s=0.5)
    assert watch.alive() and set(watch.ages()) == {"robot pose", "robot joint", "gripper joint states"}
    robot.alive = False
    with pytest.raises(ServerLost, match="robot pose 10.0 s old"):
        watch.check()
    gripper.joint_state_age = None
    assert "gripper joint states" in watch.stale()
    assert not watch.wait_back(timeout_s=0.1, fresh_s=0.0, poll_s=0.01)
    robot.alive, gripper.joint_state_age = True, 0.01
    assert watch.wait_back(timeout_s=1.0, fresh_s=0.05, poll_s=0.01)
    answers = iter(["what", "c"])
    assert ask_continue("lost", ask=lambda prompt: next(answers)) is True
    assert ask_continue("lost", ask=lambda prompt: "s") is False

    def eof(prompt):
        raise EOFError

    assert ask_continue("lost", ask=eof) is False
    assert ServerWatch(SimpleNamespace(), None).alive()  # Nothing to watch (fakes): never lost


# --- Camera, with a fake RealSense pipeline and video writer
class FakeColor:
    def __init__(self, n, shape):
        self.n, self.shape = n, shape

    def __bool__(self):
        return True

    def get_data(self):
        return np.full(self.shape, self.n % 255, dtype=np.uint8)

    def get_timestamp(self):
        return 1000.0 + 33.3 * self.n

    def get_frame_number(self):
        return self.n


class FakePipeline:
    def __init__(self, cfg, fail=False):
        self.cfg, self.fail, self.n, self.started, self.stopped = cfg, fail, 0, False, False

    def start(self, config):
        if self.fail:
            raise RuntimeError("No device connected")
        self.started = True

    def wait_for_frames(self, timeout_ms):
        time.sleep(0.005)
        self.n += 1
        return SimpleNamespace(get_color_frame=lambda: FakeColor(self.n, (self.cfg.height, self.cfg.width, 3)))

    def stop(self):
        self.stopped = True


class FakeWriter:
    def __init__(self, path, cfg):
        self.frames, self.released = [], False

    def write(self, image):
        self.frames.append(image.shape)

    def release(self):
        self.released = True


def test_camera_records_frames_with_timestamps(tmp_path):
    cfg = CameraConfig(width=64, height=48, fps=30)
    pipelines, writers = [], []
    rec = D435Recorder(
        tmp_path,
        cfg,
        pipeline_factory=lambda: pipelines.append(FakePipeline(cfg)) or pipelines[-1],
        writer_factory=lambda path, c: writers.append(FakeWriter(path, c)) or writers[-1],
    )
    t0 = time.monotonic()
    rec.start()
    time.sleep(0.1)
    rec.stop()
    assert pipelines[0].started and pipelines[0].stopped and writers[0].released
    with open(rec.csv_path) as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == rec.n_frames == len(writers[0].frames) > 5
    assert writers[0].frames[0] == (48, 64, 3)
    t_mono = [float(r["t_mono"]) for r in rows]
    assert t0 <= t_mono[0] and all(b > a for a, b in zip(t_mono, t_mono[1:]))
    assert [int(r["frame_number"]) for r in rows] == list(range(1, len(rows) + 1))
    assert float(rows[1]["device_ms"]) - float(rows[0]["device_ms"]) == pytest.approx(33.3)
    index, t_mono, image = rec.latest()  # The newest frame, a copy, for a live view
    assert index == rec.n_frames - 1 and image.shape == (48, 64, 3) and t_mono == pytest.approx(t_mono_last(rows))


def t_mono_last(rows):
    return float(rows[-1]["t_mono"])


def test_live_plot_with_camera_only(monkeypatch):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    pytest.importorskip("pyqtgraph")
    import signal

    import gripper_live_plot
    import pyqtgraph as pg
    from pyqtgraph.Qt import QtCore

    class Camera:
        mode = (64, 48, 30)

        def __init__(self):
            self.calls = 0

        def latest(self):
            self.calls += 1
            return self.calls, 0.0, np.full((48, 64, 3), self.calls % 255, dtype=np.uint8)

    camera, sigint = Camera(), signal.getsignal(signal.SIGINT)
    app = pg.mkQApp()
    QtCore.QTimer.singleShot(300, app.quit)
    try:
        status = lambda: {"message": "Grasping", "width": None, "z": None}  # noqa: E731
        gripper_live_plot.show(None, None, status, threading.Event(), lambda: 0.5, camera=camera)
    finally:
        signal.signal(signal.SIGINT, sigint)
    assert camera.calls > 2  # The view polled the camera


def test_choose_mode_on_usb2():
    from camera import choose_mode

    usb2 = [(424, 240, f) for f in (6, 15, 30, 60)] + [(640, 480, f) for f in (6, 15, 30)]
    usb2 += [(1280, 720, f) for f in (6, 10, 15)] + [(1920, 1080, 8)]  # A D435 on USB 2.1
    assert choose_mode(usb2, 1280, 720, 15) == (1280, 720, 15)  # Offered
    assert choose_mode(usb2, 1280, 720, 30) == (640, 480, 30)  # The rate kept, the largest size at it
    assert choose_mode(usb2, 1920, 1080, 20) == (1280, 720, 15)  # The highest rate below, its largest size
    assert choose_mode(usb2, 640, 480, 2) == (1280, 720, 6)  # Nothing below: the lowest rate above
    with pytest.raises(RuntimeError):
        choose_mode([], 640, 480, 30)


def test_camera_reports_a_missing_device(tmp_path):
    cfg = CameraConfig(start_timeout_s=1.0)
    rec = D435Recorder(tmp_path, cfg, pipeline_factory=lambda: FakePipeline(cfg, fail=True))
    with pytest.raises(RuntimeError, match="No device connected"):
        rec.start()
