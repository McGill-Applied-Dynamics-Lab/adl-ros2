"""Tests of the gripper demo (wg_gripper_demo.py) and its waveguide source (touch.PywgTouchSource): no robot, no Teensy.

pixi run -e wg pytest experiments/waveguide/tests/test_gripper_demo.py
"""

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

from touch import HoleTouch, PywgConfig, PywgTouchSource, TouchFrame  # noqa: E402

wg_gripper_demo = pytest.importorskip("wg_gripper_demo")
from wg_gripper_demo import (  # noqa: E402
    BOTTOM_HOLES,
    FACE_HOLES,
    CubeExplorer,
    Grasp,
    GripperDemoConfig,
    cube_width,
    grasp_orientation,
    grasp_position,
)

HOLE_IDS = tuple(range(1, 30))
DOWN = Rotation.from_quat([1.0, 0.0, 0.0, 0.0])  # Gripper pointing down, the home orientation


# --- TouchFrame
def test_frame_amplitudes():
    amplitudes = tuple(0.1 * i for i in range(len(HOLE_IDS)))
    frame = TouchFrame((HoleTouch(12, 20.0, 1.1),), amplitudes=amplitudes, hole_ids=HOLE_IDS)
    assert frame.covered_any(BOTTOM_HOLES) and not frame.covered_any(FACE_HOLES)
    assert frame.peak_amplitude() == pytest.approx(2.8)
    assert frame.peak_amplitude(BOTTOM_HOLES) == pytest.approx(1.8)  # Hole 19
    # Without amplitudes (other sources): from the covered holes
    assert TouchFrame((HoleTouch(3, 0.0, 0.7),)).peak_amplitude({3}) == 0.7
    assert TouchFrame().peak_amplitude() == 0.0


def test_terminal_aliases_are_the_contacts():
    from touch import TerminalTouchSource

    source = TerminalTouchSource(wg_gripper_demo.TERMINAL_ALIASES)
    holes, tap = source.parse("t bottom")
    assert tap and set(holes) <= BOTTOM_HOLES and holes
    holes, tap = source.parse("t face")
    assert tap and set(holes) <= FACE_HOLES and holes


# --- Geometry
def test_cube_width():
    assert cube_width(0.04, 0.0) == pytest.approx(0.04)
    assert cube_width(0.04, 45.0) == pytest.approx(0.04 * np.sqrt(2))
    assert cube_width(0.04, 90.0) == pytest.approx(0.04)


def test_grasp_position_depth_and_lateral():
    center = grasp_position([0.4, 0.1], 0.2, Grasp("c", depth=0.015), DOWN)
    np.testing.assert_allclose(center, [0.4, 0.1, 0.185])
    # Lateral: along the hand x, which is the base x when pointing down (180 deg about x)
    lateral = grasp_position([0.4, 0.1], 0.2, Grasp("l", depth=0.0, lateral=0.02), DOWN)
    np.testing.assert_allclose(lateral, [0.42, 0.1, 0.2], atol=1e-12)
    # Turned by 90 deg, the lateral offset turns with the hand
    turned = grasp_position([0.4, 0.1], 0.2, Grasp("t", depth=0.0, yaw_deg=90.0, lateral=0.02), DOWN)
    np.testing.assert_allclose(turned, [0.4, 0.12, 0.2], atol=1e-12)


def test_grasp_orientation_keeps_pointing_down():
    turned = grasp_orientation(DOWN, 45.0)
    np.testing.assert_allclose(turned.apply([0, 0, 1]), [0, 0, -1], atol=1e-12)  # Approach axis still down
    assert (turned * DOWN.inv()).magnitude() == pytest.approx(np.radians(45.0))


# --- The pywg source, against a fake USB link speaking the V2 protocol
class FakeUsbLink:
    """Answers the commands like TEENSY_BLUETOOTH_V2 (holding a calibration). Every cycle it sends a raw frame (as
    the firmware does while the port is open; `frame_fn(cycle, covered)`, default: the cycle number in every sample)
    and, once streaming, a map in which `covered` holes have amplitude 1.2. Items are stamped `rx` (arrival order)
    like touch.ordered_usb_link, and cycles come `BURST` at a time, as when the reader lags."""

    CYCLE_S = 0.005
    BURST = 3

    def __init__(self, port, frame_fn=None):
        from pywg.links import _Link
        from pywg.protocol import CMD

        self.port, self.names, self.link = port, {v: k for k, v in CMD.items()}, _Link()
        self.parser, self.queues, self.error = self.link.parser, self.link.queues, None
        self.commands, self.streaming, self.covered = [], False, set()
        self._stop = threading.Event()
        self.cycle = self._rx = 0
        self._lock = threading.Lock()
        self.frame_fn = frame_fn or (lambda cycle, covered: np.full(1500, cycle, dtype=np.uint16))

    def get(self, kind, timeout=None):
        return self.link.get(kind, timeout)

    def clear(self, kind):
        self.link.clear(kind)

    def start(self, timeout=None):
        threading.Thread(target=self._stream, daemon=True).start()
        return self

    def stop(self):
        self._stop.set()

    def _put(self, kind, item):
        with self._lock:
            item["rx"], self._rx = self._rx, self._rx + 1
            self.queues[kind].put_nowait(item)

    def write(self, data):
        code, length = data[2], int.from_bytes(data[3:5], "little")
        payload, name = bytes(data[5 : 5 + length]), self.names[data[2]]
        self.commands.append(name)
        if name == "get_status":
            self._put("status", dict(type="status", config_ok=True, background_ok=True, templates_ok=True))
            return
        if name == "stream":
            self.streaming = bool(payload[0])
        if name == "send_raw" and payload[1] == 1:  # The background
            self._put("raw", dict(type="raw", samples=np.full(1500, 10 * 2000, dtype=np.uint16), n_averaged=10))
        self._put("ack", dict(type="ack", command=code, status="ok", value=0))

    def _stream(self):
        while not self._stop.is_set():
            time.sleep(self.CYCLE_S)
            for _ in range(self.BURST):
                self._cycle()

    def _cycle(self):
        self.cycle += 1
        samples = self.frame_fn(self.cycle, set(self.covered))
        self._put("frame", dict(type="frame", samples=samples, received=time.time()))
        if not self.streaming:
            return
        amplitudes = np.array([1.2 if i in self.covered else 0.05 for i in HOLE_IDS])
        self._put(
            "map",
            dict(type="map", sequence=self.cycle, time_ms=5 * self.cycle, detected=bool(self.covered), explained=0.9, amplitudes=amplitudes, saturated=amplitudes >= 2.55),
        )


class ListLog:
    """touch.PywgListener keeping what it gets."""

    def __init__(self):
        self.raw, self.maps, self.backgrounds, self.calibrations, self.pc_maps = [], [], [], [], []

    def calibration(self, cfg, cal):
        self.calibrations.append(cal)

    def raw_frame(self, t, index, samples):
        self.raw.append((index, int(samples[0])))

    def map(self, t, packet, raw_index, covered):
        self.maps.append((packet["sequence"], raw_index, covered))

    def pc_map(self, t, result, raw_index, covered):
        self.pc_maps.append((raw_index, covered, result))

    def background(self, t, reason, cycles, samples, source="teensy"):
        self.backgrounds.append((reason, None if samples is None else float(samples[0])))
        self.sources = getattr(self, "sources", []) + [source]


@pytest.fixture
def pywg_source(tmp_path):
    pytest.importorskip("pywg")
    from touch import WAVEGUIDE_REPO

    cal = WAVEGUIDE_REPO / "sensors" / "calibration" / "gripper_18-23_19-11-2026.npz"
    if not cal.exists():
        pytest.skip("No gripper calibration (external/WAVEGUIDE_HOLES_PROJECT submodule)")
    links, log = [], ListLog()

    def factory(port):
        links.append(FakeUsbLink(port))
        return links[0]

    source = PywgTouchSource(PywgConfig(calibration_path=cal, upload=False), listener=log, link_factory=factory)
    source.start()
    yield source, links[0], log
    source.close()


def wait_for(condition, timeout=2.0):
    t_end = time.monotonic() + timeout
    while not condition():
        assert time.monotonic() < t_end, "timed out"
        time.sleep(0.005)


def test_pywg_source_set_up_and_stream(pywg_source):
    source, link, log = pywg_source
    # Firmware detected (set_nonneg answered), calibration kept (upload=False), then the nonneg set-up
    assert link.commands[:4] == ["stream", "set_nonneg", "get_status", "set_nonneg"]
    assert link.commands[4:] == ["set_method", "set_average", "record_background", "send_raw", "stream"]
    assert log.backgrounds == [("start", 2000.0)]  # The Teensy's background, per cycle
    assert source.hole_ids == HOLE_IDS and source.hole_cm[1] == pytest.approx(20.0)

    link.covered = {12, 25}
    wait_for(lambda: (f := source.latest()) is not None and f.covered == {12, 25})
    frame = source.latest()
    assert len(frame.amplitudes) == 29 and frame.peak_amplitude(BOTTOM_HOLES) == pytest.approx(1.2)
    assert frame.holes[0].distance_cm == pytest.approx(source.hole_cm[12])


def test_pywg_source_pairs_maps_with_their_raw_frame(pywg_source):
    source, link, log = pywg_source
    wait_for(lambda: len(log.maps) >= 20)
    raw = dict(log.raw)  # index -> cycle (the fake frame's samples are its cycle)
    for sequence, raw_index, _ in log.maps[:20]:
        assert raw[raw_index] == sequence
    assert [i for i, _ in log.raw] == list(range(len(log.raw)))  # Every frame, in order


def test_pywg_source_background_again(pywg_source):
    source, link, log = pywg_source
    source.record_background("above grasp 0")
    assert log.backgrounds[-1] == ("above grasp 0", 2000.0)
    assert link.commands[-2:] == ["record_background", "send_raw"]


# --- processing "pc": pywg.estimate on the raw frames
def _gripper_cal():
    from touch import WAVEGUIDE_REPO

    path = WAVEGUIDE_REPO / "sensors" / "calibration" / "gripper_18-23_19-11-2026.npz"
    if not path.exists():
        pytest.skip("No gripper calibration (external/WAVEGUIDE_HOLES_PROJECT submodule)")
    return path


def pressed_frames(cal_path):
    """frame_fn of FakeUsbLink: the calibration's background, plus each covered hole's template (a press)."""
    import pywg

    cal = pywg.load_calibration(cal_path)
    background = np.asarray(cal["background"], dtype=float)
    start, stop = int(cal["search_start"]), int(cal["search_stop"])
    ids = [int(i) for i in cal["hole_ids"]]

    def frame(cycle, covered):
        out = background.copy()
        for hole in covered:
            out[start:stop] += np.asarray(cal["template_re"][ids.index(hole)], dtype=float)
        return np.clip(np.round(out), 0, 4095).astype(np.uint16)

    return frame


def pc_source(teensy_maps, **cfg):
    pytest.importorskip("pywg")
    cal = _gripper_cal()
    links, log = [], ListLog()

    def factory(port):
        links.append(FakeUsbLink(port, frame_fn=pressed_frames(cal)))
        return links[0]

    config = PywgConfig(calibration_path=cal, upload=False, processing="pc", teensy_maps=teensy_maps, **cfg)
    source = PywgTouchSource(config, listener=log, link_factory=factory)
    source.start()
    return source, links[0], log


def test_pc_processing_alone_sends_nothing_to_the_teensy():
    source, link, log = pc_source(teensy_maps=False)
    try:
        assert link.commands == []  # No upload, no command: the raw frames come anyway
        assert log.sources == ["pc"] and source.pc_background is not None
        wait_for(lambda: (f := source.latest()) is not None and not f.covered)
        link.covered = {15}
        wait_for(lambda: (f := source.latest()) is not None and f.covered == {15})
        frame = source.latest()
        assert frame.peak_amplitude({15}) == pytest.approx(1.0, abs=0.1)
        assert log.maps == []  # No Teensy map
        raw_index, covered, result = log.pc_maps[-1]
        assert covered == [15] and result["explained"] > 0.9 and raw_index < source.n_raw
    finally:
        source.close()


def test_pc_processing_with_the_teensy_maps_beside_it():
    source, link, log = pc_source(teensy_maps=True, average=2)
    try:
        assert "record_background" in link.commands and link.commands[-1] == "stream"
        assert log.sources == ["teensy", "pc"]  # Both backgrounds
        link.covered = {25}
        wait_for(lambda: (f := source.latest()) is not None and f.covered == {25})
        wait_for(lambda: len(log.maps) > 5)  # The Teensy's maps, recorded only
        # average 2: one PC result per two raw frames
        indices = [i for i, _, _ in log.pc_maps]
        assert all(b - a == 2 for a, b in zip(indices, indices[1:]))
        source.record_background("again")
        assert log.sources[-2:] == ["teensy", "pc"]
    finally:
        source.close()


def test_pc_processing_needs_raw_frames():
    pytest.importorskip("pywg")
    cal = _gripper_cal()

    class Silent(FakeUsbLink):
        def _cycle(self):
            pass

    source = PywgTouchSource(
        PywgConfig(calibration_path=cal, processing="pc", teensy_maps=False),
        link_factory=lambda port: Silent(port),
    )
    source.BACKGROUND_TIMEOUT_S = 0.3
    try:
        with pytest.raises(RuntimeError, match="No raw frames"):
            source.start()
    finally:
        source.close()


# --- Config file (--config)
def test_load_settings_from_yaml(tmp_path):
    (tmp_path / "cal.npz").write_bytes(b"")
    path = tmp_path / "demo.yaml"
    path.write_text(
        """
cube: {xy: [0.5, 0.1], size: 0.04}
repetitions: 2
grasps:
  - {name: a, depth: 0.01}
  - {name: b, depth: 0.02, yaw_deg: 45}
demo: {contact_speed: 0.02}
sensor: {processing: pc, phase_deg: 20, calibration_path: cal.npz}
"""
    )
    settings = wg_gripper_demo.load_settings(path)
    assert settings.cube.xy == (0.5, 0.1) and settings.cube.size == 0.04
    assert settings.cube.top_guess == wg_gripper_demo.CUBE.top_guess  # Not given: kept
    assert settings.repetitions == 2 and [g.name for g in settings.grasps] == ["a", "b"]
    assert settings.grasps[1].yaw_deg == 45 and settings.demo.contact_speed == 0.02
    assert settings.demo.move_speed == wg_gripper_demo.CFG.move_speed
    assert settings.sensor.processing == "pc" and settings.sensor.phase_deg == 20
    assert settings.sensor.calibration_path == tmp_path / "cal.npz"  # Relative to the file


@pytest.mark.parametrize(
    "text, message",
    [
        ("demo: {contact_sped: 0.02}", "unknown keys \\['contact_sped'\\]"),
        ("cubes: {size: 0.04}", "unknown sections"),
        ("grasps: [{name: a}]", "needs at least a name and a depth"),
        ("grasps: [{name: a, depth: 0.01}, {name: a, depth: 0.02}]", "unique"),
        ("sensor: {processing: gpu}", "processing must be one of"),
    ],
)
def test_load_settings_rejects_mistakes(tmp_path, text, message):
    path = tmp_path / "bad.yaml"
    path.write_text(text)
    with pytest.raises(ValueError, match=message):
        wg_gripper_demo.load_settings(path)


def test_example_config_loads():
    path = Path(wg_gripper_demo.__file__).parent / "configs" / "gripper_demo.yaml"
    settings = wg_gripper_demo.load_settings(path)
    assert settings.grasps and settings.sensor.processing in ("teensy", "pc")


def test_command_line_wins_over_the_file(tmp_path):
    import subprocess

    import yaml

    path = tmp_path / "demo.yaml"
    path.write_text("repetitions: 5\nsensor: {threshold: 0.6, phase_deg: 20, upload: false}\ndemo: {hold_s: 1.0}\n")
    script = Path(wg_gripper_demo.__file__)
    out = subprocess.run(
        [sys.executable, str(script), "--config", str(path), "--threshold", "0.7", "--dump-config"],
        capture_output=True,
        text=True,
        timeout=60,
        cwd=script.parent,
    )
    assert out.returncode == 0, out.stderr
    dumped = yaml.safe_load(out.stdout)
    assert dumped["sensor"]["threshold"] == 0.7  # Command line
    assert dumped["sensor"]["phase_deg"] == 20 and dumped["sensor"]["upload"] is False  # File
    assert dumped["repetitions"] == 5 and dumped["demo"]["hold_s"] == 1.0
    assert dumped["demo"]["move_speed"] == wg_gripper_demo.CFG.move_speed  # Default


# --- The sequence, with a fake arm, gripper and waveguide
class FakeRobot:
    """Reaches each goal at once; the arm cannot go below the cube top over the cube (it is rigid)."""

    def __init__(self, world):
        from arm_client.robot import Pose

        self.world, self.Pose = world, Pose
        self.pose = Pose(np.array([0.3, 0.0, 0.4]), DOWN)
        self.goals, self.widths = [], []  # Each goal, and the gripper width then
        self.controller_switcher_client = SimpleNamespace(switch_controller=lambda name: None)
        self.fr3_pose_controller_parameters_client = SimpleNamespace(load_param_config=lambda file_path: None, set_parameters=lambda params: None)

    def set_target_streaming(self, enabled):
        pass

    @property
    def end_effector_pose(self):
        return self.pose.copy()

    def publish_target(self, pose):
        position = pose.position.copy()
        self.goals.append(position)
        self.widths.append(self.world.gripper.value)
        if self.world.over_cube(position) and self.world.gripper.value < 0.01:
            position[2] = max(position[2], self.world.top)  # Closed fingertips on the cube top
        self.pose = self.Pose(position, pose.orientation)


class FakeFuture:
    """Like GripperActionFuture: the gripper closes 1 mm per done() check, until cancelled."""

    def __init__(self, gripper):
        self.gripper, self._cancelled = gripper, False

    def done(self):
        if self._cancelled:
            return True
        self.gripper.value = max(self.gripper.value - 1e-3, self.gripper.target)
        return self.gripper.value <= self.gripper.target

    def cancel(self):
        self._cancelled = True
        return True

    def cancelled(self):
        return self._cancelled

    def result(self):
        return not self._cancelled


class FakeGripper:
    min_width, max_width = 0.0, 0.08

    def __init__(self, width):
        self.value, self.target = width, None

    def set_target(self, width, speed=None, block=True):
        self.target = width
        if block:
            self.value = width
            return True
        return FakeFuture(self)


class World:
    """The cube (top at `top`, `size` wide, at `xy`) and the waveguide it covers."""

    def __init__(self, xy, top, size):
        self.xy, self.top, self.size = np.asarray(xy), top, size
        self.gripper, self.robot = FakeGripper(0.08), None
        self.sensor_ok = True

    def over_cube(self, position):
        return np.all(np.abs(position[:2] - self.xy) <= self.size / 2 + 0.005)

    def latest(self):
        if not self.sensor_ok:
            return TouchFrame(t=time.monotonic() - 5.0)
        position, covered = self.robot.pose.position, set()
        at_top = position[2] <= self.top + 1e-9
        if at_top and self.gripper.value < 0.01 and self.over_cube(position):
            covered |= {14, 15, 16}
        yaw_deg = np.degrees((self.robot.pose.orientation * DOWN.inv()).magnitude())
        if position[2] < self.top and self.gripper.value <= cube_width(self.size, yaw_deg) + 1e-9:
            covered |= {5, 25}
        amplitudes = tuple(1.0 if i in covered else 0.0 for i in HOLE_IDS)
        return TouchFrame(tuple(HoleTouch(i, 0.0, 1.0) for i in sorted(covered)), amplitudes=amplitudes, hole_ids=HOLE_IDS)


class EventLog:
    def __init__(self):
        self.events, self.trials = [], []

    def event(self, phase, message, **data):
        self.events.append((phase, data))

    def trial(self, values):
        self.trials.append(values)


FAST = GripperDemoConfig(move_speed=10.0, min_move_s=0.002, settle_s=0.0, step_margin_s=0.0, hold_s=0.0, poll_s=0.0, width_settle_s=0.0)


@pytest.fixture
def explorer(monkeypatch):
    pytest.importorskip("arm_client.robot")
    world = World(wg_gripper_demo.CUBE_XY, top=wg_gripper_demo.CUBE_TOP_GUESS - 0.0052, size=wg_gripper_demo.CUBE_SIZE)
    world.robot = FakeRobot(world)
    log = EventLog()
    return CubeExplorer(world.robot, world.gripper, world, FAST, recorder=log), world, log


def test_close_until_contact_and_target_first(explorer):
    demo, world, _ = explorer
    world.robot.pose.position[:] = [*world.xy, world.top - 0.01]
    world.gripper.value = world.size + 0.008
    stopped, frame = demo.close_until(world.size - 0.01, 0.005, lambda f: f.covered_any(FACE_HOLES))
    assert stopped and frame.covered == {5, 25} and world.gripper.value == pytest.approx(world.size)
    world.gripper.value = world.size + 0.008
    stopped, _ = demo.close_until(world.size + 0.005, 0.005, lambda f: f.covered_any(FACE_HOLES))
    assert not stopped and world.gripper.value == pytest.approx(world.size + 0.005)


def test_sequence_finds_the_top_and_grasps(explorer):
    demo, world, log = explorer
    grasps = (Grasp("center", depth=0.015), Grasp("edges", depth=0.015, yaw_deg=45.0), Grasp("above", depth=-0.01))
    trials = demo.run(grasps, repetitions=2)

    # Surface: stepped down 1 mm per goal from 30 mm above the guess, stopped at the cube top
    assert demo.top_z == pytest.approx(world.top, abs=1e-9)
    steps = np.diff([g[2] for g in world.robot.goals[1:25]])
    assert np.allclose(steps[steps < 0], -FAST.search_step)
    phases = [p for p, _ in log.events]
    assert phases[:6] == ["start", "surface_open", "surface_above", "surface_close", "surface_search", "surface_contact"]
    assert world.robot.widths[0] == pytest.approx(0.08)  # To the start pose open: never closing on the cube

    assert [t["status"] for t in log.trials][:2] == ["ok", "ok"]
    assert log.trials[2]["status"].startswith("No contact")  # Fingertips above the top: nothing to grasp
    assert len(trials) == len(log.trials) == 6 and [t.round for t in trials] == [0, 0, 0, 1, 1, 1]
    center = log.trials[0]
    assert center["contact"] and center["contact_holes"] == [5, 25]
    assert center["contact_width"] == pytest.approx(world.size)
    assert center["squeezed_width"] == pytest.approx(world.size - 0.001)
    np.testing.assert_allclose(center["position"], [*world.xy, world.top - 0.015])
    assert log.trials[1]["cube_width"] == pytest.approx(world.size * np.sqrt(2))
    assert phases[-1] == "done" and world.gripper.value == pytest.approx(0.08)  # Released


def test_no_cube_fails_the_surface_search(explorer):
    demo, world, _ = explorer
    world.xy = world.xy + 0.2
    with pytest.raises(RuntimeError, match="No contact down to"):
        demo.run((), repetitions=1, surface_only=True)
    assert world.robot.goals[-1][2] == pytest.approx(wg_gripper_demo.CUBE_TOP_GUESS - FAST.search_below)


def test_stale_waveguide_stops_the_search(explorer):
    demo, world, _ = explorer
    demo.mover.activate()
    demo.start_orientation = DOWN
    world.sensor_ok = False
    with pytest.raises(RuntimeError, match="waveguide data"):
        demo.find_top()


def test_bigger_cube_stops_the_fast_close(explorer):
    demo, world, log = explorer
    world.size = wg_gripper_demo.CUBE_SIZE + 0.02  # Wider than the fast close target
    trials = demo.run((Grasp("center", depth=0.015),), repetitions=1)
    assert "during the fast close" in trials[0].status and "cube size" in trials[0].status
    assert world.gripper.value == pytest.approx(0.08)  # Stopped on the contact, then released


def test_stop_request_stops_the_sequence(explorer):
    demo, world, _ = explorer
    demo.stop_requested.set()
    with pytest.raises(wg_gripper_demo.StopRequested):
        demo.run((Grasp("center", depth=0.015),), repetitions=1)
    assert demo.last_message == "Surface search"


def test_live_plot_renders(monkeypatch):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    pytest.importorskip("pyqtgraph")
    import signal

    import gripper_live_plot
    import pyqtgraph as pg
    from pyqtgraph.Qt import QtCore

    class Moving:
        """A touch source whose amplitudes move with time."""

        threshold = 0.5

        def latest(self):
            phase = time.monotonic() * 5.0
            amplitudes = tuple(max(0.0, np.sin(phase + 0.3 * i)) * 1.2 for i in HOLE_IDS)
            covered = tuple(HoleTouch(i, 0.0, a) for i, a in zip(HOLE_IDS, amplitudes) if a > 0.5)
            return TouchFrame(covered, amplitudes=amplitudes, hole_ids=HOLE_IDS)

    np.testing.assert_allclose(gripper_live_plot.frame_amplitudes(TouchFrame((HoleTouch(3, 0, 1),)), [2, 3]), [0, 1])
    app = pg.mkQApp()
    QtCore.QTimer.singleShot(400, app.quit)
    sigint = signal.getsignal(signal.SIGINT)
    done = threading.Event()
    done.set()
    try:
        status = lambda: {"message": "Closing until contact", "width": 0.04, "z": 0.1}  # noqa: E731
        gripper_live_plot.show(Moving(), HOLE_IDS, status, done, lambda: 0.5, history_s=2.0)
    finally:
        signal.signal(signal.SIGINT, sigint)


def test_finger_on_the_cube_fails_the_grasp(explorer):
    demo, world, log = explorer
    demo.run((), repetitions=1, surface_only=True)
    demo.cfg = replace(FAST)
    # A gripper that cannot open: the closed fingertips land on the cube top
    world.gripper.set_target = lambda width, speed=None, block=True: True
    world.gripper.value = 0.0
    trials = demo.run_grasps((Grasp("center", depth=0.0),), repetitions=1)
    assert "a finger is on the cube" in trials[0].status
