"""Tests of the run recording (recording.py), with the in-memory logger and the frames of calibration_dummy.db."""

import json
import multiprocessing as mp
import sqlite3
import sys
import time
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

pytest.importorskip("serial")  # sensor.py
experiment_logger = pytest.importorskip("experiment_logger")
import recording  # noqa: E402
import sensor  # noqa: E402

CALIBRATION_DIR = Path(__file__).resolve().parents[1] / "calibration"


@pytest.fixture
def logger():
    log = experiment_logger.ExperimentLogger(experiment_logger.LoggingConfig.in_memory())
    log.start()
    yield log
    log.stop()


def frames_by_key():
    rows = sqlite3.connect(CALIBRATION_DIR / "calibration_dummy.db").execute(
        "SELECT key_vector, signal_blob FROM signals ORDER BY id"
    ).fetchall()
    frames = {}
    for key_vector, blob in rows:
        frames.setdefault(json.loads(key_vector)[0], []).append(np.frombuffer(blob, dtype="<u2").copy())
    return frames


def test_sensor_recorder(logger, tmp_path):
    frames = frames_by_key()
    detector = sensor.HoleDetector(
        CALIBRATION_DIR / "calibration_dummy.npz", replace(sensor.DETECTION_CFG, n_background_frames=5)
    )
    recorder = recording.SensorRecorder(logger.log_sample, tmp_path)
    t = time.monotonic()
    for i, frame in enumerate(frames[0][:5] + frames[12][:5]):
        pressed = detector.update(frame)
        recorder.frame(t + 0.05 * i, detector, pressed)
    swipe = sensor.Swipe(t + 1.0, 12, 15, 0.4, sensor.MoveCommand("x", -0.06, 0.15))
    recorder.swipe(swipe)
    logger.flush()

    streams = logger.to_dataframes()
    assert len(streams["sensor/background"]) == 1
    frame_columns = streams["sensor/frame"].filter(regex=r"^frame_\d+$")
    assert len(streams["sensor/frame"]) == 5 and frame_columns.shape[1] == sensor.FRAME_SIZE
    detection = streams["sensor/detection"]
    assert len(detection) == 5 and detection["detected"].iloc[-1] and detection["hole"].iloc[-1] == 12
    assert streams["sensor/swipe"]["axis"].iloc[0] == "x" and streams["sensor/swipe"]["end_hole"].iloc[0] == 15
    calibration = streams["sensor/calibration"]
    assert calibration["file"].iloc[0] == "calibration_1.npz" and (tmp_path / "calibration_1.npz").exists()


def test_queue_log_and_drain(logger):
    samples = mp.get_context("spawn").Queue()
    log = recording.QueueLog(samples)
    for i in range(3):
        log("sensor/detection", {"t_mono": float(i), "frame": np.arange(4)}, 100.0 + i)
    drain = recording.QueueDrain(samples, logger)
    drain.start()
    drain.stop()
    logger.flush()
    detection = logger.to_dataframes()["sensor/detection"]
    assert list(detection["t_mono"]) == [0.0, 1.0, 2.0]
    assert list(detection.filter(regex=r"^frame_\d+$").iloc[0]) == [0, 1, 2, 3]


def test_robot_recorder(logger):
    state = (np.array([0.4, 0.0, 0.3]), np.array([1.0, 0.0, 0.0, 0.0]), np.array([0.4, 0.0, 0.3]))
    recorder = recording.RobotRecorder(logger, lambda: state, rate_hz=200.0)
    recorder.start()
    recorder.command(sensor.MoveCommand("y", 0.05, 0.1), "executed", target=[0.4, 0.05, 0.3])
    recorder.command(None, "home")
    time.sleep(0.1)
    recorder.stop()
    logger.flush()
    streams = logger.to_dataframes()
    commands = streams["robot/command"]
    assert list(commands["status"]) == ["executed", "home"] and commands["axis"].iloc[0] == "y"
    state = streams["robot/state"]
    assert len(state) >= 5 and list(state[["position_0", "position_1", "position_2"]].iloc[0]) == [0.4, 0.0, 0.3]


def test_plot_run_reads_a_recorded_run(tmp_path, monkeypatch):
    """A run written by the logger (MCAP file) is read back and plotted by plot_run, which does not use it."""
    import matplotlib

    matplotlib.use("Agg")
    import plot_run

    monkeypatch.setattr(recording, "DATA_DIR", tmp_path)
    logger = recording.start_logger("teleop", "test", {"gesture": {"debounce_s": 0.3}})
    t = time.monotonic()
    log = logger.log_sample
    log("sensor/background", {"t_mono": t, "frame": np.full(1500, 2000.0)}, 1e9)
    log("sensor/calibration", {"t_mono": t, "threshold": 20.0, "hole_ids": [1, 2]}, 1e9)
    for i in range(10):
        ts = t + 0.05 * (i + 1)
        log("sensor/frame", {"t_mono": ts, "frame": np.full(1500, 2000.0 + i)}, 1e9 + i)
        log("sensor/detection", {"t_mono": ts, "detected": i > 5, "hole": 3, "hole2": None, "amplitude": 10.0 * i,
                                 "echo_time_ms": 1.5, "distance_cm": 27.0, "pressed": [3]}, 1e9 + i)
        log("robot/state", {"t_mono": ts, "position": [0.4, 0.0, 0.3 + 0.01 * i], "orientation": [1, 0, 0, 0],
                            "target": [0.4, 0.0, 0.35]}, 1e9 + i)
    log("sensor/swipe", {"t_mono": t + 0.8, "kind": "swipe", "start_hole": 3, "end_hole": 6, "duration_s": 0.2,
                         "axis": "x", "distance": -0.03, "speed": 0.1, "ignored_reason": ""}, 1e9 + 20)
    log("robot/command", {"t_mono": t + 0.85, "status": "executed", "detail": "", "axis": "x", "distance": -0.03,
                          "speed": 0.1, "t_created": t + 0.8, "target": [0.37, 0.0, 0.35]}, 1e9 + 21)
    logger.stop()

    run = plot_run.load_run(logger.run_dir)
    assert plot_run.stack(run["sensor/frame"], "frame").shape == (10, 1500)
    assert plot_run.stack(run["sensor/detection"], "detected", dtype=bool).sum() == 4
    assert plot_run.latest_run(tmp_path) == logger.run_dir
    assert "x -3.0 cm" in plot_run.summary(run)
    fig = plot_run.plot_run(run, title="test")
    assert len(fig.axes) == 4


def test_body_demo_run_is_recorded_and_plotted(tmp_path, monkeypatch):
    """wg_body_demo `run` with a recorder, the simulated arm and scripted Teensy results: the run folder is read back
    and plotted by plot_run (no echo panel: no frames)."""
    import threading

    import matplotlib

    matplotlib.use("Agg")
    import plot_run
    import wg_body_demo
    from touch import HoleTouch, TouchFrame, TouchSource

    class Scripted(TouchSource):
        """A new result every call: hole 1 (+x) for 0.3 s, then hole 2 (-x), the opposite: a stop."""

        def __init__(self):
            self.t0 = time.monotonic()

        def latest(self):
            hole = 1 if time.monotonic() - self.t0 < 0.3 else 2
            return TouchFrame((HoleTouch(hole, 25.0, 50.0),))

    monkeypatch.setattr(recording, "DATA_DIR", tmp_path)
    cfg = wg_body_demo.BodyDemoConfig(direction_holes={"+x": (1,), "-x": (2,)}, acceleration=1.0, min_presses=3)
    logger = recording.start_logger("body", "test", {})
    recorder = recording.BodyRecorder(logger)
    recorder.calibration(CALIBRATION_DIR / "calibration_dummy.npz", logger.run_dir)
    monitor = wg_body_demo.DemoMonitor()
    thread = threading.Thread(
        target=wg_body_demo.run,
        args=(wg_body_demo.SimJogger(cfg), Scripted(), cfg, None, None, monitor, recorder),
        daemon=True,
    )
    thread.start()
    time.sleep(0.6)
    monitor.stop_event.set()
    thread.join(timeout=1.0)
    logger.stop()

    run = plot_run.load_run(logger.run_dir)
    detections = run["sensor/detection"]
    assert detections[0]["covered"] == [1] and detections[0]["pressed"] == []  # Not yet min_presses
    assert any(s["pressed"] == [1] for s in detections)
    assert [e["state"] for e in run["robot/event"]][:3] == ["idle", "moving", "stop"]
    assert json.loads(run["body/mapping"][0]["direction_holes"]) == {"+x": [1], "-x": [2]}
    position = np.array([s["position"] for s in run["robot/state"]])
    assert position[-1, 0] > position[0, 0]  # Moved along +x before the stop
    assert (logger.run_dir / "calibration_1.npz").exists()
    fig = plot_run.plot_run(run, title="body")
    assert len(fig.axes) == 3


def test_gripper_recorder(logger, tmp_path):
    from types import SimpleNamespace

    cal_path = tmp_path / "cal.npz"
    np.savez(cal_path, hole_ids=np.arange(1, 30), hole_cm=np.linspace(20.0, 38.0, 29))
    recorder = recording.GripperRecorder(logger, tmp_path, rate_hz=200.0)
    cfg = SimpleNamespace(calibration_path=cal_path, threshold=None, phase_deg=30.0, average=1)
    recorder.calibration(cfg, dict(np.load(cal_path)))
    for i in range(3):
        recorder.raw_frame(time.monotonic(), i, np.full(1500, 2000 + i, dtype=np.uint16))
        amplitudes = np.zeros(29)
        amplitudes[13] = 1.1
        packet = dict(
            sequence=i, time_ms=50 * i, detected=True, explained=0.8, amplitudes=amplitudes, saturated=amplitudes >= 2.55
        )
        recorder.map(time.monotonic(), packet, i, [14])
    recorder.background(time.monotonic(), "start", 10, np.full(1500, 2000.0))
    recorder.background(time.monotonic(), "lost", 10, None)
    recorder.event("contact", "Contact", width=np.float64(0.04), holes=[5, 25])
    recorder.trial(dict(index=0, name="center", position=np.array([0.4, 0.0, 0.1]), contact_holes=[5, 25], status="ok"))
    recorder.start_state(lambda: {"position": np.array([0.4, 0.0, 0.1]), "gripper_width": 0.04})
    time.sleep(0.05)
    recorder.stop()

    streams = logger.to_dataframes()
    assert (tmp_path / "calibration_1.npz").exists()
    assert streams["sensor/calibration"]["file"].iloc[0] == "calibration_1.npz"
    raw = streams["sensor/raw_frame"]
    assert len(raw) == 3 and raw.filter(regex=r"^frame_\d+$").shape[1] == 1500
    maps = streams["sensor/map"]
    assert len(maps) == 3 and maps["amplitudes_13"].iloc[0] == pytest.approx(1.1)
    assert list(maps["raw_index"]) == [0, 1, 2]
    assert list(streams["sensor/background"]["reason"]) == ["start", "lost"]
    assert json.loads(streams["robot/event"]["data"].iloc[0]) == {"width": 0.04, "holes": [5, 25]}
    assert streams["grasp/trial"]["name"].iloc[0] == "center"
    state = streams["robot/state"]
    assert len(state) >= 2 and state["gripper_width"].iloc[0] == pytest.approx(0.04)
