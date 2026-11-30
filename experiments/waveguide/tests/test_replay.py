"""Tests of the offline processing (replay_gripper.py) on a synthetic run written by the recorder: frames from the
gripper calibration (its background, plus hole templates for the presses), quiet windows, a tap, a grasp.

    pixi run -e wg pytest experiments/waveguide/tests/test_replay.py
"""

import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

pytest.importorskip("pywg")
pytest.importorskip("experiment_logger")
pytest.importorskip("mcap")
import recording  # noqa: E402
import replay_gripper as rg  # noqa: E402
from touch import WAVEGUIDE_REPO  # noqa: E402

CAL = WAVEGUIDE_REPO / "sensors" / "calibration" / "gripper_18-23_19-11-2026.npz"
RATE = 20.0  # Frames per second
TAP_S, GRASP = 1.5, (3.5, 5.0)  # The tap, the press of holes 5 and 25 [s from the run start]


def synthetic_frame(cal, holes=(), amplitude=1.0):
    ids = [int(i) for i in cal["hole_ids"]]
    start, stop = int(cal["search_start"]), int(cal["search_stop"])
    frame = np.asarray(cal["background"], dtype=float).copy()
    for hole in holes:
        frame[start:stop] += amplitude * np.asarray(cal["template_re"][ids.index(hole)], dtype=float)
    return np.clip(np.round(frame), 0, 4095).astype(np.uint16)


@pytest.fixture(scope="module")
def run_dir(tmp_path_factory):
    import pywg

    if not CAL.exists():
        pytest.skip("No gripper calibration (external/WAVEGUIDE_HOLES_PROJECT submodule)")
    cal = pywg.load_calibration(CAL)
    data_dir = tmp_path_factory.mktemp("data")
    recording.DATA_DIR, old = data_dir, recording.DATA_DIR
    try:
        logger = recording.start_logger("gripper_blind", "test", {})
    finally:
        recording.DATA_DIR = old
    run_dir = Path(logger.run_dir)
    rec = recording.GripperRecorder(logger, run_dir)
    t0 = time.monotonic()
    rec.calibration(SimpleNamespace(calibration_path=CAL, threshold=None, phase_deg=30.0, average=1), cal)
    for i in range(int(6.0 * RATE)):
        t = i / RATE
        if abs(t - TAP_S) < 1e-9:
            holes, amplitude = (2, 3, 4), 3.0  # A tap: one strong frame
        elif GRASP[0] <= t <= GRASP[1]:
            holes, amplitude = (5, 25), 1.0
        else:
            holes, amplitude = (), 1.0
        rec.raw_frame(t0 + t, i, synthetic_frame(cal, holes, amplitude))
        logger.log_sample("robot/state", {"t_mono": t0 + t, "gripper_width": 0.08 if t < GRASP[0] else 0.05},
                          recording.wall_time(t0 + t))
    for a, b in ((0.2, 1.0), (2.0, 3.0)):
        logger.log_sample(
            "robot/event",
            {"t_mono": t0 + b, "phase": "quiet_end", "message": "quiet", "data": f'{{"t_start": {t0 + a}, "t_end": {t0 + b}}}'},
            recording.wall_time(t0 + b),
        )
    rec.trial(dict(index=0, name="center", t_start=t0 + 2.0, t_quiet=[t0 + 2.0, t0 + 3.0], t_close=t0 + 3.4,
                   t_open=t0 + 5.1, t_end=t0 + 5.5, status="ok"))
    logger.stop()
    return run_dir


def test_load_run(run_dir):
    run = rg.load_gripper_run(run_dir)
    assert run.frames.shape == (120, 1500) and run.t[0] == 0.0
    assert run.duration == pytest.approx(119 / RATE)
    assert run.quiet == [pytest.approx((0.2, 1.0)), pytest.approx((2.0, 3.0))]
    assert run.trials[0]["t_close"] == pytest.approx(3.4) and run.trials[0]["t_quiet"] == pytest.approx([2.0, 3.0])
    assert len(run.width) == 120


def test_process_quiet_backgrounds(run_dir):
    run = rg.load_gripper_run(run_dir)
    cal = rg.load_calibration(run, rg.ProcessingConfig())  # The run's copy
    p = rg.process(run, cal, rg.ProcessingConfig())
    assert len(p.t) == len(run.t) and len(p.segments) == 2  # One background per quiet window
    k = p.at(4.0)
    assert p.covered(k, 0.5) == [5, 25] and p.amplitudes[k][4] == pytest.approx(1.0, abs=0.1)
    assert p.covered(p.at(0.5), 0.5) == [] and p.covered(p.at(5.8), 0.5) == []
    averaged = rg.process(run, cal, rg.ProcessingConfig(average=4, background="start"))
    assert len(averaged.segments) == 1 and len(averaged.t) == len(run.t) // 4
    assert averaged.covered(averaged.at(4.2), 0.5) == [5, 25]


def test_tap_and_video_sync(run_dir, tmp_path):
    import cv2

    run = rg.load_gripper_run(run_dir)
    assert rg.find_tap(run) == pytest.approx(TAP_S)
    assert rg.video_offset(run, rg.VideoConfig(video_s=0.5)) == pytest.approx(TAP_S - 0.5)
    assert rg.video_offset(run, rg.VideoConfig(video_s=0.5, run_s=2.0)) == pytest.approx(1.5)
    assert rg.video_offset(run, rg.VideoConfig(offset_s=-3.0, video_s=0.5)) == -3.0
    path = tmp_path / "video.mp4"
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), 20.0, (64, 48))
    for i in range(40):
        writer.write(np.full((48, 64, 3), 5 * i, dtype=np.uint8))
    writer.release()
    video = rg.Video(path)
    assert video.frame_at(0.5).shape == (48, 64, 3) and video.frame_at(-1.0) is None and video.frame_at(10.0) is None
    assert video.frame_at(1.0).mean() > video.frame_at(0.1).mean()  # Later frames are brighter


def test_export_and_overview(run_dir, tmp_path):
    import cv2

    run = rg.load_gripper_run(run_dir)
    settings = rg.ReplaySettings(export=rg.ExportConfig(fps=5, start_s=3.0, end_s=4.0, width=320, height=240))
    p = rg.process(run, rg.load_calibration(run, settings.processing), settings.processing)
    out = tmp_path / "grasp.mp4"
    assert rg.export_video(out, run, p, settings, None, 0.0) == 5
    capture = cv2.VideoCapture(str(out))
    assert int(capture.get(cv2.CAP_PROP_FRAME_COUNT)) == 5 and int(capture.get(cv2.CAP_PROP_FRAME_WIDTH)) == 320
    rg.save_overview(tmp_path / "overview.png", run, p, settings.processing)
    assert (tmp_path / "overview.png").stat().st_size > 10_000
    rg.save_processed(tmp_path / "replay", p, settings)
    saved = np.load(tmp_path / "replay" / "processed.npz")
    assert saved["amplitudes"].shape == p.amplitudes.shape and (tmp_path / "replay" / "settings.yaml").exists()


def test_replay_settings(tmp_path):
    path = tmp_path / "replay.yaml"
    path.write_text("processing: {phase_deg: 20, calibration: cals/x.npz}\nvideo: {video_s: 2.5, path: v.mp4}\n")
    s = rg.load_replay_settings(path)
    assert s.processing.phase_deg == 20 and s.processing.calibration == (tmp_path / "cals" / "x.npz").resolve()
    assert s.video.path == (tmp_path / "v.mp4").resolve() and s.video.run_s == "tap"
    path.write_text("processing: {phase: 20}\n")
    with pytest.raises(ValueError, match="unknown keys"):
        rg.load_replay_settings(path)
    path.write_text("processing: {background: everywhere}\n")
    with pytest.raises(ValueError, match="background"):
        rg.load_replay_settings(path)
    example = Path(rg.__file__).parent / "configs" / "replay.yaml"
    assert rg.load_replay_settings(example).processing.background == "quiet"


def test_viewer_runs(run_dir, monkeypatch):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    pytest.importorskip("pyqtgraph")
    import signal

    import pyqtgraph as pg
    from pyqtgraph.Qt import QtCore

    run = rg.load_gripper_run(run_dir)
    settings = rg.ReplaySettings()
    p = rg.process(run, rg.load_calibration(run, settings.processing), settings.processing)
    calls = []

    def loader():
        calls.append(1)
        return settings, p, 0.0

    sigint = signal.getsignal(signal.SIGINT)
    app = pg.mkQApp()
    QtCore.QTimer.singleShot(400, app.quit)
    try:
        rg.view(run, loader)
    finally:
        signal.signal(signal.SIGINT, sigint)
    assert calls == [1]


def test_command_line(run_dir, tmp_path):
    script = Path(rg.__file__)
    out = subprocess.run(
        [sys.executable, str(script), str(run_dir), "--phase-deg", "25", "--save", str(tmp_path / "o.png"),
         "--out", str(tmp_path / "replay"), "--no-show"],
        capture_output=True, text=True, timeout=120, cwd=script.parent,
    )
    assert out.returncode == 0, out.stderr
    assert "120 raw frames" in out.stdout and (tmp_path / "o.png").exists()
    assert "phase_deg: 25" in (tmp_path / "replay" / "settings.yaml").read_text()
