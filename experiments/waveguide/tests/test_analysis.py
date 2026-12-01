"""Tests of the video processing of the blind gripper experiments (analysis/): processing.yaml, the grasp clips, the
side-by-side videos, the gripper drawing and the sync tool, on the synthetic run of test_replay.py and a synthetic
video (its brightness = its frame index, so the cuts can be checked to the frame).

    pixi run -e wg pytest experiments/waveguide/tests/test_analysis.py
"""

import datetime as dt
import json
import shutil
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "analysis"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

pytest.importorskip("pywg")
cv2 = pytest.importorskip("cv2")
import experiment as ex  # noqa: E402
import process_videos as pv  # noqa: E402
import sync_video as sv  # noqa: E402
from gripper_drawing import GripperPanel, amplitude_color  # noqa: E402
from test_replay import run_dir  # noqa: E402, F401  (the synthetic run, a fixture)

VIDEO_FPS, VIDEO_S = 20.0, 10.0


def _write_video(path: Path, fps: float = VIDEO_FPS, seconds: float = VIDEO_S) -> None:
    """Frame i shows i in binary: 8 columns, black or white (survives the lossy codecs)."""
    path.parent.mkdir(parents=True, exist_ok=True)
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (64, 48))
    for i in range(int(fps * seconds)):
        bits = [(i >> b) & 1 for b in range(8)]
        writer.write(np.repeat(np.array(bits, dtype=np.uint8) * 255, 8)[None, :, None].repeat(48, 0).repeat(3, 2))
    writer.release()


def frame_index(frame) -> int:
    """The index a frame of `_write_video` shows (any size: its columns)."""
    columns = np.array_split(np.asarray(frame, dtype=float).mean(axis=(0, 2)), 8)
    return sum(int(c[len(c) // 4: -len(c) // 4 or None].mean() > 128) << b for b, c in enumerate(columns))


def _indices(path: Path) -> list:
    capture, found = cv2.VideoCapture(str(path)), []
    while True:
        ok, frame = capture.read()
        if not ok:
            return found
        found.append(frame_index(frame))


@pytest.fixture
def experiment(run_dir, tmp_path):  # noqa: F811
    """(data dir, experiment dir, video file name): a copy of the synthetic run, with a video that starts 1 s before
    it (its name: the phone's VID_<date>_<time>, the time rounded down to the second)."""
    root = tmp_path / "data"
    exp_dir = root / run_dir.name
    shutil.copytree(run_dir, exp_dir)
    run = ex.Experiment.open(exp_dir, require_config=False).run
    start = dt.datetime.fromtimestamp(np.floor(run.t0_wall) - 1.0)
    name = f"VID_{start:%Y%m%d_%H%M%S}.mp4"
    _write_video(exp_dir / ex.VIDEOS_NAME / name)
    return root, exp_dir, name


def test_config_and_set_video_sync(tmp_path):
    path = tmp_path / ex.CONFIG_NAME
    path.write_text(
        "# top comment\n"
        "videos:   # in videos/\n"
        "  - file: a.mp4\n"
        "    offset_s: 1.5     # draft\n"
        "    synced: false\n"
        "\n"
        "  - file: b[1].mp4\n"
        "    offset_s: 2.0\n"
        "\n"
        "processing: {phase_deg: 20, calibration: cal.npz}\n"
        "drawing: {legs: [[1, 2], [4, 3]], tip: up, labels: all}\n"
    )
    cfg = ex.load_config(path)
    assert [v.file for v in cfg.videos] == ["a.mp4", "b[1].mp4"] and cfg.videos[1].synced is False
    assert cfg.processing.phase_deg == 20 and cfg.processing.calibration == (tmp_path / "cal.npz").resolve()
    assert cfg.drawing.legs == ((1, 2), (4, 3)) and cfg.drawing.labels == "all" and cfg.clips.fps == 30.0

    ex.set_video_sync(path, "a.mp4", 1.23456)
    ex.set_video_sync(path, "b[1].mp4", -0.5)  # No synced key: added to its entry
    text = path.read_text()
    assert "# top comment" in text and "offset_s: 1.235     # draft" in text
    cfg = ex.load_config(path)
    assert cfg.videos[0].offset_s == pytest.approx(1.235) and cfg.videos[0].synced is True
    assert cfg.videos[1].offset_s == -0.5 and cfg.videos[1].synced is True and cfg.processing.phase_deg == 20
    with pytest.raises(ValueError, match="no video"):
        ex.set_video_sync(path, "c.mp4", 0.0)

    path.write_text("clips: {fsp: 30}\n")
    with pytest.raises(ValueError, match="unknown keys"):
        ex.load_config(path)
    path.write_text("videos:\n  - {offset_s: 1}\n")
    with pytest.raises(ValueError, match="needs a file"):
        ex.load_config(path)


def test_shared_settings(tmp_path):
    root = tmp_path / "data"
    exp_dir = root / "20261130-120000"
    exp_dir.mkdir(parents=True)
    (root / ex.CONFIG_NAME).write_text("processing: {threshold: 0.6, phase_deg: 20, calibration: cals/x.npz}\n"
                                       "clips: {fps: 25}\n")
    assert ex.load_settings(exp_dir).processing.threshold == 0.6  # No file of its own: the shared settings
    (exp_dir / ex.CONFIG_NAME).write_text("videos:\n  - {file: a.mp4, offset_s: 1.0}\nprocessing: {threshold: 0.7}\n")
    cfg = ex.load_settings(exp_dir)
    assert cfg.processing.threshold == 0.7 and cfg.processing.phase_deg == 20  # Only the keys it gives
    assert cfg.processing.calibration == (root / "cals" / "x.npz").resolve()  # From the shared file's folder
    assert cfg.clips.fps == 25 and cfg.clips.pad_before_s == 0.5 and [v.file for v in cfg.videos] == ["a.mp4"]
    (root / ex.CONFIG_NAME).write_text("videos: []\n")
    with pytest.raises(ValueError, match="unknown"):  # The videos are each experiment's
        ex.load_settings(exp_dir)


def test_find_experiments(experiment, monkeypatch):
    root, exp_dir, _ = experiment
    monkeypatch.setenv("GRIPPER_DATA_DIR", str(root))
    assert ex.data_dir() == root and ex.list_experiments(root) == [exp_dir]
    assert ex.find_experiments([exp_dir.name], root) == [exp_dir.resolve()]
    with pytest.raises(FileNotFoundError):
        ex.find_experiments(["nope"], root)


def test_init_and_process(experiment, capsys):
    root, exp_dir, name = experiment
    args = ["--data-dir", str(root), exp_dir.name]
    pv.main(["--init", *args])
    exp = ex.Experiment.open(exp_dir)
    run = exp.run
    draft = np.floor(run.t0_wall) - 1.0 - run.t0_wall
    assert [v.file for v in exp.config.videos] == [name]
    assert exp.config.videos[0].offset_s == pytest.approx(draft, abs=1e-3) and not exp.config.videos[0].synced
    assert exp.config.drawing.legs == (tuple(range(1, 11)), tuple(range(29, 19, -1)))  # gripper_29, palm -> tip
    shared = root / ex.CONFIG_NAME  # The settings: in the shared file, not in the experiment's
    assert "legs: [[1, 2" in shared.read_text() and "\nprocessing:" not in exp.config_path.read_text()
    pv.main(["--init", *args])
    assert "exists" in capsys.readouterr().out  # Not written again without --force
    exp.config_path.write_text("sync: {old_key: 1}\n")  # Broken: --force writes it again anyway
    pv.main(["--init", "--force", *args])
    assert "Wrote" in capsys.readouterr().out and ex.Experiment.open(exp_dir).config.videos[0].file == name

    # A known offset: run time = video time - 1 (the video starts 1 s before the run)
    ex.set_video_sync(exp.config_path, name, -1.0)
    pv.main(args)
    out = capsys.readouterr().out
    assert "grasp_00" in out and "extracted 135 frames" in out and "made (135 frames)" in out
    clip = exp_dir / "processing" / "videos" / "grasp_00.mp4"
    info = json.loads(clip.with_suffix(".json").read_text())
    assert info["run_start_s"] == pytest.approx(1.5) and info["frames"] == 135 and info["synced"] is True
    found = _indices(clip)
    assert len(found) == 135
    # Clip frame k is at run 1.5 + k / 30 s, video 2.5 + k / 30 s: the video's frame floor(20 (2.5 + k / 30))
    assert found == [int(np.floor(VIDEO_FPS * (2.5 + k / 30) + 1e-6)) for k in range(135)]

    assert "threshold: 0.5" in (exp_dir / "processing" / "settings.yaml").read_text()  # The settings in effect
    side = exp_dir / "processing" / "side_by_side" / "grasp_00.mp4"
    capture = cv2.VideoCapture(str(side))
    assert int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT)) == 960
    assert int(capture.get(cv2.CAP_PROP_FRAME_WIDTH)) == 1280 + 720  # 64 x 48 scaled to 960 high, the panel
    assert (exp_dir / "processing" / "processed.npz").exists()
    rows = (exp_dir / "processing" / "grasps.csv").read_text().splitlines()
    assert len(rows) == 2 and rows[1].startswith("grasp_00,0,") and "side_by_side/grasp_00.mp4" in rows[1]

    pv.main(args)  # Nothing changed: skipped
    out = capsys.readouterr().out
    assert "clip: up to date; side by side: up to date" in out
    ex.set_video_sync(exp.config_path, name, -1.1)  # A new offset: both made again
    pv.main([*args, "--steps", "extract"])
    assert "extracted" in capsys.readouterr().out
    pv.main(args)
    assert "clip: up to date; side by side: made" in capsys.readouterr().out
    pv.main([*args, "--force", "--grasps", "0"])
    assert "extracted" in capsys.readouterr().out

    shared.write_text(shared.read_text().replace("panel_width: 720", "panel_width: 400"))  # Shared: made again
    pv.main(args)
    assert "clip: up to date; side by side: made" in capsys.readouterr().out
    capture = cv2.VideoCapture(str(side))
    assert int(capture.get(cv2.CAP_PROP_FRAME_WIDTH)) == 1280 + 400

    pv.main(["--data-dir", str(root)])  # The status
    assert f"{exp_dir.name}: 1 videos (1 present, 1 synced), 1 clips, 1 side-by-side" in capsys.readouterr().out


def test_video_for_needs_the_grasp(experiment):
    root, exp_dir, name = experiment
    exp_dir.joinpath(ex.CONFIG_NAME).write_text(f"videos:\n  - file: {name}\n    offset_s: 4.0\n")
    exp = ex.Experiment.open(exp_dir)
    grasp = exp.grasps()[0]  # Closing 3.4 s, opening 5.1 s: the video starts at 4.0 s
    assert exp.video_for(grasp) is None
    exp_dir.joinpath(ex.CONFIG_NAME).write_text(f"videos:\n  - file: {name}\n    offset_s: 3.0\n")
    exp = ex.Experiment.open(exp_dir)
    assert exp.video_for(grasp).file == name  # Not all of the pads, but the grasp
    assert "extracted" in pv.extract_clip(exp, grasp)
    info = json.loads((exp.out / "videos" / "grasp_00.json").read_text())
    assert info["run_start_s"] == pytest.approx(3.0)


def test_gripper_panel():
    panel = GripperPanel(500, 800, [(1, 2, 3), (6, 5, 4)], threshold=0.3, max_amplitude=1.0)
    image = panel.render({2: 1.0, 5: 0.1}, ["title", "line"])
    assert image.shape == (800, 500, 3) and image.dtype == np.uint8
    centers = panel.hole_centers()
    bgr = lambda h: image[int(round(centers[h][1])), int(round(centers[h][0]))]  # noqa: E731
    assert tuple(bgr(2)[::-1]) == pytest.approx(amplitude_color(1.0, 1.0), abs=2)  # The top of the paper's map
    assert amplitude_color(1.0, 1.0) == (70, 53, 58) and amplitude_color(0.0, 1.0) == (254, 251, 233)
    assert tuple(bgr(1)[::-1]) == pytest.approx(amplitude_color(0.0, 1.0), abs=2)
    assert centers[1][0] < centers[6][0] and centers[1][1] < centers[3][1]  # The first leg left; the tip down
    assert abs(centers[1][1] - centers[6][1]) < 1  # The palm ends level
    again = panel.render({}, [])  # Each frame from the same background: nothing left from the last one
    assert tuple(again[int(round(centers[2][1])), int(round(centers[2][0]))][::-1]) == pytest.approx((254, 251, 233), abs=2)
    panel.close()
    from gripper_drawing import Trace

    t = np.linspace(0, 10, 50)
    traced = GripperPanel(500, 800, [(1, 2, 3), (6, 5, 4)], 0.3, 1.0, header_lines=5,
                          trace=Trace(t, [(2, np.sin(t) ** 2)], [(1.0, 4.0, "Closing"), (4.0, 6.0, "Holding")]))
    a, b = traced.render({}, ["a"] * 5, 2.0), traced.render({}, ["a"] * 5, 8.0)
    assert a.shape == (800, 500, 3) and (a != b).any()  # The cursor moved
    assert traced.hole_centers()[3][1] < 0.6 * 800  # The drawing over the trace
    traced.close()
    up = GripperPanel(500, 800, [(1, 2, 3), (6, 5, 4)], 0.3, 1.0, tip="up", tip_holes=(7, 8), labels="all")
    centers = up.hole_centers()
    assert centers[1][1] > centers[3][1] and set(centers) == {1, 2, 3, 4, 5, 6, 7, 8}
    up.close()


def test_panel_step(experiment, capsys):
    root, exp_dir, name = experiment
    args = ["--data-dir", str(root), exp_dir.name]
    pv.main(["--init", *args])
    pv.main([*args, "--steps", "panel"])  # No video needed
    assert "panel: made" in capsys.readouterr().out
    out = exp_dir / "processing" / "panel" / "grasp_00.mp4"
    capture = cv2.VideoCapture(str(out))
    assert int(capture.get(cv2.CAP_PROP_FRAME_WIDTH)) == 720 and int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT)) == 960
    assert int(capture.get(cv2.CAP_PROP_FRAME_COUNT)) == 135 and out.with_suffix(".png").exists()
    pv.main([*args, "--steps", "panel"])
    assert "panel: up to date" in capsys.readouterr().out
    exp = ex.Experiment.open(exp_dir)
    grasp, processed = exp.grasps()[0], exp.processed()
    trace = pv.grasp_trace(grasp, processed, 0.5)
    assert {h for h, _ in trace.series} == {5, 25}  # The holes pressed (no t_closed here: their maximum)
    assert trace.t[0] == pytest.approx(-0.5, abs=0.06) and trace.spans == []  # No t_closed: no phases
    shared = root / ex.CONFIG_NAME
    shared.write_text(shared.read_text().replace("text: demo", "text: debug").replace("trace: false", "trace: true"))
    pv.main([*args, "--steps", "panel"])  # The settings changed: made again
    assert "panel: made" in capsys.readouterr().out
    assert pv._position({"lateral": -0.025, "depth": 0.03}) == "$-$25 mm offset, 30 mm depth"
    assert pv._position({"lateral": 0.025, "depth": 0.07}) == "+25 mm offset, 70 mm depth"


def test_references():
    t = np.arange(0, 10, 0.02)
    z = 0.3 - 0.02 * np.clip(t - 2.0, 0.0, 3.0)  # Down at 20 mm/s from 2.0 s to 5.0 s
    run = SimpleNamespace(events=[(1.9, "grasp_down", ""), (6.0, "grasp_down", "")], position_t=t,
                          position=np.stack([0 * t, 0 * t, z], axis=1))
    grasps = [ex.Grasp("grasp_00", {"t_start": 1.0, "t_end": 5.0}, 0.5, 5.5),
              ex.Grasp("grasp_01", {"t_start": 5.5, "t_end": 9.0}, 5.0, 9.5)]
    exp = SimpleNamespace(run=run, grasps=lambda: grasps)
    refs = dict(sv.references(exp, motion_mm=1.0))
    assert refs["grasp_00"] == pytest.approx(2.06, abs=0.021)  # 1 mm at 20 mm/s after 2.0 s
    assert refs["grasp_01"] == 6.0  # Not going down: the event's time


def test_sync_tool(experiment, monkeypatch):
    root, exp_dir, name = experiment
    exp_dir.joinpath(ex.CONFIG_NAME).write_text(f"videos:\n  - file: {name}   # the phone\n    offset_s: -0.8\n"
                                                "    synced: false\n")
    exp = ex.Experiment.open(exp_dir)
    tool = sv.SyncTool(exp, name)
    assert len(tool.times) == 200 and tool.times[1] == pytest.approx(1 / VIDEO_FPS)
    tool.refs = [("grasp_00", 3.0), ("grasp_01", 5.0)]
    assert tool.goto_grasp(1) == "grasp_00" and tool.video_s == pytest.approx(3.8)  # With the draft
    tool.step(-4)  # The arm seen moving 4 frames earlier: offset -0.6
    assert tool.mark() == ("grasp_00", pytest.approx(-0.6))
    assert tool.offset == pytest.approx(-0.6) and tool.goto_grasp(1) == "grasp_01"
    assert tool.video_s == pytest.approx(5.6)
    tool.step(-2)
    tool.mark()
    assert tool.offset == pytest.approx(-0.55) and tool.spread == pytest.approx(0.1)
    assert tool.unmark() == "grasp_01" and tool.offset == pytest.approx(-0.6)
    tool.manual = tool.frame_dt
    out = tool.write()
    cfg = ex.load_config(exp.config_path)
    assert cfg.videos[0].offset_s == pytest.approx(-0.55) and cfg.videos[0].synced
    assert "# the phone" in exp.config_path.read_text()
    marks = json.loads(out.read_text())
    assert marks["draft_offset_s"] == -0.8 and list(marks["marks"]) == ["grasp_00"]

    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    pytest.importorskip("pyqtgraph")
    from pyqtgraph.Qt import QtCore

    window = sv.SyncWindow(tool)
    key = lambda k, mod=QtCore.Qt.KeyboardModifier.NoModifier: SimpleNamespace(key=lambda: k, modifiers=lambda: mod)  # noqa: E731
    k0 = tool.k
    window.on_key(key(QtCore.Qt.Key.Key_Right))
    assert tool.k == k0 + 1 and window.image.image is not None
    window.on_key(key(QtCore.Qt.Key.Key_Left, QtCore.Qt.KeyboardModifier.ShiftModifier))
    assert tool.k == k0 + 1 - 20
    window.on_key(key(QtCore.Qt.Key.Key_Home))
    window.on_key(key(QtCore.Qt.Key.Key_N))
    assert tool.k == int(round((3.0 - tool.offset) * VIDEO_FPS))
    frame = window.frame(150)  # After a seek: the frame of that time
    assert frame_index(frame) == 150
