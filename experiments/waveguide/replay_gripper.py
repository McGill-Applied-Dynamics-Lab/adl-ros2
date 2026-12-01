"""Offline processing of a gripper demo run: the nonneg fit of its recorded raw frames, with any calibration and
parameters, as a heatmap next to the gripper, the grasps and the video.

The run's raw frames do not depend on the calibration nor on the processing used live, so they can be processed
again with other settings (pywg.online.OnlineEstimator, the same fit as `wg live --processing pc`). The background
of each part of the run comes from the run itself (`processing.background`):
- "quiet" (default): the mean of the frames of each quiet window (the blind demo waits `quiet_s` above each grasp,
  gripper open, and at the start), used from that window until the next one; `quiet_skip_s` of each window is left
  out (the arm settling);
- "recorded": the backgrounds the demo recorded (sensor/background, the PC ones if any);
- "start": the first quiet window (else the first frames) for the whole run.

Settings: a YAML file (`--config`, see configs/replay.yaml) with the sections `processing`, `video` and `export`
(fields of `ProcessingConfig`, `VideoConfig`, `ExportConfig`; relative paths from the file's folder), then the
command line options. Results go to <run>/replay/ (`processed.npz`: t [s from the run start], amplitudes, explained,
hole_ids; `settings.yaml`).

Phone video: give its path and one event seen in both, `video.video_s` (its time in the video) and `video.run_s`
(its time in the run, s from the start; "tap": the largest change of the raw frames in the first `tap_search_s`, a
tap on the waveguide at the start, on camera). The grasps (`t_close`, gripper width) check the sync. If OpenCV
cannot read the video (some phone HEVC files), convert it: `ffmpeg -i in.mov -c:v libx264 -crf 18 out.mp4`.

    python experiments/waveguide/replay_gripper.py RUN_DIR                         # the viewer, run defaults
    python experiments/waveguide/replay_gripper.py RUN_DIR --config experiments/waveguide/configs/replay.yaml
    python experiments/waveguide/replay_gripper.py RUN_DIR --config ... --export grasps.mp4 --no-show
    python experiments/waveguide/replay_gripper.py RUN_DIR --phase-deg 20 --save overview.png --no-show

Viewer keys: Space play/pause, Left/Right one frame (Shift: 1 s), Home/End, R reload the config and process again,
Q quit. Click or drag in the plots to move the cursor.
"""

import argparse
import json
import time
from dataclasses import asdict, dataclass, field, fields, replace
from pathlib import Path

import numpy as np
from holes import HoleGroup, HoleLayout, layout_for

BACKGROUNDS = ("quiet", "recorded", "start")
TOUCH, QUIET_COLOR, GRASP_COLOR = "#D55E00", (120, 120, 120, 50), (213, 94, 0, 40)


# --- Settings
@dataclass(frozen=True)
class ProcessingConfig:
    calibration: Path | None = None  # None: the run's copy (calibration_1.npz)
    phase_deg: float = 30.0  # nonneg phase tolerance (deg)
    threshold: float = 0.5  # covered above this amplitude (1 = a calibration press)
    average: int = 1  # Frames averaged per result
    background: str = "quiet"  # "quiet", "recorded" or "start" (see the module docstring)
    quiet_skip_s: float = 0.2  # The start of each quiet window, left out of its background
    max_amplitude: float = 1.5  # Top of the colour scale

    def __post_init__(self):
        if self.background not in BACKGROUNDS:
            raise ValueError(f"processing.background must be one of {BACKGROUNDS}, not {self.background!r}")
        if self.average < 1:
            raise ValueError("processing.average must be at least 1")


@dataclass(frozen=True)
class VideoConfig:
    path: Path | None = None  # The video (phone, ...); None: no video
    video_s: float | None = None  # Time of the sync event in the video [s]
    run_s: float | str | None = "tap"  # Its time in the run [s from the start], or "tap" (found in the raw frames)
    tap_search_s: float = 30.0  # "tap": searched in the first seconds of the run
    offset_s: float | None = None  # Or directly: run time = video time + offset_s (wins over video_s / run_s)


@dataclass(frozen=True)
class ExportConfig:
    fps: float = 15.0  # Frames per second of the exported video
    start_s: float | None = None  # Part of the run exported [s from the start]; None: from the start / to the end
    end_s: float | None = None
    width: int = 1600  # Size of the exported video [px]
    height: int = 900
    window_s: float = 10.0  # Time shown in the plots, 3/4 before the cursor and 1/4 after


@dataclass(frozen=True)
class ReplaySettings:
    processing: ProcessingConfig = ProcessingConfig()
    video: VideoConfig = VideoConfig()
    export: ExportConfig = ExportConfig()


def load_replay_settings(path=None, base: ReplaySettings = ReplaySettings()) -> ReplaySettings:
    """`base` updated with the YAML file at `path` (sections `processing`, `video`, `export`)."""
    from pywg import config

    if path is None:
        return base
    data = config.load(path)
    config.check_sections(data, [f.name for f in fields(base)], path)
    values = {}
    for f in fields(base):
        section = dict(data.get(f.name) or {})
        for key in ("calibration", "path"):  # Paths, from the file's folder
            if section.get(key) is not None:
                section[key] = config.resolve_path(section[key], path)
        values[f.name] = config.update(getattr(base, f.name), section, f"{path}: {f.name}")
    return replace(base, **values)


# --- The run
@dataclass
class RunData:
    """What the processing needs from a run; times in s from the run start (the first raw frame)."""

    run_dir: Path
    t0: float  # CLOCK_MONOTONIC of the run start [s]
    t: np.ndarray  # (n,) raw frame times
    frames: np.ndarray  # (n, samples) raw frames
    quiet: list  # [(start, end)] quiet windows
    backgrounds: list  # [(t, frame, source)] backgrounds recorded during the run
    trials: list  # grasp/trial samples, their times made relative ("t_*" fields, t_quiet)
    events: list  # [(t, phase, message)]
    width_t: np.ndarray  # Gripper width samples
    width: np.ndarray  # [m]
    layout: dict | None = None  # The hole layout the run recorded (holes.HoleLayout.as_dict), if any
    t0_wall: float | None = None  # Wall time (s since the epoch) of the run start
    position_t: np.ndarray = field(default_factory=lambda: np.empty(0))  # End-effector position samples
    position: np.ndarray = field(default_factory=lambda: np.empty((0, 3)))  # (n, 3) measured, base frame [m]

    @property
    def duration(self) -> float:
        return float(self.t[-1]) if len(self.t) else 0.0


def load_gripper_run(run_dir) -> RunData:
    """A run of wg_gripper_demo_blind.py or wg_gripper_demo.py (it must have raw frames: sensor/raw_frame)."""
    from plot_run import load_run, stack

    run_dir = Path(run_dir).expanduser()
    run = load_run(run_dir)
    raw = sorted(run.get("sensor/raw_frame", []), key=lambda s: s["index"])
    if not raw:
        raise ValueError(f"{run_dir}: no raw frames (sensor/raw_frame): not a run of the gripper demos")
    t_mono = stack(raw, "t_mono")
    t0 = float(t_mono[0])
    frames = np.array([s["frame"] for s in raw], dtype=np.uint16)

    events, quiet = [], []
    for s in run.get("robot/event", []):
        t = s["t_mono"] - t0
        events.append((t, s.get("phase", s.get("state", "")), s.get("message", "")))
        if s.get("phase") == "quiet_end":
            data = json.loads(s.get("data") or "{}")
            if data.get("t_start") is not None:
                quiet.append((data["t_start"] - t0, data["t_end"] - t0))
    backgrounds = [
        (s["t_mono"] - t0, np.asarray(s["frame"], dtype=float), s.get("source", "teensy"))
        for s in run.get("sensor/background", [])
        if s.get("frame") is not None
    ]
    trials = []
    for s in run.get("grasp/trial", []):
        trial = dict(s)
        for key, value in s.items():
            if key.startswith("t_") and isinstance(value, (int, float)):
                trial[key] = value - t0
        if isinstance(s.get("t_quiet"), list):
            trial["t_quiet"] = [v - t0 for v in s["t_quiet"]]
        trials.append(trial)
    state = [s for s in run.get("robot/state", []) if s.get("gripper_width") is not None]
    width_t = stack(state, "t_mono") - t0 if state else np.empty(0)
    width = stack(state, "gripper_width") if state else np.empty(0)
    moving = [s for s in run.get("robot/state", []) if s.get("position") is not None]
    position_t = stack(moving, "t_mono") - t0 if moving else np.empty(0)
    position = np.array([s["position"] for s in moving], dtype=float).reshape(-1, 3)
    layout = None
    metadata = run_dir / "metadata.json"
    if metadata.exists():
        layout = json.loads(metadata.read_text()).get("layout")
    return RunData(
        run_dir, t0, t_mono - t0, frames, sorted(quiet), backgrounds, trials, events, width_t, width, layout,
        float(raw[0]["ts"]) if "ts" in raw[0] else None, position_t, position,
    )


def run_layout(run: RunData, hole_ids) -> HoleLayout:
    """The run's hole layout (recorded in its metadata), else the one matching the calibration's holes."""
    if run.layout:
        groups = tuple(HoleGroup(g["name"], tuple(g["holes"]), g["role"]) for g in run.layout["groups"])
        return HoleLayout(run.layout.get("name", "recorded"), groups)
    return layout_for("auto", hole_ids)


# --- Processing
@dataclass
class Processed:
    t: np.ndarray  # (m,) result times [s from the run start] (the last of the averaged frames)
    amplitudes: np.ndarray  # (m, holes)
    explained: np.ndarray  # (m,)
    hole_ids: list
    segments: list  # [(from t, label)] of the backgrounds used
    groups: list = field(default_factory=list)  # (name, holes, colour) of the hole groups (holes.HoleLayout)

    def covered(self, k: int, threshold: float) -> list:
        return [h for h, a in zip(self.hole_ids, self.amplitudes[k]) if a > threshold]

    def at(self, t: float) -> int | None:
        """Index of the latest result at or before `t` (None before the first)."""
        k = int(np.searchsorted(self.t, t, side="right")) - 1
        return None if k < 0 else k


def background_segments(run: RunData, cfg: ProcessingConfig) -> list:
    """[(from t, background frame, label)], in time order (see the module docstring)."""
    def window_mean(a, b):
        keep = (run.t >= a + cfg.quiet_skip_s) & (run.t <= b)
        if not keep.any():
            keep = (run.t >= a) & (run.t <= b)
        return run.frames[keep].mean(axis=0) if keep.any() else None

    quiet = [(a, window_mean(a, b), f"quiet {a:.1f}-{b:.1f} s") for a, b in run.quiet]
    quiet = [q for q in quiet if q[1] is not None]
    if cfg.background == "quiet" and quiet:
        return quiet
    if cfg.background == "recorded" and run.backgrounds:
        pc = [b for b in run.backgrounds if b[2] == "pc"]
        return [(t, frame, f"recorded ({source}) {t:.1f} s") for t, frame, source in (pc or run.backgrounds)]
    if quiet:  # "start", or the mode asked for is not in this run
        return [(0.0, quiet[0][1], quiet[0][2])]
    n = min(10, len(run.frames))
    return [(0.0, run.frames[:n].mean(axis=0), f"first {n} frames")]


def process(run: RunData, cal: dict, cfg: ProcessingConfig) -> Processed:
    """The nonneg fit of every frame (or `average` frames) against its background."""
    from pywg.online import OnlineEstimator

    segments = background_segments(run, cfg)
    starts = np.array([s[0] for s in segments])
    est = OnlineEstimator(cal, phase_deg=cfg.phase_deg, threshold=cfg.threshold, average=cfg.average)
    t, amplitudes, explained, current = [], [], [], None
    for ti, frame in zip(run.t, run.frames):
        k = max(int(np.searchsorted(starts, ti, side="right")) - 1, 0)
        if k != current:
            est.set_background(segments[k][1])  # Also starts a new average
            current = k
        result = est.feed(frame)
        if result is not None:
            t.append(ti)
            amplitudes.append(result["amplitudes"])
            explained.append(result["explained"])
    holes = len(est.hole_ids)
    return Processed(
        np.asarray(t), np.asarray(amplitudes).reshape(-1, holes), np.asarray(explained), list(est.hole_ids),
        [(s[0], s[2]) for s in segments], run_layout(run, est.hole_ids).plot_groups(),
    )


def find_tap(run: RunData, search_s: float = 30.0, skip_s: float = 1.0) -> float:
    """Run time [s] of the largest change of the raw frames (after `skip_s`, in the first `search_s`) from the first
    second's median: a tap on the waveguide, to sync a video."""
    from pywg.processing import SEARCH_START, ema

    reference = np.median(run.frames[run.t < skip_s] if (run.t < skip_s).any() else run.frames[:5], axis=0)
    candidates = np.flatnonzero((run.t >= skip_s) & (run.t <= search_s))
    if len(candidates) == 0:
        raise ValueError("No frame to look for the tap in")
    change = [ema(np.abs(run.frames[i].astype(float) - reference))[SEARCH_START:].max() for i in candidates]
    return float(run.t[candidates[int(np.argmax(change))]])


def video_offset(run: RunData, cfg: VideoConfig) -> float:
    """Run time = video time + offset [s]."""
    if cfg.offset_s is not None:
        return float(cfg.offset_s)
    if cfg.video_s is None:
        return 0.0
    run_s = find_tap(run, cfg.tap_search_s) if cfg.run_s in (None, "tap") else float(cfg.run_s)
    return run_s - float(cfg.video_s)


def load_calibration(run: RunData, cfg: ProcessingConfig) -> dict:
    import pywg

    path = cfg.calibration or run.run_dir / "calibration_1.npz"
    if not Path(path).exists():
        raise FileNotFoundError(f"No calibration at {path} (processing.calibration)")
    return pywg.load_calibration(path)


def save_processed(out_dir: Path, processed: Processed, settings: ReplaySettings) -> None:
    from pywg import config

    out_dir.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        out_dir / "processed.npz", t=processed.t, amplitudes=processed.amplitudes, explained=processed.explained,
        hole_ids=np.asarray(processed.hole_ids), segments=json.dumps(processed.segments),
    )
    (out_dir / "settings.yaml").write_text(config.dump(asdict(settings)))


# --- Video
class Video:
    """Frames of a video file by time (OpenCV): `frame_at(video_s)` (RGB, or None outside the video)."""

    def __init__(self, path):
        import cv2

        self.cv2, self.capture = cv2, cv2.VideoCapture(str(path))
        if not self.capture.isOpened():
            raise RuntimeError(f"Cannot read {path} (convert it: ffmpeg -i in -c:v libx264 -crf 18 out.mp4)")
        self.fps = self.capture.get(cv2.CAP_PROP_FPS) or 30.0
        self.n = int(self.capture.get(cv2.CAP_PROP_FRAME_COUNT))
        self._index, self._frame = -1, None

    def frame_at(self, video_s: float):
        index = int(round(video_s * self.fps))
        if index < 0 or (self.n and index >= self.n):
            return None
        if index != self._index:
            if index != self._index + 1:  # A jump: seek (else the next frame, read in order)
                self.capture.set(self.cv2.CAP_PROP_POS_FRAMES, index)
            ok, frame = self.capture.read()
            if not ok:
                return None
            self._index, self._frame = index, frame[..., ::-1]
        return self._frame


# --- Figures
def _spans(run: RunData):
    """[(start, end, kind)] of the quiet windows and the grasps (from the closing to the opening)."""
    spans = [(a, b, "quiet") for a, b in run.quiet]
    for trial in run.trials:
        start, end = trial.get("t_close", trial.get("contact_t_mono")), trial.get("t_open", trial.get("t_end"))
        if isinstance(start, (int, float)) and isinstance(end, (int, float)):
            spans.append((start, end, "grasp"))
    return spans


def save_overview(path, run: RunData, processed: Processed, cfg: ProcessingConfig, title: str = "") -> None:
    """A figure of the whole run: heatmap, gripper width with the quiet windows and grasps."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, (ax_map, ax_width) = plt.subplots(2, 1, figsize=(14, 7), sharex=True, gridspec_kw=dict(height_ratios=[3, 1]))
    _draw_heatmap(ax_map, processed, cfg)
    _draw_width(ax_width, run)
    ax_map.set_title(title or f"{run.run_dir.name}: phase {cfg.phase_deg:g} deg, threshold {cfg.threshold:g}, "
                     f"average {cfg.average}, background {cfg.background}")
    fig.subplots_adjust(left=0.06, right=0.92, top=0.94, bottom=0.08, hspace=0.08)  # Room for the colour bar
    fig.savefig(path, dpi=120)
    plt.close(fig)


def _draw_heatmap(ax, processed: Processed, cfg: ProcessingConfig):
    from matplotlib.colors import LinearSegmentedColormap

    cmap = LinearSegmentedColormap.from_list("wg", ["#FFFFFF", "#E69F00", TOUCH])
    t = processed.t if len(processed.t) else np.array([0.0, 1.0])
    image = ax.imshow(
        processed.amplitudes.T if len(processed.t) else np.zeros((len(processed.hole_ids), 1)),
        aspect="auto", origin="lower", cmap=cmap, vmin=0, vmax=cfg.max_amplitude, interpolation="nearest",
        extent=(t[0], t[-1], 0.5, len(processed.hole_ids) + 0.5),
    )
    for _, holes, _ in processed.groups[:-1]:  # Lines between the groups (of the calibration's holes)
        if max(holes) not in processed.hole_ids:
            continue
        ax.axhline(processed.hole_ids.index(max(holes)) + 1.5, color="#8C8C8C", lw=0.8)
    ax.set_ylabel("Hole")
    # In an inset outside the axes: the heatmap keeps the width of the plots below it, so their times line up
    ax.figure.colorbar(image, cax=ax.inset_axes([1.01, 0.0, 0.012, 1.0]), label="Amplitude")
    return image


def _draw_width(ax, run: RunData):
    for a, b, kind in _spans(run):
        ax.axvspan(a, b, color="#BBBBBB" if kind == "quiet" else "#F4C7A8", alpha=0.6, lw=0)
    if len(run.width):
        ax.plot(run.width_t, run.width * 1e3, color="#0072B2", lw=1.5)
    ax.set_ylabel("Gripper (mm)")
    ax.set_xlabel("Time from the run start (s)")
    ax.grid(alpha=0.3)


def export_video(path, run: RunData, processed: Processed, settings: ReplaySettings, video: "Video | None",
                 offset: float) -> int:
    """The heatmap with a moving cursor, the amplitude bars and (if any) the video, as an mp4; returns the frames
    written."""
    import cv2
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    cfg, ex = settings.processing, settings.export
    start = ex.start_s if ex.start_s is not None else 0.0
    end = ex.end_s if ex.end_s is not None else run.duration
    dpi = 100
    fig = plt.figure(figsize=(ex.width / dpi, ex.height / dpi), dpi=dpi)
    grid = fig.add_gridspec(3, 2 if video else 1, height_ratios=[3, 1, 1.4], width_ratios=[1.1, 1] if video else [1])
    ax_map, ax_width, ax_bars = (fig.add_subplot(grid[k, -1]) for k in range(3))
    _draw_heatmap(ax_map, processed, cfg)
    _draw_width(ax_width, run)
    ax_width.sharex(ax_map)
    cursors = [ax.axvline(start, color=TOUCH, lw=1.5) for ax in (ax_map, ax_width)]
    x = np.arange(len(processed.hole_ids))
    bars = ax_bars.bar(x, np.zeros(len(x)), color="#8C8C8C")
    ax_bars.axhline(cfg.threshold, color=TOUCH, ls="--", lw=1)
    ax_bars.set_ylim(0, cfg.max_amplitude)
    ax_bars.set_xticks(x[::5], [str(h) for h in processed.hole_ids[::5]])
    ax_bars.set_xlabel("Hole")
    ax_bars.set_ylabel("Amplitude")
    color_of = {h: c for _, holes, c in processed.groups for h in holes}
    if video:
        ax_video = fig.add_subplot(grid[:, 0])
        ax_video.axis("off")
        shown = ax_video.imshow(np.zeros((10, 10, 3), dtype=np.uint8))
    title = fig.suptitle("")
    fig.subplots_adjust(left=0.05, right=0.93, top=0.93, bottom=0.08, hspace=0.35, wspace=0.12)

    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), ex.fps, (ex.width, ex.height))
    n = 0
    try:
        for t in np.arange(start, end, 1.0 / ex.fps):
            for cursor in cursors:
                cursor.set_xdata([t, t])
            k = processed.at(t)
            amplitudes = processed.amplitudes[k] if k is not None else np.zeros(len(x))
            for bar, hole, a in zip(bars, processed.hole_ids, amplitudes):
                bar.set_height(min(a, cfg.max_amplitude))
                bar.set_color(TOUCH if a > cfg.threshold else color_of.get(hole, "#8C8C8C"))
            covered = processed.covered(k, cfg.threshold) if k is not None else []
            title.set_text(f"t = {t:6.2f} s   covered {covered or '-'}")
            if video:
                frame = video.frame_at(t - offset)
                if frame is not None:
                    shown.set_data(frame)
                    shown.set_extent((0, frame.shape[1], frame.shape[0], 0))
            low = min(max(t - 0.75 * ex.window_s, 0.0), max(run.duration - ex.window_s, 0.0))
            ax_map.set_xlim(low, low + ex.window_s)  # Moves with the cursor, inside the run
            fig.canvas.draw()
            image = np.asarray(fig.canvas.buffer_rgba())[..., :3]
            writer.write(np.ascontiguousarray(image[..., ::-1]))
            n += 1
    finally:
        writer.release()
        plt.close(fig)
    return n


# --- Viewer
def view(run: RunData, settings_loader, video_path=None) -> None:
    """The interactive viewer (see the module docstring). `settings_loader()` returns (ReplaySettings, Processed,
    offset): called at the start and on R."""
    import signal

    import pyqtgraph as pg
    from pyqtgraph.Qt import QtCore

    pg.setConfigOptions(antialias=True, background="w", foreground="#222222")
    app = pg.mkQApp("Gripper replay")
    settings, processed, offset = settings_loader()
    video = Video(video_path or settings.video.path) if (video_path or settings.video.path) else None
    state = dict(t=0.0, playing=False, t_play=None, settings=settings, processed=processed, offset=offset)

    win = pg.GraphicsLayoutWidget(title=f"Gripper replay: {run.run_dir.name}")
    win.resize(1700 if video else 1100, 950)
    status = win.addLabel("", row=0, col=0, colspan=2 if video else 1, size="12pt")

    heat = win.addPlot(row=1, col=0)
    heat.setLabel("left", "Hole")
    image = pg.ImageItem(axisOrder="row-major")
    cmap = pg.ColorMap([0, 0.5, 1], [(255, 255, 255), (230, 159, 0), (213, 94, 0)])
    image.setLookupTable(cmap.getLookupTable(nPts=256))
    heat.addItem(image)
    width_plot = win.addPlot(row=2, col=0)
    width_plot.setLabel("left", "Gripper (mm)")
    width_plot.setLabel("bottom", "Time from the run start (s)")
    width_plot.setXLink(heat)
    for a, b, kind in _spans(run):
        width_plot.addItem(pg.LinearRegionItem((a, b), movable=False, brush=QUIET_COLOR if kind == "quiet" else GRASP_COLOR,
                                               pen=pg.mkPen(None)))
    if len(run.width):
        width_plot.plot(run.width_t, run.width * 1e3, pen=pg.mkPen("#0072B2", width=2))
    bars_plot = win.addPlot(row=3, col=0)
    bars_plot.setLabel("left", "Amplitude")
    bars_plot.setLabel("bottom", "Hole")
    bars = pg.BarGraphItem(x=np.arange(len(processed.hole_ids)), height=np.zeros(len(processed.hole_ids)), width=0.8)
    bars_plot.addItem(bars)
    bars_plot.getAxis("bottom").setTicks(
        [[(k, str(h)) for k, h in enumerate(processed.hole_ids) if h % 5 == 0 or k == 0]]
    )
    threshold_line = pg.InfiniteLine(angle=0, pen=pg.mkPen(TOUCH, style=QtCore.Qt.PenStyle.DashLine))
    bars_plot.addItem(threshold_line)
    color_of = {h: c for _, holes, c in processed.groups for h in holes}
    cursors = [pg.InfiniteLine(0.0, angle=90, movable=True, pen=pg.mkPen(TOUCH, width=2)) for _ in range(2)]
    heat.addItem(cursors[0])
    width_plot.addItem(cursors[1])
    if video:
        video_box = win.addViewBox(row=1, col=1, rowspan=3, lockAspect=True, invertY=True)
        video_image = pg.ImageItem(axisOrder="row-major")
        video_box.addItem(video_image)

    def show_processing():
        s, p = state["settings"], state["processed"]
        if len(p.t):
            image.setImage(p.amplitudes.T, levels=(0, s.processing.max_amplitude), autoLevels=False)
            image.setRect(QtCore.QRectF(p.t[0], 0.5, max(p.t[-1] - p.t[0], 1e-3), len(p.hole_ids)))
        heat.setYRange(0.5, len(p.hole_ids) + 0.5, padding=0)
        bars_plot.setYRange(0, s.processing.max_amplitude, padding=0)
        threshold_line.setPos(s.processing.threshold)

    def set_time(t, from_cursor=None):
        state["t"] = float(np.clip(t, 0.0, run.duration))
        for cursor in cursors:
            if cursor is not from_cursor:
                cursor.blockSignals(True)
                cursor.setValue(state["t"])
                cursor.blockSignals(False)
        refresh()

    def refresh():
        s, p, t = state["settings"], state["processed"], state["t"]
        k = p.at(t)
        amplitudes = p.amplitudes[k] if k is not None else np.zeros(len(p.hole_ids))
        brushes = [pg.mkBrush(TOUCH if a > s.processing.threshold else color_of.get(h, "#8C8C8C"))
                   for h, a in zip(p.hole_ids, amplitudes)]
        bars.setOpts(height=np.minimum(amplitudes, s.processing.max_amplitude), brushes=brushes)
        covered = p.covered(k, s.processing.threshold) if k is not None else []
        explained = f"{100 * p.explained[k]:.0f}%" if k is not None else "-"
        trial = next((tr for tr in run.trials if tr.get("t_start", np.inf) <= t <= tr.get("t_end", -np.inf)), None)
        if video:
            frame = video.frame_at(t - state["offset"])
            if frame is not None:
                video_image.setImage(frame, autoLevels=False, levels=(0, 255))
        p_cfg = s.processing
        status.setText(
            f"t {t:6.2f} s  |  {'grasp ' + str(trial.get('name')) if trial else ''}  covered {covered or '-'}  "
            f"explained {explained}  |  phase {p_cfg.phase_deg:g}, threshold {p_cfg.threshold:g}, average "
            f"{p_cfg.average}, background {p_cfg.background}  |  Space play, arrows, R reload, Q quit"
        )

    def reload():
        try:
            state["settings"], state["processed"], state["offset"] = settings_loader()
        except (OSError, ValueError) as e:
            print(f"Reload failed: {e}")
            return
        print("Processed again with the reloaded settings")
        show_processing()
        refresh()

    def on_key(event):
        key, Qt = event.key(), QtCore.Qt.Key
        step = 1.0 if event.modifiers() & QtCore.Qt.KeyboardModifier.ShiftModifier else 0.05
        if key == Qt.Key_Space:
            state["playing"], state["t_play"] = not state["playing"], None
        elif key == Qt.Key_Right:
            set_time(state["t"] + step)
        elif key == Qt.Key_Left:
            set_time(state["t"] - step)
        elif key == Qt.Key_Home:
            set_time(0.0)
        elif key == Qt.Key_End:
            set_time(run.duration)
        elif key == Qt.Key_R:
            reload()
        elif key == Qt.Key_Q:
            app.quit()

    def on_click(event):
        for plot in (heat, width_plot):
            if plot.sceneBoundingRect().contains(event.scenePos()):
                set_time(plot.vb.mapSceneToView(event.scenePos()).x())

    def tick():
        if not state["playing"]:
            return
        now = time.monotonic()
        if state["t_play"] is not None:
            set_time(state["t"] + now - state["t_play"])
        state["t_play"] = now
        if state["t"] >= run.duration:
            state["playing"] = False

    for cursor in cursors:
        cursor.sigPositionChanged.connect(lambda c: set_time(c.value(), from_cursor=c))
    win.scene().sigMouseClicked.connect(on_click)
    win.keyPressEvent = on_key
    show_processing()
    heat.setXRange(0, run.duration, padding=0.01)
    set_time(0.0)
    win.show()
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    timer = QtCore.QTimer()
    timer.timeout.connect(tick)
    app.aboutToQuit.connect(timer.stop)
    timer.start(33)
    app.exec()


# --- Command line
def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run_dir", type=Path, help="a run of the gripper demos (with sensor/raw_frame)")
    parser.add_argument("--config", type=Path, help="YAML settings (processing, video, export); options below win")
    parser.add_argument("--calibration", type=Path, help="calibration .npz (default: the run's copy)")
    parser.add_argument("--phase-deg", type=float)
    parser.add_argument("--threshold", type=float)
    parser.add_argument("--average", type=int)
    parser.add_argument("--background", choices=BACKGROUNDS)
    parser.add_argument("--video", type=Path, help="the video (phone, ...)")
    parser.add_argument("--video-s", type=float, help="time of the sync event in the video [s]")
    parser.add_argument("--run-s", help="its time in the run [s], or 'tap' (default)")
    parser.add_argument("--offset-s", type=float, help="run time = video time + this (instead of --video-s/--run-s)")
    parser.add_argument("--save", type=Path, help="save an overview figure (png)")
    parser.add_argument("--export", type=Path, help="export the heatmap (and the video) as an mp4")
    parser.add_argument("--start", type=float, help="--export from this time [s]")
    parser.add_argument("--end", type=float, help="--export to this time [s]")
    parser.add_argument("--out", type=Path, help="results folder (default: <run>/replay)")
    parser.add_argument("--no-show", action="store_true", help="no viewer")
    args = parser.parse_args()

    run = load_gripper_run(args.run_dir)
    print(f"{run.run_dir}: {len(run.t)} raw frames over {run.duration:.1f} s, {len(run.quiet)} quiet windows, "
          f"{len(run.trials)} grasps")

    def settings_loader():
        s = load_replay_settings(args.config)
        overrides = {k: v for k, v in dict(calibration=args.calibration, phase_deg=args.phase_deg,
                                            threshold=args.threshold, average=args.average,
                                            background=args.background).items() if v is not None}
        video = {k: v for k, v in dict(path=args.video, video_s=args.video_s, offset_s=args.offset_s).items()
                 if v is not None}
        if args.run_s is not None:
            video["run_s"] = args.run_s if args.run_s == "tap" else float(args.run_s)
        export = {k: v for k, v in dict(start_s=args.start, end_s=args.end).items() if v is not None}
        s = replace(s, processing=replace(s.processing, **overrides), video=replace(s.video, **video),
                    export=replace(s.export, **export))
        t0 = time.monotonic()
        processed = process(run, load_calibration(run, s.processing), s.processing)
        offset = video_offset(run, s.video) if s.video.path else 0.0
        print(f"Processed {len(processed.t)} results in {time.monotonic() - t0:.2f} s; backgrounds: "
              f"{len(processed.segments)} ({s.processing.background})" + (f"; video offset {offset:.2f} s" if s.video.path else ""))
        save_processed(args.out or run.run_dir / "replay", processed, s)
        return s, processed, offset

    settings, processed, offset = settings_loader()
    if args.save:
        save_overview(args.save, run, processed, settings.processing)
        print(f"Saved {args.save}")
    if args.export:
        video = Video(settings.video.path) if settings.video.path else None
        n = export_video(args.export, run, processed, settings, video, offset)
        print(f"Exported {n} frames to {args.export}")
    if not args.no_show:
        view(run, settings_loader)


if __name__ == "__main__":
    main()
