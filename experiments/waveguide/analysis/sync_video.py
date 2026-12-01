"""Sync a video of a blind gripper experiment by hand: step through it frame by frame, mark where the arm starts
going down for a grasp, and write the offset (run time = video time + offset_s) to processing.yaml.

The reference of each grasp is in the recording: the arm measured `sync.motion_mm` below where it was at the
`grasp_down` event (it starts slowly, so that is about when it is seen moving). On the right, the measured height
of the end effector and the gripper width around the cursor (the video frame's run time with the current offset),
with the grasps' references (dashed) and events: once the offset is right, the arm moves in the video when the
curves do.

    pixi run -e wg python experiments/waveguide/analysis/sync_video.py 20261130-191252             # its first unsynced video
    pixi run -e wg python experiments/waveguide/analysis/sync_video.py 20261130-183910 --video VID_20261130_184103.mp4

Keys: Left/Right a frame (Shift: 1 s), Up/Down 10 s, PageUp/PageDown 60 s, Home/End; N/P the next/previous grasp's
reference with the current offset; M mark this frame as the reference of the nearest grasp (its offset; several
marks: their mean, the spread checks them); U remove the nearest grasp's mark; [ / ] the offset one frame less/more;
W write the offset to processing.yaml (synced: true) and the marks to processing/sync/<video>.json; Q quit. Click
in the plots to go to that time.

Mark a few grasps spread over the video (one at the start, one at the end): the spread shows a drift (the phone's
clock), if any.
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import experiment as ex  # noqa: E402

EVENT_COLORS = {"grasp_down": "#009E73", "grasp_close": "#E69F00", "grasped": "#D55E00", "release": "#0072B2"}


def references(exp: ex.Experiment, motion_mm: float) -> list[tuple[str, float]]:
    """[(grasp label, run time)] of each grasp's reference: the first measured position `motion_mm` below the one at
    its `grasp_down` event (the event's time if no position was recorded)."""
    run = exp.run
    downs = np.array([t for t, phase, _ in run.events if phase == "grasp_down"])
    z_t, z = (run.position_t, run.position[:, 2]) if len(run.position_t) else (np.empty(0), np.empty(0))
    refs = []
    for grasp in exp.grasps():
        inside = downs[(downs >= grasp.t_start) & (downs <= grasp.t_end)]
        if not len(inside):
            continue
        t_down = float(inside[0])
        t_ref = t_down
        if len(z_t):
            z0 = float(np.interp(t_down, z_t, z))
            after = np.flatnonzero((z_t >= t_down) & (z_t <= grasp.t_end) & (z < z0 - motion_mm / 1000.0))
            if len(after):
                t_ref = float(z_t[after[0]])
        refs.append((grasp.label, t_ref))
    return refs


class SyncTool:
    """The state of the sync of one video (no window: `SyncWindow` shows it)."""

    def __init__(self, exp: ex.Experiment, file: str, times=None):
        self.exp, self.source = exp, exp.video(file)
        self.path = exp.video_path(self.source)
        self.times = ex.frame_times(self.path) if times is None else np.asarray(times)
        self.refs = references(exp, exp.config.sync.motion_mm)
        self.draft = self.source.offset_s
        self.marks: dict[str, tuple[float, float]] = {}  # label: (video time, reference run time)
        self.manual = 0.0  # [ / ] nudges
        self.k = 0
        self.frame_dt = float(np.median(np.diff(self.times))) if len(self.times) > 1 else 1 / 30

    @property
    def offset(self) -> float:
        base = np.mean([ref - v for v, ref in self.marks.values()]) if self.marks else self.draft
        return float(base + self.manual)

    @property
    def spread(self) -> float:
        offsets = [ref - v for v, ref in self.marks.values()]
        return float(np.ptp(offsets)) if len(offsets) > 1 else 0.0

    @property
    def video_s(self) -> float:
        return float(self.times[self.k])

    @property
    def run_s(self) -> float:
        return self.video_s + self.offset

    def goto_video(self, video_s: float) -> None:
        self.k = int(np.clip(np.searchsorted(self.times, video_s - 1e-6), 0, len(self.times) - 1))

    def step(self, frames: int = 0, seconds: float = 0.0) -> None:
        if seconds:
            self.goto_video(self.video_s + seconds)
        self.k = int(np.clip(self.k + frames, 0, len(self.times) - 1))

    def nearest(self) -> tuple[str, float] | None:
        """The grasp reference nearest the cursor's run time."""
        if not self.refs:
            return None
        return min(self.refs, key=lambda r: abs(r[1] - self.run_s))

    def goto_grasp(self, direction: int) -> str | None:
        """The next (1) or previous (-1) grasp reference from the cursor, with the current offset."""
        refs = [r for r in self.refs if (r[1] - self.run_s) * direction > self.frame_dt / 2]
        if not refs:
            return None
        label, t = min(refs, key=lambda r: abs(r[1] - self.run_s))
        self.goto_video(t - self.offset)
        return label

    def mark(self) -> tuple[str, float] | None:
        """This frame is the nearest grasp's reference; returns (label, its offset)."""
        ref = self.nearest()
        if ref is None:
            return None
        self.marks[ref[0]] = (self.video_s, ref[1])
        self.manual = 0.0
        return ref[0], ref[1] - self.video_s

    def unmark(self) -> str | None:
        if not self.marks:
            return None
        label = min(self.marks, key=lambda lb: abs(dict(self.refs)[lb] - self.run_s))
        del self.marks[label]
        return label

    def write(self) -> Path:
        """The offset to processing.yaml (synced: true) and the marks to processing/sync/<video>.json."""
        ex.set_video_sync(self.exp.config_path, self.source.file, self.offset, synced=True)
        out = self.exp.out / "sync" / f"{Path(self.source.file).stem}.json"
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps({
            "video": self.source.file, "offset_s": self.offset, "draft_offset_s": self.draft,
            "spread_s": self.spread, "motion_mm": self.exp.config.sync.motion_mm, "manual_s": self.manual,
            "marks": {label: {"video_s": v, "run_s": ref, "offset_s": ref - v} for label, (v, ref) in self.marks.items()},
        }, indent=1))
        return out

    def status(self) -> str:
        marks = "  ".join(f"{lb} {ref - v:+.3f}" for lb, (v, ref) in sorted(self.marks.items()))
        near = self.nearest()
        near_text = f"nearest {near[0]} ref {near[1]:.2f} s ({self.run_s - near[1]:+.2f})" if near else ""
        return (f"{self.source.file}   frame {self.k + 1}/{len(self.times)}   video {self.video_s:8.3f} s   "
                f"run {self.run_s:8.3f} s   offset {self.offset:+.3f} s"
                + (f" (spread {1000 * self.spread:.0f} ms, {len(self.marks)} marks)" if self.marks else " (draft)")
                + f"   {near_text}<br>marks: {marks or '-'}<br>"
                "Left/Right frame (Shift 1 s), Up/Down 10 s, N/P next/prev grasp, M mark, U unmark, [ ] nudge, "
                "W write, Q quit<br>Lines: dashed = grasp references, green = grasp_down, orange = closing, "
                "vermillion = closed, blue = release, pink = this frame")


class SyncWindow:
    """The window of a `SyncTool` (pyqtgraph, as replay_gripper.py's viewer)."""

    def __init__(self, tool: SyncTool):
        import pyqtgraph as pg
        from pyqtgraph.Qt import QtCore

        self.tool, self.pg, self.QtCore = tool, pg, QtCore
        exp = tool.exp
        pg.setConfigOptions(antialias=True, background="w", foreground="#222222")
        self.app = pg.mkQApp("Video sync")
        self.reader = ex.VideoReader(tool.path)
        self._read_k = None

        self.win = pg.GraphicsLayoutWidget(title=f"Video sync: {exp.name} / {tool.source.file}")
        self.win.resize(1700, 1000)
        self.label = self.win.addLabel("", row=0, col=0, colspan=2, size="11pt")
        self.video_box = self.win.addViewBox(row=1, col=0, rowspan=2, lockAspect=True, invertY=True)
        self.image = pg.ImageItem(axisOrder="row-major")
        self.video_box.addItem(self.image)

        run = exp.run
        self.z_plot = self.win.addPlot(row=1, col=1)
        self.z_plot.setLabel("left", "End effector z (mm)")
        if len(run.position_t):
            self.z_plot.plot(run.position_t, run.position[:, 2] * 1e3, pen=pg.mkPen("#0072B2", width=2))
        self.w_plot = self.win.addPlot(row=2, col=1)
        self.w_plot.setLabel("left", "Gripper width (mm)")
        self.w_plot.setLabel("bottom", "Run time (s)")
        self.w_plot.setXLink(self.z_plot)
        if len(run.width):
            self.w_plot.plot(run.width_t, run.width * 1e3, pen=pg.mkPen("#0072B2", width=2))
        for plot in (self.z_plot, self.w_plot):
            for t, phase, _ in run.events:
                if phase in EVENT_COLORS:
                    plot.addItem(pg.InfiniteLine(t, angle=90, pen=pg.mkPen(EVENT_COLORS[phase], width=1)))
            for label, t in tool.refs:
                plot.addItem(pg.InfiniteLine(t, angle=90, label=label if plot is self.z_plot else None,
                                             labelOpts=dict(position=0.92, color="#222222"),
                                             pen=pg.mkPen("#222222", width=1, style=QtCore.Qt.PenStyle.DashLine)))
        self.cursors = [pg.InfiniteLine(0.0, angle=90, pen=pg.mkPen("#CC79A7", width=3)) for _ in range(2)]
        self.z_plot.addItem(self.cursors[0])
        self.w_plot.addItem(self.cursors[1])
        self.win.ci.layout.setColumnStretchFactor(0, 3)
        self.win.ci.layout.setColumnStretchFactor(1, 2)
        self.win.keyPressEvent = self.on_key
        self.win.scene().sigMouseClicked.connect(self.on_click)

    def frame(self, k: int):
        """Frame k, read in order when it is the next one, else after a seek."""
        import cv2

        tool = self.tool
        if self._read_k is None or k != self._read_k + 1:
            self.reader.seek(tool.times[k])
            t, frame = self.reader.read()
            while frame is not None and t < tool.times[k] - tool.frame_dt / 2:
                t, frame = self.reader.read()
            if frame is not None and t > tool.times[k] + tool.frame_dt / 2:  # Seek went past: from a second before
                self.reader.seek(tool.times[k] - 1.0)
                t, frame = self.reader.read()
                while frame is not None and t < tool.times[k] - tool.frame_dt / 2:
                    t, frame = self.reader.read()
        else:
            _, frame = self.reader.read()
        self._read_k = k
        if frame is None:
            return None
        size = tool.exp.config.sync.display_size
        scale = size / max(frame.shape[:2])
        if scale < 1:
            frame = cv2.resize(frame, (int(frame.shape[1] * scale), int(frame.shape[0] * scale)),
                               interpolation=cv2.INTER_AREA)
        return frame[..., ::-1]

    def refresh(self) -> None:
        tool = self.tool
        frame = self.frame(tool.k)
        if frame is not None:
            self.image.setImage(frame, autoLevels=False, levels=(0, 255))
        for cursor in self.cursors:
            cursor.setValue(tool.run_s)
        half = tool.exp.config.sync.window_s
        self.z_plot.setXRange(tool.run_s - half, tool.run_s + half, padding=0)
        self.label.setText(tool.status())

    def on_key(self, event) -> None:
        Qt, tool = self.QtCore.Qt.Key, self.tool
        key = event.key()
        shift = bool(event.modifiers() & self.QtCore.Qt.KeyboardModifier.ShiftModifier)
        if key == Qt.Key_Right:
            tool.step(seconds=1.0) if shift else tool.step(1)
        elif key == Qt.Key_Left:
            tool.step(seconds=-1.0) if shift else tool.step(-1)
        elif key == Qt.Key_Up:
            tool.step(seconds=10.0)
        elif key == Qt.Key_Down:
            tool.step(seconds=-10.0)
        elif key == Qt.Key_PageUp:
            tool.step(seconds=60.0)
        elif key == Qt.Key_PageDown:
            tool.step(seconds=-60.0)
        elif key == Qt.Key_Home:
            tool.k = 0
        elif key == Qt.Key_End:
            tool.k = len(tool.times) - 1
        elif key == Qt.Key_N:
            tool.goto_grasp(1)
        elif key == Qt.Key_P:
            tool.goto_grasp(-1)
        elif key == Qt.Key_M:
            marked = tool.mark()
            if marked:
                print(f"Marked {marked[0]}: offset {marked[1]:+.3f} s -> {tool.offset:+.3f} s "
                      f"(spread {1000 * tool.spread:.0f} ms over {len(tool.marks)} marks)")
        elif key == Qt.Key_U:
            label = tool.unmark()
            if label:
                print(f"Removed the mark of {label}")
        elif key == Qt.Key_BracketLeft:
            tool.manual -= tool.frame_dt
        elif key == Qt.Key_BracketRight:
            tool.manual += tool.frame_dt
        elif key == Qt.Key_W:
            out = tool.write()
            print(f"Wrote offset_s {tool.offset:.3f} (synced) to {tool.exp.config_path}; marks: {out}")
        elif key == Qt.Key_Q:
            self.app.quit()
            return
        self.refresh()

    def on_click(self, event) -> None:
        for plot in (self.z_plot, self.w_plot):
            if plot.sceneBoundingRect().contains(event.scenePos()):
                self.tool.goto_video(plot.vb.mapSceneToView(event.scenePos()).x() - self.tool.offset)
                self.refresh()

    def show(self) -> None:
        import signal

        self.refresh()
        self.win.show()
        signal.signal(signal.SIGINT, lambda *_: self.app.quit())
        timer = self.QtCore.QTimer()  # Lets Python see Ctrl+C
        timer.timeout.connect(lambda: None)
        timer.start(200)
        self.app.exec()
        self.reader.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("experiment", help="experiment folder name (or path)")
    parser.add_argument("--video", help="the video (file name in processing.yaml); default: the first unsynced one")
    parser.add_argument("--data-dir", type=Path, help="default: $GRIPPER_DATA_DIR, else ~/data/waveguide/gripper_blind")
    args = parser.parse_args(argv)

    path = ex.find_experiments([args.experiment], ex.data_dir(args.data_dir))[0]
    exp = ex.Experiment.open(path)
    if not exp.config.videos:
        raise SystemExit(f"{exp.config_path}: no videos")
    present = [v for v in exp.config.videos if exp.video_path(v).exists()]
    if args.video:
        source = exp.video(args.video)
    else:
        source = next((v for v in present if not v.synced), present[0] if present else None)
    if source is None or not exp.video_path(source).exists():
        raise SystemExit(f"No video in {exp.dir / ex.VIDEOS_NAME} (processing.yaml lists "
                         f"{[v.file for v in exp.config.videos]})")
    print(f"{exp.name}: {source.file} (offset {source.offset_s:+.3f} s, {'synced' if source.synced else 'draft'}); "
          f"the other videos: {[v.file for v in exp.config.videos if v is not source] or '-'}")
    tool = SyncTool(exp, source.file)
    print(f"{len(tool.times)} frames; {len(tool.refs)} grasp references (motion {exp.config.sync.motion_mm:g} mm)")
    tool.goto_grasp(1)  # The first grasp after the start, with the draft offset
    SyncWindow(tool).show()


if __name__ == "__main__":
    main()
