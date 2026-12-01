"""Experiments of the blind gripper demo (`wg_gripper_demo_blind.py`) for the offline analysis.

An experiment is a run folder under the data folder (`$GRIPPER_DATA_DIR`, default ~/data/waveguide/gripper_blind):

    <experiment>/samples.mcap, metadata.json, ...   the recording
    <experiment>/videos/                             the videos taken during it (phone, ...)
    <experiment>/processing.yaml                     its videos, and its own settings if any
    processing.yaml (in the data folder)             the settings of all the experiments
    <experiment>/processing/                         everything the analysis scripts make

Times: "run time" is s from the run start (the first raw frame, as replay_gripper.py); "video time" is s from a
video's first frame (OpenCV's frame time, exact for variable frame rate phone videos). For each video,
run time = video time + `offset_s`.

Settings (`load_settings`): the defaults, then <data dir>/processing.yaml (shared: every section but `videos`), then
the experiment's processing.yaml (its `videos`, and any key that differs for it). Every section is optional, unknown
keys are errors:

    videos:                       # the videos, in videos/
      - file: VID_20261130_191301.mp4
        offset_s: 1.23            # run time = video time + offset_s (sync_video.py finds it)
        synced: false             # true once checked with sync_video.py
    processing: {...}             # the nonneg fit (replay_gripper.ProcessingConfig: phase_deg, threshold, ...)
    clips: {...}                  # the video of each grasp (`ClipConfig`)
    side_by_side: {...}           # the grasp next to the gripper drawing (`SideBySideConfig`)
    drawing: {...}                # where the holes are on the drawing (`DrawingConfig`)
    sync: {...}                   # sync_video.py (`SyncConfig`)

`python experiments/waveguide/analysis/process_videos.py --init EXP` writes a first one (videos assigned by time), and
the shared one if there is none.
Nothing here imports ROS.
"""

import datetime as dt
import json
import os
import re
import shutil
import subprocess
import sys
from dataclasses import asdict, dataclass, field, fields, is_dataclass, replace
from functools import cached_property
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # experiments/waveguide: replay_gripper, holes, ...
import replay_gripper as rg  # noqa: E402
from holes import FACE, TIP  # noqa: E402

DEFAULT_DATA_DIR = Path.home() / "data" / "waveguide" / "gripper_blind"
CONFIG_NAME, OUT_NAME, VIDEOS_NAME = "processing.yaml", "processing", "videos"
VIDEO_SUFFIXES = (".mp4", ".mov", ".m4v", ".avi", ".mkv")


def data_dir(path=None) -> Path:
    """`path`, else $GRIPPER_DATA_DIR, else ~/data/waveguide/gripper_blind."""
    return Path(path or os.environ.get("GRIPPER_DATA_DIR") or DEFAULT_DATA_DIR).expanduser()


def list_experiments(root) -> list[Path]:
    """The run folders (with samples.mcap) under `root`, in name (time) order."""
    return sorted(p.parent for p in Path(root).glob("*/samples.mcap"))


def find_experiments(names, root, every: bool = False) -> list[Path]:
    """The experiments `names` (folder names under `root`, or paths), or every one with `every`."""
    if every:
        return list_experiments(root)
    found = []
    for name in names:
        path = Path(name).expanduser()
        path = path if path.is_dir() else Path(root) / name
        if not (path / "samples.mcap").exists():
            raise FileNotFoundError(f"{path}: not an experiment (no samples.mcap)")
        found.append(path.resolve())
    return found


# --- Settings
@dataclass(frozen=True)
class VideoSource:
    file: str  # In the experiment's videos/ folder (or a path relative to it)
    offset_s: float = 0.0  # Run time = video time + offset_s
    synced: bool = False  # Checked with sync_video.py (else a draft, about 1 s off)


@dataclass(frozen=True)
class ClipConfig:
    pad_before_s: float = 0.5  # Before the trial start (the arm above the object)
    pad_after_s: float = 0.5  # After the trial end (back above it)
    fps: float = 30.0  # The clips are re-encoded at a constant frame rate
    crf: int = 20  # x264 quality (lower: better, larger)
    width: int | None = None  # Resized to this width [px]; None: as recorded (after the crop)
    crop: tuple | None = None  # (x, y, width, height) of the recorded video [px]; None: all of it


@dataclass(frozen=True)
class SideBySideConfig:
    height: int = 960  # Of the output [px]; the video is scaled to it
    panel_width: int = 720  # Width of the drawing [px]
    crf: int = 20
    text: str = "demo"  # Over the drawing: "demo" (the cube's offset and depth) or "debug" (grasp, time, step, ...)
    trace: bool = False  # Under the drawing: the amplitudes of the grasp's holes over time (the figure's panel (b))

    def __post_init__(self):
        if self.text not in ("demo", "debug"):
            raise ValueError(f"side_by_side.text must be 'demo' or 'debug', not {self.text!r}")


@dataclass(frozen=True)
class DrawingConfig:
    """The waveguide on the finger pad (gripper_drawing.py, as the paper figure): a U, one leg down each side of the
    pad, joined around the fingertip."""

    # The holes of each leg, from the palm to the fingertip, the left leg first; None: the face groups of the run's
    # hole layout (holes.py), the second one reversed (the waveguide runs down one leg and up the other)
    legs: tuple | None = None
    tip: str = "down"  # Where the fingertip points on the drawing: "down" or "up"
    labels: str = "ends"  # Hole numbers: "ends" (of each leg, as the figure) or "all"

    def __post_init__(self):
        if self.tip not in ("down", "up"):
            raise ValueError(f"drawing.tip must be 'down' or 'up', not {self.tip!r}")
        if self.labels not in ("ends", "all"):
            raise ValueError(f"drawing.labels must be 'ends' or 'all', not {self.labels!r}")
        if self.legs is not None and len(self.legs) != 2:
            raise ValueError("drawing.legs: two lists of holes (left leg, right leg)")


@dataclass(frozen=True)
class SyncConfig:
    motion_mm: float = 1.0  # Reference of each grasp: the arm went down this far after `grasp_down` [mm]
    window_s: float = 3.0  # Time shown on each side of the cursor in the plots [s]
    display_size: int = 960  # The frames are shown with their longer side this long [px]


@dataclass(frozen=True)
class ExperimentConfig:
    videos: tuple = ()  # VideoSource, ...
    processing: rg.ProcessingConfig = rg.ProcessingConfig()
    clips: ClipConfig = ClipConfig()
    side_by_side: SideBySideConfig = SideBySideConfig()
    drawing: DrawingConfig = DrawingConfig()
    sync: SyncConfig = SyncConfig()


def load_config(path, base: "ExperimentConfig | None" = None, shared: bool = False) -> ExperimentConfig:
    """`base` (default: the defaults) with the settings in `path` (see the module docstring): only the keys given
    change. `shared`: the file of the data folder, which cannot have `videos` (they are each experiment's)."""
    from pywg import config

    data = config.load(path) or {}
    base = ExperimentConfig() if base is None else base
    config.check_sections(data, [f.name for f in fields(base) if not (shared and f.name == "videos")], path)
    values = {}
    for f in fields(base):
        if f.name == "videos":
            if "videos" not in data:
                values["videos"] = base.videos
                continue
            entries = data.get("videos") or []
            if not isinstance(entries, list):
                raise ValueError(f"{path}: videos: a list of {{file, offset_s, synced}}")
            values["videos"] = tuple(config.update(VideoSource(file=""), e, f"{path}: videos") for e in entries)
            if any(not v.file for v in values["videos"]):
                raise ValueError(f"{path}: videos: every entry needs a file")
            continue
        section = dict(data.get(f.name) or {})
        if f.name == "processing" and section.get("calibration") is not None:
            section["calibration"] = config.resolve_path(section["calibration"], path)
        values[f.name] = config.update(getattr(base, f.name), section, f"{path}: {f.name}")
    if values["drawing"].legs is not None:
        values["drawing"] = replace(values["drawing"], legs=tuple(tuple(int(h) for h in leg) for leg in values["drawing"].legs))
    if values["clips"].crop is not None and len(values["clips"].crop) != 4:
        raise ValueError(f"{path}: clips.crop: [x, y, width, height]")
    return replace(base, **values)


def shared_config_path(exp_dir) -> Path:
    """The settings shared by the experiments of a data folder: <data dir>/processing.yaml."""
    return Path(exp_dir).parent / CONFIG_NAME


def load_settings(exp_dir) -> ExperimentConfig:
    """The settings of an experiment: the defaults, then the shared file (<data dir>/processing.yaml), then the
    experiment's own processing.yaml (its videos, and any key that differs for it), each key overriding the last."""
    cfg = ExperimentConfig()
    if shared_config_path(exp_dir).exists():
        cfg = load_config(shared_config_path(exp_dir), cfg, shared=True)
    own = Path(exp_dir) / CONFIG_NAME
    return load_config(own, cfg) if own.exists() else cfg


def set_video_sync(path, file: str, offset_s: float, synced: bool = True) -> None:
    """Writes `offset_s` and `synced` of the video `file` in the processing.yaml at `path`, keeping the rest of the
    text (comments included). ValueError if the video is not listed."""
    lines = Path(path).read_text().splitlines(keepends=True)
    start = next((i for i, line in enumerate(lines) if re.match(rf"\s*-\s*file:\s*['\"]?{re.escape(file)}['\"]?\s*(#.*)?$", line)), None)
    if start is None:
        raise ValueError(f"{path}: no video {file!r} under videos")
    indent = len(re.match(r"(\s*-\s*)", lines[start]).group(1))  # The column of the entry's keys
    end = start + 1
    while end < len(lines):
        line = lines[end]
        if line.strip() and (len(line) - len(line.lstrip(" ")) < indent or line.lstrip().startswith("-")):
            break
        end += 1
    while end > start + 1 and not lines[end - 1].strip():  # New keys go before the blank lines
        end -= 1
    for key, value in (("offset_s", f"{offset_s:.3f}"), ("synced", "true" if synced else "false")):
        for i in range(start + 1, end):
            m = re.match(rf"(\s*{key}:\s*)([^#\n]*?)(\s*#.*)?(\n?)$", lines[i])
            if m:
                lines[i] = f"{m.group(1)}{value}{m.group(3) or ''}{m.group(4)}"
                break
        else:
            lines.insert(end, f"{' ' * indent}{key}: {value}\n")
            end += 1
    Path(path).write_text("".join(lines))


def plain(value):
    """Settings as plain YAML/JSON values (paths as text, tuples as lists)."""
    if is_dataclass(value):
        return {k: plain(v) for k, v in asdict(value).items()}
    if isinstance(value, dict):
        return {k: plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [plain(v) for v in value]
    if isinstance(value, Path):
        return str(value)
    if isinstance(value, np.generic):
        return value.item()
    return value


# --- Videos
def ffmpeg(name: str = "ffmpeg") -> str:
    path = shutil.which(name)
    if path is None:
        raise RuntimeError(f"No {name} on the PATH (it is in the pixi wg environment: pixi run -e wg ...)")
    return path


def probe(path) -> dict:
    """Duration [s], creation time (the phone writes the END of the recording) and frame size of a video."""
    out = subprocess.run(
        [ffmpeg("ffprobe"), "-v", "error", "-select_streams", "v:0", "-show_entries",
         "format=duration:format_tags=creation_time:stream=width,height", "-of", "json", str(path)],
        capture_output=True, text=True, check=True,
    )
    info = json.loads(out.stdout)
    stream = (info.get("streams") or [{}])[0]
    created = (info.get("format", {}).get("tags") or {}).get("creation_time")
    return {
        "duration": float(info["format"]["duration"]),
        "creation_time": dt.datetime.fromisoformat(created.replace("Z", "+00:00")).timestamp() if created else None,
        "width": stream.get("width"),
        "height": stream.get("height"),
    }


def frame_times(path) -> np.ndarray:
    """Video time [s] of every frame (from the packets' timestamps, without decoding): OpenCV's frame times."""
    out = subprocess.run(
        [ffmpeg("ffprobe"), "-v", "error", "-select_streams", "v:0", "-show_entries", "packet=pts_time", "-of",
         "csv=p=0", str(path)],
        capture_output=True, text=True, check=True,
    )
    pts = np.sort(np.array([float(x) for x in out.stdout.split() if x not in ("", "N/A")]))
    return pts - pts[0] if len(pts) else pts


def video_start_wall(path) -> float | None:
    """Wall time [s since the epoch] the video started: from a phone name `VID_YYYYMMDD_HHMMSS` (local time), else
    its creation time minus its duration (to about a second either way)."""
    m = re.search(r"(\d{8})_(\d{6})", Path(path).name)
    if m:
        return dt.datetime.strptime(m.group(1) + m.group(2), "%Y%m%d%H%M%S").timestamp()
    info = probe(path)
    return info["creation_time"] - info["duration"] if info["creation_time"] else None


class VideoReader:
    """The frames of a video in time order (OpenCV): `seek(video_s)`, then `read()` -> (video time, BGR frame)."""

    def __init__(self, path):
        import cv2

        self.cv2, self.path = cv2, Path(path)
        self.capture = cv2.VideoCapture(str(path))
        if not self.capture.isOpened():
            raise RuntimeError(f"Cannot read {path} (convert it: ffmpeg -i in -c:v libx264 -crf 18 out.mp4)")

    def seek(self, video_s: float) -> None:
        """The next `read()` is a frame at or before `video_s` (some frames before it, at worst the first)."""
        self.capture.set(self.cv2.CAP_PROP_POS_MSEC, max(0.0, video_s) * 1000.0)

    def read(self):
        ok, frame = self.capture.read()
        if not ok:
            return None, None
        return self.capture.get(self.cv2.CAP_PROP_POS_MSEC) / 1000.0, frame

    def close(self) -> None:
        self.capture.release()


class VideoWriter:
    """An H.264 mp4 written by ffmpeg from BGR frames (the size made even, as yuv420p needs)."""

    def __init__(self, path, width: int, height: int, fps: float, crf: int = 20):
        self.path, self.size = Path(path), (width - width % 2, height - height % 2)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.n = 0
        self.process = subprocess.Popen(
            [ffmpeg(), "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s",
             f"{self.size[0]}x{self.size[1]}", "-r", f"{fps}", "-i", "-", "-an",
             # Exact colours (else swscale's rounding darkens them a few levels); tagged as the phones' bt709
             "-sws_flags", "bicubic+accurate_rnd+full_chroma_int", "-colorspace", "bt709", "-color_primaries", "bt709",
             "-color_trc", "bt709", "-color_range", "tv", "-c:v", "libx264", "-preset",
             "veryfast", "-crf", str(crf), "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(self.path)],
            stdin=subprocess.PIPE,
        )

    def write(self, frame) -> None:
        w, h = self.size
        self.process.stdin.write(np.ascontiguousarray(frame[:h, :w]).tobytes())
        self.n += 1

    def close(self) -> None:
        self.process.stdin.close()
        if self.process.wait() != 0:
            raise RuntimeError(f"ffmpeg failed writing {self.path}")


def constant_rate(reader: VideoReader, start: float, n: int, fps: float):
    """The frames at video times start + k / fps (k < n): each the latest frame at or before it (before the video's
    first frame: the first one). Yields (k, frame); stops at the end of the video."""
    reader.seek(start - 1.0)
    t_current, current = None, None
    t_next, frame_next = reader.read()
    for k in range(n):
        t = start + k / fps
        while frame_next is not None and t_next <= t + 1e-6:
            t_current, current = t_next, frame_next
            t_next, frame_next = reader.read()
        if current is None:
            if frame_next is None:
                return
            t_current, current = t_next, frame_next
        elif frame_next is None and t > t_current + 2.0 / fps:  # Past the last frame
            return
        yield k, current


# --- Experiment
@dataclass
class Grasp:
    """One grasp of the run (a `grasp/trial`) and its part of the run [run time]."""

    label: str  # grasp_<index>, _a<attempt> for a new attempt of the same grasp
    trial: dict
    start: float  # t_start - pad
    end: float  # t_end + pad

    @property
    def t_start(self) -> float:
        return float(self.trial["t_start"])

    @property
    def t_end(self) -> float:
        return float(self.trial["t_end"])


@dataclass
class Experiment:
    dir: Path
    config: ExperimentConfig = field(default_factory=ExperimentConfig)

    @classmethod
    def open(cls, path, require_config: bool = True) -> "Experiment":
        path = Path(path).expanduser().resolve()
        config_path = path / CONFIG_NAME
        if config_path.exists():
            return cls(path, load_settings(path))
        if require_config:
            raise FileNotFoundError(f"{config_path} missing: write a first one with process_videos.py --init")
        return cls(path)

    @property
    def name(self) -> str:
        return self.dir.name

    @property
    def config_path(self) -> Path:
        return self.dir / CONFIG_NAME

    @property
    def out(self) -> Path:
        return self.dir / OUT_NAME

    @cached_property
    def run(self) -> rg.RunData:
        return rg.load_gripper_run(self.dir)

    def video_path(self, source: VideoSource) -> Path:
        return self.dir / VIDEOS_NAME / source.file

    def video(self, file: str) -> VideoSource:
        for source in self.config.videos:
            if source.file == file or Path(source.file).name == file:
                return source
        raise ValueError(f"{self.name}: no video {file!r} in {CONFIG_NAME} (videos: "
                         f"{[v.file for v in self.config.videos]})")

    @cached_property
    def video_spans(self) -> dict:
        """{file: (first, last) run time} of each video (its duration from ffprobe)."""
        spans = {}
        for source in self.config.videos:
            path = self.video_path(source)
            if path.exists():
                spans[source.file] = (source.offset_s, source.offset_s + probe(path)["duration"])
        return spans

    def grasps(self) -> list[Grasp]:
        pad_a, pad_b = self.config.clips.pad_before_s, self.config.clips.pad_after_s
        grasps = []
        for trial in self.run.trials:
            if not isinstance(trial.get("t_start"), (int, float)) or not isinstance(trial.get("t_end"), (int, float)):
                continue
            label = f"grasp_{int(trial.get('index', len(grasps))):02d}"
            if trial.get("attempt"):
                label += f"_a{int(trial['attempt'])}"
            grasps.append(Grasp(label, trial, trial["t_start"] - pad_a, trial["t_end"] + pad_b))
        return grasps

    def video_for(self, grasp: Grasp) -> VideoSource | None:
        """The video with most of the grasp (with its pads); it must have the grasp itself, from the closing to the
        opening (`t_close`, `t_open`; else `t_start`, `t_end`). None if no video has it."""
        a = grasp.trial.get("t_close", grasp.t_start)
        b = grasp.trial.get("t_open", grasp.t_end)
        a, b = (a, b) if isinstance(a, (int, float)) and isinstance(b, (int, float)) else (grasp.t_start, grasp.t_end)
        best, best_cover = None, 0.0
        for source in self.config.videos:
            span = self.video_spans.get(source.file)
            if span is None or not (span[0] <= a and b <= span[1]):
                continue
            cover = min(span[1], grasp.end) - max(span[0], grasp.start)
            if cover > best_cover:
                best, best_cover = source, cover
        return best

    def processed(self, force: bool = False) -> rg.Processed:
        """The nonneg fit of the run (replay_gripper.process), cached in processing/processed.npz with the settings
        it was made with: done again if they changed, or with `force`."""
        path, key_path = self.out / "processed.npz", self.out / "processed.json"
        key = {"processing": plain(self.config.processing)}
        if not force and path.exists() and key_path.exists() and json.loads(key_path.read_text()) == key:
            data = np.load(path)
            hole_ids = [int(h) for h in data["hole_ids"]]
            return rg.Processed(
                data["t"], data["amplitudes"], data["explained"], hole_ids,
                [tuple(s) for s in json.loads(str(data["segments"]))],
                rg.run_layout(self.run, hole_ids).plot_groups(),
            )
        cfg = self.config.processing
        processed = rg.process(self.run, rg.load_calibration(self.run, cfg), cfg)
        self.out.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(
            path, t=processed.t, amplitudes=processed.amplitudes, explained=processed.explained,
            hole_ids=np.asarray(processed.hole_ids), segments=json.dumps(processed.segments),
        )
        key_path.write_text(json.dumps(key, indent=1))
        return processed

    @cached_property
    def hole_cm(self) -> dict:
        """{hole: position along the waveguide [cm]} from the calibration used."""
        import pywg

        cal = pywg.load_calibration(self.config.processing.calibration or self.dir / "calibration_1.npz")
        return {int(h): float(c) for h, c in zip(cal["hole_ids"], cal["hole_cm"])}

    def legs(self) -> tuple:
        """(left, right) leg holes, palm to fingertip (`DrawingConfig.legs`, else from the run's hole layout)."""
        if self.config.drawing.legs is not None:
            return self.config.drawing.legs
        layout = rg.run_layout(self.run, sorted(self.hole_cm))
        faces = [g.holes for g in layout.groups if g.role == FACE]
        if len(faces) != 2:
            raise ValueError(f"{self.name}: the hole layout {layout.name!r} has {len(faces)} finger faces: set "
                             "drawing.legs in processing.yaml")
        return tuple(faces[0]), tuple(reversed(faces[1]))

    def tip_holes(self) -> tuple:
        layout = rg.run_layout(self.run, sorted(self.hole_cm))
        return tuple(h for g in layout.groups if g.role == TIP for h in g.holes)


# --- A first processing.yaml
def assign_videos(run: rg.RunData, videos) -> list[tuple[Path, float]]:
    """The videos (paths) that overlap the run, with their draft offset (run time = video time + offset) from their
    start time (`video_start_wall`), in time order."""
    if run.t0_wall is None:
        raise ValueError(f"{run.run_dir}: no wall time for the run start")
    found = []
    for path in videos:
        start = video_start_wall(path)
        if start is None:
            continue
        offset = start - run.t0_wall
        duration = probe(path)["duration"]
        if offset < run.duration and offset + duration > 0:
            found.append((Path(path), offset))
    return sorted(found, key=lambda v: v[1])


def draft_config(exp: Experiment, videos) -> str:
    """The text of a first processing.yaml of an experiment: the `videos` (paths) that overlap the run, with their
    draft offsets (to about a second: sync them with sync_video.py). The settings are in the shared file."""
    lines = [
        f"# Processing of the experiment {exp.name} (experiments/waveguide/analysis/).",
        f"# The settings are in ../{CONFIG_NAME} (all the experiments); a section here overrides only the keys it",
        "# gives, for this experiment, e.g.  processing: {threshold: 0.6}",
        "# Times: run time = s from the run start; video time = s from the video's first frame.",
        "",
        "videos:                       # in videos/",
    ]
    assigned = assign_videos(exp.run, videos)
    for path, offset in assigned:
        lines += [
            f"  - file: {path.name}",
            f"    {'offset_s: ' + format(offset, '.3f'):26s}# run time = video time + offset_s (draft from the file's time)",
            f"    {'synced: false':26s}# true once set with sync_video.py",
        ]
    if not assigned:
        lines[-1] = "videos: []                   # none found: add {file, offset_s} entries (files in videos/)"
    return "\n".join(lines) + "\n"


def draft_shared_config(exp: Experiment) -> str:
    """The text of a first <data dir>/processing.yaml: the default settings, the drawing from `exp`'s hole layout."""
    from pywg import config

    lines = [
        "# Processing settings of all the experiments of this folder (experiments/waveguide/analysis/). Every key is",
        "# optional. An experiment's own processing.yaml has its videos, and overrides any key here for itself.",
    ]

    def section(name, value, comment=""):
        text = config.dump({name: plain(value)}).rstrip()
        return [f"{text.splitlines()[0]}{'  ' + comment if comment else ''}"] + text.splitlines()[1:]

    default = ExperimentConfig()
    lines += [""] + section("processing", default.processing, "# the nonneg fit (replay_gripper.py's processing section)")
    lines += [""] + section("clips", default.clips, "# processing/videos/grasp_<i>.mp4: t_start - pad to t_end + pad")
    lines += [""] + section("side_by_side", default.side_by_side, "# processing/side_by_side/grasp_<i>.mp4")
    legs = ", ".join("[" + ", ".join(str(h) for h in leg) + "]" for leg in exp.legs())
    lines += [""] + section("drawing", replace(default.drawing, legs=None), "# the waveguide on the pad, as the paper figure")
    lines[lines.index("  legs: null")] = f"  legs: [{legs}]  # holes palm -> fingertip; the left leg first"
    lines += [""] + section("sync", default.sync, "# sync_video.py")
    return "\n".join(lines) + "\n"
