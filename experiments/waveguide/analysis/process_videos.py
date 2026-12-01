"""Video processing of the blind gripper experiments: the video of each grasp, and the grasp next to the gripper
drawing (its holes coloured by their amplitude).

Experiments are run folders under $GRIPPER_DATA_DIR (default ~/data/waveguide/gripper_blind), each with its videos in
videos/ and a processing.yaml (see experiment.py). For each grasp (`grasp/trial`: from `t_start`, the arm above the
object, to `t_end`, back above it, with `clips.pad_*_s` around):
- processing/videos/<grasp>.mp4: the grasp cut from the video that has all of it, re-encoded at `clips.fps`;
- processing/side_by_side/<grasp>.mp4: that clip next to the gripper drawing (gripper_drawing.py), the amplitudes of
  the nonneg fit of the raw frames (`processing` section; cached in processing/processed.npz);
- processing/grasps.csv: one row per grasp (its trial, the video used, what was made).
<grasp> is grasp_<index> (two digits), _a<attempt> for a new attempt of the same grasp. Each output has a .json
beside it with what it was made from: it is skipped while that has not changed (offset, settings, ...), made again
if it has, always with --force.

    P="pixi run -e wg python experiments/waveguide/analysis/process_videos.py"
    $P                                     # the experiments and what is done
    $P --init 20261130-191252              # a first processing.yaml (videos assigned by time, offsets drafted)
    $P 20261130-191252                     # extract the grasps, then the side-by-side videos
    $P --all                               # every experiment with a processing.yaml
    $P 20261130-191252 --steps extract     # only the clips
    $P 20261130-191252 --grasps 3 12 --force

The offsets in processing.yaml must be synced first (sync_video.py): the drafts are about a second off.
"""

import argparse
import csv
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import experiment as ex  # noqa: E402
from gripper_drawing import GripperPanel  # noqa: E402

STEPS = ("extract", "side")
PHASES = {  # Shown on the side-by-side videos: the step of the grasp (robot/event phases)
    "grasp_above": "above the object",
    "quiet": "quiet (background)",
    "quiet_end": "going down",
    "grasp_down": "going down",
    "grasp_close": "closing",
    "grasped": "closed",
    "hold": "holding",
    "release": "opening, going up",
}


def _up_to_date(json_path: Path, out: Path, inputs: dict) -> bool:
    if not out.exists() or not json_path.exists():
        return False
    try:
        return json.loads(json_path.read_text()).get("inputs") == inputs
    except json.JSONDecodeError:
        return False


# --- Steps
def extract_clip(exp: ex.Experiment, grasp: ex.Grasp, force: bool = False) -> str:
    """processing/videos/<grasp>.mp4 (and .json); returns what was done."""
    source = exp.video_for(grasp)
    if source is None:
        return "no video"
    cfg = exp.config.clips
    first, last = exp.video_spans[source.file]
    start, end = max(grasp.start, first), min(grasp.end, last)
    out = exp.out / "videos" / f"{grasp.label}.mp4"
    json_path = out.with_suffix(".json")
    inputs = {"video": source.file, "offset_s": source.offset_s, "start": round(start, 6), "end": round(end, 6),
              "clips": ex.plain(cfg)}
    if not force and _up_to_date(json_path, out, inputs):
        return "up to date"

    import cv2

    n = int(round((end - start) * cfg.fps))
    reader = ex.VideoReader(exp.video_path(source))
    writer = None
    try:
        for _, frame in ex.constant_rate(reader, start - source.offset_s, n, cfg.fps):
            if cfg.crop is not None:
                x, y, w, h = (int(v) for v in cfg.crop)
                frame = frame[y:y + h, x:x + w]
            if cfg.width is not None:
                frame = cv2.resize(frame, (int(cfg.width), int(round(frame.shape[0] * cfg.width / frame.shape[1]))),
                                   interpolation=cv2.INTER_AREA)
            if writer is None:
                writer = ex.VideoWriter(out, frame.shape[1], frame.shape[0], cfg.fps, cfg.crf)
            writer.write(frame)
    finally:
        reader.close()
        if writer is not None:
            writer.close()
    if writer is None or writer.n == 0:
        return "no frames"
    trial = {k: ex.plain(grasp.trial.get(k)) for k in ("index", "round", "attempt", "name", "status", "grasped")}
    json_path.write_text(json.dumps({
        "experiment": exp.name, "grasp": grasp.label, "trial": trial, "video": source.file,
        "offset_s": source.offset_s, "synced": source.synced, "run_start_s": start, "fps": cfg.fps,
        "frames": writer.n, "size": list(writer.size), "inputs": inputs,
    }, indent=1))
    return f"extracted {writer.n} frames ({start:.1f}-{end:.1f} s, {source.file})"


def side_by_side(exp: ex.Experiment, grasp: ex.Grasp, processed, force: bool = False) -> str:
    """processing/side_by_side/<grasp>.mp4 (and .json) from the grasp's clip; returns what was done."""
    clip = exp.out / "videos" / f"{grasp.label}.mp4"
    clip_json = clip.with_suffix(".json")
    if not clip.exists() or not clip_json.exists():
        return "no clip"
    info = json.loads(clip_json.read_text())
    cfg, drawing, proc = exp.config.side_by_side, exp.config.drawing, exp.config.processing
    out = exp.out / "side_by_side" / f"{grasp.label}.mp4"
    json_path = out.with_suffix(".json")
    inputs = {"clip": info["inputs"], "frames": info["frames"], "synced": info.get("synced"),
              "processing": ex.plain(proc), "side_by_side": ex.plain(cfg), "drawing": ex.plain(drawing),
              "fingers": ex.plain(exp.fingers())}
    if not force and _up_to_date(json_path, out, inputs):
        return "up to date"

    import cv2

    run, trial = exp.run, grasp.trial
    height = cfg.height - cfg.height % 2
    panel = GripperPanel(cfg.panel_width, height, exp.fingers(), exp.hole_cm, proc.threshold, proc.max_amplitude,
                         drawing.tip, drawing.open_width, exp.tip_holes())
    phases = [(t, p) for t, p, _ in run.events if p in PHASES]
    phase_t = np.array([t for t, _ in phases])
    capture = cv2.VideoCapture(str(clip))
    writer = None
    status = trial.get("status", "")
    head = [f"{exp.name}   {grasp.label}",
            f"{trial.get('name', '')}   round {trial.get('round', '-')}"
            + (f"   attempt {trial['attempt']}" if trial.get("attempt") else "")
            + ("" if status == "ok" else f"   ({status[:24]})")]
    try:
        i = 0
        while True:
            ok, frame = capture.read()
            if not ok:
                break
            t = info["run_start_s"] + i / info["fps"]
            i += 1
            frame = cv2.resize(frame, (int(round(frame.shape[1] * height / frame.shape[0])), height),
                               interpolation=cv2.INTER_AREA)
            k = processed.at(t)
            amplitudes = dict(zip(processed.hole_ids, processed.amplitudes[k])) if k is not None else {}
            covered = processed.covered(k, proc.threshold) if k is not None else []
            width = float(np.interp(t, run.width_t, run.width)) if len(run.width) else None
            j = int(np.searchsorted(phase_t, t, side="right")) - 1
            phase = PHASES[phases[j][1]] if j >= 0 else ""
            lines = head + [
                f"t = {t - grasp.t_start:5.2f} s   {phase}",
                (f"width {width * 1e3:4.1f} mm   " if width is not None else "")
                + f"covered: {' '.join(str(h) for h in covered) or '-'}",
            ]
            if not info.get("synced"):
                lines.append("video sync: draft (about 1 s)")
            image = np.concatenate([frame, panel.render(amplitudes, width, lines)], axis=1)
            if writer is None:
                writer = ex.VideoWriter(out, image.shape[1], image.shape[0], info["fps"], cfg.crf)
            writer.write(image)
    finally:
        capture.release()
        if writer is not None:
            writer.close()
    if writer is None:
        return "no frames"
    json_path.write_text(json.dumps({"experiment": exp.name, "grasp": grasp.label, "frames": writer.n,
                                     "inputs": inputs}, indent=1))
    return f"made ({writer.n} frames)"


def write_summary(exp: ex.Experiment, grasps) -> Path:
    path = exp.out / "grasps.csv"
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="") as f:
        out = csv.writer(f)
        out.writerow(["grasp", "index", "round", "attempt", "name", "status", "grasped", "t_start", "t_end",
                      "video", "video_synced", "clip", "side_by_side"])
        for g in grasps:
            source = exp.video_for(g)
            clip = exp.out / "videos" / f"{g.label}.mp4"
            side = exp.out / "side_by_side" / f"{g.label}.mp4"
            out.writerow([
                g.label, g.trial.get("index"), g.trial.get("round"), g.trial.get("attempt"), g.trial.get("name"),
                g.trial.get("status"), g.trial.get("grasped"), f"{g.t_start:.3f}", f"{g.t_end:.3f}",
                source.file if source else "", source.synced if source else "",
                clip.relative_to(exp.dir) if clip.exists() else "", side.relative_to(exp.dir) if side.exists() else "",
            ])
    return path


def select(grasps, wanted) -> list:
    """The grasps named in `wanted` (labels, or indices: every attempt of that grasp); all if empty."""
    if not wanted:
        return grasps
    chosen = [g for g in grasps if g.label in wanted or str(g.trial.get("index")) in wanted
              or f"{g.trial.get('index'):02d}" in wanted]
    missing = [w for w in wanted if not any(w in (g.label, str(g.trial.get("index"))) for g in grasps)]
    if missing:
        print(f"  no grasp {missing}")
    return chosen


# --- Command line
def process(exp: ex.Experiment, steps, wanted=(), force: bool = False) -> None:
    unsynced = [v.file for v in exp.config.videos if not v.synced]
    if unsynced:
        print(f"  Not synced (draft offsets, about 1 s): {unsynced}. Run sync_video.py {exp.name}")
    missing = [v.file for v in exp.config.videos if not exp.video_path(v).exists()]
    if missing:
        print(f"  Missing in {exp.dir / ex.VIDEOS_NAME}: {missing}")
    grasps = exp.grasps()
    chosen = select(grasps, wanted)
    processed = None
    for grasp in chosen:
        t = time.monotonic()
        done = []
        if "extract" in steps:
            done.append(f"clip: {extract_clip(exp, grasp, force)}")
        if "side" in steps:
            if processed is None:
                processed = exp.processed(force)
            done.append(f"side by side: {side_by_side(exp, grasp, processed, force)}")
        print(f"  {grasp.label:12s} {grasp.trial.get('name', ''):14s} " + "; ".join(done)
              + f"  [{time.monotonic() - t:.1f} s]")
    print(f"  Summary: {write_summary(exp, grasps)}")


def status(root: Path) -> None:
    experiments = ex.list_experiments(root)
    if not experiments:
        print(f"No experiments in {root} (set GRIPPER_DATA_DIR or --data-dir)")
        return
    print(f"Experiments in {root}:")
    for path in experiments:
        config = path / ex.CONFIG_NAME
        if not config.exists():
            print(f"  {path.name}: no {ex.CONFIG_NAME} (--init)")
            continue
        try:
            cfg = ex.load_config(config)
        except (OSError, ValueError) as e:
            print(f"  {path.name}: {e}")
            continue
        clips = len(list((path / ex.OUT_NAME / "videos").glob("*.mp4")))
        sides = len(list((path / ex.OUT_NAME / "side_by_side").glob("*.mp4")))
        synced = sum(v.synced for v in cfg.videos)
        present = sum((path / ex.VIDEOS_NAME / v.file).exists() for v in cfg.videos)
        print(f"  {path.name}: {len(cfg.videos)} videos ({present} present, {synced} synced), {clips} clips, "
              f"{sides} side-by-side")


def init(exp_dir: Path, videos_dirs, force: bool) -> None:
    exp = ex.Experiment(Path(exp_dir).resolve())  # Default settings: the existing file is not read (it may be broken)
    if exp.config_path.exists() and not force:
        print(f"  {exp.config_path} exists (--force to write it again)")
        return
    videos = sorted({p.resolve() for d in videos_dirs if Path(d).is_dir() for p in Path(d).iterdir()
                     if p.suffix.lower() in ex.VIDEO_SUFFIXES})
    text = ex.draft_config(exp, videos)
    exp.config_path.write_text(text)
    assigned = [line.split("file:")[1].strip() for line in text.splitlines() if "- file:" in line]
    print(f"  Wrote {exp.config_path}: videos {assigned or 'none'}")
    outside = [v for v in assigned if not (exp.dir / ex.VIDEOS_NAME / v).exists()]
    if outside:
        print(f"  Move them to {exp.dir / ex.VIDEOS_NAME}/: {outside}")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("experiments", nargs="*", help="experiment folder names (or paths)")
    parser.add_argument("--all", action="store_true", help="every experiment (with a processing.yaml)")
    parser.add_argument("--data-dir", type=Path, help="default: $GRIPPER_DATA_DIR, else ~/data/waveguide/gripper_blind")
    parser.add_argument("--init", action="store_true", help="write a first processing.yaml (not over one, unless --force)")
    parser.add_argument("--videos-dir", type=Path, action="append",
                        help="--init: also assign the videos of this folder (default: <data dir>/videos)")
    parser.add_argument("--steps", nargs="+", choices=STEPS, default=list(STEPS), help="default: all")
    parser.add_argument("--grasps", nargs="+", default=[], help="only these grasps (labels or indices)")
    parser.add_argument("--force", action="store_true", help="make everything again (else: skip what is up to date)")
    args = parser.parse_args(argv)

    root = ex.data_dir(args.data_dir)
    if not args.experiments and not args.all:
        status(root)
        print("\nGive the experiments to process (or --all).")
        return
    paths = ex.find_experiments(args.experiments, root, every=args.all)
    for path in paths:
        print(f"{path.name}:")
        if args.init:
            dirs = [path / ex.VIDEOS_NAME] + (args.videos_dir or [root / ex.VIDEOS_NAME])
            init(path, dirs, args.force)
            continue
        if not (path / ex.CONFIG_NAME).exists():
            print(f"  no {ex.CONFIG_NAME}: skipped (--init writes one)")
            continue
        process(ex.Experiment.open(path), args.steps, args.grasps, args.force)


if __name__ == "__main__":
    main()
