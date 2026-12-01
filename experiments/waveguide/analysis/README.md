# Analysis of the blind gripper experiments

Offline processing of the runs of `wg_gripper_demo_blind.py` (see `../gripper_demo.md`). For now: the videos. Each
script's docstring is the reference.

| File | Role |
|---|---|
| `experiment.py` | An experiment folder, its `processing.yaml`, its grasps; video reading/writing (OpenCV in, ffmpeg out) |
| `process_videos.py` | The video of each grasp, and the grasp next to the gripper drawing |
| `sync_video.py` | Sync a video by hand, frame by frame; writes the offset to `processing.yaml` |
| `gripper_drawing.py` | The gripper drawing: the holes on the finger faces, coloured by their amplitude |

Tests: `pixi run -e wg pytest experiments/waveguide/tests/test_analysis.py`.

## Experiment folders

The experiments are under `$GRIPPER_DATA_DIR` (default `~/data/waveguide/gripper_blind`; every script also takes
`--data-dir`):

```
<data dir>/<run, e.g. 20261130-191252>/
    samples.mcap, metadata.json, calibration_1.npz, ...   the recording
    videos/                                               the videos taken during the run (phone, ...)
    processing.yaml                                       how to process it
    processing/                                           everything made from it
        processed.npz (+ .json)       the nonneg fit of the raw frames (section `processing`)
        videos/grasp_<i>.mp4 (+ .json)        the video of each grasp
        side_by_side/grasp_<i>.mp4 (+ .json)  the grasp next to the gripper drawing
        sync/<video>.json             the marks of sync_video.py
        grasps.csv                    one row per grasp: its trial, its video, what was made
```

`grasp_<i>`: the trial index (`grasp/trial`), with `_a<attempt>` for a new attempt of the same grasp (after a
`server lost`). A grasp is from `t_start` (the arm above the object) to `t_end` (back above it), with
`clips.pad_*_s` around; its video is the one that has it from the closing to the opening (else: no clip).

## Steps

```bash
export GRIPPER_DATA_DIR=/usr/local/data/csirois/data/waveguide/gripper_blind
P="pixi run -e wg python experiments/waveguide/analysis"

$P/process_videos.py                       # the experiments and what is done
$P/process_videos.py --init 20261130-191252   # 1. a first processing.yaml: the videos of <data dir>/videos that overlap the
                                           #    run (by their file time), draft offsets (about 1 s off)
                                           #    then move those videos to <run>/videos/
$P/sync_video.py 20261130-191252           # 2. sync each video (below); --video NAME for the others
$P/process_videos.py 20261130-191252       # 3. the clips, then the side-by-side videos
$P/process_videos.py --all                 #    every experiment
```

`process_videos.py` options: `--steps extract` / `--steps side` (one step), `--grasps 3 12` (indices or labels),
`--force` (make everything again). Without `--force`, an output is skipped while what it was made from is unchanged
(its .json: the video, the offset, the settings), and made again if not: after a new sync, just run it again.

## Syncing a video

There is no sync event in the videos, so each one is synced by hand against the arm: `sync_video.py` steps
through the video next to the measured end-effector height and gripper width. The reference of each grasp is when
the arm has gone down `sync.motion_mm` (1 mm) after the `grasp_down` event (dashed lines).

1. It opens on the first grasp, with the draft offset. Step with Left/Right (Shift: 1 s) to the first frame where
   the arm moves down, and press **M**: the offset is now that grasp's.
2. **N** goes to the next grasp's reference with that offset: the arm should start moving there. Mark a few more
   (one near the end of the video): the offset is their mean, and the spread (shown) should be a frame or two.
3. **W** writes it to `processing.yaml` (`synced: true`) and the marks to `processing/sync/`.

## processing.yaml

```yaml
videos:
  - file: VID_20261130_191301[1].mp4
    offset_s: 6.143           # run time = video time + offset_s
    synced: false             # true once set with sync_video.py
processing:                   # the nonneg fit, as replay_gripper.py (phase_deg, threshold, average, background, ...)
  threshold: 0.5
clips: {pad_before_s: 0.5, pad_after_s: 0.5, fps: 30, crf: 20, width: null, crop: null}   # crop: [x, y, w, h]
side_by_side: {height: 960, panel_width: 460, crf: 20}
drawing:
  fingers: [[1, 2, 3, 4, 5, 6, 7], [14, 13, 12, 11, 10, 9, 8]]   # holes base -> tip; the left finger (in the video) first
  tip: down
sync: {motion_mm: 1.0, window_s: 3.0, display_size: 960}
```

Every key is optional (an unknown one is an error). `drawing.fingers` comes from the run's hole layout (`../holes.py`):
the first face group as is, the second reversed (the waveguide goes down one finger and up the other). If the
drawing's fingers are swapped, or a finger upside down, against the video, change it here.
