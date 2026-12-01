# Analysis of the blind gripper experiments

Offline processing of the runs of `wg_gripper_demo_blind.py` (see `../gripper_demo.md`). For now: the videos. Each
script's docstring is the reference.

| File | Role |
|---|---|
| `experiment.py` | An experiment folder, its `processing.yaml`, its grasps; video reading/writing (OpenCV in, ffmpeg out) |
| `process_videos.py` | The video of each grasp, and the grasp next to the waveguide drawing |
| `sync_video.py` | Sync a video by hand, frame by frame; writes the offset to `processing.yaml` |
| `gripper_drawing.py` | The waveguide on the finger pad, its holes coloured by their amplitude: the paper figure's scheme (05_gripper_demo.ipynb) |

Tests: `pixi run -e wg pytest experiments/waveguide/tests/test_analysis.py`.

## Experiment folders

The experiments are under `$GRIPPER_DATA_DIR` (default `~/data/waveguide/gripper_blind`; every script also takes
`--data-dir`):

```
<data dir>/processing.yaml                                the settings of all the experiments
<data dir>/<run, e.g. 20261130-191252>/
    samples.mcap, metadata.json, calibration_1.npz, ...   the recording
    videos/                                               the videos taken during the run (phone, ...)
    processing.yaml                                       its videos and offsets (+ its own settings, if any)
    processing/                                           everything made from it
        settings.yaml                 the settings in effect (shared + its own), as last processed
        processed.npz (+ .json)       the nonneg fit of the raw frames (section `processing`)
        videos/grasp_<i>.mp4 (+ .json)        the video of each grasp
        side_by_side/grasp_<i>.mp4 (+ .json)  the grasp next to the waveguide drawing
        panel/grasp_<i>.mp4, .png     the drawing alone (`--steps panel`: to check it, no video needed)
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
                                           #    run (by their file time), draft offsets (about 1 s off); and the shared
                                           #    <data dir>/processing.yaml if there is none. Then move those videos to
                                           #    <run>/videos/
$P/sync_video.py 20261130-191252           # 2. sync each video (below); --video NAME for the others
$P/process_videos.py 20261130-191252       # 3. the clips, then the side-by-side videos
$P/process_videos.py --all                 #    every experiment
```

`process_videos.py` options: `--steps extract` / `--steps side` (one step), `--grasps 3 12` (indices or labels),
`--force` (make everything again). Without `--force`, an output is skipped while what it was made from is unchanged
(its .json: the video, the offset, the settings), and made again if not: after a new sync, just run it again.

**Checking the drawing** (no video or sync needed): `$P/process_videos.py 20261130-191252 --grasps 1 --steps panel`
writes `processing/panel/grasp_01.mp4` (the drawing over the grasp) and `grasp_01.png` (the middle of the hold).
Change `drawing` / `side_by_side.panel_width` / `processing` in the shared file and run it again.

## The drawing

As the paper figure (WAVEGUIDE_HOLES_PROJECT `paper_analysis/05_gripper_demo.ipynb`, `draw_waveguide`): the sensor is
on one finger pad, so the gripper width is not drawn. The U-shaped waveguide (`drawing.legs`: each leg's holes from
the palm to the fingertip, the left one first), the holes coloured with the paper's map (`cmap_by`, 0 to
`processing.max_amplitude`), outlined black when reported (above `processing.threshold`), the hole numbers at the leg
ends (`drawing.labels: all` for all of them); the figure's proportions and Computer Modern (matplotlib's cmr10, no
LaTeX needed).

- `side_by_side.text`: over the drawing, `demo` (default) the cube's place only ("0 mm offset, 30 mm depth", as the
  figure's cells); `debug` the grasp and round, the time from the grasp start and its step, the reported holes, the
  experiment, the trial's status and a draft sync.
- `side_by_side.trace` (default `false`): under the drawing, the amplitude of the grasp's holes over time, as the
  figure's panel (b): the holes reported while held (mean from 0.3 s after the fingers stop to the opening, above the
  threshold), the threshold dashed, Closing / Holding / Opening shaded, a cursor at the frame's time.

The outputs are made again when the drawing's code changes (its hash is in their .json).

## Syncing a video

There is no sync event in the videos, so each one is synced by hand against the arm: `sync_video.py` steps
through the video next to the measured end-effector height and gripper width. The reference of each grasp is when
the arm has gone down `sync.motion_mm` (1 mm) after the `grasp_down` event (dashed lines).

1. It opens on the first grasp, with the draft offset. Step with Left/Right (Shift: 1 s) to the first frame where
   the arm moves down, and press **M**: the offset is now that grasp's.
2. **N** goes to the next grasp's reference with that offset: the arm should start moving there. Mark a few more
   (one near the end of the video): the offset is their mean, and the spread (shown) should be a frame or two.
3. **W** writes it to `processing.yaml` (`synced: true`) and the marks to `processing/sync/`.

## Settings: two processing.yaml

The settings are the defaults, then `<data dir>/processing.yaml` (all the experiments), then the experiment's own
`processing.yaml`: each one changes only the keys it gives. Every key is optional; an unknown one is an error.

`<data dir>/processing.yaml`, shared (every section but `videos`):

```yaml
processing:                   # the nonneg fit, as replay_gripper.py (phase_deg, threshold, average, background, ...)
  threshold: 0.3             # as the paper figure (THRESHOLD)
  max_amplitude: 1.0         # top of the colour scale (AMPLITUDE_MAX)
clips: {pad_before_s: 0.5, pad_after_s: 0.5, fps: 30, crf: 20, width: null, crop: null}   # crop: [x, y, w, h]
side_by_side: {height: 960, panel_width: 720, crf: 20, text: demo, trace: false}   # text: demo or debug
drawing:
  legs: [[1, 2, 3, 4, 5, 6, 7], [14, 13, 12, 11, 10, 9, 8]]   # holes palm -> fingertip; the left leg first
  tip: down
  labels: ends
sync: {motion_mm: 1.0, window_s: 3.0, display_size: 960}
```

`<run>/processing.yaml`, the experiment's:

```yaml
videos:
  - file: VID_20261130_191301.mp4
    offset_s: 6.143           # run time = video time + offset_s
    synced: false             # true once set with sync_video.py
processing: {threshold: 0.6}  # optional: only for this experiment (the other keys stay the shared ones)
```

Changing the shared file makes the outputs it changes again, in every experiment, on the next run of
`process_videos.py` (each output's .json keeps the settings it was made with). `processing/settings.yaml` shows
what an experiment was processed with.

`drawing.legs` comes from the run's hole layout (`../holes.py`): the first face group as is, the second reversed (the
waveguide goes down one leg and up the other, around the fingertip).
