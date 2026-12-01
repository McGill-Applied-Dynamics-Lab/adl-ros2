# Gripper demo: testing steps

Two scripts, same set-up (the waveguide along the Franka Hand fingers: holes 1-10 and 20-29 on the inner faces,
11-19 across the fingertips):

| Script | The sensor | Use |
| --- | --- | --- |
| `wg_gripper_demo_blind.py` | only records (raw frames) | the demo recordings: grasps an object (`--object`: a cube, a cylinder, ...) by force at its known top, processing tuned offline, video (`--camera`) |
| `wg_gripper_demo.py` | drives the robot | surface search (stops on a fingertip hole), grasps stopped on a face hole |

Commands from the root of adl-ros2 unless said otherwise; `pywg` commands (`wg ...`) from
`WAVEGUIDE_HOLES_PROJECT-pywg/sensors/calibration/`. Only one program can hold the Teensy's USB port at a time: close
`wg connect` / `wg live` before a demo.

## 0. Once per machine / worktree

```bash
git submodule update --init --recursive     # external/WAVEGUIDE_HOLES_PROJECT (pywg) and external/adl-python
pixi install -e wg                          # pywg, pyrealsense2, ...
pixi run -e wg build                        # arm_client
```

- Run the demos from a shell of **this** checkout (`pixi shell -e wg` here, or `pixi run -e wg ...`): a shell started
  in another checkout has another environment (`No module named 'pywg'`). Check with `which python`.
- Camera (D435/D435f), on the computer it plugs into: librealsense's udev rules once (sudo), then replug, on a USB 3
  port:
  ```bash
  sudo cp 99-realsense-libusb.rules /etc/udev/rules.d/     # from github.com/IntelRealSense/librealsense, config/
  sudo udevadm control --reload-rules && sudo udevadm trigger
  ```

## 1. Sensor

1. **Power the Teensy with the sensor disconnected** (the rangefinder calibrates at power-up), then connect it.
2. **Check the connection** against the calibration's background; adjust until **MATCH**:
   ```bash
   wg connect --cal gripper_25-11.npz
   ```
3. **Calibrate** if the set-up changed (new connection, no MATCH): see `sensor_setup.md` (`wg calibrate`). Then
   point the demos at the new `.npz` (step 6, `sensor.calibration_path`).
4. **Check the detection**, gripper open, then pressing holes by hand:
   ```bash
   wg live --cal gripper_25-11.npz --link usb --usb                                   # fit on the Teensy
   wg live --cal gripper_25-11.npz --processing pc --phase 30 --threshold 0.5 --average 1   # fit on the PC
   ```
   - Untouched: every bar well under the threshold (dashed line). Note the largest untouched amplitude.
   - A press: its hole near 1.0, the others low. B re-records the background.
   - `--processing pc` is what the demos run with `sensor.processing: pc`: use the same `phase` / `threshold` /
     `average` / `background-cycles` as their `sensor:` section. Options can go in a file: `wg live --config
     live.yaml` (`wg live --dump-config` prints them).
5. **Same check with the demo's own code** (no robot), if needed:
   ```bash
   pixi run -e wg python experiments/waveguide/touch.py --input pywg --processing pc --phase-deg 30
   ```

## 2. Camera

```bash
pixi run -e wg python experiments/waveguide/camera.py --seconds 5 --out /tmp/cam
pixi run -e wg python experiments/waveguide/camera.py --preview --seconds 0 --out /tmp/cam   # live view, to place it
```
Check: ~30 frames/s printed, `/tmp/cam/camera.mp4` shows the gripper and the cube, `camera_frames.csv` has
consecutive `frame_number`s (a skip in the first frames, while the camera settles, is normal). Place the camera so
the fingers and the cube are both in view during a grasp.

USB 2 works, with fewer modes: `camera.py --list` prints them (a D435 on USB 2.1: 640x480 up to 30 fps, 1280x720 up
to 15). A mode it does not offer is replaced by the closest one (the rate kept if possible), printed at the start.
Choose with `--width/--height/--fps` here, `--camera-size 1280x720 --camera-fps 15` in the blind demo.

## 3. Measure

| What | How | Where it goes |
| --- | --- | --- |
For each object (blind demo: `objects.<name>.*`; main demo, the cube: `cube.*`):

| What | How | Where it goes |
| --- | --- | --- |
| Centre `xy` (base frame, m) | Move the end-effector over the object's centre (hand guiding or jog), read `robot.end_effector_pose.position[:2]` | `objects.<name>.xy` / `cube.xy` |
| Width `size` (m) between the fingers at yaw 0 (box: side; round: diameter), and `shape` (`box` / `round`) | Calliper | `objects.<name>.size`, `.shape` / `cube.size` |
| Top `top` (m): end-effector z with the **closed** fingertips touching the top | Close the gripper, bring the fingertips onto the top, read `robot.end_effector_pose.position[2]`; or run the main demo with `--surface-only` over it and take its `Cube top at z = ...` | `objects.<name>.top` (blind) / `cube.top_guess` (main demo, the search starts 3 cm above) |
| Gripper width on the object | The `Grasped: width ...` line of a blind run (or `Contact at ...` of the main demo) vs `size` | check `grasp_epsilon`; the waveguide's thickness makes it smaller than `size`; a grasp's own `width` for odd shapes |
| Largest untouched amplitude | `wg live` (step 1.4) | `sensor.threshold` above it (main demo: it stops the robot) |

The object must not move between grasps (tape it): its `top` and `xy` are used for every grasp.

## 4. Blind demo (`wg_gripper_demo_blind.py`)

Config: `experiments/waveguide/configs/gripper_demo_blind.yaml` (copy it per set-up). Describe each object under
`objects:` (its `xy`, `size`, `top`, `shape` and its own `grasps:` list), choose one with `blind.object` (or
`--object NAME`), and set `sensor.calibration_path`. One run grasps one object: change objects between runs.

```bash
B="pixi run -e wg python experiments/waveguide/wg_gripper_demo_blind.py --config experiments/waveguide/configs/gripper_demo_blind.yaml"

$B --dump-config                                              # check every setting
$B --object cylinder --dump-config                            # another object of the config
$B --no-sensor --no-record --repetitions 1 --grasps center_d20  # arm and gripper only: positions, depth, grasp
$B --no-record --repetitions 1 --live-plot                    # + the sensor, nothing saved
$B --repetitions 1 --live-plot --camera --notes "dry run"     # + recording and video (shown live on the right)
$B --camera --notes "cube 50 mm, take 1"                      # the run
```

Watch at each step:
- **Arm only**: the fingers straddle the cube when going down (not landing on it); the depth is right; `Grasped:
  width ...` (not `Missed`); the grasp does not push the object. Too high or too low: `objects.<name>.top` (or
  `--top`); off to a side: `.xy`; `Missed`: `.size`, `.shape`, the grasp's `width`, or `blind.grasp_epsilon`.
- **With the sensor**: in the live plot, the face holes rise while grasped and drop when released; nothing during
  the quiet windows (`Quiet 1 s ...`). If the quiet windows are not quiet: something touches the waveguide, or the
  arm is still moving (`blind.settle_s`, `blind.quiet_s`).
- **Recording**: the last line, `Recorded to ~/data/waveguide/gripper_blind/<date-time>`. The folder: `samples.mcap`
  (raw frames, PC fit, backgrounds, arm/gripper state, events, one `grasp/trial` per grasp), `settings.yaml` (the
  settings used), the config file and the calibration copied, `camera.mp4` and `camera_frames.csv`.

Stop: Ctrl+C, or close the live plot (stops at the next step; a move or the hold ends first). The arm holds its last
target, the gripper its width.

**franka-server stops during a run** (its pose / joint / gripper states quiet for `blind.server_timeout_s`, 1 s):
the grasp is recorded as `server lost: ...` and the terminal shows a banner and asks:
- `c`: restart the server first, then type c. The script waits for the server (`blind.server_wait_s`, then asks
  again), activates `fr3_pose_controller` again, opens the gripper, goes up from where the arm is, and redoes the
  interrupted grasp (recorded with `attempt: 1`); the run goes on.
- `s`: the run is saved (recording closed: `Recorded to ...`) and the script stops.

A grasp that fails while the server is alive stays a `missed`. The sensor and the camera keep recording during the
pause. A loss outside a grasp (start, homing) stops and saves the run.

## 5. Main demo, the sensor in the loop (`wg_gripper_demo.py`)
**This was not run**

Config: `experiments/waveguide/configs/gripper_demo.yaml`. Set `cube.xy`, `cube.size`, `cube.top_guess` (within
±3 cm), `sensor.calibration_path`.

```bash
D="pixi run -e wg python experiments/waveguide/wg_gripper_demo.py --config experiments/waveguide/configs/gripper_demo.yaml"

$D --dump-config
$D --input terminal --no-record --repetitions 1          # no sensor: type `t bottom` / `t face` for the contacts
$D --surface-only --no-record --live-plot                # cube top search only: note "Cube top at z = ..."
$D --repetitions 1 --live-plot --notes "dry run"
$D --notes "cube 50 mm, take 1"
```

The prints while the gripper closes (every 0.2 s: width, covered holes, peak amplitudes per group, data age) show why
it stops or not. `Face holes [...] covered during the fast close`: `cube.size` too small, or false contacts
(`sensor.threshold`, the background). It never stops: the covered holes are not face holes (see the prints).

## 6. Offline processing (`replay_gripper.py`)

The recorded raw frames do not depend on the calibration nor on the live processing: process them again with any
settings. Config: `experiments/waveguide/configs/replay.yaml` (sections `processing`, `video`, `export`).

```bash
R="pixi run -e wg python experiments/waveguide/replay_gripper.py"
RUN=~/data/waveguide/gripper_blind/<date-time>

$R $RUN                                                   # viewer: heatmap, gripper, bars, run defaults
$R $RUN --config experiments/waveguide/configs/replay.yaml   # edit the file, press R in the viewer to redo
$R $RUN --phase-deg 20 --threshold 0.4 --average 3        # options win over the file
$R $RUN --video take1.mp4 --video-s 4.2                   # phone video; 4.2 s = the tap in the video
$R $RUN --config ... --export take1_heatmap.mp4 --no-show # the video next to the heatmap, moving cursor
$R $RUN --save overview.png --no-show                     # one figure of the whole run
```

- **Settings to tune**: `processing.phase_deg`, `threshold`, `average`; `background` (`quiet`: each quiet window
  of the blind demo, used until the next one; `recorded`: the run's own backgrounds; `start`: one for the whole
  run), `quiet_skip_s`; `calibration` (default: the run's copy; a newer one made with the same connection works).
- **Video sync**: tap the waveguide on camera at the start of the run. `video_s` = the tap's time in the video;
  `run_s: tap` finds it in the raw frames (or give `run_s`, or `offset_s` directly: run time = video time + offset).
  Check against the grasps: the fingers closing on video vs the orange spans / the gripper width. Phone HEVC that
  OpenCV cannot read: `ffmpeg -i in.mov -c:v libx264 -crf 18 out.mp4`.
- **Viewer**: Space play/pause, Left/Right a frame (Shift: 1 s), Home/End, click or drag to move the cursor, R
  reload the config and process again, Q quit. Grey: quiet windows; orange: grasps (closing to opening).
- **Results** in `<run>/replay/`: `processed.npz` (t, amplitudes, explained, hole_ids) and `settings.yaml`.
- **Videos of the experiments** (each grasp's video, next to the gripper drawing; syncing a video by hand):
  `analysis/` (see `analysis/README.md`).

## 7. Where to change things

Order: the script's defaults, then the YAML (`--config`), then the command line options (they win). `--dump-config`
prints what is in effect; a recorded run keeps it as `settings.yaml`.

| What | YAML key | Option | Default in |
| --- | --- | --- | --- |
| Objects (blind): centre, width, top, shape, grasps | `objects.<name>.xy`, `.size`, `.top`, `.shape`, `.grasps` | `--top` (the selected object's) | `GraspObject` (`wg_gripper_demo_blind.py`) |
| Object grasped (blind) | `blind.object` | `--object` | `cube` |
| Hole layout (which holes are on each finger face / the fingertips) | `layout` (`auto`: from the calibration's holes; `gripper_14`: 7 per face, no fingertips; `gripper_29`) | | `holes.py` (`LAYOUTS`; add one for a new waveguide) |
| Cube centre, side (main) | `cube.xy`, `cube.size` | | `CUBE_XY`, `CUBE_SIZE` (`wg_gripper_demo.py`) |
| Cube top guess (main) | `cube.top_guess` | | `CUBE_TOP_GUESS` |
| Grasp positions | blind: `objects.<name>.grasps`; main: `grasps:` (`name`, `depth`, `yaw_deg`, `lateral`; blind: `width`) | `--grasps <names>` picks some | `GRASPS` |
| Rounds | `repetitions` | `--repetitions` | `REPETITIONS` |
| Blind: speeds, force, quiet windows, hold | `blind.*` (`move_speed`, `descend_speed`, `grasp_speed`, `grasp_force`, `grasp_epsilon`, `quiet_s`, `hold_s`, ...) | | `BlindConfig` (`wg_gripper_demo_blind.py`) |
| Main: speeds, search, closing, squeeze | `demo.*` (`move_speed`, `grasp_step`, `contact_speed`, `fast_margin`, `squeeze_mm`, ...) | | `GripperDemoConfig` (`wg_gripper_demo.py`) |
| Calibration | `sensor.calibration_path` | `--sensor-calibration` | `PywgConfig` (`touch.py`) |
| Where the fit runs | `sensor.processing` (`teensy` / `pc`), `sensor.teensy_maps` | `--processing`, `--no-teensy-maps` | `PywgConfig` |
| Fit parameters | `sensor.phase_deg`, `sensor.threshold`, `sensor.average`, `sensor.background_cycles` | `--phase-deg`, `--threshold`, `--average`, `--background-cycles` | `PywgConfig` (None: pywg's 30 deg, 0.5) |
| Arm controller limits | | | `configs/controllers/fr3_pose/default.yaml` (`max_angular_speed` mirrors it) |
| Live plot, recording, video | | `--live-plot` (with `--camera`: the video beside it; with `--no-sensor`: the video only), `--no-record`, `--notes`, `--camera`, `--camera-size`, `--camera-fps` | |
| Without the sensor | | blind: `--no-sensor`; main: `--input terminal` | |

`wg live` options (sensor checks) are its own: `wg live --help`, or a YAML of its long option names (`phase: 25`,
`background-cycles: 10`, `cal: x.npz`) with `--config`.
