# fr3_haptic

Haptic teleoperation of the real Franka Research 3 with a Haply Inverse3, built on
`haptic_teleop` (adl-python). The Inverse3 drives the robot along an interface axis, and the
force is rendered at the handle by one of several methods, with optional simulated delays on
both links.

The earlier RIM orchestrator (`fr3_haptic` command, `bench/`, its own logger) is on the
`archive/legacy-ros-packages` branch.

## Requirements

- The `humble` pixi environment with the workspace built (`pixi run -e humble build`): the
  package imports `arm_client`.
- franka-server running with `osc_controller`.
- Haply's Inlet service for the Inverse3 (not needed with `--device scripted`).

The package is installed in the pixi environment (editable), with `pyrim`, `haptic_teleop`,
`experiment_logger` and `utilities` from the `external/adl-python` submodule.

## Running

```bash
# Defaults from the YAML; the command line overrides it
pixi run -e humble fr3_teleop --conf python/fr3_haptic/configs/teleop.yaml

# Another method, with the force rendered at the handle
pixi run -e humble fr3_teleop --conf python/fr3_haptic/configs/teleop.yaml --method linear --force

# Save the run (MCAP + metadata)
pixi run -e humble fr3_teleop --conf python/fr3_haptic/configs/teleop.yaml --save

# All flags
pixi run -e humble fr3_teleop --help
```

**Forces are off unless `--force`.** Run without it first: the arm should follow the handle
along the interface axis. The force then fades in over `--force-ramp-s`.

Every key of [configs/teleop.yaml](configs/teleop.yaml) is a command-line flag (its `dest`
name). Priority is command line, then YAML, then the flag's default.

| Group | What it sets |
|-------|--------------|
| `method` | Rendering method (`zoh`, `linear`, `tdpa-zoh`, `tdpa-linear`, `tdpa2-zoh`, `tdpa2-linear`, `proxy-god-object`, `proxy-fixed-mass`, `proxy-rim`), coupling stiffness `kv` and damping `dv`, `contact_surface` for the proxy methods |
| `rates` | Haptic loop, robot → haptic updates, RIM model updates, haptic → robot commands |
| `delays` | Simulated delay and jitter per link, or a recorded trace (`--delay-trace 5g` replays [data/5G-data.csv](data/5G-data.csv)) |
| `interface` | Interface axes and the bounds on the commanded position |
| `inverse3` | Device URI, axis mapping, workspace scale, force gain and clamp |
| `safety` | Guards in the haptic loop, and the watchdog that freezes the robot when its samples go stale |
| `script` | The scripted operator (`--device scripted`): a programmed leader instead of a hand |

### Before a run on the robot

1. For a proxy method, set `contact_surface` to the height of the physical surface on the
   interface axis, in the robot base frame.
2. Check the `axes` mapping of the Inverse3 without `--force`.
3. Check the printed "felt" stiffness (`kv · scale · force_gain`) before enabling `--force`.

## Demos for visitors

Short games that let a visitor feel the difference between the methods under delay. A session is
one demo for one player over a list of conditions (method × round-trip delay): an unsaved
practice run (P-P, no delay), then the conditions in a random order, the method hidden until each
run is over. Every run is saved under `~/data/franka/demos/<demo>/<user>/`.

| Demo | The player | Scored on (offline, robot side) |
|------|------------|---------------------------------|
| `force-target` | per round, presses to a target force (5, 10, 15 N) and holds it 2 s; the bar is the felt force | did the robot hold the band; the robot's force while the player held the felt band |
| `landing` | per round, on GO, touches the table as fast as possible, gently; nothing shows where the table is | time from GO to the robot's contact; its peak force |
| `guided` | follows E6's taps and holds | E6's contact metrics (`experiments/rim-delays`) |

### Running a session

1. Start franka-server with `osc_controller` and Haply's Inlet service (as for `fr3_teleop`).
2. Open the launcher: `pixi run -e humble fr3_demo_ui` (a page at `http://127.0.0.1:8090`).
3. Pick the demo, check its parameters, type the player's id, pick the methods and delays
   (850 ms round trip is a good default: P-P is hard, still playable).
4. Start session. On the real robot it asks that the workspace be clear: each run first moves the
   arm to the start, then waits. Press **START TRIAL** once the player holds the handle; the
   game window opens beside it.
5. After each blind run the page shows "that was: <method>, <delay>". **Stop run** stops the
   current run safely (the robot freezes, the run is saved) and pauses the session; **Quit
   session** ends it.
6. Score the runs afterwards: `pixi run -e humble fr3_scores` (below).

The same session without the launcher, from a terminal (Enter at each run's prompt starts it):

```bash
pixi run -e humble fr3_demo --list                                   # demos and their parameters (JSON)
pixi run -e humble fr3_demo force-target --user alice --methods zoh proxy-god-object proxy-rim --rtts 850
pixi run -e humble fr3_demo landing --user bob --set rounds=5 hover_mm=60 --dry-run
```

**Rehearse on the simulated arm** (no robot): tick *Simulated robot* in the launcher, device
`inverse3` for a hand on the handle, or run a game directly:

```bash
pixi run -e humble python experiments/rim-delays/sim_teleop.py --conf python/fr3_haptic/configs/teleop.yaml \
    --device inverse3 --method proxy-rim --interface-axis xyz --lock-axes xy --contact-surface 0.083 \
    --game force-target --force --seconds 60
```

### The games

The game window ([games.py](src/fr3_haptic/games.py)) shows only the operator's side: the felt
force and the time, never the table or the hand's height (that would give P-P the table's
position). The rounds run on a fixed timeline, the same for every method and delay, stored in the
run's `metadata.json` (`game`).

- Under delay, P-P's bar also shows the drag of the lagging robot (≈ K v T) in free air: the bar
  can be in the band while the robot is not touching. That is P-P's failure, and the score shows it.
- A landing touch counts only as a new contact after GO: a hand resting on the table at GO must
  lift first (the countdown says so). The score applies the same rule to the robot.
- Every game run sets a floor 30 mm under the table on the commanded position (`max_depth_mm`),
  which bounds how hard any method can push.
- Only z is teleoperated (`--lock-axes xy`, a light spring centres the handle), as in E6.

### Scores

`fr3_scores` scores every saved game run from what the robot did, each robot sample matched to
the player's action that caused it (the first target published from each haptic tick: the
measured command delay, as in E6):

```bash
pixi run -e humble fr3_scores                       # every run under ~/data/franka/demos
pixi run -e humble fr3_scores ~/data/franka/demos/landing/alice --gentle-n 15
```

| Demo | Per round |
|------|-----------|
| `force-target` | `robot_held` (the robot in the band for `hold_s`), `robot_err_at_felt_hold_N` (the robot's force while the player held the felt band, minus the target), `robot_to_band_s`, peak and overshoot |
| `landing` | `robot_contact_s` (GO → the robot touches, delay included), `robot_contact_after_action_s` (delay excluded), peak force within 1 s, impact speed, `gentle` (peak ≤ `--gentle-n`), `robot_on_table_at_go` |

It writes `rounds.csv` and `runs.csv` to `<root>/scores/` and prints the summary per demo, method
and delay. The table force is the simulated contact force in a sim run, and on the robot
`-task_force_z` while the tool is within 2 mm of the table (the controller's push, quasi-static).
Expect the proxy methods' robot force a little below the felt one in contact (≈ 1–3 N): the
robot's position gain resists sinking into the table.

## How it works

The haptic loop (device, rendering method, guards, watchdog) runs in its own process
(`haptic_teleop.HapticProcess`) that imports no ROS. This process runs the robot side, one
loop per direction, and they exchange the latest values through shared memory.

| Direction | What runs | Rate |
|-----------|-----------|------|
| Robot → haptic | `FR3Plant` callbacks publish the interface state (`x_i`, `v_i`, `λ`) from each controller tick | `--model-update-hz` |
| Robot → haptic | `RimModelLoop` recomputes the dynamics model (`proxy-rim` only) | `--rim-update-hz` |
| Haptic → robot | `CommandLoop` streams the targets to `osc_controller` | `--command-hz` |

The coupling methods stream the leader state as the controller's target, with the
interface-axis gains set to `kv`, `dv`. The proxy methods stream the proxy state and a
feedforward force.

If the setup fails (or is interrupted) before the run starts, the robot is sent a freeze
target and everything the setup created is released. During the run, the haptic watchdog
freezes the robot when plant samples are older than `--plant-max-age-ms`.

## Modules

| Module | Role |
|--------|------|
| [teleop.py](src/fr3_haptic/teleop.py) | `fr3_teleop` entry point: arguments, setup, run, logging. Its docstring is the reference |
| [session.py](src/fr3_haptic/session.py) | `CommandLoop` and `RimModelLoop` |
| [plant.py](src/fr3_haptic/plant.py) | The real FR3 as a `haptic_teleop` plant |
| [port.py](src/fr3_haptic/port.py) | Two-port TDPA, robot end |
| [links.py](src/fr3_haptic/links.py) | Simulated delays on the two links |
| [scripted.py](src/fr3_haptic/scripted.py) | Programmed operator |
| [guide.py](src/fr3_haptic/guide.py) | Operator guide window for hand-in-the-loop contact runs |
| [games.py](src/fr3_haptic/games.py) | Visitor games (`--game force-target / landing`): rounds on the run's clock, their window |
| [demos.py](src/fr3_haptic/demos.py) | `fr3_demo`: the demo registry and the session runner (user id, conditions, blind order) |
| [demo_ui.py](src/fr3_haptic/demo_ui.py) | `fr3_demo_ui`: the launcher page (NiceGUI, localhost) |
| [game_scores.py](src/fr3_haptic/game_scores.py) | `fr3_scores`: offline scores of the game runs, from the robot's side |
| [live.py](src/fr3_haptic/live.py) | Live view in Foxglove (`ws://localhost:8766`, layout in [configs/foxglove_live_layout.json](configs/foxglove_live_layout.json)) |
| [recorder.py](src/fr3_haptic/recorder.py) | Robot-side topics recorded during a run |
| [adapters/model_estimator_adapter.py](src/fr3_haptic/adapters/model_estimator_adapter.py) | Pinocchio dynamics from the live robot state, as a `pyrim.DynModel` |
| [plot_run.py](src/fr3_haptic/plot_run.py) | `fr3_plot`: figures and summary of a saved run |

## Data

`--save` writes `samples.mcap` and `metadata.json` to `<output-dir>/<run-name>/`
(`data/fr3_haptic/run_<date>_<time>` by default). The metadata holds every argument, the
controller's parameters read back after setup, the delays, and why the run stopped. A game run
also has its rounds (`game`) and the player (`args.operator`); a demo session writes one line per
run to `session_log.jsonl` in the player's folder.

```bash
pixi run -e humble fr3_plot                # latest run in the default output dir
pixi run -e humble fr3_plot <run_dir> --figs tracking,torques --t0 2 --t1 8
pixi run -e humble fr3_plot <run_dir> --save
```

Load a run in Python with `experiment_logger.load_streams`.

## Tests

```bash
pixi run -e humble test-py
```
