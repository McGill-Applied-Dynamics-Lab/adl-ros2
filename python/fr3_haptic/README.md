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
| `method` | Rendering method (`zoh`, `linear`, `tdpa-zoh`, `tdpa-linear`, `proxy-rim`, `proxy-fixed-mass`), coupling stiffness `kv` and damping `dv`, `contact_surface` for the proxy methods |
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
| [live.py](src/fr3_haptic/live.py) | Live view in Foxglove (`ws://localhost:8766`, layout in [configs/foxglove_live_layout.json](configs/foxglove_live_layout.json)) |
| [recorder.py](src/fr3_haptic/recorder.py) | Robot-side topics recorded during a run |
| [adapters/model_estimator_adapter.py](src/fr3_haptic/adapters/model_estimator_adapter.py) | Pinocchio dynamics from the live robot state, as a `pyrim.DynModel` |
| [plot_run.py](src/fr3_haptic/plot_run.py) | `fr3_plot`: figures and summary of a saved run |

## Data

`--save` writes `samples.mcap` and `metadata.json` to `<output-dir>/<run-name>/`
(`data/fr3_haptic/run_<date>_<time>` by default). The metadata holds every argument, the
controller's parameters read back after setup, the delays, and why the run stopped.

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
