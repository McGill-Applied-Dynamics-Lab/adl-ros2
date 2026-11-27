# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Build & Test

Uses [Pixi](https://pixi.sh) for environment and task management. All commands must run inside the `humble` environment.

```bash
# First-time setup
pixi install
pixi run setup-colcon

# Build
pixi run -e humble build

# Test (depends on build)
pixi run -e humble test

# Smoke test installation
pixi run -e humble test-install

# Generate VS Code env file (for debugger)
pixi run gen-vscode-env
```

Build artifacts go to `build_humble/` and `install_humble/`. Tests use pytest via `colcon test --python-testing pytest`; test files live in `src/*/test/`.

The pixi environment auto-sources `install_humble/setup.sh` on activation ([scripts/activate_overlay.sh](scripts/activate_overlay.sh), POSIX so it works from bash and zsh), so no manual `source` is needed. A package newly added by a build is only visible in a fresh `pixi run` / `pixi shell`.

To run a single test file directly:
```bash
pixi run -e humble pytest src/<package>/test/test_foo.py
```

Tests for the python-only package in `python/` (`fr3_haptic`): `pixi run -e humble test-py`. The `adl-python` packages are tested in their own repo.

## Architecture

**Two-repository system:**
- **franka-server** (separate repo, mini-PC): real-time ROS2 C++ controllers, libfranka interface, hardware drivers. Never edit server-side controller logic here.
- **adl-ros2** (this repo): high-level Python client API for research workflows — control, planning, teleoperation, experiment pipelines.

**Keep all real-time loops and torque-level logic in franka-server. Keep all orchestration, planning, and research workflow code in arm_client.**

## Key Source Files

| File | Role |
|------|------|
| [src/arm_client/arm_client/robot.py](src/arm_client/arm_client/robot.py) | Primary `Robot` class — state I/O, controller switching, trajectory planning/execution, teleop helpers |
| [src/arm_client/arm_client/robot_config.py](src/arm_client/arm_client/robot_config.py) | FR3 defaults: joint names, home config, topics, IK/planner weights/limits |
| [src/arm_client/arm_client/control/controller_switcher.py](src/arm_client/arm_client/control/controller_switcher.py) | controller_manager service client (load/configure/list/switch) |
| [src/arm_client/arm_client/control/joint_trajectory_controller_client.py](src/arm_client/arm_client/control/joint_trajectory_controller_client.py) | `FollowJointTrajectory` action and joint trajectory topic publishing |
| [src/arm_client/arm_client/planning/ik_pyroki.py](src/arm_client/arm_client/planning/ik_pyroki.py) | Sequential dense IK and online planning via PyRoki + JAX/jaxls |
| [configs/controllers/](configs/controllers/) | Runtime parameter YAMLs for `osc_pd`, `joint_space`, `fr3_pose` controllers |

## ROS2 Packages in `src/`

- **arm_client** — main user-facing Python API
- **arm_interfaces** — ROS2 message/service/action definitions (ament_cmake)
- **acoustic_sensing** — TCP bridge for BeagleBone acoustic sensing
- **adg_ros2_utils** — general ROS2 utilities
- **robot_tasks** — task automation and experiment pipelines
- **robot_arm/franka_rim** — Reduced Interface Model computation for FR3

## Python-only Packages

Plain Python packages (no `package.xml`), installed into the pixi env as editable `[pypi-dependencies]` — not built by colcon.

In `python/`:

- **fr3_haptic** — haptic teleoperation of the real FR3; imports `arm_client`/`rclpy`, so it needs the colcon overlay sourced. Entry points: `fr3_teleop` (run), `fr3_plot` (figures of a saved run)

In the `external/adl-python` git submodule (`packages/`), shared with other repos — change them there, not here:

- **pyrim** — ROS-free RIM core: interface frame, `RIMCalculator`, thread-safe `RIMIntegrator`, `RIM` facade
- **haptic_teleop** — ROS-free haptic loop process, rendering methods (ZOH, linear, TDPA, proxy), devices
- **experiment_logger** — run logging and loading
- **utilities** — shared helpers

Put new code in `src/` as a colcon package if it needs ROS resources (msgs, launch, `ament_index` lookups); otherwise in `python/` with a `pyproject.toml` added to `pixi.toml`. Test with `pixi run -e humble test-py`.

## Controller Strategy

**Default precision strategy for Cartesian tracking:**
1. Generate Cartesian waypoints in Python
2. Solve sequential dense IK → joint trajectory (via PyRoki + JAX)
3. Execute through `joint_trajectory_controller`

Controller switching is explicit via controller_manager services. `Robot.home()` and trajectory execution automatically switch to `joint_trajectory_controller` when needed.

**Server-side controllers to be aware of:** `joint_trajectory_controller`, `osc_pd_controller`, `joint_space_controller`, `fr3_pose_controller`, `cartesian_impedance_controller`, `joint_impedance_controller`.

## IK and Planning

- Use PyRoki + JAX (`jax`, `jaxls`, `jaxlie`, `jax_dataclasses`) as the primary IK/planning stack.
- Preferred pattern: sequential dense IK with warm-start between waypoints and a similarity/rest cost to prevent joint flips.
- Always maintain strong pose tracking costs (position + orientation) and joint limit constraints.
- Seed each trajectory segment with the previous segment's endpoint to maintain joint continuity.
- Keep endpoint-accuracy safeguards (final-point exact IK solve).

## Robot API Patterns

- Call `Robot.wait_until_ready()` before commanding motion.
- `Robot.move_to()` dispatches based on active controller: joint-space active → IK + joint trajectory; otherwise → Cartesian interpolation + target pose publishing.
- `Robot.execute_sequence()` for ordered multi-step experiment pipelines (supports trajectories and callables).
- `Robot.online_planning()` for online IK in teleoperation loops.
- Avoid simultaneous command streams (continuous pose publishing vs. trajectory mode conflict).
- `Robot.set_target(pose, twist=None, accel=None)` sets the **reference**: the pose and its optional feedforward twist/accel are republished together (100 Hz, one timer). `target_twist`/`target_accel` are feedforward only (e.g. `osc_controller`), never a velocity command; they are not published unless given.
- `Robot.jog(linear, angular)` / `stop_jog()` send a **velocity command** on `target_jog` (only `fr3_pose_controller`, listed in `config.jog_controllers`). Exclusive with the reference: the pose is not republished from `jog()` until the next pose target.
- With `fr3_pose_controller`, send pose goals once (`set_target` / `move_to`): the controller replans a jerk-limited move (Ruckig) on every new target, limits in `configs/controllers/fr3_pose/`.

## ROS Topics/Services (arm_client)

**Published:** `target_pose` (PoseStamped), `target_joint` (JointState), `target_trajectory` (CartesianTrajectory), `target_wrench` (WrenchStamped), `target_twist` (TwistStamped, feedforward), `target_accel` (AccelStamped, feedforward), `target_jog` (TwistStamped, velocity command)

**Subscribed:** `current_pose` (PoseStamped), `joint_states` (JointState), `/fr3/franka_robot_state_broadcaster/external_wrench_in_base_frame` (WrenchStamped)

**Services:** `controller_manager/{load,configure,list,switch}_controller`

**Action:** `joint_trajectory_controller/follow_joint_trajectory`

## Data Logging

Do not assume synchronized sample counts between pose and joint streams. Always use explicit per-stream timestamps when computing derivatives, delays, or tracking error.

## Haptic Teleoperation (`fr3_haptic`)

Bilateral haptic teleoperation of the real FR3 with a Haply Inverse3, built on `haptic_teleop` and `pyrim` (adl-python). See [python/fr3_haptic/README.md](python/fr3_haptic/README.md); the docstring of [teleop.py](python/fr3_haptic/src/fr3_haptic/teleop.py) is the reference.

```bash
pixi run -e humble fr3_teleop --conf python/fr3_haptic/configs/teleop.yaml [--method ...] [--force] [--save]
pixi run -e humble fr3_demo_ui        # visitor demos (games), launcher page
pixi run -e humble fr3_scores         # offline scores of the saved game runs
```

### Architecture
The haptic loop (device, rendering method, guards, watchdog) runs in its own ROS-free process (`haptic_teleop.HapticProcess`, 1 kHz). The `fr3_teleop` process runs the robot side, and the two exchange the latest values through shared-memory mailboxes.

| Direction | What runs | Rate |
|-----------|-----------|------|
| Robot → haptic | `FR3Plant` callbacks publish the interface state from each `osc_controller` tick | `--model-update-hz` |
| Robot → haptic | `RimModelLoop` recomputes the dynamics model (`proxy-rim` only) | `--rim-update-hz` |
| Haptic → robot | `CommandLoop` streams targets to `osc_controller` | `--command-hz` |

- Coupling methods (`zoh`, `linear`, `tdpa-zoh`, `tdpa-linear`): the leader state is the controller's target, and the controller's interface-axis gains are set to the coupling `kv`, `dv`.
- Proxy methods (`proxy-rim`, `proxy-fixed-mass`, `proxy-god-object`): the proxy runs in the haptic process and is streamed as the target with a feedforward force (`-force`, clamped at `--feedforward-cap`).

### Key files
| File | Role |
|------|------|
| [python/fr3_haptic/src/fr3_haptic/teleop.py](python/fr3_haptic/src/fr3_haptic/teleop.py) | Entry point: arguments, setup, run, logging |
| [python/fr3_haptic/src/fr3_haptic/session.py](python/fr3_haptic/src/fr3_haptic/session.py) | `CommandLoop`, `RimModelLoop` |
| [python/fr3_haptic/src/fr3_haptic/plant.py](python/fr3_haptic/src/fr3_haptic/plant.py) | The real FR3 as a `haptic_teleop` plant; `freeze()` holds the robot |
| [python/fr3_haptic/src/fr3_haptic/links.py](python/fr3_haptic/src/fr3_haptic/links.py) | Simulated delays per link, 5G trace replay |
| [python/fr3_haptic/src/fr3_haptic/adapters/model_estimator_adapter.py](python/fr3_haptic/src/fr3_haptic/adapters/model_estimator_adapter.py) | Pinocchio dynamics; produces `DynModel` from live robot state |
| [python/fr3_haptic/configs/teleop.yaml](python/fr3_haptic/configs/teleop.yaml) | Defaults; every key is a CLI flag's `dest` |
| [python/fr3_haptic/src/fr3_haptic/games.py](python/fr3_haptic/src/fr3_haptic/games.py) | Visitor games (`--game`): rounds on the run's clock, the game window, `Referee` |
| [python/fr3_haptic/src/fr3_haptic/demos.py](python/fr3_haptic/src/fr3_haptic/demos.py) | `fr3_demo`: demo registry (`DEMOS`), `teleop_argv`, session runner |
| [python/fr3_haptic/src/fr3_haptic/demo_ui.py](python/fr3_haptic/src/fr3_haptic/demo_ui.py) | `fr3_demo_ui`: NiceGUI launcher (localhost); session logic in plain classes |
| [python/fr3_haptic/src/fr3_haptic/game_scores.py](python/fr3_haptic/src/fr3_haptic/game_scores.py) | `fr3_scores`: offline game scores from the robot's side |
| [external/adl-python/packages/pyrim/src/pyrim/core/](external/adl-python/packages/pyrim/src/pyrim/core/) | `RIM`, `RIMCalculator`, `RIMIntegrator`, `InterfaceFrame`, `DynModel` |

### Safety-relevant ordering in `fr3_teleop`
- Arguments are checked before the robot moves.
- Target streaming is enabled before the controller switch, so no stale target reaches the new controller.
- Forces are off unless `--force`.
- A setup that fails or is interrupted sends a freeze target and releases what it created (`_SetupUndo`); during the run, the `finally` blocks do.
- The haptic watchdog freezes the robot when plant samples go stale (`--plant-max-age-ms`).

### Visitor demos (games)
Sessions of short games for visitors: `fr3_demo_ui` (launcher page at `http://127.0.0.1:8090`) or `fr3_demo <demo> --user <id>`; runs saved under `~/data/franka/demos/<demo>/<user>/`; scored offline with `fr3_scores`. Procedure in the README ("Demos for visitors").
- The game window shows only the operator's side (felt force, time), never the table or the hand's height: that would give P-P the table's position. Keep it so when adding games.
- Scores are robot-side, each robot sample matched to the action that caused it (first target of each haptic tick, as the rim-delays E6 metrics), never the felt force alone.
- Every game run sets a floor 30 mm under the table on the commanded position (`--interface-min`), which bounds the push of any method.
- A new demo is a `Demo` entry in `demos.py` (`base` flags, `params`, `to_flags`); the launcher and `fr3_demo` pick it up.
- Rehearse without the robot: `experiments/rim-delays/sim_teleop.py` takes the same flags (`--game`, `--start-prompt`).

### Key tuning parameters
- `contact_surface`: height of the physical surface on the interface axis, robot base frame; must be set for each setup (proxy methods).
- `kv` / `dv`: coupling stiffness and damping.
- `force_gain`, `max_i3_force`: force scale and clamp at the handle.

## Development Conventions

- Extend `Robot` and the planning/control helper modules rather than duplicating ROS plumbing in new packages.
- Reuse existing controller parameter clients and config YAMLs — do not hardcode gains in scripts.
- When adding new controller support, update both the arm_client API surface/config references and the server-side controller configuration/launch assumptions.
- Reference examples in `examples/` (especially `00_home.py`, `02_move_to.py`, `07_follow_trajectory.py`, `08_execute_sequence.py`) to stay aligned with current API behavior.
