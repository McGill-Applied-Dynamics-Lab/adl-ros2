"""Waveguide Demo 2b - Gripper, blind: grasp objects with the sensor only recording, for offline processing

Same set-up as wg_gripper_demo.py (the waveguide along the Franka Hand fingers, holes 1-10 and 20-29 on the inner
faces, 11-19 across the fingertips), but the sensor does not drive anything: the object's top is known (measured once)
and each grasp closes with the gripper's force-limited grasp at the object's width. The waveguide's raw frames are
recorded the whole time (and fitted on the PC for the live plot), with the arm and gripper state and the events, so
the processing can be tuned afterwards on the recording (replay_gripper.py), next to the video.

The objects are described in the config (`objects`: a name for each, its position, width, measured top, shape and
its own grasp positions); a run grasps one of them (`blind.object`, or `--object NAME`). For each of its grasps
(`repetitions` rounds):
1. above the grasp position (object top + `clearance`), gripper open;
2. quiet: `quiet_s` without moving, nothing touching the waveguide (a background, for the offline processing; the
   live plot records its own then);
3. down to `depth` below the top, at `descend_speed`;
4. grasp: close at `grasp_speed` until the fingers hold the object with `grasp_force` (succeeds if they stop within
   `grasp_epsilon` of its width at that grasp);
5. hold `hold_s`, open, up.

franka-server lost (its state streams quiet for `server_timeout_s`, server_watch.py) during a grasp: the grasp is
recorded as "server lost", and the terminal asks: continue (once you restarted the server: it waits for it, activates
the controller again, opens the gripper, goes up, and redoes that grasp) or save and stop. The status line of the live
plot says so too.

Settings: the defaults below, then a YAML file (`--config`, sections `objects`, `repetitions`, `blind` and `sensor`,
see configs/gripper_demo_blind.yaml), then the command line. Each object needs its `top`: the end-effector z when
the closed fingertips touch its top (jog them onto it and read `robot.end_effector_pose.position[2]`, or take the
"Cube top at z = ..." of a wg_gripper_demo.py --surface-only run over it).

The run (~/data/waveguide/gripper_blind/<date-time>/, recording.GripperRecorder streams) also has `settings.yaml`
(every setting used, all the objects, `blind.object` the one grasped), the config file copied, and with `--camera`
`camera.mp4` and `camera_frames.csv`.

    pixi run -e wg python experiments/waveguide/wg_gripper_demo_blind.py --config experiments/waveguide/configs/gripper_demo_blind.yaml
    pixi run -e wg python experiments/waveguide/wg_gripper_demo_blind.py --config ... --object cylinder --live-plot
    pixi run -e wg python experiments/waveguide/wg_gripper_demo_blind.py --config ... --object cube --grasps center_d20
    pixi run -e wg python experiments/waveguide/wg_gripper_demo_blind.py --config ... --dump-config
"""

import argparse
import json
import threading
import time
from dataclasses import asdict, dataclass, field, fields, replace
from pathlib import Path

import numpy as np
from camera import CameraConfig, D435Recorder
from holes import layout_for
from scipy.spatial.transform import Rotation
from server_watch import ServerLost, ServerWatch, ask_continue
from touch import PywgConfig, PywgTouchSource, add_pywg_args, pywg_config
from wg_gripper_demo import (
    CUBE_SIZE,
    CUBE_XY,
    GRASPS,
    REPETITIONS,
    Grasp,
    PoseMover,
    StopRequested,
    _grasps,
    _hole_ids,
    _json_default,
    _submodule_commit,
    cube_width,
    grasp_orientation,
    grasp_position,
    robot_state,
    run_with_live_plot,
)

SHAPES = ("box", "round")
GRASP_MODES = ("grasp", "move")


@dataclass(frozen=True)
class GraspObject:
    """An object to grasp (an entry of the `objects` section of a config file). Lengths in m."""

    xy: tuple[float, float] = tuple(float(v) for v in CUBE_XY)  # Its centre, base frame
    size: float = CUBE_SIZE  # Its width between the fingers at yaw 0 (box: side; round: diameter)
    top: float | None = None  # MEASURED: end-effector z with the closed fingertips on its top (see the docstring)
    shape: str = "box"  # "box": the width grows to the diagonal as the hand turns; "round": the same at any yaw
    grasps: tuple[Grasp, ...] = GRASPS  # Its grasp positions (a Grasp's `width`, if set, overrides the computed one)

    def __post_init__(self):
        if self.shape not in SHAPES:
            raise ValueError(f"shape must be one of {SHAPES}, not {self.shape!r}")
        object.__setattr__(self, "xy", tuple(float(v) for v in self.xy))

    def width(self, grasp: Grasp) -> float:
        """The object's width between the fingers at `grasp` [m]."""
        if grasp.width is not None:
            return float(grasp.width)
        return cube_width(self.size, grasp.yaw_deg) if self.shape == "box" else float(self.size)


@dataclass(frozen=True)
class BlindConfig:
    """The blind sequence (`blind` section of a config file). Lengths in m, speeds in m/s."""

    object: str = "cube"  # The object grasped: a name of the `objects` section (--object)
    move_speed: float = 0.05  # Arm moves between poses (fr3_pose_controller motion.max_linear_velocity)
    descend_speed: float = 0.02  # From above the object down to the grasp depth
    max_angular_speed: float = 1.0  # rad/s, motion.max_angular_velocity in configs/controllers/fr3_pose/default.yaml
    min_move_s: float = 0.5  # fr3_pose_controller stretches shorter moves to this
    settle_s: float = 0.3  # After each move
    clearance: float = 0.03  # Above the object's top between grasps

    open_width: float = 0.08  # Clipped to the gripper's maximum
    open_speed: float = 0.05
    grasp_speed: float = 0.01  # Closing on the object
    grasp_force: float = 20.0  # N, held once the fingers stop on the object
    grasp_epsilon: float = 0.01  # The grasp succeeds if the fingers stop within this of the object's width
    # "grasp": the gripper's force grasp (closes until it pushes with grasp_force; the width only judges success).
    # "move": a position-controlled close to the object's width - squeeze (the fingers stop there: a bounded squeeze)
    grasp_mode: str = "grasp"
    squeeze: float = 0.002  # grasp_mode move: how far under the object's width the fingers go [m]
    hold_s: float = 2.0  # Grasped

    start_quiet_s: float = 2.0  # At the start, gripper open in the air: a background
    quiet_s: float = 1.0  # Above each grasp, gripper open, not moving: a background
    record_background: bool = True  # Also record a background (live plot, sensor/background) in each quiet window

    def __post_init__(self):
        if self.grasp_mode not in GRASP_MODES:
            raise ValueError(f"blind.grasp_mode must be one of {GRASP_MODES}, not {self.grasp_mode!r}")

    gripper_timeout_s: float = 15.0  # A gripper action (open, grasp) longer than this fails
    server_timeout_s: float = 1.0  # franka-server lost: its state streams quiet this long (server_watch.py)
    server_wait_s: float = 120.0  # After "continue": how long to wait for the server before asking again
    server_fresh_s: float = 1.0  # The server is back once its streams are fresh this long


@dataclass(frozen=True)
class BlindSettings:
    """Everything a blind run is set up with: the sections of a config file (`load_blind_settings`)."""

    objects: dict = field(default_factory=lambda: {"cube": GraspObject()})  # name -> GraspObject
    repetitions: int = REPETITIONS
    blind: BlindConfig = BlindConfig()
    # The robot does not use the sensor: on the PC (live plot), nothing sent to the Teensy
    sensor: PywgConfig = PywgConfig(processing="pc", teensy_maps=False)
    layout: str = "auto"  # holes.py: a name of LAYOUTS, or auto (the layout with the calibration's holes)

    @property
    def selected(self) -> GraspObject:
        """The object grasped (`blind.object`)."""
        if self.blind.object not in self.objects:
            raise ValueError(f"blind.object {self.blind.object!r} is not in objects {sorted(self.objects)}")
        return self.objects[self.blind.object]


def load_blind_settings(path=None, base: BlindSettings = BlindSettings()) -> BlindSettings:
    """`base` updated with the YAML file at `path` (None: `base`). `objects` (if given) is the full set of objects:
    for each name, `GraspObject` fields (missing ones: the defaults) and a `grasps` list (fields of `Grasp`; missing:
    the default grasps); `blind` and `sensor` take some of their fields; `repetitions` a number. Relative paths are
    from the file's folder. ValueError if `blind.object` names no object."""
    from pywg import config

    if path is None:
        return base
    data = config.load(path)
    config.check_sections(data, [f.name for f in fields(base)], path)
    objects = base.objects
    if "objects" in data:
        if not isinstance(data["objects"], dict) or not data["objects"]:
            raise ValueError(f"{path}: objects must map names to objects (e.g. cube: {{size: 0.05, top: 0.2}})")
        objects = {}
        for name, section in data["objects"].items():
            section = dict(section or {})
            grasps = section.pop("grasps", None)
            obj = config.update(GraspObject(), section, f"{path}: objects.{name}")
            if grasps is not None:
                obj = replace(obj, grasps=_grasps(grasps, f"{path}: objects.{name}"))
            objects[str(name)] = obj
    sensor = dict(data.get("sensor") or {})
    if sensor.get("calibration_path") is not None:
        sensor["calibration_path"] = config.resolve_path(sensor["calibration_path"], path)
    settings = replace(
        base,
        objects=objects,
        repetitions=int(data.get("repetitions", base.repetitions)),
        layout=str(data.get("layout", base.layout)),
        blind=config.update(base.blind, data.get("blind"), f"{path}: blind"),
        sensor=config.update(base.sensor, sensor, f"{path}: sensor"),
    )
    settings.selected  # noqa: B018 (checks blind.object)
    return settings


@dataclass
class BlindTrial:
    """One grasp, recorded as `grasp/trial`."""

    index: int
    round: int
    name: str
    depth: float  # m
    yaw_deg: float
    lateral: float  # m
    position: list  # End-effector target at the grasp [m]
    object_width: float  # m, the object's width expected between the fingers
    object: str = ""  # The object's name
    attempt: int = 0  # 0, then 1, 2, ... when the grasp is redone after a server loss
    # "ok", "missed" (the grasp action failed: no object within the tolerance), "server lost: ...", or the error
    status: str = "started"
    grasped: bool | None = None  # The grasp action's result
    grasped_width: float | None = None  # m, gripper width once grasped
    close_target: float | None = None  # m, grasp_mode move: the width closed to (object width - squeeze)
    t_quiet: tuple | None = None  # (start, end) CLOCK_MONOTONIC [s] of the quiet window above the grasp
    t_close: float | None = None  # The grasp command
    t_closed: float | None = None  # The grasp action's end (fingers on the object, or the miss)
    t_open: float | None = None  # The opening command
    t_start: float = 0.0
    t_end: float | None = None


class BlindGrasper:
    """The sequence of the module docstring, on `obj` (named `name`). `touch` (or None): a source with
    `record_background(reason)`, for the quiet windows. `recorder` (recording.GripperRecorder or None) gets the events
    and trials."""

    def __init__(
        self, robot, gripper, obj: GraspObject, cfg: BlindConfig = BlindConfig(), touch=None, recorder=None,
        name: str = "", ask=None,
    ):
        """`ask(message)`: True to continue after a server loss, False to save and stop (default: in the
        terminal, server_watch.ask_continue)."""
        self.name = name or cfg.object
        if obj.top is None:
            raise ValueError(f"objects.{self.name}.top is not set: the blind demo needs the measured top (docstring)")
        self.robot, self.gripper, self.obj, self.cfg = robot, gripper, obj, cfg
        self.touch, self.recorder = touch, recorder
        self.mover = PoseMover(robot, cfg)  # Uses move_speed, max_angular_speed, min_move_s, settle_s
        self.start_orientation: Rotation | None = None
        self.stop_requested = threading.Event()  # Set from another thread (the live plot): StopRequested
        self.last_message = ""
        self.watch = ServerWatch(robot, gripper, cfg.server_timeout_s)
        self.ask = ask or ask_continue

    def _check(self) -> None:
        """StopRequested on a stop request, ServerLost if franka-server went quiet."""
        if self.stop_requested.is_set():
            raise StopRequested("Stop requested")
        self.watch.check()

    def _record(self, phase: str, message: str, **data) -> None:
        """An event, printed and recorded, without the checks of `event`."""
        print(message)
        self.last_message = message
        if self.recorder is not None:
            self.recorder.event(phase, message, **data)

    def event(self, phase: str, message: str, **data) -> None:
        self._record(phase, message, **data)
        self._check()

    def _sleep(self, seconds: float) -> None:
        """Sleeps, checking for a stop request and the server."""
        t_end = time.monotonic() + seconds
        while (left := t_end - time.monotonic()) > 0:
            self._check()
            time.sleep(min(left, 0.05))

    def _move(self, position, orientation, speed: float | None = None) -> None:
        """A move with fr3_pose_controller (PoseMover), the server watched until it ends."""
        self._check()
        try:
            duration = self.mover.send(position, orientation, speed or self.cfg.move_speed)
        except AssertionError as e:  # ParametersClient: the controller's parameter service is not there
            raise ServerLost(f"fr3_pose_controller not reachable ({e})") from e
        self._sleep(duration + self.cfg.settle_s)

    def _gripper_wait(self, future, what: str) -> bool:
        """The result of a non-blocking gripper action, the server watched meanwhile. A failure while the server is
        gone is a ServerLost, not a failure."""
        t_end = time.monotonic() + self.cfg.gripper_timeout_s
        while not future.done():
            self._check()
            if time.monotonic() > t_end:
                raise RuntimeError(f"{what}: no result from the gripper in {self.cfg.gripper_timeout_s:g} s")
            time.sleep(0.02)
        ok = bool(future.result())
        if not ok:
            self.watch.check()
        return ok

    def _width(self) -> float | None:
        try:
            return float(self.gripper.value)
        except RuntimeError:
            return None

    def _open(self) -> None:
        width = float(np.clip(self.cfg.open_width, self.gripper.min_width, self.gripper.max_width))
        if not self._gripper_wait(self.gripper.set_target(width, speed=self.cfg.open_speed, block=False), "opening"):
            print("  gripper: the opening reported a failure")

    def quiet(self, seconds: float, reason: str) -> tuple[float, float]:
        """`seconds` without moving (a background window); returns its (start, end) [s]."""
        t0 = time.monotonic()
        self.event("quiet", f"Quiet {seconds:g} s ({reason}): nothing touches the waveguide", reason=reason, seconds=seconds)
        if self.cfg.record_background and self.touch is not None and hasattr(self.touch, "record_background"):
            self.touch.record_background(reason)  # Its frames are part of the window
        self._sleep(max(0.0, seconds - (time.monotonic() - t0)))
        t1 = time.monotonic()
        self.event("quiet_end", f"Quiet window {t1 - t0:.1f} s", reason=reason, t_start=t0, t_end=t1)
        return t0, t1

    def grasp(self, trial: BlindTrial, grasp: Grasp) -> None:
        cfg = self.cfg
        orientation = grasp_orientation(self.start_orientation, grasp.yaw_deg)
        above = np.array([trial.position[0], trial.position[1], self.obj.top + cfg.clearance])
        if trial.object_width > min(cfg.open_width, self.gripper.max_width) - 0.005:
            raise RuntimeError(f"The {self.name} ({trial.object_width * 1e3:.0f} mm) does not fit the open gripper")

        self.event("grasp_above", f"[{trial.index}] {self.name} {grasp.name}: above at {np.round(above, 3)}",
                   object=self.name, **asdict(grasp))
        self._move(above, orientation)
        self._open()
        trial.t_quiet = self.quiet(cfg.quiet_s, f"above grasp {trial.index}")

        self.event("grasp_down", f"Down to z = {trial.position[2]:.4f} m ({grasp.depth * 1e3:.0f} mm under the top)")
        self._move(trial.position, orientation, speed=cfg.descend_speed)

        if cfg.grasp_mode == "move":  # Position-controlled: the fingers stop at the target, a bounded squeeze
            target = float(np.clip(trial.object_width - cfg.squeeze, self.gripper.min_width, self.gripper.max_width))
            trial.close_target = target
            self.event(
                "grasp_close",
                f"Closing to {target * 1e3:.1f} mm ({cfg.squeeze * 1e3:.1f} mm under {trial.object_width * 1e3:.1f}) "
                f"at {cfg.grasp_speed * 1e3:.0f} mm/s",
                width=trial.object_width,
                target=target,
                speed=cfg.grasp_speed,
                mode="move",
            )
            trial.t_close = time.monotonic()
            future = self.gripper.set_target(target, speed=cfg.grasp_speed, block=False)
            trial.grasped = self._gripper_wait(future, "close")  # False: the fingers did not reach the target
        else:
            self.event(
                "grasp_close",
                f"Grasping {trial.object_width * 1e3:.1f} mm at {cfg.grasp_speed * 1e3:.0f} mm/s, {cfg.grasp_force:g} N",
                width=trial.object_width,
                speed=cfg.grasp_speed,
                force=cfg.grasp_force,
                mode="grasp",
            )
            trial.t_close = time.monotonic()
            future = self.gripper.grasp(
                trial.object_width,
                force=cfg.grasp_force,
                speed=cfg.grasp_speed,
                epsilon_inner=cfg.grasp_epsilon,
                epsilon_outer=cfg.grasp_epsilon,
                block=False,
            )
            trial.grasped = self._gripper_wait(future, "grasp")  # A miss only if the server is still there
        trial.t_closed = time.monotonic()
        time.sleep(0.15)  # A fresh gripper joint state (15 Hz)
        trial.grasped_width = self._width()
        width_text = "?" if trial.grasped_width is None else f"{trial.grasped_width * 1e3:.1f} mm"
        if cfg.grasp_mode == "move":
            message = f"Closed to {width_text}" if trial.grasped else f"Blocked before the target: width {width_text}"
        else:
            message = f"{'Grasped' if trial.grasped else 'Missed (no object within the tolerance)'}: width {width_text}"
        self.event(
            "grasped" if trial.grasped else "missed",
            message,
            grasped=trial.grasped,
            width=trial.grasped_width,
        )
        self.event("hold", f"Holding {cfg.hold_s:g} s")
        self._sleep(cfg.hold_s)

    def release(self, trial: BlindTrial) -> None:
        trial.t_open = time.monotonic()
        self.event("release", f"[{trial.index}] Opening and going up")
        self._open()
        above = np.array([*self.mover.target[:2], self.obj.top + self.cfg.clearance])
        self._move(above, grasp_orientation(self.start_orientation, trial.yaw_deg))

    def recover(self) -> None:
        """After a server loss, once the user restarted it: waits for its streams, activates the controller again,
        opens the gripper and goes up from where the arm is (to free the object)."""
        cfg = self.cfg
        print("Waiting for franka-server...")
        while not self.watch.wait_back(timeout_s=cfg.server_wait_s, fresh_s=cfg.server_fresh_s):
            if not self.ask(f"franka-server is not back after {cfg.server_wait_s:g} s ({self.watch.stale()})"):
                raise StopRequested("Saved and stopped: franka-server did not come back")
        self._record("server_back", "franka-server is back: activating the controller again")
        for attempt in range(10):
            try:
                self.mover._speed = None  # A new controller has its default speed
                self.mover.activate()
                break
            except Exception as e:  # noqa: BLE001, the controller manager not ready yet
                print(f"  controller not ready ({e}), again in 1 s")
                time.sleep(1.0)
        else:
            raise ServerLost("fr3_pose_controller could not be activated after the restart")
        self._open()
        pose = self.robot.end_effector_pose
        up = np.array([pose.position[0], pose.position[1], max(pose.position[2], self.obj.top + cfg.clearance)])
        self._record("recover", f"Opened, going up to z = {up[2]:.3f} m", position=up)
        self._move(up, pose.orientation)

    def _attempt(self, index: int, round_: int, grasp: Grasp, attempt: int) -> BlindTrial:
        """One try of `grasp`, recorded once released. On a server loss: recorded as "server lost", then the user
        chooses: continue (`recover`, the caller redoes the grasp) or save and stop (StopRequested)."""
        position = grasp_position(self.obj.xy, self.obj.top, grasp, self.start_orientation)
        trial = BlindTrial(
            index, round_, grasp.name, grasp.depth, grasp.yaw_deg, grasp.lateral, position.tolist(),
            self.obj.width(grasp), object=self.name, attempt=attempt, t_start=time.monotonic(),
        )
        try:
            try:
                self.grasp(trial, grasp)
                trial.status = "ok" if trial.grasped else "missed"
            except ServerLost:
                raise
            except RuntimeError as e:  # This grasp only
                trial.status = str(e)
                self.event("trial_failed", f"[{trial.index}] {grasp.name} failed: {e}")
            self.release(trial)
        except ServerLost as e:
            trial.status = f"server lost: {e}"
            self._finish(trial)
            message = f"franka-server lost during the {self.name} grasp {trial.index} ({grasp.name}): {e}"
            self._record("server_lost", message + " -- answer in the terminal", trial=trial.index, grasp=grasp.name)
            if not self.ask(message):
                self._record("server_stop", "Saving and stopping (user)")
                raise StopRequested("Saved and stopped after the franka-server loss") from e
            self._record("server_continue", "Continuing once franka-server is back (user)")
            self.recover()
            return trial
        except BaseException as e:  # Ctrl+C, a closed live plot, timeouts: stop
            trial.status = f"interrupted: {e!r}"
            self._finish(trial)
            raise
        self._finish(trial)
        return trial

    def _finish(self, trial: BlindTrial) -> None:
        trial.t_end = time.monotonic()
        if self.recorder is not None:
            self.recorder.trial(asdict(trial))

    def run(self, grasps: tuple[Grasp, ...] | None, repetitions: int) -> list[BlindTrial]:
        """The grasps (None: all of the object's) `repetitions` times."""
        grasps = self.obj.grasps if grasps is None else grasps
        self.mover.activate()
        self.start_orientation = self.robot.end_effector_pose.orientation  # Top-down, as at home
        self.event("start", f"Blind grasps of the {self.name}", object=self.name, object_settings=asdict(self.obj),
                   grasps=[g.name for g in grasps])
        self._open()
        start_above = np.array([*self.obj.xy, self.obj.top + self.cfg.clearance])
        self._move(start_above, self.start_orientation)
        self.quiet(self.cfg.start_quiet_s, "start")
        trials: list[BlindTrial] = []
        index = 0  # One per grasp: a grasp redone after a server loss keeps it (its `attempt` counts the tries)
        for round_ in range(repetitions):
            for grasp in grasps:
                attempt = 0
                while True:  # Again after a server loss, if the user continues
                    trial = self._attempt(index, round_, grasp, attempt)
                    trials.append(trial)
                    if not trial.status.startswith("server lost"):
                        break
                    attempt += 1
                index += 1
        done = [t for t in trials if not t.status.startswith("server lost")]  # The last try of each grasp
        ok = sum(t.status == "ok" for t in done)
        self.event("done", f"Done: {ok}/{len(done)} grasps held the {self.name}")
        return trials


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config", type=Path, help="YAML settings file (see BlindSettings); options below win over it")
    parser.add_argument("--object", help="the object to grasp: a name of the config's objects (blind.object)")
    pre = argparse.ArgumentParser(add_help=False)  # Without -h: --help then lists every option
    pre.add_argument("--config", type=Path)
    pre.add_argument("--object")
    known, _ = pre.parse_known_args()
    try:
        settings = load_blind_settings(known.config)
        if known.object is not None:
            settings = replace(settings, blind=replace(settings.blind, object=known.object))
        obj = settings.selected
    except (OSError, ValueError, TypeError) as e:
        parser.exit(1, f"Error in --config / --object: {e}\n")
    name = settings.blind.object
    names = [g.name for g in obj.grasps]
    parser.add_argument("--grasps", nargs="+", choices=names, default=names, help=f"{name}'s grasps (default: all)")
    parser.add_argument("--repetitions", type=int, default=settings.repetitions, help="rounds over the grasps")
    parser.add_argument("--top", "--cube-top", dest="top", type=float, default=obj.top,
                        help=f"measured top z of the object [m] (objects.{name}.top)")
    parser.add_argument("--no-home", action="store_true", help="start from where the arm is, not from home")
    parser.add_argument("--no-record", action="store_true", help="do not save the run (no camera then)")
    parser.add_argument("--notes", default="", help="purpose of the run, saved in its metadata")
    parser.add_argument(
        "--live-plot", action="store_true", help="show the hole amplitudes (PC fit) and the camera (--camera) live"
    )
    parser.add_argument("--camera", action="store_true", help="record the video of an Intel RealSense (D435)")
    parser.add_argument("--camera-fps", type=int, default=CameraConfig.fps, help="video rate (closest offered if not)")
    parser.add_argument(
        "--camera-size",
        default=f"{CameraConfig.width}x{CameraConfig.height}",
        help="video size WxH (closest offered if not; on USB 2 the D435 has 640x480 at 30 fps, 1280x720 at 15)",
    )
    parser.add_argument("--no-sensor", action="store_true", help="without the waveguide (test the arm and gripper)")
    parser.add_argument("--dump-config", action="store_true", help="print the settings as YAML and exit")
    add_pywg_args(parser, default=settings.sensor)
    args = parser.parse_args()
    cfg_touch = pywg_config(args, default=settings.sensor)
    obj = replace(obj, top=args.top, grasps=tuple(g for g in obj.grasps if g.name in args.grasps))
    settings = replace(
        settings, objects={**settings.objects, name: obj}, repetitions=args.repetitions, sensor=cfg_touch
    )
    from pywg import config as config_file

    dumped = config_file.dump({f.name: getattr(settings, f.name) for f in fields(settings)})
    if args.dump_config:
        print(dumped, end="")
        return
    if obj.top is None:
        parser.exit(1, f"Error: the {name}'s top is not set (objects.{name}.top in --config, or --top): see the "
                    "docstring\n")
    if args.camera and args.no_record:
        parser.exit(1, "Error: --camera saves the video in the run folder: not with --no-record\n")
    if not args.no_sensor and not cfg_touch.calibration_path.exists():
        parser.exit(1, f"Error: no calibration at {cfg_touch.calibration_path} (--sensor-calibration)\n")
    try:
        layout = layout_for(settings.layout, _hole_ids("terminal" if args.no_sensor else "pywg", cfg_touch))
    except ValueError as e:
        parser.exit(1, f"Error: {e}\n")
    print(f"Hole layout {layout.name}: " + ", ".join(f"{g.name} ({g.role})" for g in layout.groups))

    import recording
    from arm_client.gripper.franka_hand import Gripper
    from arm_client.robot import Robot

    logger = recorder = camera = None
    if not args.no_record:
        metadata = {
            "args": vars(args),
            "config_file": None if args.config is None else str(args.config.resolve()),
            "object": name,
            "objects": {k: asdict(v) for k, v in settings.objects.items()},
            "blind": asdict(settings.blind),
            "teensy": None if args.no_sensor else asdict(cfg_touch),
            "repetitions": settings.repetitions,
            "layout": layout.as_dict(),
            "pywg_commit": _submodule_commit(),
        }
        logger = recording.start_logger(
            "gripper_blind", args.notes or name, json.loads(json.dumps(metadata, default=_json_default))
        )
        run_dir = Path(logger.run_dir)
        recorder = recording.GripperRecorder(logger, run_dir)
        (run_dir / "settings.yaml").write_text(dumped)
        if args.config is not None:
            import shutil

            shutil.copy2(args.config, run_dir / f"config_{args.config.name}")
        print(f"Recording to {run_dir} (object: {name})")

    robot = Robot(namespace="fr3")
    gripper = Gripper(namespace="fr3")
    touch = None if args.no_sensor else PywgTouchSource(cfg_touch, listener=recorder)
    grasper = BlindGrasper(robot, gripper, obj, settings.blind, touch, recorder, name=name)

    def sequence():
        robot.wait_until_ready()
        gripper.wait_until_ready()
        if recorder is not None:
            recorder.start_state(lambda: robot_state(robot, gripper))
        if not args.no_home:
            print("Going home...")
            robot.home()
        grasper._open()
        if touch is not None:
            touch.start()  # Background: gripper open, in the air
        grasper.run(obj.grasps, settings.repetitions)
        if not args.no_home:
            print("Going home...")
            robot.home()

    try:
        if args.camera:
            width, height = (int(v) for v in args.camera_size.lower().split("x"))
            camera = D435Recorder(run_dir, CameraConfig(width, height, args.camera_fps)).start()
            recorder.event("camera", "Camera started", video=camera.video_path.name, frames=camera.csv_path.name)
        if args.live_plot:  # The sensor panels (unless --no-sensor) and the camera (with --camera)
            hole_ids = None if touch is None else _hole_ids("pywg", cfg_touch)
            run_with_live_plot(
                sequence, grasper, touch, hole_ids, robot, gripper, camera=camera, groups=layout.plot_groups()
            )
        else:
            sequence()
    except KeyboardInterrupt:
        print()
    except (RuntimeError, TimeoutError) as e:
        print(f"Stopping: {e}")
        if recorder is not None:
            recorder.event("error", str(e))
    finally:
        # The arm holds its last target, the gripper its width
        if camera is not None:
            camera.stop()
        if touch is not None:
            touch.close()
        if recorder is not None:
            recorder.stop()
            logger.stop()
            print(f"Recorded to {logger.run_dir}")
        robot.shutdown()


if __name__ == "__main__":
    main()
