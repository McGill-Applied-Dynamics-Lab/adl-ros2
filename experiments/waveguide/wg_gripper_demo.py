"""Waveguide Demo 2 - Gripper: feel a cube

The waveguide runs along the fingers of the Franka Hand: holes 1-10 on one finger's inner face, 11-19 across the
fingertips (the bottom), 20-29 on the other finger's inner face. The Teensy (TEENSY_BLUETOOTH_V2 firmware) fits every
hole's amplitude on board (nonneg, 1 = a calibration press) and sends it over USB with the raw frame of each cycle
(`touch.PywgTouchSource`). The sequence:
1. Surface: with the gripper closed, above the cube, the arm steps down until a bottom hole (`BOTTOM_HOLES`) is
   covered: that end-effector height is the cube top
2. Stops there, goes up `GripperDemoConfig.clearance` and opens the gripper
3. Grasps the cube at each position of `GRASPS` (`REPETITIONS` rounds): above it, background, down to `depth` below
   the top, fast close to just wider than the cube, slow close until a hole is covered, squeeze `squeeze_mm`, hold,
   open, up. A failed grasp (no contact, a finger landing on the cube) is recorded and skipped
4. Home

The shape is analysed afterwards: `--record` (on by default) saves everything, see `recording.GripperRecorder`
(`~/data/waveguide/gripper/<date-time>/`, `plot_run.py` / `experiment_logger.load_streams` to read it).

Arm motions use fr3_pose_controller, one goal at a time (it ignores a new goal during a move, and moves last at
least 0.5 s): the surface search steps down `search_step` per goal and checks the waveguide during each step, so
it stops at most one step (1 mm) past the contact. The cube top found this way also absorbs the finger length.

    pixi run -e wg python experiments/waveguide/wg_gripper_demo.py --notes "cube 40 mm, take 1"
    pixi run -e wg python experiments/waveguide/wg_gripper_demo.py --repetitions 1 --grasps center_d15 edges_d15
    pixi run -e wg python experiments/waveguide/wg_gripper_demo.py --surface-only     # step 1-2 only
    pixi run -e wg python experiments/waveguide/wg_gripper_demo.py --live-plot        # amplitudes while it runs
    pixi run -e wg python experiments/waveguide/wg_gripper_demo.py --config configs/gripper_demo.yaml
    pixi run -e wg python experiments/waveguide/wg_gripper_demo.py --processing pc    # the fit on the PC

Settings: the defaults below, then a YAML file (`--config`, sections `cube`, `repetitions`, `grasps`, `demo` and
`sensor`, see configs/gripper_demo.yaml and `DemoSettings`), then the command line options. `--dump-config` prints
the result as YAML (a starting point for a file); a recorded run keeps it, and a copy of the file.
    pixi run -e wg python experiments/waveguide/touch.py --input pywg                 # check the sensor first

Without the sensor (`--input terminal`, to test the arm and the gripper), contacts are typed in the terminal: a tap
`t bottom` (hole 15) ends the surface search, `t face` (holes 5 and 25) is the grasp contact; the tap lasts 0.2 s, so
nothing is left covered for the next step. Remove the cube (or raise CUBE_TOP_GUESS): untapped, the surface search
goes down to CUBE_TOP_GUESS - search_below.

    pixi run -e wg python experiments/waveguide/wg_gripper_demo.py --input terminal --no-record --repetitions 1
"""

import argparse
import json
import threading
import time
from collections.abc import Callable
from dataclasses import asdict, dataclass, field, fields, is_dataclass, replace
from pathlib import Path

import numpy as np
from holes import LAYOUTS, HoleLayout, layout_for
from scipy.spatial.transform import Rotation
from touch import (
    PywgConfig,
    PywgTouchSource,
    TerminalTouchSource,
    TouchFrame,
    TouchSource,
    add_pywg_args,
    pywg_config,
)

# --- Update for the set-up
CUBE_XY = np.array([0.55, 0.0])  # m, base frame: the cube's centre.
CUBE_SIZE = 0.050  # m, side of the cube (faces aligned with the fingers at yaw 0). TODO: measure
# m, end-effector z expected when the closed fingertips touch the cube top: the surface search starts
# `search_above` above it and gives up `search_below` under it. TODO: measure (jog down to the cube)
CUBE_TOP_GUESS = 0.21
REPETITIONS = 3  # Rounds over GRASPS

# Where the holes are (holes.py): the layout of the calibration (`layout: auto`) or a named one. The names below are
# the first waveguide's (29 holes), the default of CubeExplorer
DEFAULT_LAYOUT = LAYOUTS["gripper_29"]
BOTTOM_HOLES = DEFAULT_LAYOUT.bottom  # On the fingertips: the surface contact
FACE_HOLES = DEFAULT_LAYOUT.face  # On the inner faces of the fingers
TERMINAL_ALIASES = DEFAULT_LAYOUT.terminal_aliases()  # --input terminal: names for the contacts to type
MIN_Z = 0.05  # m, fr3_pose_controller workspace.min z (configs/controllers/fr3_pose/default.yaml): goals are clipped


@dataclass(frozen=True)
class Cube:
    """The cube (`cube` section of a config file)."""

    xy: tuple[float, float] = tuple(float(v) for v in CUBE_XY)  # m, base frame: its centre
    size: float = CUBE_SIZE  # m, side (faces aligned with the fingers at yaw 0)
    # m, end-effector z expected when the closed fingertips touch its top (see CUBE_TOP_GUESS)
    top_guess: float = CUBE_TOP_GUESS
    # m, that z measured (jog the closed fingertips onto the top): the blind demo (wg_gripper_demo_blind.py) grasps
    # from it, with no surface search. None: not measured
    top: float | None = None


CUBE = Cube()


@dataclass(frozen=True)
class Grasp:
    """A grasp position, relative to the cube top found in step 1."""

    name: str
    depth: float  # m, fingertips below the cube top
    yaw_deg: float = 0.0  # Hand rotation about the base z from the start orientation (0: fingers on two faces)
    lateral: float = 0.0  # m, offset from the cube's centre along the hand x (across the fingers' width)
    # m, the object's width between the fingers at this grasp (blind demo); None: from the object's size and shape
    width: float | None = None


GRASPS = (
    # The cube's top edge at different heights along the finger faces
    Grasp("center_d5", depth=0.02),
    Grasp("center_d15", depth=0.03),
    Grasp("center_d25", depth=0.05),
    # Fingers on two vertical edges of the cube: line contacts
    # Grasp("edges_d15", depth=0.015, yaw_deg=45.0),
    # Half the finger width past the cube: a vertical face edge across each finger
    Grasp("lateral_d15", depth=0.015, lateral=CUBE_SIZE / 2),
)


@dataclass(frozen=True)
class GripperDemoConfig:
    move_speed: float = 0.05  # m/s, arm moves (fr3_pose_controller motion.max_linear_velocity)
    max_angular_speed: float = 1.0  # rad/s, motion.max_angular_velocity in configs/controllers/fr3_pose/default.yaml
    min_move_s: float = 0.5  # fr3_pose_controller stretches shorter moves to this
    settle_s: float = 0.3  # After each move, before the next step

    clearance: float = 0.03  # m, above the cube top when moving between grasps
    search_above: float = 0.03  # m, the surface search starts this far above CUBE_TOP_GUESS
    search_below: float = 0.03  # m, and fails this far below it
    search_step: float = 0.001  # m, per goal of the surface search
    grasp_approach: float = 0.005  # m, above the cube top: the grasp descent steps down from there, watching the
    grasp_step: float = 0.003  # bottom holes (a finger landing on the cube), this much per goal [m]

    closed_width: float = 0.0  # m, the gripper for the surface search (clipped to the gripper's minimum)
    open_width: float = 0.08  # m (clipped to the gripper's maximum)
    fast_margin: float = 0.008  # m, fast close to the cube width + this
    fast_speed: float = 0.05  # m/s
    contact_speed: float = 0.01  # m/s, closing until the contact default: 0.005
    contact_overtravel: float = 0.020  # m, no contact this far under the cube width: the grasp fails
    squeeze_mm: float = 1.0  # Closing after the contact
    squeeze_speed: float = 0.002  # m/s
    hold_s: float = 2.0  # Squeezed

    poll_s: float = 0.002  # Period of the waveguide checks while closing or stepping
    step_margin_s: float = 0.05  # After each surface search step, before its next goal (a goal during a move is lost)
    max_frame_age_s: float = 0.5  # Older waveguide data stops the demo (the stream died): never move blind
    debug_period_s: float = 0.2  # While the gripper closes: the width and the covered holes printed this often
    # On the stop condition: also the franka_gripper stop service, in case the action's cancel is not honoured
    stop_service: bool = True
    width_timeout_s: float = 2.0  # Waiting for a gripper joint state newer than a stop
    close_timeout_s: float = 20.0
    # The gripper width is published at 15 Hz (franka_gripper state_publish_rate): wait for a fresh one
    width_settle_s: float = 0.15
    background_each_grasp: bool = True  # Record the background again above each grasp (gripper open, in the air)


CFG = GripperDemoConfig()


# --- Geometry
def grasp_orientation(start: Rotation, yaw_deg: float) -> Rotation:
    """The hand orientation: `start` turned by `yaw_deg` about the base z."""
    return Rotation.from_euler("z", yaw_deg, degrees=True) * start


def grasp_position(cube_xy, top_z: float, grasp: Grasp, start: Rotation) -> np.ndarray:
    """End-effector position of `grasp` [m]: `lateral` along the hand x (in the horizontal plane), `depth` under
    `top_z`."""
    x_axis = grasp_orientation(start, grasp.yaw_deg).as_matrix()[:, 0]
    horizontal = np.array([x_axis[0], x_axis[1]])
    horizontal /= np.linalg.norm(horizontal)
    xy = np.asarray(cube_xy, dtype=float) + grasp.lateral * horizontal
    return np.array([xy[0], xy[1], top_z - grasp.depth])


def cube_width(size: float, yaw_deg: float) -> float:
    """Width of the cube between the fingers at `yaw_deg` (0: on two faces, 45: on two edges, the diagonal)."""
    yaw = np.radians(yaw_deg)
    return size * (abs(np.cos(yaw)) + abs(np.sin(yaw)))


# --- Robot
class PoseMover:
    """Moves the end-effector with fr3_pose_controller, one goal at a time (see the module docstring)."""

    def __init__(self, robot, cfg: GripperDemoConfig = CFG):
        self.robot, self.cfg = robot, cfg
        self.target: np.ndarray | None = None  # Last commanded position [m]
        self._speed: float | None = None  # motion.max_linear_velocity set last

    def activate(self) -> None:
        from arm_client import CONFIG_DIR

        self.robot.controller_switcher_client.switch_controller("fr3_pose_controller")
        self.robot.fr3_pose_controller_parameters_client.load_param_config(
            file_path=CONFIG_DIR / "controllers" / "fr3_pose" / "default.yaml"
        )
        # Publish each goal once instead of republishing at 100 Hz (each repeat would be a new >= 0.5 s move)
        self.robot.set_target_streaming(True)

    def send(self, position, orientation: Rotation, speed: float) -> float:
        """Publishes the goal, without waiting; returns the move's duration [s]."""
        from arm_client.robot import Pose

        position = np.asarray(position, dtype=float)
        if position[2] < MIN_Z:
            raise RuntimeError(f"Target z {position[2]:.3f} m under the controller's workspace ({MIN_Z} m)")
        if speed != self._speed:
            self.robot.fr3_pose_controller_parameters_client.set_parameters(
                [("motion.max_linear_velocity", float(speed))]
            )
            time.sleep(0.01)  # The controller refreshes its parameters on its next update
            self._speed = speed
        current = self.robot.end_effector_pose
        rotation = (orientation * current.orientation.inv()).magnitude()
        duration = max(
            float(np.linalg.norm(position - current.position)) / speed,
            rotation / self.cfg.max_angular_speed,
            self.cfg.min_move_s,
        )
        self.robot.publish_target(pose=Pose(position, orientation))
        self.target = position.copy()
        return duration

    def move(self, position, orientation: Rotation, speed: float | None = None) -> None:
        """Moves to `position` with `orientation` (blocking)."""
        time.sleep(self.send(position, orientation, speed or self.cfg.move_speed) + self.cfg.settle_s)


# --- Demo
class SensorLost(RuntimeError):
    """No fresh waveguide data: the demo stops (never move blind)."""


class StopRequested(KeyboardInterrupt):
    """The live plot was closed: the demo stops at its next waveguide check, like Ctrl+C."""


@dataclass
class Trial:
    """One grasp, recorded as `grasp/trial`."""

    index: int
    round: int
    name: str
    depth: float  # m
    yaw_deg: float
    lateral: float  # m
    position: list = field(default_factory=list)  # End-effector target at the grasp [m]
    cube_width: float = float("nan")  # m, expected between the fingers
    status: str = "started"  # "ok", or why it failed
    contact: bool = False
    contact_width: float | None = None  # m, gripper width when a hole got covered
    contact_holes: list = field(default_factory=list)
    contact_amplitudes: list = field(default_factory=list)  # Every hole's amplitude then
    contact_t_mono: float | None = None
    squeezed_width: float | None = None  # m, after the squeeze
    t_start: float = 0.0  # CLOCK_MONOTONIC [s]
    t_end: float | None = None


class CubeExplorer:
    """The sequence of the module docstring. `recorder` (recording.GripperRecorder or None) gets the events and
    trials."""

    def __init__(
        self, robot, gripper, touch: TouchSource, cfg: GripperDemoConfig = CFG, recorder=None, cube: Cube = CUBE,
        layout: HoleLayout = DEFAULT_LAYOUT,
    ):
        self.robot, self.gripper, self.touch, self.cfg = robot, gripper, touch, cfg
        self.recorder, self.cube, self.layout = recorder, cube, layout
        self.bottom, self.face = layout.bottom, layout.face  # The fingertip and face holes
        self.mover = PoseMover(robot, cfg) if robot is not None else None
        self.top_z: float | None = None
        self.start_orientation: Rotation | None = None
        self.stop_requested = threading.Event()  # Set from another thread (the live plot): StopRequested
        self.last_message = ""  # Of the last event, for the live plot

    def _check_stop(self) -> None:
        if self.stop_requested.is_set():
            raise StopRequested("Stop requested")

    def event(self, phase: str, message: str, **data) -> None:
        print(message)
        self.last_message = message
        if self.recorder is not None:
            self.recorder.event(phase, message, **data)
        self._check_stop()

    def _frame(self) -> TouchFrame:
        """The latest waveguide frame; RuntimeError if older than `max_frame_age_s`."""
        self._check_stop()
        frame = self.touch.latest()
        if frame is None:
            return TouchFrame()
        if time.monotonic() - frame.t > self.cfg.max_frame_age_s:
            raise SensorLost(f"No waveguide data for {time.monotonic() - frame.t:.1f} s")
        return frame

    def _fresh_frame(self, after: float, timeout: float = 1.0) -> TouchFrame:
        """The first frame newer than `after` (CLOCK_MONOTONIC) [s]."""
        t_end = time.monotonic() + timeout
        while (frame := self.touch.latest()) is None or frame.t <= after:
            self._check_stop()
            if time.monotonic() > t_end:
                raise SensorLost(f"No waveguide data for {timeout} s")
            time.sleep(self.cfg.poll_s)
        return frame

    def _background(self, reason: str) -> TouchFrame:
        """Records the background again (if the source can); returns the first frame after it."""
        if hasattr(self.touch, "record_background"):
            self.touch.record_background(reason)  # The stream pauses meanwhile
        return self._fresh_frame(time.monotonic())

    # --- Debug output
    def _width_text(self) -> str:
        """The gripper width and the age of its joint state (the width is only as fresh as it)."""
        try:
            width = self.gripper.value
        except RuntimeError:
            return "width ?"
        age = getattr(self.gripper, "joint_state_age", None)
        return f"width {width * 1e3:.1f} mm" + ("" if age is None else f" ({age * 1e3:.0f} ms old)")

    def _holes_text(self, frame: TouchFrame) -> str:
        covered = frame.covered
        return (
            f"covered {sorted(covered) or '-'} (faces {sorted(covered & self.face) or '-'}, "
            f"tips {sorted(covered & self.bottom) or '-'}), peak faces {frame.peak_amplitude(self.face):.2f} "
            f"tips {frame.peak_amplitude(self.bottom):.2f}, data {(time.monotonic() - frame.t) * 1e3:.0f} ms old"
        )

    # --- Gripper
    def close_until(
        self, target_width: float, speed: float, stop: Callable[[TouchFrame], bool], what: str = "stop condition"
    ) -> tuple[bool, TouchFrame]:
        """Close towards `target_width` [m] at `speed` [m/s] until `stop(frame)` (`what`, for the prints) is true.

        Returns whether `stop` happened (False: the target width was reached first) and the frame then.
        """
        cfg = self.cfg
        t0 = time.monotonic()
        print(
            f"  gripper: closing to {target_width * 1e3:.1f} mm at {speed * 1e3:.1f} mm/s until {what}; {self._width_text()}"
        )
        future = self.gripper.set_target(target_width, speed=speed, block=False)
        t_end, t_print = t0 + cfg.close_timeout_s, t0
        try:
            while not future.done():
                frame = self._frame()
                now = time.monotonic()
                if stop(frame):
                    print(f"  gripper: {what} after {now - t0:.2f} s, {self._width_text()}: {self._holes_text(frame)}")
                    self._stop_gripper(future)
                    return True, frame
                if now >= t_print:
                    print(f"    {now - t0:5.2f} s  {self._width_text()}  {self._holes_text(frame)}")
                    t_print = now + cfg.debug_period_s
                if now > t_end:
                    raise TimeoutError("Gripper did not reach its target width in time")
                time.sleep(cfg.poll_s)
        except BaseException:  # Also on Ctrl+C: never leave the gripper closing
            future.cancel()
            raise
        frame = self._frame()
        result = getattr(future, "result", lambda: None)()
        print(
            f"  gripper: reached the target without {what} after {time.monotonic() - t0:.2f} s (action result {result}), {self._width_text()}: {self._holes_text(frame)}"
        )
        return False, frame

    def _stop_gripper(self, future) -> None:
        """Cancels the closing action (and calls the stop service), then waits for the gripper to stop."""
        cfg, t0 = self.cfg, time.monotonic()
        sent = future.cancel()
        stop = getattr(self.gripper, "stop", None)
        stopped = stop(block=False) if cfg.stop_service and stop is not None else None
        print(f"  gripper: cancel sent {sent}, stop service {'not used' if stopped is None else f'sent {stopped}'}")
        t_end, t_print = t0 + cfg.close_timeout_s, t0
        while not future.done():
            now = time.monotonic()
            if now > t_end:
                raise TimeoutError("Gripper did not stop in time")
            if now >= t_print:
                print(f"    stopping {now - t0:5.2f} s  {self._width_text()}")
                t_print = now + cfg.debug_period_s
            time.sleep(0.01)
        cancelled = getattr(future, "cancelled", lambda: None)()
        print(f"  gripper: action ended {time.monotonic() - t0:.2f} s after the stop (cancelled {cancelled})")
        self._t_stop = time.monotonic()

    def width(self) -> float:
        """The gripper width [m], from a joint state received after the last stop (or after `width_settle_s`)."""
        t_stop = getattr(self, "_t_stop", None)
        time.sleep(self.cfg.width_settle_s)
        age = getattr(self.gripper, "joint_state_age", None)
        if t_stop is not None and age is not None:
            t_end = time.monotonic() + self.cfg.width_timeout_s
            while (age := self.gripper.joint_state_age) is None or time.monotonic() - age < t_stop:
                if time.monotonic() > t_end:
                    print(f"  gripper: no joint state for {age:.1f} s after the stop: the width may be old")
                    break
                time.sleep(0.01)
        return self.gripper.value

    def _gripper_to(self, width: float, speed: float) -> None:
        width = float(np.clip(width, self.gripper.min_width, self.gripper.max_width))
        self.gripper.set_target(width, speed=speed, block=True)

    # --- 1-2. Surface
    def find_top(self) -> float:
        """Steps down with the gripper closed until a bottom hole is covered; returns the end-effector z then [m]."""
        cfg = self.cfg
        # Open, then to the start pose, then close: closing first could close on the cube
        self.event("surface_open", "Opening the gripper")
        self._gripper_to(cfg.open_width, cfg.fast_speed)
        start = np.array([*self.cube.xy, self.cube.top_guess + cfg.search_above])
        self.event("surface_above", f"Above the cube at {np.round(start, 3)} (gripper open)", position=start)
        self.mover.move(start, self.start_orientation)
        self.event("surface_close", "Closing the gripper for the surface search")
        self._gripper_to(cfg.closed_width, cfg.fast_speed)
        frame = self._background("closed, above the cube")
        if frame.covered_any(self.bottom):
            raise RuntimeError(f"Bottom holes {sorted(frame.covered & self.bottom)} covered in the air")

        z_end = self.cube.top_guess - cfg.search_below
        self.event(
            "surface_search",
            f"Stepping down {cfg.search_step * 1e3:.1f} mm per goal to z = {z_end:.3f} m until holes {sorted(self.bottom)}",
            z_start=start[2],
            z_end=z_end,
            step=cfg.search_step,
        )
        found = self.step_down(start, z_end, self.start_orientation, cfg.search_step, self.bottom)
        if found is None:
            raise RuntimeError(f"No contact down to z = {z_end:.3f} m: is the cube there (cube xy, top_guess)?")
        frame, top = found
        holes = sorted(frame.covered & self.bottom)
        self.event(
            "surface_contact",
            f"Cube top at z = {top[2]:.4f} m (holes {holes}, commanded z {self.mover.target[2]:.4f} m)",
            position=top,
            holes=holes,
            amplitudes=frame.amplitudes,
            commanded=self.mover.target,
        )
        return float(top[2])

    def step_down(
        self, start, z_end: float, orientation: Rotation, step: float, holes
    ) -> tuple[TouchFrame, np.ndarray] | None:
        """Steps down from `start` [m] to `z_end` [m], `step` [m] per goal, until one of `holes` is covered: then holds
        there and returns the frame and the end-effector position at the contact; None if `z_end` is reached first.

        fr3_pose_controller ignores a goal during a move, so each step ends before the next goal (or the hold) and the
        arm stops at most one step past the contact."""
        cfg, z = self.cfg, start[2]
        speed = step / cfg.min_move_s
        while z > z_end:
            z = max(z - step, z_end)
            t_step_end = (
                time.monotonic() + self.mover.send([start[0], start[1], z], orientation, speed) + cfg.step_margin_s
            )
            while time.monotonic() < t_step_end:
                frame = self._frame()
                if frame.covered_any(holes):
                    position = self.robot.end_effector_pose.position.copy()
                    time.sleep(max(0.0, t_step_end - time.monotonic()))
                    # Hold where the arm is: no push beyond the contact
                    self.mover.move(self.robot.end_effector_pose.position, orientation)
                    return frame, position
                time.sleep(cfg.poll_s)
        return None

    def release_surface(self) -> None:
        above = np.array([*self.cube.xy, self.top_z + self.cfg.clearance])
        self.event("surface_release", "Up and opening the gripper", position=above)
        self.mover.move(above, self.start_orientation)
        self._gripper_to(self.cfg.open_width, self.cfg.fast_speed)

    # --- 3. Grasps
    def grasp(self, trial: Trial, grasp: Grasp) -> None:
        cfg = self.cfg
        orientation = grasp_orientation(self.start_orientation, grasp.yaw_deg)
        target = grasp_position(self.cube.xy, self.top_z, grasp, self.start_orientation)
        width = cube_width(self.cube.size, grasp.yaw_deg)
        trial.position, trial.cube_width = target.tolist(), width
        if width + cfg.fast_margin > min(cfg.open_width, self.gripper.max_width):
            raise RuntimeError(
                f"The cube ({width * 1e3:.0f} mm at {grasp.yaw_deg:g} deg) does not fit the open gripper"
            )

        above = np.array([target[0], target[1], self.top_z + cfg.clearance])
        self.event("grasp_above", f"[{trial.index}] {grasp.name}: above at {np.round(above, 3)}", **asdict(grasp))
        self.mover.move(above, orientation)
        if cfg.background_each_grasp:
            self._background(f"open, above grasp {trial.index}")
        if self._frame().covered:
            raise RuntimeError(f"Holes {sorted(self._frame().covered)} covered in the air, above the cube")
        self.event("grasp_down", f"Down to z = {target[2]:.4f} m ({grasp.depth * 1e3:.0f} mm under the top)")
        approach = np.array([target[0], target[1], max(target[2], self.top_z + cfg.grasp_approach)])
        self.mover.move(approach, orientation)
        landed = self.step_down(approach, target[2], orientation, cfg.grasp_step, self.bottom)
        if landed is not None or self._frame().covered_any(self.bottom):
            holes = sorted((landed[0] if landed else self._frame()).covered & self.bottom)
            raise RuntimeError(f"Bottom holes {holes} covered: a finger is on the cube")

        fast = width + cfg.fast_margin
        self.event("fast_close", f"Fast closing to {fast * 1e3:.1f} mm", width=fast)
        print(f"  waveguide before closing: {self._holes_text(self._frame())}")
        # Watched too: with a wrong CUBE_SIZE the fast close would squeeze the cube
        early, frame = self.close_until(
            fast, cfg.fast_speed, lambda f: f.covered_any(self.face), "a face hole (early)"
        )
        if early:
            raise RuntimeError(
                f"Face holes {sorted(frame.covered & self.face)} covered during the fast close to {fast * 1e3:.1f} mm: is the cube size ({self.cube.size * 1e3:.0f} mm) right?"
            )

        stop_width = max(width - cfg.contact_overtravel, self.gripper.min_width)
        self.event(
            "contact_search",
            f"Closing until a face hole is covered, at {cfg.contact_speed * 1e3:.1f} mm/s",
            stop_width=stop_width,
        )
        contact, frame = self.close_until(
            stop_width, cfg.contact_speed, lambda f: f.covered_any(self.face), "a face hole"
        )
        if not contact:
            raise RuntimeError(f"No contact down to {stop_width * 1e3:.1f} mm")
        trial.contact, trial.contact_t_mono = True, frame.t
        trial.contact_holes, trial.contact_amplitudes = sorted(frame.covered), list(frame.amplitudes)
        trial.contact_width = self.width()
        self.event(
            "contact",
            f"Contact at {trial.contact_width * 1e3:.1f} mm (expected {width * 1e3:.1f}): holes {trial.contact_holes}",
            width=trial.contact_width,
            holes=trial.contact_holes,
        )

        squeeze_to = max(trial.contact_width - cfg.squeeze_mm * 1e-3, self.gripper.min_width)
        self.event("squeeze", f"Squeezing {cfg.squeeze_mm:.1f} mm", width=squeeze_to)
        ok = self.gripper.set_target(squeeze_to, speed=cfg.squeeze_speed, block=True)
        self._t_stop = time.monotonic()
        trial.squeezed_width = self.width()
        print(f"  gripper: squeeze action result {ok}, {self._width_text()}")
        covered = sorted(self._frame().covered)
        self.event(
            "hold",
            f"Holding {cfg.hold_s} s at {trial.squeezed_width * 1e3:.1f} mm, holes {covered}",
            width=trial.squeezed_width,
            holes=covered,
        )
        time.sleep(cfg.hold_s)

    def _release(self, trial: Trial) -> None:
        """Opens and goes up, after a grasp (or a failed one)."""
        self.event("release", f"[{trial.index}] Opening and going up")
        self._gripper_to(self.cfg.open_width, self.cfg.fast_speed)
        above = np.array([*self.mover.target[:2], self.top_z + self.cfg.clearance])
        self.mover.move(above, grasp_orientation(self.start_orientation, trial.yaw_deg))

    def run_grasps(self, grasps: tuple[Grasp, ...], repetitions: int) -> list[Trial]:
        trials = []
        for round_ in range(repetitions):
            for grasp in grasps:
                trial = Trial(len(trials), round_, grasp.name, grasp.depth, grasp.yaw_deg, grasp.lateral)
                trial.t_start = time.monotonic()
                trials.append(trial)
                try:
                    self.grasp(trial, grasp)
                    trial.status = "ok"
                except SensorLost as e:
                    trial.status = f"interrupted: {e}"
                    raise
                except RuntimeError as e:  # This grasp only: the next one may work
                    trial.status = str(e)
                    self.event("trial_failed", f"[{trial.index}] {grasp.name} failed: {e}")
                except BaseException as e:  # Ctrl+C, timeouts: stop
                    trial.status = f"interrupted: {e!r}"
                    raise
                finally:  # Also on Ctrl+C and timeouts: the trial is recorded
                    trial.t_end = time.monotonic()
                    if self.recorder is not None:
                        self.recorder.trial(asdict(trial))
                self._release(trial)
        return trials

    # --- Sequence
    def run(self, grasps: tuple[Grasp, ...], repetitions: int, surface_only: bool = False) -> list[Trial]:
        if not self.bottom:
            raise RuntimeError(
                f"The hole layout {self.layout.name} has no fingertip holes: the surface search needs them "
                "(wg_gripper_demo_blind.py works without)"
            )
        self.mover.activate()
        self.start_orientation = self.robot.end_effector_pose.orientation  # Top-down, as at home
        self.event(
            "start", "Surface search", cube_xy=self.cube.xy, cube_size=self.cube.size, top_guess=self.cube.top_guess
        )
        self.top_z = self.find_top()
        self.release_surface()
        trials = [] if surface_only else self.run_grasps(grasps, repetitions)
        ok = sum(t.status == "ok" for t in trials)
        self.event("done", f"Done: cube top z = {self.top_z:.4f} m, {ok}/{len(trials)} grasps ok", top_z=self.top_z)
        return trials


def robot_state(robot, gripper) -> dict:
    """The `recording.GRIPPER_STATE_FIELDS` now; a field not available yet is None."""

    def get(fn):
        try:
            return fn()
        except Exception:  # Not received yet
            return None

    pose, target = get(lambda: robot.end_effector_pose), get(lambda: robot.target_pose)
    wrench = get(lambda: robot.end_effector_external_wrench) or {}
    return {
        "position": None if pose is None else pose.position,
        "orientation": None if pose is None else pose.orientation.as_quat(),
        "target_position": None if target is None else target.position,
        "target_orientation": None if target is None else target.orientation.as_quat(),
        "q": get(lambda: robot.q),
        "dq": get(lambda: robot.dq),
        "tau": get(lambda: robot.tau),
        "tau_ext": get(lambda: robot.external_joint_torques),
        "force": wrench.get("force"),
        "torque": wrench.get("torque"),
        "gripper_width": get(lambda: gripper.value),
        "gripper_joints": get(lambda: gripper.joint_states),
    }


def run_with_live_plot(
    sequence: Callable[[], None], explorer, touch, hole_ids, robot, gripper, camera=None, groups=None
) -> None:
    """`sequence` in a background thread, with the live plot (`gripper_live_plot.show`) in this one (Qt needs the main
    thread). Closing the window (or Ctrl+C) stops the sequence at its next waveguide check; its error is raised here."""
    import gripper_live_plot  # Qt, only needed here

    done, errors = threading.Event(), []

    def control() -> None:
        try:
            sequence()
        except BaseException as e:  # noqa: BLE001, raised again below
            errors.append(e)
        finally:
            done.set()

    def status() -> dict:
        def get(fn):
            try:
                return fn()
            except Exception:  # Not received yet
                return None

        return {
            "message": explorer.last_message,
            "width": get(lambda: gripper.value),
            "z": get(lambda: robot.end_effector_pose.position[2]),
        }

    thread = threading.Thread(target=control, name="gripper_demo", daemon=True)
    thread.start()
    try:
        gripper_live_plot.show(
            touch, hole_ids, status, done, lambda: getattr(touch, "threshold", 0.0) or 0.5, camera=camera, groups=groups
        )
    finally:
        explorer.stop_requested.set()
        if thread.is_alive():
            print("Stopping the demo...")
        thread.join(timeout=15.0)  # A move or the hold finishes first
    if errors and not isinstance(errors[0], StopRequested):
        raise errors[0]
    if errors or thread.is_alive():
        raise KeyboardInterrupt


def _hole_ids(input_: str, cfg_touch) -> list[int]:
    """The holes of the calibration (pywg), or 1-29 (terminal: the first waveguide)."""
    if input_ != "pywg":
        return list(range(1, 30))
    with np.load(cfg_touch.calibration_path) as cal:
        return [int(i) for i in cal["hole_ids"]]


@dataclass(frozen=True)
class DemoSettings:
    """Everything a run is set up with: the sections of a config file (`load_settings`)."""

    cube: Cube = CUBE
    repetitions: int = REPETITIONS
    grasps: tuple[Grasp, ...] = GRASPS
    demo: GripperDemoConfig = CFG
    sensor: PywgConfig = PywgConfig()
    layout: str = "auto"  # holes.py: a name of LAYOUTS, or auto (the layout with the calibration's holes)


def load_settings(path=None, base=DemoSettings()):
    """`base` (`DemoSettings`, or another settings dataclass of the same kind, e.g. the blind demo's) updated with the
    YAML file at `path` (None: `base`). Each field of `base` is a section: a dataclass field (`cube`, `demo`, `sensor`,
    ...) takes some of its fields (only those given change), `grasps` a list of `Grasp` fields (it replaces the whole
    list), a number its value. Relative paths are from the file's folder."""
    from pywg import config as config_file

    if path is None:
        return base
    data = config_file.load(path)
    config_file.check_sections(data, [f.name for f in fields(base)], path)
    values = {}
    for f in fields(base):
        if f.name not in data:
            continue
        current, section = getattr(base, f.name), data[f.name]
        where = f"{path}: {f.name}"
        if f.name == "grasps":
            values[f.name] = _grasps(section, path)
        elif is_dataclass(current):
            section = dict(section or {})
            if "calibration_path" in section:
                section["calibration_path"] = config_file.resolve_path(section["calibration_path"], path)
            values[f.name] = config_file.update(current, section, where)
        else:
            try:
                values[f.name] = type(current)(section)
            except (TypeError, ValueError):
                raise ValueError(f"{where}: expected a {type(current).__name__}, got {section!r}") from None
    return replace(base, **values)


def _grasps(section, path) -> tuple[Grasp, ...]:
    from pywg import config as config_file

    if not isinstance(section, list) or not section:
        raise ValueError(f"{path}: grasps must be a non-empty list")
    for k, g in enumerate(section):
        if not isinstance(g, dict) or "name" not in g or "depth" not in g:
            raise ValueError(f"{path}: grasps[{k}] needs at least a name and a depth, got {g!r}")
    grasps = tuple(
        config_file.update(Grasp(name="", depth=0.0), g, f"{path}: grasps[{k}]") for k, g in enumerate(section)
    )
    names = [g.name for g in grasps]
    if len(set(names)) != len(names):
        raise ValueError(f"{path}: grasp names must be unique, got {names}")
    return grasps


def _json_default(value):
    if isinstance(value, (np.ndarray, np.generic)):
        return value.tolist()
    if isinstance(value, (set, frozenset)):
        return sorted(value)
    return str(value)  # Paths


def _submodule_commit() -> str | None:
    import subprocess

    from touch import WAVEGUIDE_REPO

    try:
        out = subprocess.run(
            ["git", "rev-parse", "HEAD"], cwd=WAVEGUIDE_REPO, capture_output=True, text=True, timeout=5
        )
        return out.stdout.strip() or None
    except (OSError, subprocess.SubprocessError):
        return None


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config", type=Path, help="YAML settings file (see DemoSettings); options below win over it")
    # The file's values are the defaults of the options below: read it first
    pre = argparse.ArgumentParser(add_help=False)  # Without -h: --help then lists every option
    pre.add_argument("--config", type=Path)
    known, _ = pre.parse_known_args()
    try:
        settings = load_settings(known.config)
    except (OSError, ValueError, TypeError) as e:
        parser.exit(1, f"Error in --config: {e}\n")
    names = [g.name for g in settings.grasps]
    parser.add_argument("--grasps", nargs="+", choices=names, default=names, help="positions to do (default: all)")
    parser.add_argument(
        "--repetitions", type=int, default=settings.repetitions, help=f"rounds over the grasps ({settings.repetitions})"
    )
    parser.add_argument("--dump-config", action="store_true", help="print the settings as YAML and exit")
    parser.add_argument("--surface-only", action="store_true", help="steps 1-2 only (find the cube top)")
    parser.add_argument("--no-home", action="store_true", help="start from where the arm is, not from home")
    parser.add_argument("--no-record", action="store_true", help="do not save the run")
    parser.add_argument("--notes", default="", help="purpose of the run, saved in its metadata")
    parser.add_argument("--live-plot", action="store_true", help="show the hole amplitudes while it runs")
    parser.add_argument(
        "--input",
        choices=["pywg", "terminal"],
        default="pywg",
        help="pywg: the waveguide (Teensy V2 over USB); terminal: contacts typed, without the sensor",
    )
    add_pywg_args(parser, default=settings.sensor)
    args = parser.parse_args()
    grasps = tuple(g for g in settings.grasps if g.name in args.grasps)
    cfg_touch = pywg_config(args, default=settings.sensor)
    settings = replace(settings, grasps=grasps, repetitions=args.repetitions, sensor=cfg_touch)
    cfg, cube = settings.demo, settings.cube
    if args.dump_config:
        from pywg import config as config_file

        print(config_file.dump({f.name: getattr(settings, f.name) for f in fields(settings)}), end="")
        return
    if args.input == "pywg" and not cfg_touch.calibration_path.exists():
        parser.exit(1, f"Error: no calibration at {cfg_touch.calibration_path} (--sensor-calibration)\n")
    try:
        layout = layout_for(settings.layout, _hole_ids(args.input, cfg_touch))
    except ValueError as e:
        parser.exit(1, f"Error: {e}\n")
    print(f"Hole layout {layout.name}: " + ", ".join(f"{g.name} ({g.role})" for g in layout.groups))

    import recording
    from arm_client.gripper.franka_hand import Gripper
    from arm_client.robot import Robot

    logger = recorder = None
    if not args.no_record:
        metadata = {
            "args": vars(args),
            "config_file": None if args.config is None else str(args.config.resolve()),
            "demo": asdict(cfg),
            "teensy": asdict(cfg_touch) if args.input == "pywg" else None,
            "cube": asdict(cube),
            "repetitions": settings.repetitions,
            "grasps": [asdict(g) for g in grasps],
            "layout": layout.as_dict(),
            "pywg_commit": _submodule_commit(),
        }
        logger = recording.start_logger("gripper", args.notes, json.loads(json.dumps(metadata, default=_json_default)))
        run_dir = Path(logger.run_dir)
        recorder = recording.GripperRecorder(logger, run_dir)
        import shutil

        from pywg import config as config_file

        # The settings used (after the command line), and the file as written
        (run_dir / "settings.yaml").write_text(
            config_file.dump({f.name: getattr(settings, f.name) for f in fields(settings)})
        )
        if args.config is not None:
            shutil.copy2(args.config, run_dir / f"config_{args.config.name}")
        print(f"Recording to {logger.run_dir}")

    robot = Robot(namespace="fr3")
    gripper = Gripper(namespace="fr3")
    if args.input == "pywg":
        touch = PywgTouchSource(cfg_touch, listener=recorder)
    else:
        touch = TerminalTouchSource(layout.terminal_aliases())
    explorer = CubeExplorer(robot, gripper, touch, cfg, recorder, cube, layout)

    def sequence():
        robot.wait_until_ready()
        gripper.wait_until_ready()
        if recorder is not None:
            recorder.start_state(lambda: robot_state(robot, gripper))
        if not args.no_home:
            print("Going home...")
            robot.home()
        gripper.set_target(min(cfg.open_width, gripper.max_width), speed=cfg.fast_speed, block=True)
        touch.start()  # pywg: background with the gripper open, in the air
        explorer.run(grasps, args.repetitions, args.surface_only)
        if not args.no_home:
            print("Going home...")
            robot.home()

    try:
        if args.live_plot:
            hole_ids = _hole_ids(args.input, cfg_touch)
            run_with_live_plot(sequence, explorer, touch, hole_ids, robot, gripper, groups=layout.plot_groups())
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
        touch.close()
        if recorder is not None:
            recorder.stop()
            logger.stop()
            print(f"Recorded to {logger.run_dir}")
        robot.shutdown()


if __name__ == "__main__":
    main()
