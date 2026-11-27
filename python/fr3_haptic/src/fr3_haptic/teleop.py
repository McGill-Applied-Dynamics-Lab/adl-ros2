r"""Haptic teleoperation of the real FR3 with ``haptic_teleop`` (adl-python).

The real-arm counterpart of adl-python ``examples/04_i3_newton_fr3_coupling.py``: the Inverse3
drives the FR3 along one interface axis, rendered with any ``haptic_teleop`` method.

Coupling methods (``zoh``, ``linear``, ``tdpa-zoh``, ``tdpa-linear``): the follower-side spring
is ``osc_controller`` on franka-pc at 1 kHz, its interface-axis gains set to the coupling
``kv``, ``dv`` by this script, and the leader state is streamed as its target. Proxy methods
(``proxy-rim``, ``proxy-fixed-mass``): the proxy runs here at the haptic rate and is streamed
as the target with a feedforward force; the controller gains come from ``--osc-params``.

The haptic loop (device, rendering method, guard, watchdog) runs in its own process
(``haptic_teleop.HapticProcess``) that imports no ROS: nothing this process does — `Robot`'s
1 kHz subscriptions, the robot-state recorder — can take its interpreter lock. This process
runs the ROS side: the command loop (haptic -> robot) and the RIM model loop (robot -> haptic);
they exchange the latest values through shared memory.

Setup order matters for safety. Target streaming is enabled *before* the controller switch,
so ``Robot``'s periodic republishing never sends an old target to the new controller; the
hold pose (free axes, orientation) and the device origin come from the controller's own first
``ee_state`` sample, so the first target is where the robot already is.

**Forces are off unless ``--force``.** Run without it first: the arm should follow the handle
along the interface axis. The force fades in over ``--force-ramp-s``; the felt stiffness at the
handle is ``kv · scale · force_gain`` (printed at start).

    pixi run -e humble fr3_teleop --conf python/fr3_haptic/configs/teleop.yaml
    pixi run -e humble fr3_teleop --conf python/fr3_haptic/configs/teleop.yaml --method linear --force
    pixi run -e humble fr3_teleop --conf python/fr3_haptic/configs/teleop.yaml --model-update-hz 1000 --save

An operator window can run beside the haptic loop, in its own process, reading only the haptic
side: ``--guide`` (a reference height to follow, for E6's contact runs; ``guide.py``) or
``--game force-target|landing`` (a visitor game: rounds on the run's clock, the felt force,
never the table; ``games.py``), one at a time. ``--start-prompt`` waits for Enter (``s`` skips,
``q`` or a closed stdin quits) once the robot is at the start; ``--operator`` names the player.
Visitor sessions are run by ``fr3_demo`` / ``fr3_demo_ui`` (``demos.py``, ``demo_ui.py``) and
scored offline by ``fr3_scores`` (``game_scores.py``).

Needs the colcon overlay sourced (``arm_client``), franka-server running with
``osc_controller``, and Haply's Inlet service.
"""

from __future__ import annotations

import argparse
import gc
import threading
import time
from dataclasses import asdict

import numpy as np
import rclpy
from arm_client.control.parameters_client import ParametersClient
from arm_client.robot import Robot
from experiment_logger import ExperimentLogger, LoggingConfig
from haptic_teleop import (
    HapticProcess,
    HapticProcessSpec,
    HapticResult,
    HapticStateMailbox,
    HapticStepConfig,
    ModelMailbox,
    PlantMailbox,
    StatusMailbox,
    TelemetryMailbox,
    run_loop,
)
from haptic_teleop.config import FixedMassConfig, LinearConfig, RenderingConfigs, SafetyConfig, TDPAConfig
from haptic_teleop.delay import DelayConfig
from pyrim import InterfaceFrame
from rclpy.signals import SignalHandlerOptions
from utilities import apply_yaml_config

from .adapters import RobotModelAdapter
from .config import ModelConfig
from .games import Game, GameWindow
from .games import add_arguments as add_game_arguments
from .guide import Guide, GuideWindow
from .links import Links, LinksConfig, load_delay_trace
from .live import LiveView, live_logger
from .plant import FR3Plant, FR3System
from .port import RobotPort
from .recorder import RobotStateRecorder
from .scripted import PROFILES, SURFACE_PROFILES, HandConfig, Script, ScriptConfig, ScriptedOperator
from .session import PROXY_METHODS, CommandLoop, CommandLoopConfig, RimModelLoop

TAG = "[fr3_teleop]"
START_SKIPPED, START_QUIT = 10, 11  # exit codes: the operator skipped / quit at --start-prompt (nothing saved)
CONTROLLER_HZ = 1000.0  # osc_controller publishes ee_state / task_wrench every tick
METHODS = (
    "zoh",
    "linear",
    "tdpa-zoh",
    "tdpa-linear",
    "tdpa2-zoh",
    "tdpa2-linear",
    "proxy-rim",
    "proxy-fixed-mass",
    "proxy-god-object",
)
TWO_PORT = ("tdpa2-zoh", "tdpa2-linear")  # two-port TDPA: a robot end next to the controller
AXES = "xyz"
GAP_SIM_MAX_S = 300.0  # feedback-gap estimate at startup: at most this much run is simulated [s]


def parse_axes(spec: str) -> tuple[tuple[int, ...], tuple[float, ...]]:
    """``"y,-x,z"`` → ``axes=(1, 0, 2), signs=(1, -1, 1)``: one signed device axis per world axis."""
    axes, signs = [], []
    for token in spec.split(","):
        token = token.strip().lower()
        name = token.lstrip("+-")
        if name not in AXES:
            raise argparse.ArgumentTypeError(f"--axes: {token!r} is not a device axis (x, y, z, optionally signed)")
        axes.append(AXES.index(name))
        signs.append(-1.0 if token.startswith("-") else 1.0)
    if len(axes) != 3 or len(set(axes)) != 3:
        raise argparse.ArgumentTypeError(f"--axes needs each of x, y, z once, got {spec!r}")
    return tuple(axes), tuple(signs)


def parse_interface_axes(spec: str) -> str:
    """``"z"``, ``"xyz"``, ``"xz"``…: the robot base axes the interface moves along, each once."""
    spec = spec.strip().lower()
    if not spec or any(a not in AXES for a in spec) or len(set(spec)) != len(spec):
        raise argparse.ArgumentTypeError(f"--interface-axis takes distinct axes among x, y, z, got {spec!r}")
    return spec


def parse_lock_axes(spec: str) -> str:
    """``""`` (none), ``"xy"``…: interface axes whose leader stays at the start, each once."""
    spec = spec.strip().lower()
    return parse_interface_axes(spec) if spec else ""


def interface_basis(axes: str) -> tuple[np.ndarray, int]:
    """``(basis, contact_axis)`` for the interface axes: the ``(3, dim)`` basis, one base-frame
    unit vector per axis in the given order, and the interface coordinate of the proxies' wall
    (the z axis, a table; the first axis without z)."""
    basis = np.eye(3)[:, [AXES.index(a) for a in axes]]
    return basis, axes.index("z") if "z" in axes else 0


def build_parser() -> argparse.ArgumentParser:
    """The CLI. Every flag can also be set from ``--conf`` YAML (by its ``dest``)."""
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    g = p.add_argument_group("method")
    g.add_argument("--method", choices=METHODS, default="zoh")
    g.add_argument("--kv", type=float, default=500.0, help="coupling stiffness, world [N/m]")
    g.add_argument("--dv", type=float, default=70.0, help="coupling damping, world [N·s/m]")
    g.add_argument("--linear-max-extrapolation", type=float, default=1.0, help="linear: cap, in plant periods")
    g.add_argument("--tdpa-max-damping", type=float, default=10.0, help="TDPA damping cap [N·s/m]; 0 = unbounded")
    g.add_argument(
        "--tdpa-robot-max-damping",
        type=float,
        default=50.0,
        help="two-port TDPA (tdpa2-*): damping cap of the robot end [N·s/m]",
    )
    g.add_argument("--proxy-mass", type=float, default=1.0, help="proxy-fixed-mass: mass [kg]")
    g.add_argument("--contact-surface", type=float, default=None, help="proxy methods: wall on the interface axis [m]")

    g = p.add_argument_group("rates")
    g.add_argument("--haptic-hz", type=float, default=1000.0, help="haptic loop rate [Hz]")
    g.add_argument(
        "--model-update-hz",
        type=float,
        default=50.0,
        help="robot -> haptic: robot states passed to the haptic loop [Hz] (the controller measures at 1 kHz); "
        "0 = every controller tick",
    )
    g.add_argument(
        "--rim-update-hz",
        type=float,
        default=None,
        help="robot -> haptic: RIM dynamics model updates [Hz] (proxy-rim); default and maximum = --model-update-hz",
    )
    g.add_argument(
        "--command-hz",
        type=float,
        default=None,
        help="haptic -> robot: targets sent to osc_controller [Hz]; default = --model-update-hz",
    )

    g = p.add_argument_group("interface")
    g.add_argument(
        "--interface-axis",
        type=parse_interface_axes,
        default="z",
        help="robot base axes the interface moves along: z (1-DoF), xyz (3-DoF translation), ...; "
        "the proxies' wall (--contact-surface) is on z",
    )
    g.add_argument(
        "--interface-min",
        type=float,
        nargs="+",
        default=None,
        help="lowest commanded interface position [m]: one value for every axis, or one per axis",
    )
    g.add_argument(
        "--interface-max",
        type=float,
        nargs="+",
        default=None,
        help="highest commanded interface position [m]: one value for every axis, or one per axis",
    )
    g.add_argument(
        "--interface-range",
        type=float,
        default=0.1,
        help="commanded interface position stays within ± this of the start, per axis [m]; 0 disables",
    )
    g.add_argument("--free-axis-stiffness", type=float, default=0.0, help="handle spring on the free axes [world N/m]")
    g.add_argument("--free-axis-damping", type=float, default=0.0, help="handle damper on the free axes [world N·s/m]")
    g.add_argument(
        "--lock-axes",
        type=parse_lock_axes,
        default="",
        help="interface axes whose leader stays at the start (e.g. xy with --interface-axis xyz): the robot is not "
        "commanded along them, the interface and the RIM keep their dimension, and the free-axis spring holds "
        "the handle there",
    )

    g = p.add_argument_group("inverse3")
    g.add_argument("--uri", default="ws://localhost:10001", help="Inlet service address")
    g.add_argument("--axes", type=parse_axes, default="y,-x,z", help="signed device axis per world axis")
    g.add_argument("--scale", type=float, default=1.0, help="world metres per device metre")
    g.add_argument("--force", action="store_true", help="render the force (default: off)")
    g.add_argument("--force-gain", type=float, default=0.1, help="handle N per world N")
    g.add_argument("--max-i3-force", type=float, default=3.0, help="clamp at the handle [N]")
    g.add_argument("--vel-filter-hz", type=float, default=8.0, help="leader velocity low-pass [Hz]; 0 disables")
    g.add_argument("--no-write-through", action="store_true", help="send the force on the next read instead")
    g.add_argument("--force-ramp-s", type=float, default=1.0, help="force fade-in at the start [s]")

    g = p.add_argument_group("scripted operator (--device scripted: the leader follows a script, no hand)")
    g.add_argument("--device", choices=("inverse3", "scripted"), default="inverse3", help="operator input")
    g.add_argument(
        "--script",
        choices=PROFILES,
        default="press",
        help="press: down and up; circle: circles (on the table, or in the air with --script-surface-z); "
        "sine: sinusoids along a direction; approach: constant speed through the table; line: a line with a dither",
    )
    g.add_argument(
        "--script-surface-z",
        type=float,
        default=None,
        help="table height in leader coordinates [m]; default --contact-surface",
    )
    g.add_argument("--script-depth", type=float, default=0.01, help="leader depth below the surface [m]")
    g.add_argument("--script-speed", type=float, default=0.05, help="peak approach/retract speed [m/s]")
    g.add_argument("--script-hold-s", type=float, default=2.0, help="press: time at the bottom [s]")
    g.add_argument("--script-rest-s", type=float, default=1.0, help="time at the origin between moves [s]")
    g.add_argument("--script-repeats", type=int, default=3, help="press: number of presses")
    g.add_argument("--script-radius", type=float, default=0.05, help="circle: radius [m]")
    g.add_argument("--script-period-s", type=float, default=6.0, help="circle: time per lap [s]")
    g.add_argument("--script-laps", type=int, default=2, help="circle: number of laps")
    g.add_argument("--script-direction", type=float, nargs=3, default=[0.0, 0.0, 1.0], help="sine: direction (world)")
    g.add_argument("--script-amplitude", type=float, default=0.05, help="sine: amplitude [m]")
    g.add_argument("--script-frequency", type=float, default=1.0, help="sine: frequency [Hz]")
    g.add_argument("--script-cycles", type=int, default=5, help="sine: cycles at full amplitude")
    g.add_argument("--script-ramp-cycles", type=float, default=1.0, help="sine / line: envelope ramp [cycles]")
    g.add_argument("--script-approach-speed", type=float, default=0.05, help="approach: speed through the table [m/s]")
    g.add_argument("--script-pre-height", type=float, default=0.03, help="approach: constant speed from this high above the table [m]")
    g.add_argument("--script-line-end", type=float, nargs=3, default=None, help="line: end point (world) [m]")
    g.add_argument("--script-dither-amplitude", type=float, default=0.01, help="line: dither amplitude [m]")
    g.add_argument("--script-dither-hz", type=float, default=1.0, help="line: dither frequency [Hz]")
    g.add_argument("--script-dither-direction", type=float, nargs=3, default=None, help="line: dither direction; default along the line")
    g.add_argument("--script-return-speed", type=float, default=None, help="line: peak speed back to the origin [m/s]; default --script-speed")
    g.add_argument(
        "--hand",
        action="store_true",
        help="a simulated hand holds the scripted handle, so the rendered force acts on the operator "
        "(closed loop: try it in sim first)",
    )
    g.add_argument("--hand-mass", type=float, default=0.6, help="hand + handle mass [kg]")
    g.add_argument("--hand-stiffness", type=float, default=200.0, help="grip stiffness [N/m]")
    g.add_argument("--hand-damping", type=float, default=8.0, help="grip damping [N·s/m]")

    g = p.add_argument_group("safety")
    g.add_argument("--energy-budget-mj", type=float, default=0.0, help="guard: energy budget [mJ]; 0 disables")
    g.add_argument("--saturation-abort-ms", type=float, default=0.0, help="guard: saturation [ms]; 0 disables")
    g.add_argument("--chatter-hz", type=float, default=25.0, help="guard: force reversal rate [Hz]; 0 disables")
    g.add_argument("--chatter-deadband-n", type=float, default=1.0, help="guard: reversal deadband [N]")
    g.add_argument(
        "--guard-cooldown-s", type=float, default=3.0, help="force off after a guard trip [s]; 0 ends the run"
    )
    g.add_argument("--plant-max-age-ms", type=float, default=50.0, help="watchdog: largest plant sample age [ms]")
    g.add_argument("--watchdog-ramp-ms", type=float, default=100.0, help="watchdog: force ramp [ms]")
    g.add_argument("--haptic-cpu", type=int, default=None, help="pin the haptic process to this CPU")
    g.add_argument(
        "--haptic-rt-priority",
        type=int,
        default=None,
        help="SCHED_FIFO priority of the haptic process (needs the privilege)",
    )
    g.add_argument("--feedforward-cap", type=float, default=15.0, help="proxy methods: feedforward clamp [N]")

    g = p.add_argument_group("delays (simulated, per link; 0 = none)")
    g.add_argument("--feedback-delay-ms", type=float, default=0.0, help="robot -> haptic: base delay [ms]")
    g.add_argument("--feedback-jitter-ms", type=float, default=0.0, help="robot -> haptic: jitter [ms]")
    g.add_argument("--command-delay-ms", type=float, default=0.0, help="haptic -> robot: base delay [ms]")
    g.add_argument("--command-jitter-ms", type=float, default=0.0, help="haptic -> robot: jitter [ms]")
    g.add_argument(
        "--jitter-dist",
        choices=("uniform", "normal"),
        default="uniform",
        help="jitter distribution: uniform (base +- jitter) or normal (sigma = jitter), clipped at 0",
    )
    g.add_argument("--delay-seed", type=int, default=None, help="random seed for the delays; default: drawn and logged")
    g.add_argument(
        "--delay-trace",
        default=None,
        help="add a recorded latency trace on both links: a CSV with a latency column [ms], or 5g (the lab's 5G data)",
    )
    g.add_argument(
        "--delay-trace-filter",
        nargs="*",
        default=["condition=5G"],
        metavar="COLUMN=VALUE",
        help="keep only these trace rows (5g: condition 5G|5GE, server, location, record_time)",
    )
    g.add_argument("--delay-trace-scale", type=float, default=0.5, help="factor on the trace (0.5: round trip -> one link)")
    g.add_argument(
        "--delay-trace-mode",
        choices=("iid", "sequential"),
        default="iid",
        help="iid: each item draws a trace sample; sequential: replay in order, one sample per --delay-trace-period-ms",
    )
    g.add_argument("--delay-trace-period-ms", type=float, default=10.0, help="sequential: send time per trace sample [ms]")

    g = p.add_argument_group("robot")
    g.add_argument("--namespace", default="fr3")
    g.add_argument("--controller", default="osc_controller")
    g.add_argument("--osc-params", default=None, help="controller parameter YAML loaded before the coupling gains")
    g.add_argument("--home", action="store_true", help="move to the home configuration first")
    g.add_argument(
        "--start-position",
        type=float,
        nargs=3,
        default=None,
        metavar=("X", "Y", "Z"),
        help="move the end effector here before starting (after --home), orientation kept [m, robot base frame]",
    )
    g.add_argument("--start-speed", type=float, default=0.05, help="speed of the move to --start-position [m/s]")
    g.add_argument("--ee-state-topic", default="/fr3/osc/ee_state")
    g.add_argument("--task-wrench-topic", default="/fr3/osc/task_wrench")
    g.add_argument(
        "--contact-limit-topic",
        default="/fr3/osc/contact_limit",
        help="osc_controller's contact force limiter event count, logged in the run metadata; '' disables",
    )
    g.add_argument("--tool-tip-offset", type=float, nargs=3, default=None, help="proxy-rim: model interface point [m]")
    g.add_argument(
        "--rim-hold-orientation",
        action=argparse.BooleanOptionalAction,
        default=False,
        help="proxy-rim: reduce with the end effector's orientation held still (what the OSC's orientation "
        "control does at low frequency) instead of free",
    )

    g = p.add_argument_group("live view (Foxglove)")
    g.add_argument(
        "--live-hz", type=float, default=50.0, help="stream the run's state to Foxglove at this rate [Hz]; 0 disables"
    )
    g.add_argument("--live-port", type=int, default=8766, help="Foxglove websocket port (ws://<host>:<port>)")

    g = p.add_argument_group("run")
    g.add_argument("--seconds", type=float, default=60.0, help="run length [s]")
    g.add_argument(
        "--start-prompt",
        default=None,
        help="once the robot is ready, print this and wait for Enter before the haptic loop (and the forces) "
        f"start; s skips (exit {START_SKIPPED}), q quits (exit {START_QUIT}), nothing saved",
    )
    g.add_argument(
        "--guide",
        default=None,
        help="operator guide window: a reference height to follow, contacts as a comma list of tap / hold "
        "(e.g. tap,hold,tap,hold); needs --contact-surface (guide.py)",
    )
    g.add_argument("--guide-hold-s", type=float, default=4.0, help="guide: time at depth of a hold [s]")
    g.add_argument("--guide-depth-mm", type=float, default=10.0, help="guide: depth below the table [mm]")
    g.add_argument("--guide-hover-mm", type=float, default=30.0, help="guide: height between contacts [mm]")
    g.add_argument("--guide-tap-cms", type=float, default=8.0, help="guide: descent speed of a tap [cm/s]")
    g.add_argument("--guide-tap-dwell-s", type=float, default=0.3, help="guide: time at depth of a tap [s]")
    g.add_argument("--print-every-s", type=float, default=1.0, help="haptic status line period [s]; 0 disables")
    g.add_argument("--save", action="store_true", help="write an MCAP run")
    g.add_argument("--output-dir", default="data/fr3_haptic", help="where --save writes runs")
    g.add_argument("--notes", default="", help="free text stored with the run")
    g.add_argument("--run-name", default=None, help="--save: run directory name; default run_<date>_<time>")
    g.add_argument(
        "--robot-log-hz",
        type=float,
        default=50.0,
        help="record robot state, commanded torques, task error/wrench and EE state at this rate [Hz]; 0 disables",
    )
    g.add_argument("--operator", default="", help="who held the handle (a demo's user id), stored with the run")
    add_game_arguments(p)
    return p


class _SetupUndo:
    """What a failed setup must undo. The run's own ``finally`` blocks take over once the setup
    is done ([clear][_SetupUndo.clear]); until then an exception (or Ctrl-C) runs these.

    Steps added with ``first`` run first, in the order added (the robot's freeze target); the
    others run after, newest first. A step that raises is reported and the rest still run.
    """

    def __init__(self) -> None:
        self._first: list = []
        self._rest: list = []

    def add(self, fn, *, first: bool = False) -> None:
        (self._first if first else self._rest).append(fn)

    def clear(self) -> None:
        self._first.clear()
        self._rest.clear()

    def run(self) -> None:
        for fn in [*self._first, *reversed(self._rest)]:
            try:
                fn()
            except Exception as e:  # noqa: BLE001 - the remaining steps must still run
                print(f"{TAG} WARNING: cleanup after a failed setup: {e!r}")
        self.clear()


def _release_mailboxes(boxes: list) -> None:
    for box in boxes:
        box.close()
        box.unlink()


class _NotStarted(Exception):
    """The operator skipped or quit at ``--start-prompt``: the run never started."""


PROMPT_MARK = "[Enter] start"  # in operator_start's input() line: a launcher waits for it before answering


def operator_start(prompt: str) -> str:
    """Show ``prompt`` (the run's instructions) and wait: ``start``, ``skip`` or ``quit`` (also
    when stdin closes, e.g. the launcher died)."""
    bar = "=" * 78
    print(f"\n{TAG} {bar}\n" + "\n".join(f"{TAG}   {line}" for line in prompt.splitlines()) + f"\n{TAG} {bar}", flush=True)
    while True:
        try:
            answer = input(f"{TAG} {PROMPT_MARK} (forces on) | (s)kip | (q)uit > ").strip().lower()
        except EOFError:
            return "quit"
        if answer in ("", "start"):  # not "s": that is skip
            return "start"
        if answer in ("s", "skip"):
            return "skip"
        if answer in ("q", "quit"):
            return "quit"


def resolve_rates(args: argparse.Namespace) -> tuple[float, float, float]:
    """``(model_update_hz, rim_update_hz, command_hz)`` with the defaults applied.

    ``--model-update-hz 0`` means every controller tick (``CONTROLLER_HZ``). ``--rim-update-hz``
    and ``--command-hz`` default to the model update rate; the RIM model cannot update faster
    than the state it is computed from.

    Raises:
        ValueError: for a negative rate, or a RIM rate above the model update rate.
    """
    if args.model_update_hz < 0:
        raise ValueError(f"--model-update-hz must be >= 0, got {args.model_update_hz}")
    model_update_hz = CONTROLLER_HZ if args.model_update_hz == 0 else float(args.model_update_hz)
    rim_update_hz = model_update_hz if args.rim_update_hz is None else float(args.rim_update_hz)
    command_hz = model_update_hz if args.command_hz is None else float(args.command_hz)
    if rim_update_hz <= 0 or command_hz <= 0:
        raise ValueError(f"--rim-update-hz and --command-hz must be > 0, got {rim_update_hz}, {command_hz}")
    if rim_update_hz > model_update_hz:
        raise ValueError(f"--rim-update-hz ({rim_update_hz:g}) cannot exceed --model-update-hz ({model_update_hz:g})")
    return model_update_hz, rim_update_hz, command_hz


def absolute_limits(
    low: list[float] | None, high: list[float] | None, dim: int
) -> tuple[np.ndarray, np.ndarray] | None:
    """``--interface-min/max`` as ``(dim,)`` bounds (a single value applies to every axis), or ``None``.

    Raises:
        ValueError: for a list that is neither one value nor one per axis.
    """
    if low is None and high is None:
        return None

    def per_axis(values: list[float] | None, fill: float, flag: str) -> np.ndarray:
        if values is None:
            return np.full(dim, fill)
        if len(values) not in (1, dim):
            raise ValueError(f"{flag} takes 1 or {dim} values, got {len(values)}")
        return np.broadcast_to(np.asarray(values, dtype=float), (dim,)).copy()

    return per_axis(low, -np.inf, "--interface-min"), per_axis(high, np.inf, "--interface-max")


def interface_limits(
    absolute: tuple[np.ndarray, np.ndarray] | None, start: np.ndarray, half_range: float
) -> tuple[np.ndarray, np.ndarray] | None:
    """Commanded interface bounds, per axis: ``absolute`` (`absolute_limits`) intersected with
    ``start ± half_range`` (``--interface-range``; 0 disables it).

    Raises:
        ValueError: if the start lies outside the absolute bounds.
    """
    start = np.atleast_1d(np.asarray(start, dtype=float))
    low, high = absolute if absolute is not None else (np.full(start.shape, -np.inf), np.full(start.shape, np.inf))
    low, high = np.asarray(low, dtype=float), np.asarray(high, dtype=float)
    if not np.all((low <= start) & (start <= high)):
        raise ValueError(f"the robot starts at {start} m, outside --interface-min/max ({low}, {high})")
    if half_range > 0:
        low, high = np.maximum(low, start - half_range), np.minimum(high, start + half_range)
    if np.all(np.isinf(low)) and np.all(np.isinf(high)):
        return None
    return low, high


def links_config(args: argparse.Namespace) -> LinksConfig:
    """Both links' delays from the flags. A missing seed is drawn here, so it can be logged and
    the run reproduced; the command link uses ``seed + 1``."""
    seed = args.delay_seed if args.delay_seed is not None else int(np.random.SeedSequence().entropy % 2**31)
    trace = {}
    if args.delay_trace:
        filters = dict(f.split("=", 1) for f in (args.delay_trace_filter or []))
        trace = {
            "trace_ms": load_delay_trace(args.delay_trace, filters, args.delay_trace_scale),
            "trace_mode": args.delay_trace_mode,
            "trace_period_ms": args.delay_trace_period_ms,
        }
    return LinksConfig(
        feedback=DelayConfig(
            base_ms=args.feedback_delay_ms,
            jitter_ms=args.feedback_jitter_ms,
            jitter_dist=args.jitter_dist,
            seed=seed,
            **trace,
        ),
        command=DelayConfig(
            base_ms=args.command_delay_ms,
            jitter_ms=args.command_jitter_ms,
            jitter_dist=args.jitter_dist,
            seed=seed + 1,
            **trace,
        ),
    )


def controller_gains(args: argparse.Namespace) -> list[tuple[str, object]]:
    """``osc_controller`` parameters this run sets, after ``--osc-params``.

    Coupling methods: each interface axis becomes the coupling spring (``kv``, ``dv``, in N/m,
    so decoupling off), the twist feedforward carries the leader velocity, no wrench
    feedforward (except the two-port TDPA, whose robot end damps through it). Proxy methods:
    wrench feedforward on; gains are left to ``--osc-params``.
    """
    if args.method in PROXY_METHODS:
        return [("feedforward.wrench", True), ("feedforward.twist", True)]
    gains: list[tuple[str, object]] = [("control.inertia_decoupling", False)]
    for axis in args.interface_axis:
        gains += [(f"gains.k_pos_{axis}", float(args.kv)), (f"gains.d_pos_{axis}", float(args.dv))]
    wrench = args.method in TWO_PORT
    return gains + [("feedforward.twist", True), ("feedforward.accel", False), ("feedforward.wrench", wrench)]


def script_config(args: argparse.Namespace) -> ScriptConfig | None:
    """The programmed operator's script (``--device scripted``), or ``None`` for the Inverse3.

    Raises:
        ValueError: without a table height (``--script-surface-z`` or ``--contact-surface``) for a
            profile that goes to the table.
    """
    if args.device != "scripted":
        return None
    surface = args.script_surface_z if args.script_surface_z is not None else args.contact_surface
    if surface is None:
        if args.script in SURFACE_PROFILES:
            raise ValueError("--device scripted needs the table height: --script-surface-z or --contact-surface")
        surface = float("-inf")  # unused: the profile never goes to the table
    return ScriptConfig(
        profile=args.script,
        surface_z=surface,
        depth=args.script_depth,
        speed=args.script_speed,
        hold_s=args.script_hold_s,
        rest_s=args.script_rest_s,
        repeats=args.script_repeats,
        radius=args.script_radius,
        period_s=args.script_period_s,
        laps=args.script_laps,
        direction=tuple(args.script_direction),
        amplitude=args.script_amplitude,
        frequency_hz=args.script_frequency,
        cycles=args.script_cycles,
        ramp_cycles=args.script_ramp_cycles,
        approach_speed=args.script_approach_speed,
        pre_height=args.script_pre_height,
        line_end=None if args.script_line_end is None else tuple(args.script_line_end),
        dither_amplitude=args.script_dither_amplitude,
        dither_hz=args.script_dither_hz,
        dither_direction=None if args.script_dither_direction is None else tuple(args.script_dither_direction),
        return_speed=args.script_return_speed,
    )


def scripted_device(args: argparse.Namespace, leader_origin: np.ndarray) -> tuple[object | None, dict, float | None]:
    """``(device_factory, extra device kwargs, script duration [s])`` for ``--device scripted``;
    ``(None, {}, None)`` for the Inverse3. Warns when ``--seconds`` ends the run before the script.

    Raises:
        ValueError: as `script_config`, or for a script that starts below the table.
    """
    script = script_config(args)
    if script is None:
        return None, {}, None
    duration = Script(script, leader_origin).duration_s  # also checks the origin is above the table
    if args.seconds < duration:
        print(f"{TAG} WARNING: --seconds {args.seconds:g} ends the run before the script ({duration:.1f} s)")
    hand = (
        HandConfig(mass=args.hand_mass, stiffness=args.hand_stiffness, damping=args.hand_damping) if args.hand else None
    )
    return ScriptedOperator, {"script": script, "hand": hand}, duration


OSC_PARAM_GROUPS = ("control", "gains", "feedforward", "nullspace", "limits", "filter")


def read_controller_params(params: ParametersClient) -> dict[str, object]:
    """The controller's parameters as it runs them (read back after this run set them), for the
    metadata: the groups in ``OSC_PARAM_GROUPS``."""
    names = [n for n in params.list_parameters() if n.split(".")[0] in OSC_PARAM_GROUPS]
    return dict(zip(names, params.get_parameters(names)))


def log_run_streams(logger: ExperimentLogger, t0: float, *, commands, targets, links: Links, model_history=()) -> None:
    """The streams both backends save the same way, on the run clock (``time.monotonic() - t0``,
    the clock of the plant samples and of the haptic log's ``mono_s``).

    - ``command``: every target the command loop sent, with the haptic ``tick`` it came from
      (timestamped on the command loop's own clock).
    - ``target``: every target published to the robot, after any command delay, with its
      ``tick``: joins a haptic tick to when its action reached the robot. ``f_ff`` is NaN when
      none was published.
    - ``feedback_link`` / ``command_link``: every delivery on a delayed link.
    - ``model``: RIM's reduced model per update, when sent (``M_eff`` row-major).
    """
    for t_s, x, v, f_ff, tick in commands:
        logger.log_sample("command", {"x": x, "v": v, "f_ff": f_ff, "tick": tick}, timestamp_s=t_s)
    for mono_s, tick, position, x, v, f_ff in targets:
        if mono_s < t0:
            continue
        f_ff = np.full(len(x), np.nan) if f_ff is None else f_ff
        logger.log_sample(
            "target", {"tick": tick, "position": position, "x": x, "v": v, "f_ff": f_ff}, timestamp_s=mono_s - t0
        )
    for rx_s, delivered_s, delay_s, t_s in links.records.feedback:
        if delivered_s >= t0:
            logger.log_sample(
                "feedback_link", {"delay_ms": delay_s * 1e3, "sent_s": rx_s - t0, "t_s": t_s}, timestamp_s=delivered_s - t0
            )
    for sent_s, delivered_s, delay_s, tick in links.records.command:
        if delivered_s >= t0:
            logger.log_sample(
                "command_link",
                {"delay_ms": delay_s * 1e3, "sent_s": sent_s - t0, "tick": tick},
                timestamp_s=delivered_s - t0,
            )
    for sent_s, m_eff, z_i, f_eff, x_i in model_history:
        if sent_s >= t0:
            logger.log_sample(
                "model", {"M_eff": np.ravel(m_eff), "z_i": z_i, "f_eff": f_eff, "x_i": x_i}, timestamp_s=sent_s - t0
            )


def move_to_start(robot: Robot, position: list[float], speed: float) -> None:
    """Move the end effector to ``position``, keeping its orientation, through
    ``joint_trajectory_controller`` (IK + joint trajectory). Blocks until the move ends."""
    if speed <= 0:
        raise ValueError(f"--start-speed must be > 0, got {speed}")
    target = robot.end_effector_pose
    print(f"{TAG} moving to the start position {np.asarray(position)} m from {target.position} m")
    target.position = np.asarray(position, dtype=float)
    robot.controller_switcher_client.switch_controller("joint_trajectory_controller")
    # robot.controller_switcher_client.switch_controller("fr3_pose_controller")

    robot.move_to(pose=target, speed=speed)
    robot.wait_until_ready()


def main(argv: list[str] | None = None) -> None:
    args = apply_yaml_config(build_parser(), argv)
    undo = _SetupUndo()
    try:
        _run(args, undo)
    except BaseException:
        undo.run()  # nothing left to undo once the setup is done
        raise


def _run(args: argparse.Namespace, undo: _SetupUndo) -> None:
    axes, signs = args.axes
    signs = np.asarray(signs)
    basis, contact_axis = interface_basis(args.interface_axis)
    if any(a not in args.interface_axis for a in args.lock_axes):
        raise SystemExit(f"{TAG} --lock-axes {args.lock_axes}: only axes of --interface-axis {args.interface_axis}")
    frame = InterfaceFrame(basis)
    dim = frame.dim
    model_update_hz, rim_update_hz, command_hz = resolve_rates(args)
    links_cfg = links_config(args)
    limits = absolute_limits(args.interface_min, args.interface_max, dim)
    script = script_config(args)  # checked before the robot moves
    guide = Guide.from_args(args) if args.guide else None
    if args.guide and guide is None:
        raise SystemExit(f"{TAG} --guide needs --contact-surface")
    if args.guide and args.game:
        raise SystemExit(f"{TAG} --guide and --game: one window at a time")
    game = Game.from_args(args)  # checked before the robot moves

    # -- robot and controller setup --------------------------------------------------------------
    # Without rclpy's signal handler: it shuts the context down on Ctrl-C, before the run's
    # finally can send the freeze target. Ctrl-C is then a plain KeyboardInterrupt.
    if not rclpy.ok():
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    robot = Robot(namespace=args.namespace)
    undo.add(robot.shutdown)
    robot.wait_until_ready()
    if args.home:
        robot.home()
    if args.start_position is not None:
        move_to_start(robot, args.start_position, args.start_speed)
    robot.set_target_streaming(True)  # before the switch: no stale target reaches the controller
    # Collector off from here to the end of the run (on again in the run's finally). A
    # generation-2 collection of this heap (rclpy, arm_client, JAX) takes ~75 ms and stalls every
    # thread here, so no plant sample is sent meanwhile and the haptic watchdog (50 ms) trips.
    # It must happen before samples flow: with a feedback delay D, a stall in the D seconds before
    # the haptic loop starts is replayed into the run (a 500 ms delay tripped the watchdog 70 ms
    # in, from a collect just before haptic.start()). Disable only: gc.freeze() (what gc_paused
    # does) stalls rclpy's executors.
    gc.collect()
    gc.disable()
    undo.add(gc.enable)

    plant_box = PlantMailbox(dim)  # plant samples for the haptic process, written by the callbacks
    boxes = [plant_box]
    undo.add(lambda: _release_mailboxes(boxes))  # the list as it is then: later boxes too
    links = Links(links_cfg)  # simulated delays; a zero-delay link is bypassed
    plant = FR3Plant(
        robot,
        frame,
        ee_state_topic=args.ee_state_topic,
        task_wrench_topic=args.task_wrench_topic,
        contact_limit_topic=args.contact_limit_topic or None,
        sample_period_s=0.0 if args.model_update_hz <= 0 else 1.0 / args.model_update_hz,
        interface_limits=limits,
        record=True,
        mailbox=links.plant_sink(plant_box),
        port=RobotPort(max_damping=args.tdpa_robot_max_damping) if args.method in TWO_PORT else None,
    )
    undo.add(plant.close)
    links.start()  # delivers the delayed samples (and later targets); no thread without a delay
    undo.add(links.stop)
    robot.controller_switcher_client.switch_controller(args.controller)
    params = ParametersClient(robot.node, target_node=args.controller)
    params.wait_until_ready()
    if args.osc_params is not None:
        params.load_param_config(args.osc_params)
    gains = controller_gains(args)
    params.set_parameters(gains)
    controller_params = read_controller_params(params)
    q0 = robot.q.tolist()

    first = plant.wait_for_sample()
    hold = first.ee_pose
    plant.set_hold_pose(hold)
    # Until here the controller holds the pose it was activated at; from here targets can be sent
    undo.add(plant.freeze, first=True)
    plant.set_interface_limits(interface_limits(limits, first.x_i, args.interface_range))

    # -- interface point (proxy-rim: the model's) ------------------------------------------
    system = None
    tool_correction = np.zeros(dim)
    if args.method == "proxy-rim":
        model_cfg = ModelConfig()
        if args.tool_tip_offset is not None:
            model_cfg.tool_tip_offset = list(args.tool_tip_offset)
        model_cfg.hold_orientation = bool(args.rim_hold_orientation)
        system = FR3System(RobotModelAdapter(node=robot.node, robot=robot, model_cfg=model_cfg, frame=frame))
        system.update()
        tool_correction = first.x_i - system.model.x_i
    leader_origin = hold.position - frame.lift(tool_correction)
    device_factory, device_extra, _ = scripted_device(args, leader_origin)

    # -- haptic process: method, device and safety live there ------------------------------
    rendering = RenderingConfigs(
        linear=LinearConfig(max_extrapolation=args.linear_max_extrapolation),
        fixed_mass=FixedMassConfig(mass=args.proxy_mass),
        tdpa=TDPAConfig(max_damping=args.tdpa_max_damping),
    )
    safety = SafetyConfig(
        energy_budget_mj=args.energy_budget_mj,
        saturation_abort_ms=args.saturation_abort_ms,
        chatter_hz=args.chatter_hz,
        chatter_deadband_n=args.chatter_deadband_n,
        guard_cooldown_s=args.guard_cooldown_s,
    )
    haptic_state, status = HapticStateMailbox(dim), StatusMailbox()
    boxes += [haptic_state, status]
    telemetry = None
    if args.live_hz > 0 or game is not None:  # the game window reads the felt force from it
        telemetry = TelemetryMailbox(dim)
        boxes.append(telemetry)
    model_box = None
    if system is not None:
        model_box = ModelMailbox(system.model.n, dim, held=system.adapter.held_rows)
        boxes.append(model_box)
        model_box.write(system.model)
    spec = HapticProcessSpec(
        basis=frame.basis,
        leader_origin=leader_origin,
        method=args.method,
        rendering=rendering,
        stiffness=args.kv,
        damping=args.dv,
        contact_surface=-np.inf if args.contact_surface is None else args.contact_surface,
        contact_axis=contact_axis,
        step=HapticStepConfig(
            haptic_hz=args.haptic_hz,
            print_every_s=args.print_every_s,
            max_force_world=args.max_i3_force / args.force_gain,
            force_ramp_s=args.force_ramp_s,
            guard_cooldown_s=args.guard_cooldown_s,
            free_axis_stiffness=args.free_axis_stiffness,
            free_axis_damping=args.free_axis_damping,
            locked_axes=tuple(AXES.index(a) for a in args.lock_axes),
        ),
        safety=safety,
        max_i3_force=args.max_i3_force,
        watchdog_max_age_s=args.plant_max_age_ms * 1e-3,
        watchdog_ramp_s=args.watchdog_ramp_ms * 1e-3,
        device_kwargs={
            "scale": args.scale,
            "axes": axes,
            "signs": tuple(signs),
            "dim": 3,
            "force_gain": args.force_gain,
            "force_enabled": args.force,
            # the scripted operator only records the force, so it always does
            "max_force": args.max_i3_force if (args.force or script is not None) else 0.0,
            "write_through": not args.no_write_through,
            "velocity_filter_hz": args.vel_filter_hz,
            "uri": args.uri,
            **device_extra,
        },
        **({"device_factory": device_factory} if device_factory is not None else {}),
        seconds=args.seconds,
        plant=plant_box,
        model=model_box,
        state_out=haptic_state,
        status_out=status,
        telemetry=telemetry,
        cpu=args.haptic_cpu,
        rt_priority=args.haptic_rt_priority,
    )
    loop = CommandLoop(
        CommandLoopConfig(
            method=args.method,
            command_hz=command_hz,
            feedforward_cap=args.feedforward_cap,
            tool_correction=tool_correction,
        ),
        plant=links.command_plant(plant),
        haptic_state=haptic_state,
        status=status,
        dim=dim,
    )
    rim_loop = RimModelLoop(system, links.model_sink(model_box), record=args.save) if system is not None else None

    np.set_printoptions(precision=4, suppress=True)
    felt_k = args.kv * args.scale * args.force_gain
    print(
        f"{TAG} {args.method} along {args.interface_axis}; hold pose {hold.position} m, leader origin {leader_origin} m"
    )
    print(
        f"{TAG} rates: haptic {args.haptic_hz:g} Hz (own process) | robot -> haptic: model update {model_update_hz:g} Hz"
        + (f", RIM {rim_update_hz:g} Hz" if rim_loop is not None else "")
        + f" | haptic -> robot: commands {command_hz:g} Hz"
    )
    for name, d in (
        ("feedback (robot -> haptic)", links_cfg.feedback),
        ("command (haptic -> robot)", links_cfg.command),
    ):
        if d.enabled:
            print(f"{TAG} delay {name}: {LinksConfig.label(d)}")
    # Only a variable delay (jitter, trace) makes delivery gaps irregular; otherwise they are the update period
    gaps_s, superseded = np.zeros(0), 0.0
    sim_s = min(args.seconds, GAP_SIM_MAX_S)
    if links_cfg.variable:
        gaps_s, superseded = links_cfg.feedback_gaps_s(model_update_hz, sim_s)
    if len(gaps_s):
        gaps_ms = gaps_s * 1e3
        print(
            f"{TAG} feedback deliveries (simulated over {sim_s:g} s, this seed): gap median {np.median(gaps_ms):.0f} ms, "
            f"p99 {np.percentile(gaps_ms, 99):.0f} ms, max {gaps_ms.max():.0f} ms; {superseded:.0%} of samples superseded"
        )
        if gaps_ms.max() > args.plant_max_age_ms:
            print(
                f"{TAG} WARNING: the watchdog trips at {args.plant_max_age_ms:g} ms, below the longest gap: "
                f"set --plant-max-age-ms to at least {np.ceil(1.2 * gaps_ms.max() / 10) * 10:.0f}, or lower the jitter."
            )
    print(f"{TAG} coupling kv = {args.kv:g} N/m, dv = {args.dv:g} N·s/m (world) → felt {felt_k:g} N/m")
    print(f"{TAG} controller {args.controller}: {gains}")
    print(f"{TAG} force {'ON, clamped at %.1f N' % args.max_i3_force if args.force else 'OFF (--force to enable)'}")

    # -- run -------------------------------------------------------------------------------
    recorder = None
    if args.robot_log_hz > 0:
        recorder = RobotStateRecorder(plant.node, args.robot_log_hz, seconds=args.seconds + 10.0)
        undo.add(recorder.close)
    live = None
    if telemetry is not None and args.live_hz > 0:
        live = LiveView(
            live_logger(args.live_port),
            args.live_hz,
            dim=dim,
            basis=frame.basis,
            plant=plant,
            plant_box=plant_box,
            haptic_state=haptic_state,
            telemetry=telemetry,
            status=status,
            commands=loop.shared.commands,
        )
        live.start()
        undo.add(live.stop)
        print(f"{TAG} live view: Foxglove → ws://localhost:{args.live_port}, {args.live_hz:g} Hz")
    guide_window = None
    if guide is not None:
        if args.seconds < guide.duration_s:
            print(f"{TAG} WARNING: --seconds {args.seconds:g} ends the run before the guide ({guide.duration_s:.1f} s)")
        guide_window = GuideWindow(guide, haptic_state, frame.basis, args.method in PROXY_METHODS,
                                   f"{args.method}, {args.notes}" if args.notes else args.method)
        guide_window.start()
        undo.add(guide_window.stop)
        print(f"{TAG} guide: {args.guide} ({guide.duration_s:.1f} s), window open")
    if game is not None:
        if args.seconds < game.duration_s:
            print(f"{TAG} WARNING: --seconds {args.seconds:g} ends the run before the game ({game.duration_s:.1f} s)")
        guide_window = GameWindow(game, telemetry, frame.basis, args.operator or args.game)
        guide_window.start()
        undo.add(guide_window.stop)
        print(f"{TAG} game: {args.game}, {len(game.rounds)} rounds ({game.duration_s:.1f} s), window open")
    haptic = HapticProcess(spec)
    result = HapticResult(error="not started")
    t0, t0_wall = time.monotonic(), time.time()
    not_started = None
    undo.clear()  # setup done: from here the finally blocks below do the cleanup
    try:
        if args.start_prompt:
            choice = operator_start(args.start_prompt)
            if choice != "start":
                raise _NotStarted(choice)
        drain = links_cfg.drain_s()
        if drain > 0:
            # Setup is done: let one full feedback delay pass, so a gap a setup step left in the
            # sample stream is delivered now rather than replayed into the run.
            print(f"{TAG} draining the feedback link for {drain:.2f} s before starting")
            time.sleep(drain)
        haptic.start()  # the child opens and zeroes the device, then its loop starts
        t0, t0_wall = time.monotonic(), time.time()
        if guide_window is not None:
            guide_window.begin(t0)  # the reference runs on the haptic log's clock
        running = lambda: not loop.stopped and haptic.running  # noqa: E731
        # robot -> haptic: the RIM model, on its own thread and rate
        if rim_loop is not None:
            rim_thread = threading.Thread(
                target=run_loop,
                args=(rim_update_hz, rim_loop.step),
                kwargs={"stop_fn": lambda: not running(), "n_ticks": round((args.seconds + 5.0) * rim_update_hz)},
                name="rim_model",
                daemon=True,
            )
            rim_thread.start()
        # haptic -> robot: the targets, on the main thread
        run_loop(command_hz, loop.step, stop_fn=lambda: not running(), n_ticks=round((args.seconds + 5.0) * command_hz))
    except KeyboardInterrupt:
        print(f"\n{TAG} interrupted")
        loop.request_stop("interrupted")
    except _NotStarted as e:
        not_started = str(e)
        loop.request_stop(f"not started: {not_started}")
    finally:
        loop.request_stop(loop.shared.stop_reason or "run ended")  # also ends the RIM thread
        gc.enable()
        haptic.stop()
        result = haptic.join()
        try:
            loop.shutdown_robot()  # not delayed; drops targets still in flight
        except Exception as e:  # e.g. the ROS context is gone: the cleanup below must still run
            print(f"{TAG} WARNING: could not send the freeze target: {e!r}")
        links.stop()
        if live is not None:
            live.stop()
        if guide_window is not None:
            guide_window.stop()
        if recorder is not None:
            recorder.close()
        plant.close()

    if not_started is not None:  # nothing ran: nothing to report or save
        for box in boxes:
            box.close()
            box.unlink()
        robot.shutdown()
        print(f"{TAG} not started ({not_started}): nothing saved")
        raise SystemExit(START_SKIPPED if not_started == "skip" else START_QUIT)

    # -- report and log --------------------------------------------------------------------
    stop_reason = loop.shared.stop_reason or result.stop_reason
    if result.error:  # the haptic loop died: the run did not end, whatever the command loop saw
        stop_reason = "haptic process error"
    print(f"{TAG} stopped: {stop_reason}")
    if result.error:
        print(f"{TAG} haptic process error:\n{result.error}")
    for line in (
        result.rate_summary,
        result.jitter_summary,
        f"gc: {result.gc_summary}",
        f"scheduling: {result.realtime}",
    ):
        if line:
            print(f"{TAG} {line}")
    print(f"{TAG} guard trips: {result.guard_trips}, watchdog trips: {result.watchdog_trips}")
    print(f"{TAG} controller ticks recorded: {sum(s.rx_s >= t0 for s in plant.history)} during the run")
    contact_limit_s = [t - t0 for t in plant.contact_limit_events(t0)]
    if contact_limit_s:
        print(f"{TAG} WARNING: osc_controller's contact force limit was reached {len(contact_limit_s)} time(s), at "
              + ", ".join(f"{t:.1f}" for t in contact_limit_s) + " s: the robot's force was capped")
    if links_cfg.enabled:
        print(f"{TAG} links: {links.summary()}")
    if recorder is not None:
        print(f"{TAG} robot log ({args.robot_log_hz:g} Hz): {recorder.summary()}")

    metadata = {
        "args": {k: (list(v) if isinstance(v, tuple) else v) for k, v in vars(args).items()},
        "game": game.describe() if game is not None else None,  # its rounds on the run's clock
        "controller_gains": gains,
        "controller_params": controller_params,  # read back from the controller after setup
        "q0": q0,  # joints at the start of the run [rad]
        "t0_mono_s": t0,  # time.monotonic() at the run start: the haptic log's mono_s minus this is run time
        "t0_wall_s": t0_wall,  # time.time() at the run start: to find the run in a camera clip
        "command_loop": {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in asdict(loop.cfg).items()},
        "delays": {
            "feedback": LinksConfig.describe(links_cfg.feedback),
            "command": LinksConfig.describe(links_cfg.command),
        },
        "rates": {
            "haptic_hz": args.haptic_hz,
            "model_update_hz": model_update_hz,
            "rim_update_hz": rim_update_hz if rim_loop is not None else None,
            "command_hz": command_hz,
            "controller_hz": CONTROLLER_HZ,
        },
        "haptic_step": asdict(spec.step),
        "script": asdict(script) if script is not None else None,
        "hand": asdict(device_extra["hand"]) if device_extra.get("hand") is not None else None,
        "interface_basis": basis.tolist(),
        "contact_axis": contact_axis,
        "hold_position": hold.position.tolist(),
        "hold_orientation_xyzw": hold.orientation.as_quat().tolist(),
        "leader_origin": leader_origin.tolist(),
        "stop_reason": stop_reason,
        "haptic_error": result.error or None,  # the haptic process's traceback, when it crashed
        # osc_controller's contact force limiter: events during the run, run time of each [s]
        # (None: not subscribed)
        "contact_limit": {"events": len(contact_limit_s), "times_s": contact_limit_s} if args.contact_limit_topic else None,
        "haptic_scheduling": result.realtime,
    }
    logger_config = (
        LoggingConfig.to_file(
            args.output_dir, run_name=args.run_name, notes=args.notes or f"fr3 {args.method} kv={args.kv} dv={args.dv}"
        )
        if args.save
        else LoggingConfig.in_memory()
    )
    try:
        with ExperimentLogger(logger_config, metadata=metadata) as logger:
            if result.log is not None:
                result.log.to_logger(logger, "haptic", 1.0 / args.haptic_hz)
            # Plant samples on the local clock relative to the run start (approximately the haptic
            # t = 0). Samples from the setup, before it, are not part of the run.
            for s in plant.history:
                if s.rx_s < t0:
                    continue
                logger.log_sample(
                    "plant",
                    {
                        "x_i": s.x_i,
                        "v_i": s.v_i,
                        "lam": s.lam,
                        "t_s": s.t_s,
                        "ee_position": s.ee_position,
                        "ee_velocity": s.ee_velocity,
                        "ee_orientation": s.ee_orientation,  # (x, y, z, w), base frame
                        "task_force": s.task_force,
                    },
                    timestamp_s=s.rx_s - t0,
                )
            log_run_streams(
                logger,
                t0,
                commands=loop.shared.commands,
                targets=plant.targets,
                links=links,
                model_history=rim_loop.history if rim_loop is not None else (),
            )
            # Robot state, commanded torques, task error/wrench, EE state; same clock as "plant"
            if recorder is not None:
                recorder.to_logger(logger, t0)
            # Two-port TDPA, robot end: energies and damping, one row per command
            if plant.port is not None and plant.port.history is not None:
                for t_s, e_in, e_out, remote_in, alpha in plant.port.history:
                    if t_s >= t0:
                        logger.log_sample(
                            "robot_port",
                            {"energy_in": e_in, "energy_out": e_out, "remote_energy_in": remote_in, "damping": alpha},
                            timestamp_s=t_s - t0,
                        )
    finally:
        for box in boxes:
            box.close()
            box.unlink()
        robot.shutdown()


if __name__ == "__main__":
    main()
