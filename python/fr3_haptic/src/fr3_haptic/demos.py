r"""Demos for visitors: a registry of hand-in-the-loop demos and their runner, ``fr3_demo``.

A [Demo][] is a set of ``fr3_teleop`` flags plus a few parameters a visitor's session may change
(the target forces of a game, the number of rounds...). A session runs one demo for one user over
a list of conditions (method × round-trip delay), each condition one ``fr3_teleop`` run, saved
under ``<output-dir>/<demo>/<user>/``. The order can be shuffled and the method hidden from the
player (``--blind``, the default), so a player's scores reflect the method, not the order.

    pixi run -e humble fr3_demo --list                       # the registry, as JSON (for the UI)
    pixi run -e humble fr3_demo force-target --user alice --methods zoh proxy-rim --rtts 0 850
    pixi run -e humble fr3_demo landing --user bob --set rounds=5 --dry-run

The UI (and anything else) builds on [DEMOS][], [Demo.flags_for][] and [teleop_argv][] only: a
run is ``fr3_teleop`` with those arguments. Each run waits at its ``--start-prompt`` for a line on
stdin: Enter (or ``start``) starts it, ``s`` skips it, ``q`` quits (exit codes [START_SKIPPED][],
[START_QUIT][]).
"""

from __future__ import annotations

import argparse
import json
import random
import subprocess
import sys
import time
from collections.abc import Callable
from dataclasses import asdict, dataclass, field
from pathlib import Path

from .games import FORCE_TARGET, LANDING

METHODS = ("zoh", "tdpa-zoh", "proxy-god-object", "proxy-fixed-mass", "proxy-rim")
LABELS = {
    "zoh": "P-P (ZOH)",
    "tdpa-zoh": "P-P + TDPA",
    "proxy-god-object": "God-object",
    "proxy-fixed-mass": "Fixed mass",
    "proxy-rim": "RIM",
}
RTTS = ("0", "5g", "850", "2600")  # round trips [ms], or a replayed trace
TRACES = ("5g",)
START_SKIPPED, START_QUIT = 10, 11  # fr3_teleop's exit codes at its --start-prompt

REPO = Path(__file__).resolve().parents[4]
CONF = REPO / "python/fr3_haptic/configs/teleop.yaml"
OUTPUT_DIR = Path("~/data/franka/demos").expanduser()

SURFACE = 0.083  # table height on the interface axis, robot base frame [m]
M4_MASS = 12.64  # fixed-mass proxy: n^T Λ0 n along z at the contact under (0.4, 0, SURFACE) (E6) [kg]
RATES = {"model_update_hz": 500.0, "rim_update_hz": 25.0, "command_hz": 1000.0}  # EXP_PLAN frozen values


@dataclass(frozen=True)
class Param:
    """A demo parameter a session may change. ``kind`` is ``float``, ``int``, ``str`` or ``list``
    (comma-separated floats)."""

    name: str
    default: float | int | str
    help: str
    kind: str = "float"
    unit: str = ""
    choices: tuple | None = None

    def parse(self, text: str):
        if self.kind == "float":
            return float(text)
        if self.kind == "int":
            return int(text)
        if self.kind == "list":
            return ",".join(f"{float(v):g}" for v in str(text).split(",") if v.strip())
        if self.choices is not None and text not in self.choices:
            raise ValueError(f"{self.name}: {text!r} not in {self.choices}")
        return str(text)


@dataclass(frozen=True)
class Demo:
    """``base``: fr3_teleop flags (CLI ``dest`` names) for every run; ``params``: what a session
    may change; ``to_flags``: the parameter values → more flags."""

    name: str
    title: str
    description: str
    instructions: str  # shown at each run's start prompt
    base: dict
    params: tuple[Param, ...] = ()
    to_flags: Callable[[dict], dict] = field(default=lambda p: {}, repr=False)
    seconds: Callable[[dict], float] = field(default=lambda p: 60.0, repr=False)

    def defaults(self) -> dict:
        return {p.name: p.default for p in self.params}

    def resolve(self, overrides: dict | None = None) -> dict:
        """The parameter values: defaults, then ``overrides`` (raw strings or values)."""
        by_name = {p.name: p for p in self.params}
        values = self.defaults()
        for k, v in (overrides or {}).items():
            if k not in by_name:
                raise KeyError(f"{self.name}: no parameter {k!r} (has {sorted(by_name)})")
            values[k] = by_name[k].parse(v) if isinstance(v, str) else v
        return values

    def flags_for(self, params: dict, method: str, rtt: str) -> dict:
        """Every ``fr3_teleop`` flag of one run (without the session's ``--save``/output flags)."""
        flags = {**RATES, "print_every_s": 0, **self.base, **self.to_flags(params), "method": method,
                 **delay_flags(rtt)}
        if method == "proxy-fixed-mass":
            flags.setdefault("proxy_mass", M4_MASS)
        flags["seconds"] = round(self.seconds(params) + one_way_s(rtt) + 1.0, 1)
        return flags

    def describe(self) -> dict:
        """For the UI: everything but the callables."""
        return {"name": self.name, "title": self.title, "description": self.description,
                "instructions": self.instructions, "base": self.base, "params": [asdict(p) for p in self.params]}


def one_way_s(rtt: str) -> float:
    return 0.0 if str(rtt) in TRACES else float(rtt) / 2e3


def delay_flags(rtt: str) -> dict:
    """The delay flags of a round trip, with a fixed seed per delay condition (as the experiments)."""
    label = str(rtt)
    seed = sum(ord(c) for c in label)
    if label in TRACES:
        return {"feedback_delay_ms": 0, "command_delay_ms": 0, "delay_trace": label,
                "delay_trace_mode": "sequential", "delay_seed": seed}
    half = float(label) / 2
    return {"feedback_delay_ms": half, "command_delay_ms": half, "delay_seed": seed}


def to_argv(flags: dict) -> list[str]:
    """``{"interface_axis": "xyz", "force": True, "start_position": [0.4, 0, 0.2]}`` → CLI arguments."""
    argv = []
    for key, value in flags.items():
        flag = "--" + key.replace("_", "-")
        if value is None or value is False:
            continue
        if value is True:
            argv.append(flag)
        elif isinstance(value, (list, tuple)):
            argv += [flag, *(f"{float(v):g}" for v in value)]
        else:
            argv += [flag, str(value)]
    return argv


# z only: the leader's x, y stay at the start, a light spring holds the handle there (E6's setup)
Z_ONLY = {
    "interface_axis": "xyz",
    "lock_axes": "xy",
    "free_axis_stiffness": 150.0,
    "free_axis_damping": 10.0,
    "contact_surface": SURFACE,
    "device": "inverse3",
    "force": True,
}


def _guided_flags(p: dict) -> dict:
    return {"guide": p["pattern"], "guide_hold_s": p["hold_s"], "guide_depth_mm": p["depth_mm"],
            "guide_hover_mm": p["hover_mm"], "start_position": [0.4, 0.0, SURFACE + 1e-3 * p["hover_mm"]]}


def _guided_seconds(p: dict) -> float:
    from .guide import Guide

    return Guide.from_args({"contact_surface": SURFACE, **_guided_flags(p), "guide_tap_cms": 8.0,
                            "guide_tap_dwell_s": 0.3}).duration_s


def _game_flags(game: str, p: dict) -> dict:
    flags = {"game": game, "start_position": [0.4, 0.0, SURFACE + 1e-3 * p["hover_mm"]]}
    flags.update({f"game_{k}": v for k, v in p.items() if k != "hover_mm"})
    # the commanded position stays above this: bounds the robot's push whatever the method [m]
    flags["interface_min"] = [-1.0, -1.0, SURFACE - 1e-3 * p["max_depth_mm"]]
    flags.pop("game_max_depth_mm")
    return flags


def _game_seconds(game: str, p: dict) -> float:
    from .games import Game

    return Game.from_args({"contact_surface": SURFACE, **_game_flags(game, p)}).duration_s


DEMOS: dict[str, Demo] = {
    d.name: d
    for d in (
        Demo(
            name=FORCE_TARGET,
            title="Force target",
            description="Press the robot on the table to a target force and hold it. The bar shows the force "
            "you feel; the robot's own force is the score (offline).",
            instructions="Each round: press down until the bar is in the green band, keep it there, then lift "
            "when told.\nHold the handle the same way every run.",
            base=Z_ONLY,
            params=(
                Param("targets_n", "5,10,15", "target force of each round", kind="list", unit="N"),
                Param("tol_n", 2.0, "half-width of the target band", unit="N"),
                Param("hold_s", 2.0, "time in the band that completes a round", unit="s"),
                Param("press_s", 8.0, "time to reach and hold the target", unit="s"),
                Param("rest_s", 4.0, "lift and rest between rounds", unit="s"),
                Param("hover_mm", 30.0, "start height above the table", unit="mm"),
                Param("max_depth_mm", 30.0, "commanded position floor below the table", unit="mm"),
            ),
            to_flags=lambda p: _game_flags(FORCE_TARGET, p),
            seconds=lambda p: _game_seconds(FORCE_TARGET, p),
        ),
        Demo(
            name=LANDING,
            title="Gentle landing",
            description="On GO, touch the table as fast as you can, without hitting it hard. Nothing on screen "
            "shows where the table is: you find it by feel. Time and the robot's peak force are the score.",
            instructions="Each round: wait above the table. On GO, move down and touch the table as fast as you "
            "can, gently. Lift when told.",
            base=Z_ONLY,
            params=(
                Param("rounds", 4, "rounds", kind="int"),
                Param("go_s", 5.0, "time to touch after GO", unit="s"),
                Param("rest_s", 4.0, "lift and rest between rounds", unit="s"),
                Param("touch_n", 3.0, "felt force that counts as a touch", unit="N"),
                Param("hover_mm", 80.0, "start height above the table", unit="mm"),
                Param("max_depth_mm", 30.0, "commanded position floor below the table", unit="mm"),
            ),
            to_flags=lambda p: _game_flags(LANDING, p),
            seconds=lambda p: _game_seconds(LANDING, p),
        ),
        Demo(
            name="guided",
            title="Guided taps and holds (E6)",
            description="Follow the scrolling guide: taps and holds on the table, the E6 protocol.",
            instructions="Keep the blue dot (your hand) on the green line.",
            base=Z_ONLY,
            params=(
                Param("pattern", "tap,hold,tap,hold", "contacts, comma list of tap / hold", kind="str"),
                Param("hold_s", 4.0, "time at depth of a hold", unit="s"),
                Param("depth_mm", 10.0, "depth below the table (~10 N at K = 1000)", unit="mm"),
                Param("hover_mm", 30.0, "height between contacts", unit="mm"),
            ),
            to_flags=_guided_flags,
            seconds=_guided_seconds,
        ),
    )
}


def teleop_argv(demo: Demo, params: dict, method: str, rtt: str, *, user: str, save: bool = True,
                output_dir: Path = OUTPUT_DIR, conf: Path = CONF, prompt: str | None = None,
                run_name: str | None = None) -> list[str]:
    """The ``fr3_teleop`` command of one run of ``demo``."""
    flags = demo.flags_for(params, method, rtt)
    flags.update({
        "operator": user,
        "save": save,
        "output_dir": str(Path(output_dir).expanduser() / demo.name / user),
        "run_name": run_name or f"{time.strftime('%Y%m%d_%H%M%S')}_{method}_rtt{rtt}",
        "notes": f"demo {demo.name} user {user} {method} rtt {rtt}",
        "start_prompt": prompt or demo.instructions,
    })
    return ["fr3_teleop", "--conf", str(conf), *to_argv(flags)]


def conditions(methods, rtts, shuffle: bool, seed: int | None = None) -> list[tuple[str, str]]:
    out = [(m, str(r)) for r in rtts for m in methods]
    if shuffle:
        random.Random(seed).shuffle(out)
    return out


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="fr3_demo", description=__doc__.split("\n")[0])
    p.add_argument("demo", nargs="?", choices=sorted(DEMOS), help="the demo to run")
    p.add_argument("--list", action="store_true", help="print the registry (JSON) and exit")
    p.add_argument("--user", default="anonymous", help="player id: the runs go to <output-dir>/<demo>/<user>/")
    p.add_argument("--methods", nargs="+", default=["zoh", "proxy-god-object", "proxy-rim"], choices=METHODS)
    p.add_argument("--rtts", nargs="+", default=["850"], help="round trips [ms], or 5g")
    p.add_argument("--set", nargs="+", default=[], metavar="NAME=VALUE", help="demo parameters")
    p.add_argument("--shuffle", action=argparse.BooleanOptionalAction, default=True, help="random condition order")
    p.add_argument("--seed", type=int, default=None, help="shuffle seed (default: random, logged)")
    p.add_argument("--blind", action=argparse.BooleanOptionalAction, default=True,
                   help="hide the method from the player (the terminal shows it after the run)")
    p.add_argument("--practice", action=argparse.BooleanOptionalAction, default=True,
                   help="a first, unsaved run with P-P and no delay")
    p.add_argument("--save", action=argparse.BooleanOptionalAction, default=True)
    p.add_argument("--output-dir", type=Path, default=OUTPUT_DIR)
    p.add_argument("--conf", type=Path, default=CONF, help="fr3_teleop base config")
    p.add_argument("--dry-run", action="store_true", help="print the commands, run nothing")
    return p


def main(argv: list[str] | None = None) -> None:
    args = build_parser().parse_args(argv)
    if args.list:
        print(json.dumps({"methods": METHODS, "labels": LABELS, "rtts": RTTS,
                          "demos": [d.describe() for d in DEMOS.values()]}, indent=2))
        return
    if args.demo is None:
        raise SystemExit("fr3_demo: name a demo (or --list)")
    demo = DEMOS[args.demo]
    params = demo.resolve(dict(kv.split("=", 1) for kv in args.set))
    for r in args.rtts:
        if r not in TRACES:
            float(r)
    seed = args.seed if args.seed is not None else random.randrange(2**31)
    plan = conditions(args.methods, args.rtts, args.shuffle, seed)
    runs = ([("zoh", "0", True)] if args.practice else []) + [(m, r, False) for m, r in plan]
    print(f"[fr3_demo] {demo.title}, user {args.user}: {len(plan)} runs (shuffle seed {seed}), params {params}")
    for i, (method, rtt, practice) in enumerate(runs):
        label = "practice" if practice else f"trial {i + (0 if args.practice else 1)}/{len(plan)}"
        shown = method if not args.blind or practice else "hidden"
        prompt = f"{demo.title}: {label} (method {shown}, delay {rtt} ms)\n{demo.instructions}"
        cmd = teleop_argv(demo, params, method, rtt, user=args.user, save=args.save and not practice,
                          output_dir=args.output_dir, conf=args.conf, prompt=prompt)
        print(f"[fr3_demo] {label}: {method}, rtt {rtt}")
        if args.dry_run:
            print("  " + " ".join(cmd))
            continue
        code = subprocess.call(cmd)
        if args.blind and not practice:
            print(f"[fr3_demo] that was: {LABELS[method]}, rtt {rtt}")
        if code == START_QUIT:
            print("[fr3_demo] quit")
            break
        if code not in (0, START_SKIPPED):
            print(f"[fr3_demo] fr3_teleop exit {code}: stopping")
            sys.exit(code)


if __name__ == "__main__":
    main()
