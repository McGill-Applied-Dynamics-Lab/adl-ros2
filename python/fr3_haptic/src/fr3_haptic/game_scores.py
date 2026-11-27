r"""Scores of the visitor games (``fr3_scores``), offline, from saved runs.

The game window only knows the felt force; the score is what the robot did. Every robot quantity
is taken when the player's action reached the robot: per haptic tick, the first target published
from that tick (``t_apply``, the measured command delay, as the rim-delays E6 metrics), so the
robot is compared with the action that caused it, at any delay.

- ``force-target``, per round: did the robot hold the target (``robot_held``: ``hold_s`` in the band
  continuously, as the window asks of the felt force), its error while the player held the band
  (``robot_err_at_felt_hold_N``: the force the player believed was the target, minus the target),
  its peak and overshoot above the band.
- ``landing``, per round: the robot's time to contact after GO (``robot_contact_s``, the delay
  included: the robot touches ``T_c`` after the player's action), its peak table force within
  ``peak_window_s`` of the contact, the impact speed, and when the player felt the touch.

The table force is the simulated contact force for a sim run (ground truth), and on the robot
``-task_force_z`` while the tool is at the table (the controller's push, quasi-static).

    pixi run -e humble fr3_scores                       # every run under ~/data/franka/demos
    pixi run -e humble fr3_scores ~/data/franka/demos/landing/alice --gentle-n 15

Writes ``rounds.csv`` (one row per round) and ``runs.csv`` (one row per run) to ``--out``
(default ``<root>/scores``) and prints the summary per demo, method and delay.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

from .games import FORCE_TARGET, Game, Referee

CONTACT_MARGIN_M = 0.002  # the tool is "at the table" within this of the surface [m]
PEAK_WINDOW_S = 1.0  # landing: peak force within this of the robot's contact [s]
GENTLE_N = 15.0  # landing: a peak at or below this is gentle [N]
LABELS = {"zoh": "P-P (ZOH)", "tdpa-zoh": "P-P + TDPA", "proxy-god-object": "God-object",
          "proxy-fixed-mass": "Fixed mass", "proxy-rim": "RIM"}


# -- loading -------------------------------------------------------------------------------------


def load(run_dir: Path) -> dict | None:
    """``{"meta", "game", "t", "felt", "t_apply", "robot_t", "robot_z", "robot_vz", "table"}`` of a
    saved game run, or ``None`` (not a game run, or incomplete). Times on the haptic log's clock."""
    from experiment_logger import load_streams

    run_dir = Path(run_dir)
    meta_path = run_dir / "metadata.json"
    if not meta_path.exists() or not (run_dir / "samples.mcap").exists():
        return None
    meta = json.loads(meta_path.read_text())
    meta = meta.get("metadata", meta)
    game = Game.from_args(meta.get("args", {}))
    if game is None:
        return None
    s = load_streams(run_dir, ["haptic", "target", "plant", "sim"])
    h, tg = s.get("haptic"), s.get("target")
    if h is None or tg is None or not len(h):
        return None
    t = h.ts.to_numpy(dtype=float)
    if "mono_s" in h and meta.get("t0_mono_s") is not None:  # the run's clock, as rim-delays' load_run
        t = h.mono_s.to_numpy(dtype=float) - float(meta["t0_mono_s"])
    basis = np.asarray(meta["interface_basis"], dtype=float)  # (3, dim): interface → base frame
    dim = basis.shape[1]
    felt = (h[[f"f_{k}" for k in range(dim)]].to_numpy(dtype=float) @ basis.T)[:, 2]  # world z, up
    surface = float(meta.get("args", {}).get("contact_surface"))
    if s.get("sim") is not None:
        d = s["sim"]
        rt, rz, rvz = (d[c].to_numpy(dtype=float) for c in ("ts", "x_z", "v_z"))
        table = d.f_contact_z.to_numpy(dtype=float)
    elif s.get("plant") is not None and "ee_position_2" in s["plant"]:
        d = s["plant"]
        rt, rz = d.ts.to_numpy(dtype=float), d.ee_position_2.to_numpy(dtype=float)
        rvz = d.ee_velocity_2.to_numpy(dtype=float) if "ee_velocity_2" in d else np.gradient(rz, rt)
        at_table = rz <= surface + CONTACT_MARGIN_M
        table = np.where(at_table, np.clip(-d.task_force_2.to_numpy(dtype=float), 0.0, None), 0.0)
    else:
        return None
    return {"meta": meta, "game": game, "dir": run_dir, "surface": surface, "t": t, "felt": felt,
            "t_apply": apply_times(tg.tick.to_numpy(), tg.ts.to_numpy(dtype=float), len(t)),
            "robot_t": rt, "robot_z": rz, "robot_vz": rvz, "table": table}


def apply_times(tick: np.ndarray, ts: np.ndarray, n: int) -> np.ndarray:
    """Per haptic tick, when its action reached the robot [s]: the first target published from that
    tick or a later one; NaN past the last target (rim-delays ``metrics.apply_times``)."""
    tick = np.asarray(tick).astype(int)
    keep = tick >= 0  # a freeze carries no tick
    tick, ts = tick[keep], np.asarray(ts, dtype=float)[keep]
    tick, first = np.unique(tick, return_index=True)
    ts = ts[first]
    idx = np.searchsorted(tick, np.arange(n), side="left")
    out = np.full(n, np.nan)
    ok = idx < len(tick)
    out[ok] = ts[idx[ok]]
    return out


def robot_at(run: dict, t: np.ndarray, key: str) -> np.ndarray:
    return np.interp(t, run["robot_t"], run[key], left=np.nan, right=np.nan)


def conditions(meta: dict) -> dict:
    """User, method and round trip of a run, from its arguments."""
    a = meta.get("args", {})
    trace = a.get("delay_trace")
    rtt = trace if trace else f"{float(a.get('feedback_delay_ms', 0)) + float(a.get('command_delay_ms', 0)):g}"
    return {"user": a.get("operator") or "", "demo": a.get("game"), "method": a.get("method"), "rtt": rtt,
            "sim": bool(meta.get("sim", False))}


# -- scores --------------------------------------------------------------------------------------


def replay(game: Game, t: np.ndarray, force: np.ndarray) -> Referee:
    """The window's referee, replayed on a force trace (the felt one, or the robot's)."""
    ref = Referee(game)
    for ti, fi in zip(t, force):
        ref.update(float(ti), float(fi))
    return ref


def _band_runs(inside: np.ndarray, t: np.ndarray) -> float:
    """Longest continuous time ``inside`` [s]."""
    best, start = 0.0, None
    for ti, ok in zip(t, inside):
        if ok and start is None:
            start = ti
        elif not ok and start is not None:
            best, start = max(best, ti - start), None
    if start is not None:
        best = max(best, t[-1] - start)
    return float(best)


def force_target(run: dict) -> list[dict]:
    game, t, felt = run["game"], run["t"], run["felt"]
    cfg = game.cfg
    table = robot_at(run, run["t_apply"], "table")  # the robot's force from each tick's action
    felt_ref = replay(game, t, felt)
    rows = []
    for i, r in enumerate(game.rounds):
        win = (t >= r["t_go"]) & (t < r["t_end"]) & np.isfinite(table)
        target, tol = r["target_n"], cfg.tol_n
        row = {"round": i + 1, "target_N": target}
        done = felt_ref.done_at.get(i)
        row["felt_done"] = done is not None
        row["felt_done_s"] = done - r["t_go"] if done is not None else math.nan
        if done is not None:  # what the robot did while the player held the band
            held = (t >= done - cfg.hold_s) & (t <= done) & np.isfinite(table)
            row["robot_at_felt_hold_N"] = float(np.mean(table[held])) if held.any() else math.nan
            row["robot_err_at_felt_hold_N"] = row["robot_at_felt_hold_N"] - target
        else:
            row["robot_at_felt_hold_N"] = row["robot_err_at_felt_hold_N"] = math.nan
        if win.any():
            inside = np.abs(table[win] - target) <= tol
            row["robot_best_hold_s"] = _band_runs(inside, t[win])
            row["robot_held"] = row["robot_best_hold_s"] >= cfg.hold_s
            first = np.flatnonzero(inside)
            row["robot_to_band_s"] = float(t[win][first[0]] - r["t_go"]) if len(first) else math.nan
            row["robot_peak_N"] = float(np.max(table[win]))
            row["robot_overshoot_N"] = max(0.0, row["robot_peak_N"] - (target + tol))
        else:
            row.update(robot_best_hold_s=math.nan, robot_held=False, robot_to_band_s=math.nan,
                       robot_peak_N=math.nan, robot_overshoot_N=math.nan)
        rows.append(row)
    return rows


def landing(run: dict, gentle_n: float = GENTLE_N, peak_window_s: float = PEAK_WINDOW_S) -> list[dict]:
    game, t, felt = run["game"], run["t"], run["felt"]
    cfg = game.cfg
    felt_ref = replay(game, t, felt)
    rt, table = run["robot_t"], run["table"]
    rows = []
    for i, r in enumerate(game.rounds):
        row = {"round": i + 1, "felt_touch_s": felt_ref.touch_at.get(i, math.nan)}
        # the robot side on its own clock: from when GO's actions reach it to when the round's do
        ticks = (t >= r["t_go"]) & (t < r["t_next"]) & np.isfinite(run["t_apply"])
        if not ticks.any():
            row.update(robot_contact_s=math.nan, robot_peak_N=math.nan, impact_speed_mps=math.nan, gentle=False)
            rows.append(row)
            continue
        t0, t1 = float(np.min(run["t_apply"][ticks])), float(np.max(run["t_apply"][ticks]))
        lag = t0 - r["t_go"]  # the command delay at GO
        win = (rt >= t0) & (rt <= t1)
        touching = table >= cfg.touch_n
        row["robot_on_table_at_go"] = bool(touching[np.flatnonzero(win)[0]]) if win.any() else False
        # a new contact: the first rising edge after the robot was off the table (as the window's referee)
        off = np.flatnonzero(win & ~touching)
        hit = np.flatnonzero(win & touching & (np.arange(len(rt)) > off[0])) if len(off) else []
        if not len(hit):
            row.update(robot_contact_s=math.nan, robot_peak_N=float(np.max(table[win])) if win.any() else math.nan,
                       impact_speed_mps=math.nan, gentle=False, command_delay_s=lag)
            rows.append(row)
            continue
        tc = rt[hit[0]]
        after = (rt >= tc) & (rt <= tc + peak_window_s)
        peak = float(np.max(table[after]))
        before = np.flatnonzero((rt <= tc) & (rt >= tc - 0.05))
        row.update(
            robot_contact_s=float(tc - r["t_go"]),  # the delay included: GO → the robot touches
            robot_contact_after_action_s=float(tc - t0),  # the player's own speed: GO reached the robot → touch
            command_delay_s=lag,
            robot_peak_N=peak,
            impact_speed_mps=float(-np.mean(run["robot_vz"][before])) if len(before) else math.nan,
            gentle=peak <= gentle_n,
        )
        rows.append(row)
    return rows


def score_run(run: dict, gentle_n: float = GENTLE_N) -> tuple[list[dict], dict]:
    """``(rounds, summary)`` of one game run."""
    cond = {**conditions(run["meta"]), "run": run["dir"].name, "run_dir": str(run["dir"])}
    game = run["game"].cfg.game
    rows = force_target(run) if game == FORCE_TARGET else landing(run, gentle_n)
    rows = [{**cond, **r} for r in rows]
    summary = dict(cond)
    if game == FORCE_TARGET:
        summary.update(
            rounds=len(rows),
            robot_held=sum(bool(r["robot_held"]) for r in rows),
            felt_done=sum(bool(r["felt_done"]) for r in rows),
            mean_abs_err_at_felt_hold_N=_nanmean([abs(r["robot_err_at_felt_hold_N"]) for r in rows]),
            mean_overshoot_N=_nanmean([r["robot_overshoot_N"] for r in rows]),
        )
    else:
        summary.update(
            rounds=len(rows),
            touched=sum(math.isfinite(r["robot_contact_s"]) for r in rows),
            gentle=sum(bool(r["gentle"]) for r in rows),
            mean_contact_s=_nanmean([r["robot_contact_s"] for r in rows]),
            mean_peak_N=_nanmean([r["robot_peak_N"] for r in rows]),
            max_peak_N=_nanmax([r["robot_peak_N"] for r in rows]),
        )
    return rows, summary


def _nanmean(x) -> float:
    x = np.asarray(x, dtype=float)
    return float(np.nanmean(x)) if np.isfinite(x).any() else math.nan


def _nanmax(x) -> float:
    x = np.asarray(x, dtype=float)
    return float(np.nanmax(x)) if np.isfinite(x).any() else math.nan


# -- the command ---------------------------------------------------------------------------------


def find_runs(paths: list[Path]) -> list[Path]:
    """Run directories (with a ``metadata.json``) under ``paths``, sorted."""
    out = set()
    for p in paths:
        p = Path(p).expanduser()
        if (p / "metadata.json").exists():
            out.add(p)
        else:
            out.update(m.parent for m in p.rglob("metadata.json"))
    return sorted(out)


def table(summaries: list[dict]):
    """The summary per demo, method and delay (a pandas DataFrame)."""
    import pandas as pd

    df = pd.DataFrame(summaries)
    if df.empty:
        return df
    df["method"] = df.method.map(lambda m: LABELS.get(m, m))
    out = []
    for demo, d in df.groupby("demo"):
        if demo == FORCE_TARGET:
            g = d.groupby(["method", "rtt"]).agg(players=("user", "nunique"), runs=("run", "count"),
                                                 rounds=("rounds", "sum"), robot_held=("robot_held", "sum"),
                                                 felt_done=("felt_done", "sum"),
                                                 abs_err_at_felt_hold_N=("mean_abs_err_at_felt_hold_N", "mean"),
                                                 overshoot_N=("mean_overshoot_N", "mean"))
        else:
            g = d.groupby(["method", "rtt"]).agg(players=("user", "nunique"), runs=("run", "count"),
                                                 rounds=("rounds", "sum"), touched=("touched", "sum"),
                                                 gentle=("gentle", "sum"), contact_s=("mean_contact_s", "mean"),
                                                 peak_N=("mean_peak_N", "mean"), max_peak_N=("max_peak_N", "max"))
        g.insert(0, "demo", demo)
        out.append(g.reset_index())
    return pd.concat(out, ignore_index=True)


def main(argv: list[str] | None = None) -> None:
    import pandas as pd

    from .demos import OUTPUT_DIR

    p = argparse.ArgumentParser(prog="fr3_scores", description=__doc__.split("\n")[0])
    p.add_argument("paths", nargs="*", type=Path, default=[OUTPUT_DIR], help="run dirs or folders of runs")
    p.add_argument("--out", type=Path, default=None, help="where the CSVs go (default <first path>/scores)")
    p.add_argument("--gentle-n", type=float, default=GENTLE_N, help="landing: a gentle peak is at most this [N]")
    args = p.parse_args(argv)
    rounds, runs = [], []
    for d in find_runs(args.paths):
        run = load(d)
        if run is None:
            continue
        r, s = score_run(run, args.gentle_n)
        rounds += r
        runs.append(s)
    if not runs:
        raise SystemExit(f"fr3_scores: no game runs under {', '.join(map(str, args.paths))}")
    out = (args.out or Path(args.paths[0]).expanduser() / "scores")
    out.mkdir(parents=True, exist_ok=True)
    pd.DataFrame(rounds).to_csv(out / "rounds.csv", index=False)
    pd.DataFrame(runs).to_csv(out / "runs.csv", index=False)
    with pd.option_context("display.width", 200, "display.max_columns", 30, "display.float_format", "{:.2f}".format):
        print(table(runs).to_string(index=False))
    print(f"\n{len(runs)} runs, {len(rounds)} rounds -> {out}/rounds.csv, runs.csv")


if __name__ == "__main__":
    main()
