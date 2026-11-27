"""Games for visitors: rounds on a fixed timeline, in a window next to the run (``fr3_teleop --game``).

Like the guide ([fr3_haptic.guide][]), a game is a function of run time (``time.monotonic() - t0``,
the haptic log's clock), so every method and delay gets the same rounds, and the analysis rebuilds
the rounds from the run's ``args`` ([Game.from_args][]). The window shows only what is on the
operator's side and is not a model of the robot's world: the force felt at the handle and the
time. It never shows the table or the hand's height, which would hand every method (P-P included)
the table's position.

- ``force-target``: per round, press until the felt force is in a band around a target and keep
  it there for ``hold_s``, then lift. The bar is the felt force; the score (offline) is the
  robot's force (``task_force``), which under delay is not what P-P shows.
- ``landing``: per round, a countdown, then GO: touch the table as fast as possible, gently.
  Nothing shows where the table is. The window marks the first felt touch; the score (offline)
  is the robot's time to contact and its peak force.

[GameWindow][] draws in its own interpreter (OpenCV), as [fr3_haptic.guide.GuideWindow][], reading
the haptic loop's ``TelemetryMailbox`` (the force sent to the handle).
"""

from __future__ import annotations

import base64
import math
import os
import pickle
import subprocess
import sys
import time
from dataclasses import asdict, dataclass

import numpy as np

from .guide import GRID, INK, INK_2, INK_3, LEADER, REFERENCE, SURFACE, _put

FORCE_TARGET, LANDING = "force-target", "landing"
GAMES = (FORCE_TARGET, LANDING)
LEAD_S = 3.0  # before the first round [s]
COUNTDOWN_S = 3.0  # landing: before GO [s]


@dataclass(frozen=True)
class GameConfig:
    """``targets_n``: force-target rounds (one per target); ``rounds``: landing rounds."""

    game: str
    targets_n: tuple[float, ...] = (5.0, 10.0, 15.0)
    tol_n: float = 2.0
    hold_s: float = 2.0
    press_s: float = 8.0
    rounds: int = 4
    go_s: float = 5.0
    touch_n: float = 3.0
    rest_s: float = 4.0

    def __post_init__(self) -> None:
        if self.game not in GAMES:
            raise ValueError(f"game {self.game!r} not in {GAMES}")
        if self.game == FORCE_TARGET and (not self.targets_n or min(self.targets_n) <= self.tol_n):
            raise ValueError(f"force-target: every target must be above the tolerance {self.tol_n} N")


class Game:
    """The rounds of a [GameConfig][] on the run's clock: ``rounds[i]`` has ``t_start`` (the press
    window opens / the countdown starts), ``t_go`` (force-target: ``t_start``), ``t_end`` (the
    press window or the GO window closes) and ``t_next`` (the rest is over), and ``target_n``
    (force-target)."""

    def __init__(self, cfg: GameConfig):
        self.cfg = cfg
        t, self.rounds = LEAD_S, []
        n = len(cfg.targets_n) if cfg.game == FORCE_TARGET else cfg.rounds
        for i in range(n):
            if cfg.game == FORCE_TARGET:
                r = {"t_start": t, "t_go": t, "t_end": t + cfg.press_s, "target_n": float(cfg.targets_n[i])}
            else:
                r = {"t_start": t, "t_go": t + COUNTDOWN_S, "t_end": t + COUNTDOWN_S + cfg.go_s}
            r["t_next"] = r["t_end"] + cfg.rest_s
            self.rounds.append(r)
            t = r["t_next"]
        self.duration_s = float(t)

    @classmethod
    def from_args(cls, args) -> Game | None:
        """The game of a run's arguments (``argparse.Namespace`` or the metadata's ``args``)."""
        a = args if isinstance(args, dict) else vars(args)
        if not a.get("game"):
            return None
        targets = a.get("game_targets_n", "5,10,15")
        if isinstance(targets, str):
            targets = [float(v) for v in targets.split(",") if v.strip()]
        d = GameConfig(game=a["game"])
        return cls(GameConfig(
            game=a["game"], targets_n=tuple(float(v) for v in targets),
            **{k: type(getattr(d, k))(a.get(f"game_{k}", getattr(d, k)))
               for k in ("tol_n", "hold_s", "press_s", "rounds", "go_s", "touch_n", "rest_s")},
        ))

    def round_at(self, t: float) -> tuple[int, dict] | None:
        """The round under way (or resting) at ``t``, ``None`` before the first and after the last."""
        for i, r in enumerate(self.rounds):
            if r["t_start"] <= t < r["t_next"]:
                return i, r
        return None

    def describe(self) -> dict:
        return {**asdict(self.cfg), "rounds_timeline": self.rounds, "duration_s": self.duration_s}


def add_arguments(parser) -> None:
    """The ``--game*`` flags of ``fr3_teleop``."""
    d = GameConfig(game=FORCE_TARGET)
    g = parser.add_argument_group("game")
    g.add_argument("--game", choices=GAMES, default=None, help="visitor game window (games.py)")
    g.add_argument("--game-targets-n", default="5,10,15", help="force-target: target force per round [N]")
    g.add_argument("--game-tol-n", type=float, default=d.tol_n, help="force-target: band half-width [N]")
    g.add_argument("--game-hold-s", type=float, default=d.hold_s, help="force-target: time in the band [s]")
    g.add_argument("--game-press-s", type=float, default=d.press_s, help="force-target: press window [s]")
    g.add_argument("--game-rounds", type=int, default=d.rounds, help="landing: rounds")
    g.add_argument("--game-go-s", type=float, default=d.go_s, help="landing: time to touch after GO [s]")
    g.add_argument("--game-touch-n", type=float, default=d.touch_n, help="landing: felt force of a touch [N]")
    g.add_argument("--game-rest-s", type=float, default=d.rest_s, help="lift and rest between rounds [s]")


# ------------------------------------------------------------------ the window


@dataclass(frozen=True)
class WindowConfig:
    width: int = 900
    height: int = 600
    fps: float = 30.0


class GameWindow:
    """The game in its own interpreter: ``start()`` before the operator's prompt, ``begin(t0)`` at
    the run start, ``stop()`` at the end (the [fr3_haptic.guide.GuideWindow][] protocol)."""

    def __init__(self, game: Game, telemetry, basis: np.ndarray, title: str, cfg: WindowConfig | None = None):
        self._spec = (game.cfg, telemetry, np.asarray(basis, float), title, cfg or WindowConfig())
        self._proc: subprocess.Popen | None = None

    def start(self) -> None:
        self._proc = subprocess.Popen([sys.executable, "-c", "from fr3_haptic.games import main; main()"],
                                      stdin=subprocess.PIPE)
        self._send(base64.b64encode(pickle.dumps(self._spec)) + b"\n")

    def begin(self, t0: float) -> None:
        self._send(f"{t0!r}\n".encode())

    def stop(self) -> None:
        if self._proc is None:
            return
        try:
            self._proc.stdin.close()
        except OSError:
            pass
        try:
            self._proc.wait(timeout=2.0)
        except subprocess.TimeoutExpired:
            self._proc.terminate()

    def _send(self, line: bytes) -> None:
        try:
            self._proc.stdin.write(line)
            self._proc.stdin.flush()
        except OSError:
            pass


class Referee:
    """The window's state of play, from the felt force: time in the band (force-target), first
    touch (landing: a rising edge after GO, so a hand resting on the table at GO must lift and
    touch again). Display only: the scores are computed offline from the robot's force."""

    def __init__(self, game: Game):
        self.game = game
        self.in_band_s: dict[int, float] = {}
        self.done_at: dict[int, float] = {}
        self.touch_at: dict[int, float] = {}
        self.on_table = False  # landing: the last felt force is a touch (the countdown warns)
        self._armed: set[int] = set()  # landing: off the table since GO
        self._last_t = math.nan

    def update(self, t: float, felt_n: float) -> None:
        at = self.game.round_at(t)
        dt = t - self._last_t if math.isfinite(self._last_t) else 0.0
        self._last_t = t
        if at is None or not math.isfinite(felt_n):
            return
        i, r = at
        cfg = self.game.cfg
        if cfg.game == FORCE_TARGET:
            if i in self.done_at or not (r["t_go"] <= t < r["t_end"]):
                return
            if abs(felt_n - r["target_n"]) <= cfg.tol_n:
                self.in_band_s[i] = self.in_band_s.get(i, 0.0) + dt
                if self.in_band_s[i] >= cfg.hold_s:
                    self.done_at[i] = t
            else:
                self.in_band_s[i] = 0.0  # the hold must be continuous
        else:
            self.on_table = felt_n >= cfg.touch_n
            if r["t_go"] <= t < r["t_end"] and i not in self.touch_at:
                if not self.on_table:
                    self._armed.add(i)
                elif i in self._armed:
                    self.touch_at[i] = t - r["t_go"]


def felt_force(telemetry, basis: np.ndarray) -> float:
    """Felt force pushing the hand up (the table's reaction) [world N], NaN before the first tick."""
    tel = telemetry.read()
    if tel is None:
        return math.nan
    return float((basis @ np.asarray(tel["f"], float))[2])


def main() -> None:
    """The window's process: reads its spec and ``t0`` from stdin (see [GameWindow][])."""
    import threading

    import cv2

    cfg, telemetry, basis, title, wcfg = pickle.loads(base64.b64decode(sys.stdin.buffer.readline()))
    t0 = [math.nan]
    stop = threading.Event()

    def control():
        for line in sys.stdin.buffer:
            if line.strip():
                t0[0] = float(line)
        stop.set()

    threading.Thread(target=control, daemon=True).start()
    cv2.setNumThreads(1)  # stay out of the haptic loop's way (see guide.main)
    os.nice(10)
    game = Game(cfg)
    referee = Referee(game)
    name = f"game: {title}"
    cv2.namedWindow(name, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
    cv2.resizeWindow(name, wcfg.width, wcfg.height)
    period = 1.0 / wcfg.fps
    while not stop.is_set():
        tick = time.monotonic()
        started = math.isfinite(t0[0])
        t = tick - t0[0] if started else 0.0
        felt = felt_force(telemetry, basis) if started else math.nan
        if started:
            referee.update(t, felt)
        cv2.imshow(name, draw(game, referee, wcfg, t, started, felt, title))
        cv2.waitKey(max(1, int(1e3 * (period - (time.monotonic() - tick)))))
        if cv2.getWindowProperty(name, cv2.WND_PROP_VISIBLE) < 1:
            break
    cv2.destroyAllWindows()


GOOD, BAD = (90, 160, 30), (60, 60, 220)  # BGR


def draw(game: Game, referee: Referee, w: WindowConfig, t: float, started: bool, felt: float, title: str):
    """One frame (BGR image)."""
    img = np.full((w.height, w.width, 3), SURFACE, np.uint8)
    cfg = game.cfg
    at = game.round_at(t) if started else None
    n = len(game.rounds)
    if not started:
        head, sub = "Get ready", "waiting for Enter in the terminal"
    elif t < LEAD_S:
        head, sub = f"Starting in {LEAD_S - t:.0f}", "hold the handle still"
    elif at is None:
        head, sub = "Done!", "hold the handle still until the run ends"
    else:
        i, r = at
        head, sub = _round_text(cfg, referee, i, r, t, n)
    _text(img, head, (40, 70), 1.4, INK, 2)
    _put(img, sub, (40, 112), 0.75, INK_2)
    _put(img, title, (40, w.height - 20), 0.5, INK_3)
    if cfg.game == FORCE_TARGET:
        _force_bar(img, game, referee, w, t, felt, at)
    else:
        _landing_panel(img, game, referee, w, t, at)
    return img


def _round_text(cfg: GameConfig, referee: Referee, i: int, r: dict, t: float, n: int) -> tuple[str, str]:
    k = f"Round {i + 1}/{n}"
    if cfg.game == FORCE_TARGET:
        if t >= r["t_end"] or i in referee.done_at:
            ok = "done" if i in referee.done_at else "time's up"
            return f"{k}: LIFT", f"{ok}; next round in {r['t_next'] - t:.0f} s"
        return f"{k}: press to {r['target_n']:g} N", f"keep the bar in the green band for {cfg.hold_s:g} s " \
            f"({r['t_end'] - t:.0f} s left)"
    if t < r["t_go"]:
        if referee.on_table:
            return f"{k}: {r['t_go'] - t:.0f}...", "LIFT your hand: you are on the table"
        return f"{k}: {r['t_go'] - t:.0f}...", "hand still, above the table"
    if t < r["t_end"] and i not in referee.touch_at:
        return f"{k}: GO!", f"touch the table, gently ({t - r['t_go']:.1f} s)"
    if i in referee.touch_at and t < r["t_end"]:
        return f"{k}: touched at {referee.touch_at[i]:.2f} s", "stay on it, lift when told"
    return f"{k}: LIFT", f"next round in {r['t_next'] - t:.0f} s"


def _force_bar(img, game: Game, referee: Referee, w: WindowConfig, t: float, felt: float, at) -> None:
    import cv2

    cfg = game.cfg
    top, bottom, left, right = 160, w.height - 60, 120, w.width - 120
    f_max = 1.5 * max(cfg.targets_n)

    def u(f):  # force → pixel (horizontal bar)
        return int(left + np.clip(f / f_max, 0.0, 1.0) * (right - left))

    mid = (top + bottom) // 2
    cv2.rectangle(img, (left, mid - 40), (right, mid + 40), GRID, -1)
    if at is not None:
        _, r = at
        cv2.rectangle(img, (u(r["target_n"] - cfg.tol_n), mid - 55), (u(r["target_n"] + cfg.tol_n), mid + 55),
                      REFERENCE, -1)
        _put(img, f"{r['target_n']:g} N", (u(r["target_n"]) - 20, mid - 65), 0.7, INK)
    if math.isfinite(felt):
        cv2.rectangle(img, (left, mid - 22), (u(max(felt, 0.0)), mid + 22), LEADER, -1)
        _text(img, f"{felt:5.1f} N", (left, mid + 100), 1.0, INK, 2)
    for f in range(0, int(f_max) + 1, 5):
        cv2.line(img, (u(f), mid + 40), (u(f), mid + 50), INK_3, 1, cv2.LINE_AA)
        _put(img, f"{f}", (u(f) - 8, mid + 68), 0.5, INK_2)
    if at is not None:  # the hold's progress
        i, _ = at
        frac = 1.0 if i in referee.done_at else min(referee.in_band_s.get(i, 0.0) / cfg.hold_s, 1.0)
        cv2.rectangle(img, (left, bottom - 14), (right, bottom), GRID, -1)
        cv2.rectangle(img, (left, bottom - 14), (int(left + frac * (right - left)), bottom),
                      GOOD if frac >= 1.0 else REFERENCE, -1)
        _put(img, "hold", (left - 60, bottom - 2), 0.55, INK_2)


def _landing_panel(img, game: Game, referee: Referee, w: WindowConfig, t: float, at) -> None:
    import cv2

    cx, cy = w.width // 2, w.height // 2 + 60
    if at is None:
        return
    i, r = at
    if r["t_go"] <= t < r["t_end"] and i not in referee.touch_at:
        cv2.circle(img, (cx, cy), 110, GOOD, -1, cv2.LINE_AA)
        _text(img, "GO", (cx - 58, cy + 26), 2.4, SURFACE, 6)
    elif t < r["t_go"]:
        cv2.circle(img, (cx, cy), 110, BAD, 6, cv2.LINE_AA)
        _text(img, f"{r['t_go'] - t:.0f}", (cx - 26, cy + 32), 2.8, INK, 5)
    # the touches so far
    for j in range(len(game.rounds)):
        s = f"{referee.touch_at[j]:.2f} s" if j in referee.touch_at else "-"
        _put(img, f"{j + 1}: {s}", (w.width - 200, 170 + 32 * j), 0.7, INK_2)


def _text(img, text, org, fs, color, thickness: int) -> None:
    import cv2

    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, fs, color, thickness, cv2.LINE_AA)
