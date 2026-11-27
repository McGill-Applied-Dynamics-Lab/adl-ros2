r"""A browser launcher for the demos (``fr3_demo_ui``, NiceGUI on localhost): pick a demo, a user and
the conditions, then run the session one ``fr3_teleop`` run at a time, as ``fr3_demo`` does, from
buttons.

    pixi run -e humble fr3_demo_ui            # opens http://127.0.0.1:8090

The UI draws no game: each run opens its own game/guide window. It builds on [fr3_haptic.demos][]
only (the registry and [fr3_haptic.demos.teleop_argv][]); the session logic is plain classes,
without NiceGUI, so it is testable:

- [Session][]: the plan (an optional unsaved practice run, P-P at 0 ms, then the conditions,
  shuffled), the command of each run (``fr3_teleop``, or ``sim_teleop.py`` for a simulated FR3),
  the status transitions and the session log (``<output-dir>/<demo>/<user>/session_log.jsonl``).
- [SessionRunner][]: one child process at a time, its output, and the stdin protocol of its
  ``--start-prompt``: a line ``""`` starts the run, ``s`` skips it (exit 10), ``q`` quits (exit 11);
  SIGINT stops a run safely (freeze target, save). SIGTERM only on a second Stop, once SIGINT has
  had [SessionRunner.escalate_s][] to work; never SIGKILL.
- [ChildProcess][]: the child, its stdout+stderr read on a thread (the prompt has no newline).

- [Launcher][]: the form's values, the session and its log, shared by every open page (a reload
  keeps the session); polled on one app-level timer. Stopping the server quits the session and
  waits for the run to exit. [register][] builds the page; it only renders the launcher.

The last form values are kept in ``~/.config/fr3_demo_ui.json``.
"""

from __future__ import annotations

import json
import os
import queue
import random
import re
import signal
import subprocess
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path

from .demos import CONF, DEMOS, LABELS, METHODS, OUTPUT_DIR, REPO, RTTS, START_QUIT, START_SKIPPED, TRACES, teleop_argv
from .teleop import PROMPT_MARK  # fr3_teleop's input() prompt: the run waits for a line on stdin

SIM_SCRIPT = REPO / "experiments/rim-delays/sim_teleop.py"
SETTINGS_PATH = Path("~/.config/fr3_demo_ui.json").expanduser()
SIM_DEVICES = ("scripted", "inverse3")
HIDDEN = "hidden"

# run statuses
PENDING, LAUNCHING, WAITING, RUNNING = "pending", "launching", "waiting", "running"
DONE, SKIPPED, STOPPED, FAILED, QUIT, CANCELLED = "done", "skipped", "stopped", "failed", "quit", "cancelled"
ACTIVE = (LAUNCHING, WAITING, RUNNING)


def sanitize_user(text: str) -> str:
    """A user id usable as a directory name: letters, digits, ``_ . -``; ``""`` if nothing is left."""
    return re.sub(r"[^A-Za-z0-9_.-]+", "_", text.strip()).strip("._-")


def parse_rtt(text: str) -> str:
    """A round trip: a trace name (``5g``) or milliseconds, as ``fr3_demo`` takes them."""
    text = str(text).strip()
    if text in TRACES:
        return text
    ms = float(text)
    if ms < 0:
        raise ValueError(f"negative delay {text!r}")
    return f"{ms:g}"


def delay_label(rtt: str) -> str:
    return rtt if rtt in TRACES else f"{rtt} ms"


# -- session -------------------------------------------------------------------------------------


@dataclass
class SessionConfig:
    """What the form gives a session. ``params``: raw values (strings or values) for ``Demo.resolve``."""

    demo: str
    user: str
    methods: list[str]
    rtts: list[str]
    params: dict = field(default_factory=dict)
    shuffle: bool = True
    blind: bool = True
    practice: bool = True
    save: bool = True
    output_dir: str = str(OUTPUT_DIR)
    sim: bool = False
    sim_device: str = "scripted"
    seed: int | None = None
    conf: str = str(CONF)

    def check(self) -> list[str]:
        """Every problem of the form, empty when it can run."""
        errors = []
        if self.demo not in DEMOS:
            errors.append(f"unknown demo {self.demo!r}")
        if not self.user or sanitize_user(self.user) != self.user:
            errors.append("user id: required, letters, digits, _ . - only")
        if not self.methods:
            errors.append("pick at least one method")
        errors += [f"unknown method {m!r}" for m in self.methods if m not in METHODS]
        if not self.rtts:
            errors.append("pick at least one delay")
        for r in self.rtts:
            try:
                parse_rtt(r)
            except ValueError:
                errors.append(f"delay {r!r}: milliseconds or {', '.join(TRACES)}")
        if self.sim and self.sim_device not in SIM_DEVICES:
            errors.append(f"sim device {self.sim_device!r} not in {SIM_DEVICES}")
        if self.demo in DEMOS:
            try:
                params = DEMOS[self.demo].resolve(self.params)
                DEMOS[self.demo].flags_for(params, self.methods[0] if self.methods else "zoh", "0")
            except (KeyError, ValueError, TypeError) as e:
                errors.append(f"parameters: {e}")
        return errors


@dataclass
class Run:
    index: int  # in the plan, from 0
    method: str
    rtt: str
    practice: bool
    status: str = PENDING
    exit_code: int | None = None
    run_name: str | None = None
    run_dir: str | None = None  # where it saves, None if not saved
    argv: list[str] | None = None
    started: float | None = None  # wall clock [s]
    ended: float | None = None


class Session:
    """One demo, one user, a list of runs. No processes here: [SessionRunner][] drives them."""

    def __init__(self, cfg: SessionConfig, clock=time.time):
        errors = cfg.check()
        if errors:
            raise ValueError("; ".join(errors))
        self.cfg = cfg
        self.demo = DEMOS[cfg.demo]
        self.params = self.demo.resolve(cfg.params)
        self.seed = cfg.seed if cfg.seed is not None else random.randrange(2**31)
        self.clock = clock
        self.session_id = time.strftime("%Y%m%d_%H%M%S", time.localtime(clock()))
        rtts = [parse_rtt(r) for r in cfg.rtts]
        plan = [(m, r) for r in rtts for m in cfg.methods]  # = demos.conditions
        if cfg.shuffle:
            random.Random(self.seed).shuffle(plan)
        runs = ([("zoh", "0", True)] if cfg.practice else []) + [(m, r, False) for m, r in plan]
        self.runs = [Run(i, m, r, p) for i, (m, r, p) in enumerate(runs)]
        self.n_trials = len(plan)

    # -- what the player and the operator see --
    @property
    def user_dir(self) -> Path:
        return Path(self.cfg.output_dir).expanduser() / self.demo.name / self.cfg.user

    @property
    def log_path(self) -> Path:
        return self.user_dir / "session_log.jsonl"

    def label(self, run: Run) -> str:
        if run.practice:
            return "practice"
        return f"trial {run.index + (0 if self.cfg.practice else 1)}/{self.n_trials}"

    def hidden(self, run: Run) -> bool:
        """The method is hidden from the player: blind, not the practice, not ended yet."""
        return self.cfg.blind and not run.practice and run.status in (PENDING, *ACTIVE)

    def shown_method(self, run: Run) -> str:
        return HIDDEN if self.hidden(run) else LABELS.get(run.method, run.method)

    def reveal(self, run: Run) -> str | None:
        """``fr3_demo``'s "that was" line after a blind run, else None."""
        if not self.cfg.blind or run.practice:
            return None
        return f"that was: {LABELS.get(run.method, run.method)}, {delay_label(run.rtt)}"

    def prompt(self, run: Run) -> str:
        shown = run.method if not self.cfg.blind or run.practice else HIDDEN
        return f"{self.demo.title}: {self.label(run)} (method {shown}, delay {run.rtt} ms)\n{self.demo.instructions}"

    def redact(self, text: str, run: Run) -> str:
        """``text`` without the method of a hidden run (the log pane is on the player's screen)."""
        if not self.hidden(run):
            return text
        for word in sorted({*METHODS, *LABELS.values(), run.method}, key=len, reverse=True):
            text = text.replace(word, HIDDEN)
        return text

    # -- plan --
    def next_run(self) -> Run | None:
        return next((r for r in self.runs if r.status == PENDING), None)

    def current(self) -> Run | None:
        return next((r for r in self.runs if r.status in ACTIVE), None)

    def command(self, run: Run) -> list[str]:
        """The command of ``run``: ``fr3_teleop ...``, or the same flags to ``sim_teleop.py``."""
        save = self.cfg.save and not run.practice
        if run.run_name is None:
            stamp = time.strftime("%Y%m%d_%H%M%S", time.localtime(self.clock()))
            run.run_name = f"{stamp}_{'practice' if run.practice else 'trial'}{run.index:02d}_{run.method}_rtt{run.rtt}"
        argv = teleop_argv(
            self.demo,
            self.params,
            run.method,
            run.rtt,
            user=self.cfg.user,
            save=save,
            output_dir=Path(self.cfg.output_dir).expanduser(),
            conf=Path(self.cfg.conf),
            prompt=self.prompt(run),
            run_name=run.run_name,
        )
        if self.cfg.sim:  # same flags; the last --device wins over the demo's inverse3
            argv = [sys.executable, str(SIM_SCRIPT), *argv[1:], "--device", self.cfg.sim_device]
        run.run_dir = str(self.user_dir / run.run_name) if save else None
        return argv

    # -- transitions --
    def launch(self, run: Run) -> list[str]:
        assert run.status == PENDING, run.status
        run.argv = self.command(run)
        run.status, run.started = LAUNCHING, self.clock()
        return run.argv

    def finish(self, run: Run, code: int, *, stopped: bool = False) -> str:
        """``run`` exited with ``code`` (``stopped``: after the operator's Stop). Logs it, returns its status."""
        assert run.status in ACTIVE, run.status
        run.exit_code, run.ended = code, self.clock()
        if code == START_SKIPPED:
            run.status = SKIPPED
        elif code == START_QUIT:
            run.status = QUIT
        elif stopped:
            run.status = STOPPED
        elif code == 0:
            run.status = DONE
        else:
            run.status = FAILED
        self.write_log(run)
        return run.status

    def cancel_rest(self) -> None:
        for r in self.runs:
            if r.status == PENDING:
                r.status = CANCELLED

    def log_record(self, run: Run) -> dict:
        saved = run.run_dir is not None and run.status in (DONE, STOPPED, FAILED)
        return {
            "session": self.session_id,
            "user": self.cfg.user,
            "demo": self.demo.name,
            "params": self.params,
            "index": run.index,
            "label": self.label(run),
            "practice": run.practice,
            "method": run.method,
            "rtt": run.rtt,
            "blind": self.cfg.blind,
            "shuffle_seed": self.seed if self.cfg.shuffle else None,
            "sim": self.cfg.sim,
            "sim_device": self.cfg.sim_device if self.cfg.sim else None,
            "status": run.status,
            "exit_code": run.exit_code,
            "run_dir": run.run_dir if saved else None,
            "run_dir_exists": bool(run.run_dir and Path(run.run_dir).is_dir()),
            "start": _iso(run.started),
            "end": _iso(run.ended),
            "argv": run.argv,
        }

    def write_log(self, run: Run) -> None:
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        with open(self.log_path, "a") as f:
            f.write(json.dumps(self.log_record(run)) + "\n")


def _iso(t: float | None) -> str | None:
    return None if t is None else time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(t)) + f".{int(t % 1 * 1e3):03d}"


# -- the child process ---------------------------------------------------------------------------


class ChildProcess:
    """A run: stdout and stderr together, read on a thread into a queue (``lines()``), a stdin pipe."""

    def __init__(self, argv: list[str], env: dict | None = None, cwd: str | None = None):
        env = {**os.environ, **(env or {}), "PYTHONUNBUFFERED": "1"}
        self.proc = subprocess.Popen(argv, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=env, cwd=cwd, bufsize=0)
        self.pid = self.proc.pid
        self._lines: queue.Queue[str] = queue.Queue()
        self._eof = threading.Event()
        threading.Thread(target=self._read, name=f"run-{self.pid}", daemon=True).start()

    def _read(self) -> None:
        fd, buf = self.proc.stdout.fileno(), ""
        try:
            while chunk := os.read(fd, 4096):
                buf += chunk.decode(errors="replace")
                *lines, buf = buf.split("\n")
                for line in lines:
                    self._lines.put(line.rstrip("\r"))
                if PROMPT_MARK in buf and buf.rstrip().endswith(">"):  # input()'s prompt, no newline
                    self._lines.put(buf)
                    buf = ""
        except OSError:
            pass
        if buf:
            self._lines.put(buf)
        self._eof.set()

    def lines(self) -> list[str]:
        out = []
        while True:
            try:
                out.append(self._lines.get_nowait())
            except queue.Empty:
                return out

    def poll(self) -> int | None:
        """The exit code once the process has exited and its output is read, else None."""
        if not self._eof.is_set():
            return None
        return self.proc.wait()

    def send_line(self, text: str) -> bool:
        try:
            self.proc.stdin.write((text + "\n").encode())
            self.proc.stdin.flush()
            return True
        except (OSError, ValueError):
            return False

    def send_signal(self, sig: int) -> None:
        if self.proc.poll() is None:
            self.proc.send_signal(sig)


@dataclass
class Event:
    """For the UI: ``log`` (a line of output), ``status`` (a run changed), ``reveal``, ``info``."""

    kind: str
    text: str = ""
    run: Run | None = None


class SessionRunner:
    """Drives a [Session][]: one child at a time, the next run once one ends. Single-threaded: call
    ``poll()`` regularly (the app's timer); the buttons map to ``start``, ``start_trial``, ``skip``,
    ``stop``, ``quit``. ``spawn(argv, env)`` makes the child ([ChildProcess][] by default)."""

    escalate_s = 10.0  # a second Stop sends SIGTERM only after SIGINT had this long

    def __init__(self, session: Session, spawn=None, env: dict | None = None, clock=time.monotonic):
        self.session = session
        self.spawn = spawn or (lambda argv, env: ChildProcess(argv, env=env, cwd=str(REPO)))
        self.env = env
        self.clock = clock
        self.proc = None
        self.run: Run | None = None
        self.state = "idle"  # idle | running | paused | finished
        self.quit_requested = False
        self._stop_requested = False
        self._sigint_at: float | None = None
        self._events: list[Event] = []

    # -- state --
    @property
    def waiting(self) -> bool:
        return self.run is not None and self.run.status == WAITING

    @property
    def active(self) -> bool:
        return self.proc is not None

    def _emit(self, kind: str, text: str = "", run: Run | None = None) -> None:
        self._events.append(Event(kind, text, run))

    # -- buttons --
    def start(self) -> bool:
        """Start the session, or continue it after a Stop. False if there is nothing to start."""
        if self.proc is not None or self.state == "finished":
            return False
        return self._launch_next()

    def start_trial(self) -> bool:
        """Enter at the waiting run's prompt: the run starts (forces on)."""
        return self._answer("", RUNNING)

    def skip(self) -> bool:
        """``s`` at the prompt: the run exits without starting, the session goes on."""
        return self._answer("s", None)

    def stop(self) -> bool:
        """Stop the current run and pause the session. At the prompt: skips it (nothing ran);
        running: SIGINT (the run freezes the robot and saves); again after ``escalate_s``: SIGTERM."""
        if self.proc is None:
            return False
        self._stop_requested = True
        if self.waiting:
            return self._answer("s", None)
        return self._interrupt()

    def quit(self) -> bool:
        """End the session: ``q`` at the prompt, else SIGINT to the run; no further run."""
        self.quit_requested = True
        if self.proc is None:
            self._end_session("quit")
            return True
        if self.waiting:
            return self._answer("q", None)
        self._stop_requested = True
        return self._interrupt()

    # -- internals --
    def _answer(self, text: str, status: str | None) -> bool:
        if not self.waiting:  # a line sent early would start the run at its prompt, unseen
            return False
        if not self.proc.send_line(text):
            return False
        self.run.status = status or LAUNCHING  # skip/quit: the child is on its way out
        self._emit("status", run=self.run)
        return True

    def _interrupt(self) -> bool:
        now = self.clock()
        if self._sigint_at is None:
            self.proc.send_signal(signal.SIGINT)
            self._sigint_at = now
            self._emit("info", "Stop: SIGINT sent (the run freezes the robot and saves)")
            return True
        if now - self._sigint_at >= self.escalate_s:
            self.proc.send_signal(signal.SIGTERM)
            self._emit("info", f"Stop: still running {now - self._sigint_at:.0f} s after SIGINT, SIGTERM sent")
            return True
        self._emit("info", f"Stop: SIGINT sent {now - self._sigint_at:.0f} s ago, waiting for the run to exit (press again after {self.escalate_s:.0f} s for SIGTERM)")
        return False

    def _launch_next(self) -> bool:
        run = self.session.next_run()
        if run is None:
            self._end_session("all runs done")
            return False
        argv = self.session.launch(run)
        self.run, self.state = run, "running"
        self._stop_requested, self._sigint_at = False, None
        self._emit("info", f"{self.session.label(run)}: {self.session.shown_method(run)}, {delay_label(run.rtt)}")
        self._emit("log", "$ " + self.session.redact(" ".join(_quote(a) for a in argv), run), run)
        try:
            self.proc = self.spawn(argv, self.env)
        except OSError as e:
            self._emit("log", f"[fr3_demo_ui] could not start the run: {e}", run)
            self.session.finish(run, -1)
            self._emit("status", run=run)
            self._end_session("failed to start")
            return False
        self._emit("status", run=run)
        return True

    def _end_session(self, why: str) -> None:
        self.session.cancel_rest()
        self.state = "finished"
        self.run = None
        self._emit("status")
        self._emit("info", f"session ended: {why}")

    def poll(self) -> list[Event]:
        """Read the child's output, handle its exit, launch the next run. Returns the UI's events."""
        if self.proc is not None:
            for line in self.proc.lines():
                self._emit("log", self.session.redact(line, self.run), self.run)
                if PROMPT_MARK in line and self.run.status == LAUNCHING:
                    self.run.status = WAITING
                    self._emit("status", run=self.run)
            code = self.proc.poll()
            if code is not None:
                self._on_exit(code)
        events, self._events = self._events, []
        return events

    def _on_exit(self, code: int) -> None:
        run, stopped = self.run, self._stop_requested
        status = self.session.finish(run, code, stopped=stopped)
        if stopped and status == SKIPPED:
            run.status = STOPPED  # Stop at the prompt: nothing ran (already logged as skipped)
        self.proc, self.run = None, None
        self._emit("status", run=run)
        self._emit("info", f"{self.session.label(run)}: {status} (exit {code})")
        reveal = self.session.reveal(run)
        if reveal is not None:
            self._emit("reveal", reveal, run)
        if self.quit_requested or status == QUIT:
            self._end_session("quit")
        elif status == FAILED:
            self._end_session(f"run failed (exit {code}): stopping")
        elif stopped and self.session.next_run() is not None:
            self.state = "paused"
            self._emit("info", "paused: Start session continues with the next run")
        else:
            self._launch_next()


def _quote(arg: str) -> str:
    return arg if re.fullmatch(r"[\w./:=,+-]+", arg) else "'" + arg.replace("'", "'\\''") + "'"


# -- settings ------------------------------------------------------------------------------------


def load_settings(path: Path = SETTINGS_PATH) -> dict:
    """The last form values; ``{}`` if the file is missing or unreadable."""
    try:
        data = json.loads(Path(path).read_text())
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def save_settings(values: dict, path: Path = SETTINGS_PATH) -> None:
    try:
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_suffix(".tmp")
        tmp.write_text(json.dumps(values, indent=2))
        tmp.replace(path)
    except OSError as e:
        print(f"[fr3_demo_ui] could not save the settings: {e}", file=sys.stderr)


# -- the form -> a session ------------------------------------------------------------------------


def default_values(settings: dict | None = None) -> dict:
    """The form's values: the saved ones (``load_settings``) where valid, else the defaults."""
    s = settings or {}
    params = {k: {n: str(v) for n, v in d.items()} for k, d in s.get("params", {}).items() if isinstance(d, dict)}
    for name, demo in DEMOS.items():  # every parameter of every demo has a value
        params[name] = {p.name: params.get(name, {}).get(p.name, str(p.default)) for p in demo.params}
    return {
        "demo": s.get("demo") if s.get("demo") in DEMOS else next(iter(DEMOS)),
        "user": str(s.get("user", "")),
        "methods": [m for m in s.get("methods", ["zoh", "proxy-god-object", "proxy-rim"]) if m in METHODS],
        "rtts": [r for r in s.get("rtts", ["850"]) if r in RTTS],
        "rtt_extra": str(s.get("rtt_extra", "")),
        **{k: bool(s.get(k, d)) for k, d in (("shuffle", True), ("blind", True), ("practice", True), ("save", True), ("sim", False))},
        "sim_device": s.get("sim_device") if s.get("sim_device") in SIM_DEVICES else "scripted",
        "seed": "",
        "output_dir": str(s.get("output_dir", OUTPUT_DIR)),
        "params": params,
    }


def form_to_config(v: dict) -> tuple[SessionConfig | None, list[str]]:
    """The form's values → a [SessionConfig][], or ``None`` and every problem, one per field."""
    errors = []
    demo = DEMOS.get(v.get("demo"))
    if demo is None:
        return None, [f"unknown demo {v.get('demo')!r}"]
    params = {}
    for p in demo.params:
        try:
            params[p.name] = p.parse(str(v["params"].get(demo.name, {}).get(p.name, p.default)))
        except ValueError as e:
            errors.append(f"{p.name}: {e}")
    rtts = list(v["rtts"]) + [r.strip() for r in str(v.get("rtt_extra", "")).split(",") if r.strip()]
    seed = None
    if str(v.get("seed", "")).strip():
        try:
            seed = int(str(v["seed"]).strip())
        except ValueError:
            errors.append("seed: an integer, or empty for a random one")
    cfg = SessionConfig(
        demo=demo.name,
        user=sanitize_user(str(v.get("user", ""))),
        methods=list(v["methods"]),
        rtts=rtts,
        params=params,
        shuffle=bool(v["shuffle"]),
        blind=bool(v["blind"]),
        practice=bool(v["practice"]),
        save=bool(v["save"]),
        output_dir=str(v.get("output_dir") or OUTPUT_DIR).strip(),
        sim=bool(v["sim"]),
        sim_device=v["sim_device"],
        seed=seed,
    )
    if not errors:
        errors = cfg.check()
    return (None if errors else cfg), errors


# -- the app's state: one session for every open page ---------------------------------------------

STATUS_COLORS = {
    PENDING: "grey-5",
    LAUNCHING: "blue",
    WAITING: "amber-8",
    RUNNING: "green",
    DONE: "teal",
    SKIPPED: "grey-7",
    STOPPED: "orange",
    QUIT: "grey-7",
    FAILED: "red",
    CANCELLED: "grey-5",
}


class Launcher:
    """The form's values, the session and its log, shared by every open page: a reload or a second
    tab shows the same session. ``poll()`` runs on one app-level timer; the pages only render."""

    def __init__(self, settings_path: Path = SETTINGS_PATH, spawn=None, max_log: int = 5000):
        self.settings_path = settings_path
        self.values = default_values(load_settings(settings_path))
        self.spawn = spawn
        self.runner: SessionRunner | None = None
        self.log: deque[tuple[int, str, str]] = deque(maxlen=max_log)  # (seq, kind, text)
        self._seq = 0
        self.reveal = ""
        self.version = 0  # bumps when anything a page shows changes

    def _add(self, text: str, kind: str = "log") -> None:
        self._seq += 1
        self.log.append((self._seq, kind, text))
        self.version += 1

    # -- buttons --
    def check(self) -> tuple[SessionConfig | None, list[str]]:
        return form_to_config(self.values)

    def start(self) -> list[str]:
        """Start a session from the form (or continue a paused one); the errors, empty if it started."""
        if self.runner is not None and self.runner.state == "paused":
            self.runner.start()
            self.version += 1
            return []
        if self.runner is not None and self.runner.state == "running":
            return ["a session is running"]
        cfg, errors = self.check()
        if errors:
            return errors
        save_settings(self.values, self.settings_path)
        session = Session(cfg)
        self.runner = SessionRunner(session, spawn=self.spawn)
        self.reveal = ""
        self._add(
            f"[fr3_demo_ui] {session.demo.title}, user {cfg.user}: {session.n_trials} trials (shuffle seed "
            f"{session.seed}), params {session.params}, {'SIM ' + cfg.sim_device if cfg.sim else 'ROBOT'}; "
            f"log {session.log_path}",
            "info",
        )
        self.runner.start()
        self.poll()
        return []

    def trial(self) -> bool:
        ok = bool(self.runner and self.runner.start_trial())
        if ok:
            self.reveal = ""
        self.poll()
        return ok

    def skip(self) -> bool:
        ok = bool(self.runner and self.runner.skip())
        self.poll()
        return ok

    def stop(self) -> bool:
        ok = bool(self.runner and self.runner.stop())
        self.poll()
        return ok

    def quit(self) -> bool:
        ok = bool(self.runner and self.runner.state in ("running", "paused") and self.runner.quit())
        self.poll()
        return ok

    def poll(self) -> None:
        if self.runner is None:
            return
        for ev in self.runner.poll():
            if ev.kind == "log":
                self._add(ev.text)
            elif ev.kind == "info":
                self._add(f"[fr3_demo_ui] {ev.text}", "info")
            elif ev.kind == "reveal":
                self.reveal = ev.text
                self._add(f"[fr3_demo_ui] {ev.text}", "info")
            self.version += 1

    def shutdown(self, timeout_s: float = 20.0, sleep=time.sleep) -> None:
        """Server stopping: quit the session and wait for the run to exit (it freezes the robot)."""
        save_settings(self.values, self.settings_path)
        if self.runner is None or not self.runner.active:
            return
        self.runner.quit()
        t_end = time.monotonic() + timeout_s
        while self.runner.active and time.monotonic() < t_end:
            self.poll()
            sleep(0.05)
        if self.runner.active:
            self.runner.stop()  # SIGTERM if SIGINT has had escalate_s

    # -- what the page shows --
    @property
    def state(self) -> str:
        return self.runner.state if self.runner else "idle"

    def enabled(self) -> dict[str, bool]:
        r, state = self.runner, self.state
        return {
            "start": state in ("idle", "finished", "paused"),
            "trial": bool(r and r.waiting),
            "skip": bool(r and r.waiting),
            "stop": bool(r and r.active),
            "quit": state in ("running", "paused"),
            "form": state in ("idle", "finished"),
        }

    def status_text(self) -> tuple[str, str]:
        """``(headline, detail)``."""
        r = self.runner
        if r is None:
            return "No session", "fill in the form, then Start session"
        done = sum(x.status not in (PENDING, *ACTIVE) for x in r.session.runs)
        progress = f"{done}/{len(r.session.runs)} runs done"
        run = r.run
        if run is not None:
            what = {LAUNCHING: "moving to the start...", WAITING: "ready: press START TRIAL", RUNNING: "running"}.get(run.status, run.status)
            return f"{r.session.label(run).capitalize()}: {what}", progress
        text = {"paused": "Paused: Continue session for the next run", "finished": "Session ended"}.get(r.state, "Ready")
        return text, progress

    def rows(self) -> list[dict]:
        if self.runner is None:
            return []
        s = self.runner.session
        return [
            {"id": run.index, "run": s.label(run), "method": s.shown_method(run), "delay": delay_label(run.rtt),
             "status": run.status, "color": STATUS_COLORS.get(run.status, "grey-5"),
             "exit": "" if run.exit_code is None else run.exit_code, "current": run.status in ACTIVE}
            for run in s.runs
        ]


# -- the page (NiceGUI) ---------------------------------------------------------------------------

HOST, PORT = "127.0.0.1", 8090
COLUMNS = [
    {"name": "run", "label": "Run", "field": "run", "align": "left"},
    {"name": "method", "label": "Method", "field": "method", "align": "left"},
    {"name": "delay", "label": "Delay", "field": "delay", "align": "left"},
    {"name": "status", "label": "Status", "field": "status", "align": "left"},
    {"name": "exit", "label": "Exit", "field": "exit", "align": "left"},
]
STATUS_SLOT = r"""
<q-td :props="props">
  <q-badge :color="props.row.color" :label="props.value" class="text-body2 q-px-sm" />
</q-td>
"""


def register(launcher: Launcher) -> None:
    """The page at ``/``: the form (left), the session (right), the run's output (bottom)."""
    from nicegui import ui

    @ui.page("/")
    def page() -> None:
        v = launcher.values
        ui.query("body").classes("bg-grey-2")
        with ui.header().classes("bg-blue-grey-9 items-center"):
            ui.label("FR3 haptic demos").classes("text-h5")
            ui.space()
            ui.label().bind_text_from(launcher, "state", lambda s: f"session: {s}").classes("text-subtitle1")

        with ui.row().classes("w-full no-wrap items-start gap-4"):
            # -- the form --
            with ui.card().classes("w-[44%] min-w-[420px]") as form:
                ui.label("Demo").classes("text-h6")
                demo_toggle = ui.toggle({n: d.title for n, d in DEMOS.items()}).bind_value(v, "demo") \
                    .props("spread no-caps size=lg").classes("w-full")

                @ui.refreshable
                def params_view() -> None:
                    demo = DEMOS[v["demo"]]
                    ui.label(demo.description).classes("text-body1 text-grey-8")
                    ui.label(f"Player: {demo.instructions}").classes("text-body2 text-grey-7 italic")
                    with ui.grid(columns=2).classes("w-full gap-x-4 gap-y-1"):
                        for p in demo.params:
                            ui.input(f"{p.name} [{p.unit}]" if p.unit else p.name).bind_value(v["params"][demo.name], p.name) \
                                .props("outlined dense").tooltip(p.help)

                    def reset() -> None:
                        v["params"][demo.name] = {p.name: str(p.default) for p in demo.params}
                        params_view.refresh()

                    ui.button("Default parameters", on_click=reset, icon="restart_alt").props("flat dense no-caps")

                params_view()
                demo_toggle.on_value_change(lambda: params_view.refresh())  # after params_view exists
                ui.separator()
                ui.input("User id", placeholder="e.g. alice").bind_value(v, "user") \
                    .props("outlined clearable").classes("text-h6 w-full") \
                    .tooltip("letters, digits, _ . - ; runs go to <output dir>/<demo>/<user>/")
                ui.label().bind_text_from(v, "user", lambda u: f"saved as: {sanitize_user(u) or '(required)'}") \
                    .classes("text-caption text-grey-7")
                ui.label("Methods").classes("text-subtitle1 q-mt-sm")
                ui.select({m: f"{LABELS[m]} ({m})" for m in METHODS}, multiple=True).bind_value(v, "methods") \
                    .props("outlined use-chips").classes("w-full")
                ui.label("Round-trip delays").classes("text-subtitle1")
                with ui.row().classes("w-full items-center"):
                    ui.select({r: delay_label(r) for r in RTTS}, multiple=True).bind_value(v, "rtts") \
                        .props("outlined use-chips").classes("grow")
                    ui.input("other [ms]", placeholder="e.g. 400,1200").bind_value(v, "rtt_extra") \
                        .props("outlined dense").classes("w-36")
                with ui.row().classes("gap-x-6"):
                    ui.switch("Blind (hide the method)").bind_value(v, "blind")
                    ui.switch("Practice run first").bind_value(v, "practice")
                    ui.switch("Save runs").bind_value(v, "save")
                with ui.row().classes("items-center gap-x-4"):
                    ui.switch("Simulated robot").bind_value(v, "sim")
                    ui.toggle(list(SIM_DEVICES)).bind_value(v, "sim_device").bind_visibility_from(v, "sim")
                with ui.expansion("Advanced", icon="tune").classes("w-full"):
                    ui.switch("Shuffle the conditions").bind_value(v, "shuffle")
                    ui.input("Shuffle seed (empty = random)").bind_value(v, "seed").props("outlined dense")
                    ui.input("Output dir").bind_value(v, "output_dir").props("outlined dense").classes("w-full")

            # -- the session --
            with ui.column().classes("grow gap-3"):
                with ui.card().classes("w-full"):
                    headline = ui.label().classes("text-h4")
                    detail = ui.label().classes("text-subtitle1 text-grey-8")
                    reveal = ui.label().classes("text-h5 text-green-9")
                    with ui.row().classes("gap-3 q-mt-sm"):
                        b_start = ui.button("Start session", icon="play_arrow", on_click=lambda: on_start()) \
                            .props("size=lg no-caps").classes("bg-blue-8")
                        b_trial = ui.button("START TRIAL", icon="sports_esports", on_click=lambda: launcher.trial()) \
                            .props("size=xl").classes("bg-green-7")
                        b_skip = ui.button("Skip", icon="skip_next", on_click=lambda: launcher.skip()).props("size=lg no-caps outline")
                        b_stop = ui.button("Stop run", icon="stop", on_click=lambda: launcher.stop()) \
                            .props("size=lg no-caps").classes("bg-red-8")
                        b_quit = ui.button("Quit session", icon="logout", on_click=lambda: launcher.quit()).props("size=lg no-caps flat")
                table = ui.table(columns=COLUMNS, rows=[], row_key="id").classes("w-full").props("dense flat bordered")
                table.add_slot("body-cell-status", STATUS_SLOT)

        ui.label("Run output").classes("text-subtitle1 q-mt-md")
        log = ui.log(max_lines=2000).classes("w-full h-72 text-xs bg-white")

        robot_dialog = ui.dialog()
        with robot_dialog, ui.card():
            ui.label("Real robot").classes("text-h6")
            ui.label("Each run moves the FR3 to its start position. Is the workspace clear?")
            with ui.row():
                ui.button("Workspace clear: start", on_click=lambda: (robot_dialog.close(), begin())).classes("bg-green-7")
                ui.button("Cancel", on_click=robot_dialog.close).props("flat")

        def begin() -> None:
            errors = launcher.start()
            for e in errors:
                ui.notify(e, type="negative", multi_line=True)

        def on_start() -> None:
            if launcher.state == "paused":
                launcher.start()
                return
            cfg, errors = launcher.check()
            if errors:
                for e in errors:
                    ui.notify(e, type="negative", multi_line=True)
                return
            if cfg.sim:
                begin()
            else:
                robot_dialog.open()

        seen = {"seq": 0, "version": -1}

        def render() -> None:
            for seq, kind, text in list(launcher.log):
                if seq > seen["seq"]:
                    log.push(text, classes="text-blue-9" if kind == "info" else None)
                    seen["seq"] = seq
            if launcher.version == seen["version"]:
                return
            seen["version"] = launcher.version
            on = launcher.enabled()
            for key, b in (("start", b_start), ("trial", b_trial), ("skip", b_skip), ("stop", b_stop), ("quit", b_quit)):
                b.set_enabled(on[key])
            b_start.set_text("Continue session" if launcher.state == "paused" else "Start session")
            # the form is locked during a session (greyed, ignores the mouse)
            form.classes(remove="opacity-50 pointer-events-none") if on["form"] else form.classes(add="opacity-50 pointer-events-none")
            h, d = launcher.status_text()
            headline.set_text(h)
            detail.set_text(d)
            reveal.set_text(launcher.reveal)
            table.rows = launcher.rows()
            table.update()

        render()
        ui.timer(0.1, render)


def main(argv: list[str] | None = None) -> None:
    import argparse

    p = argparse.ArgumentParser(prog="fr3_demo_ui", description="Browser launcher for the fr3_demo demos (localhost)")
    p.add_argument("--settings", type=Path, default=SETTINGS_PATH, help="where the last form values are kept")
    p.add_argument("--port", type=int, default=PORT)
    p.add_argument("--no-browser", action="store_true", help="do not open a browser tab")
    args = p.parse_args(argv)
    from nicegui import app, ui

    launcher = Launcher(args.settings)
    register(launcher)
    app.timer(0.05, launcher.poll)  # the session advances whether or not a page is open
    app.on_shutdown(launcher.shutdown)
    ui.run(host=HOST, port=args.port, title="FR3 haptic demos", reload=False, show=not args.no_browser,
           show_welcome_message=True, favicon="🤖")


if __name__ == "__main__":
    main()
