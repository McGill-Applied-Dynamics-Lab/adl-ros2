"""The demo launcher (``fr3_haptic.demo_ui``): the session logic, the form, the shared launcher state
and the NiceGUI page, without a robot."""

from __future__ import annotations

import json
import signal
import sys

import pytest
from fr3_haptic import demo_ui
from fr3_haptic.demo_ui import (
    CANCELLED,
    DONE,
    FAILED,
    HIDDEN,
    PENDING,
    QUIT,
    RUNNING,
    SKIPPED,
    STOPPED,
    WAITING,
    Session,
    SessionConfig,
    SessionRunner,
    load_settings,
    sanitize_user,
    save_settings,
)
from fr3_haptic.demos import LABELS, START_QUIT, START_SKIPPED


class FakeProcess:
    """A run that prints its prompt (robot) or not (sim), and exits as the test says."""

    def __init__(self, argv, prompt=True):
        self.argv = argv
        self.sent: list[str] = []
        self.signals: list[int] = []
        self.out = [f"[fr3_teleop] {' '.join(argv[2:6])}"]
        if prompt:
            self.out.append("[fr3_teleop] [Enter] start (forces on) | (s)kip | (q)uit > ")
        self.code = None

    def lines(self):
        out, self.out = self.out, []
        return out

    def poll(self):
        return None if self.out else self.code

    def send_line(self, text):
        self.sent.append(text)
        if text == "s":
            self.code = START_SKIPPED
        elif text == "q":
            self.code = START_QUIT
        return True

    def send_signal(self, sig):
        self.signals.append(sig)


class Spawner:
    def __init__(self, prompt=True):
        self.procs: list[FakeProcess] = []
        self.prompt = prompt

    def __call__(self, argv, env):
        self.procs.append(FakeProcess(argv, self.prompt))
        return self.procs[-1]

    @property
    def last(self):
        return self.procs[-1]


def make(tmp_path, **kw):
    cfg = dict(demo="landing", user="alice", methods=["zoh", "proxy-rim"], rtts=["0", "850"], seed=3, output_dir=str(tmp_path), params={"rounds": "2"})
    cfg.update(kw)
    return Session(SessionConfig(**cfg), clock=lambda: 1.7e9)


def make_runner(tmp_path, prompt=True, **kw):
    spawn = Spawner(prompt)
    runner = SessionRunner(make(tmp_path, **kw), spawn=spawn)
    return runner, spawn


def log_lines(session):
    return [json.loads(line) for line in session.log_path.read_text().splitlines()]


# -- plan -----------------------------------------------------------------------------------------


def test_plan_practice_first_then_the_shuffled_conditions(tmp_path):
    s = make(tmp_path)
    assert [(r.method, r.rtt, r.practice) for r in s.runs][0] == ("zoh", "0", True)
    trials = [(r.method, r.rtt) for r in s.runs[1:]]
    assert sorted(trials) == sorted([(m, r) for m in ("zoh", "proxy-rim") for r in ("0", "850")])
    assert trials == [(r.method, r.rtt) for r in make(tmp_path).runs[1:]]  # the seed fixes the order
    assert [s.label(r) for r in s.runs] == ["practice", "trial 1/4", "trial 2/4", "trial 3/4", "trial 4/4"]


def test_plan_without_practice_or_shuffle_is_fr3_demo_order(tmp_path):
    s = make(tmp_path, practice=False, shuffle=False)
    assert [(r.method, r.rtt) for r in s.runs] == [("zoh", "0"), ("proxy-rim", "0"), ("zoh", "850"), ("proxy-rim", "850")]
    assert s.label(s.runs[0]) == "trial 1/4"


def test_config_errors(tmp_path):
    with pytest.raises(ValueError, match="user id"):
        make(tmp_path, user="")
    with pytest.raises(ValueError, match="method"):
        make(tmp_path, methods=[])
    with pytest.raises(ValueError, match="delay"):
        make(tmp_path, rtts=["slow"])
    with pytest.raises(ValueError, match="parameters"):
        make(tmp_path, params={"rounds": "two"})
    assert sanitize_user("  Jean-Luc O'Neil ") == "Jean-Luc_O_Neil"
    assert sanitize_user("../..") == ""


def test_blind_hides_the_method_until_the_run_ends(tmp_path):
    s = make(tmp_path)
    practice, trial = s.runs[0], s.runs[1]
    assert s.shown_method(practice) == LABELS["zoh"]
    assert s.shown_method(trial) == HIDDEN
    assert "method hidden" in s.prompt(trial) and "method zoh" in s.prompt(practice)
    assert trial.method not in s.redact(f"[fr3_teleop] method {trial.method}", trial)
    assert s.reveal(practice) is None
    trial.status = DONE
    assert s.shown_method(trial) == LABELS[trial.method]
    assert s.reveal(trial).startswith(f"that was: {LABELS[trial.method]}, ")

    open_ = make(tmp_path, blind=False)
    assert open_.shown_method(open_.runs[1]) == LABELS[open_.runs[1].method]
    assert open_.reveal(open_.runs[1]) is None


# -- commands -------------------------------------------------------------------------------------


def flag(argv, name):
    return argv[argv.index(name) + 1]


def test_robot_command(tmp_path):
    s = make(tmp_path)
    practice, trial = s.runs[0], s.runs[1]
    argv = s.command(trial)
    assert argv[0] == "fr3_teleop"
    assert flag(argv, "--method") == trial.method
    assert flag(argv, "--operator") == "alice"
    assert flag(argv, "--output-dir") == str(tmp_path / "landing" / "alice")
    assert flag(argv, "--game") == "landing" and flag(argv, "--game-rounds") == "2"
    assert "--save" in argv and trial.run_dir == str(tmp_path / "landing" / "alice" / flag(argv, "--run-name"))
    assert "method hidden" in flag(argv, "--start-prompt")
    assert flag(argv, "--device") == "inverse3"
    argv = s.command(practice)
    assert "--save" not in argv and practice.run_dir is None


def test_sim_command(tmp_path):
    s = make(tmp_path, sim=True, sim_device="scripted")
    argv = s.command(s.runs[1])
    assert argv[:2] == [sys.executable, str(demo_ui.SIM_SCRIPT)]
    assert argv[-2:] == ["--device", "scripted"]  # the last one wins over the demo's inverse3
    assert flag(argv, "--conf").endswith("teleop.yaml")


# -- runner: the stdin protocol and the transitions --------------------------------------------------


def test_session_runs_through_with_reveal_and_log(tmp_path):
    runner, spawn = make_runner(tmp_path)
    s = runner.session
    assert runner.start_trial() is False  # nothing waiting yet
    runner.start()
    assert runner.start_trial() is False  # the prompt is not read yet: an early Enter would start it unseen
    runner.poll()
    assert runner.waiting and s.runs[0].status == WAITING
    reveals = []
    for i in range(len(s.runs)):
        assert runner.start_trial()
        assert spawn.last.sent == [""] and s.runs[i].status == RUNNING
        spawn.last.code = 0
        events = runner.poll()
        reveals += [e.text for e in events if e.kind == "reveal"]
        runner.poll()  # the next run's prompt
    assert [r.status for r in s.runs] == [DONE] * 5
    assert runner.state == "finished"
    assert len(reveals) == 4  # not the practice
    log = log_lines(s)
    assert [r["index"] for r in log] == [0, 1, 2, 3, 4]
    assert log[0]["practice"] and log[0]["run_dir"] is None
    assert all(r["run_dir"] and r["user"] == "alice" and r["exit_code"] == 0 for r in log[1:])
    assert log[1]["params"]["rounds"] == 2 and log[1]["start"] and log[1]["end"]


def test_skip_goes_on_quit_ends(tmp_path):
    runner, spawn = make_runner(tmp_path)
    s = runner.session
    runner.start()
    runner.poll()
    assert runner.skip() and spawn.last.sent == ["s"]
    runner.poll()
    assert s.runs[0].status == SKIPPED and s.runs[0].exit_code == START_SKIPPED
    runner.poll()
    assert runner.waiting and s.runs[1].status == WAITING  # the next run launched
    assert runner.quit() and spawn.last.sent == ["q"]
    runner.poll()
    assert s.runs[1].status == QUIT
    assert [r.status for r in s.runs[2:]] == [CANCELLED] * 3
    assert runner.state == "finished" and len(spawn.procs) == 2
    assert [r["status"] for r in log_lines(s)] == [SKIPPED, QUIT]


def test_failure_stops_the_session(tmp_path):
    runner, spawn = make_runner(tmp_path)
    runner.start()
    runner.poll()
    runner.start_trial()
    spawn.last.code = 1
    runner.poll()
    assert runner.session.runs[0].status == FAILED and runner.state == "finished"
    assert len(spawn.procs) == 1


def test_stop_sends_sigint_then_pauses(tmp_path):
    now = [0.0]
    runner, spawn = make_runner(tmp_path)
    runner.clock = lambda: now[0]
    runner.start()
    runner.poll()
    runner.start_trial()
    assert runner.stop() and spawn.last.signals == [signal.SIGINT]
    now[0] = 3.0
    assert runner.stop() is False and spawn.last.signals == [signal.SIGINT]  # too early for SIGTERM
    now[0] = 11.0
    assert runner.stop() and spawn.last.signals == [signal.SIGINT, signal.SIGTERM]
    spawn.last.code = 0
    runner.poll()
    assert runner.session.runs[0].status == STOPPED and runner.state == "paused"
    assert len(spawn.procs) == 1  # paused: nothing launched
    assert runner.start() and len(spawn.procs) == 2  # continue
    assert runner.session.runs[1].status != PENDING


def test_stop_at_the_prompt_skips_and_pauses(tmp_path):
    runner, spawn = make_runner(tmp_path)
    runner.start()
    runner.poll()
    runner.stop()
    assert spawn.last.sent == ["s"] and spawn.last.signals == []
    runner.poll()
    assert runner.session.runs[0].status == STOPPED and runner.state == "paused"


def test_stop_on_the_last_run_ends_the_session(tmp_path):
    runner, spawn = make_runner(tmp_path, methods=["zoh"], rtts=["0"], practice=False)
    runner.start()
    runner.poll()
    runner.start_trial()
    runner.stop()
    spawn.last.code = 0
    runner.poll()
    assert runner.session.runs[0].status == STOPPED and runner.state == "finished"


def test_quit_while_running_interrupts(tmp_path):
    runner, spawn = make_runner(tmp_path)
    runner.start()
    runner.poll()
    runner.start_trial()
    runner.quit()
    assert spawn.last.signals == [signal.SIGINT]
    spawn.last.code = -signal.SIGINT
    runner.poll()
    assert runner.session.runs[0].status == STOPPED and runner.state == "finished"


def test_sim_runs_wait_at_their_prompt_like_robot_runs(tmp_path):
    runner, spawn = make_runner(tmp_path, prompt=True, sim=True, practice=False)
    runner.start()
    for _ in runner.session.runs:
        runner.poll()  # the prompt is read
        assert runner.start_trial()
        assert spawn.last.sent == [""]
        spawn.last.code = 0
        runner.poll()
    assert [r.status for r in runner.session.runs] == [DONE] * 4


def test_blind_redacts_the_log(tmp_path):
    runner, spawn = make_runner(tmp_path, methods=["proxy-rim"], rtts=["0"], practice=False)
    runner.start()
    spawn.last.out.append("[fr3_teleop] method proxy-rim (RIM), kv 1000")
    events = runner.poll()
    text = "\n".join(e.text for e in events if e.kind == "log")
    assert "proxy-rim" not in text and "RIM" not in text and HIDDEN in text


# -- settings ---------------------------------------------------------------------------------------


def test_settings_tolerate_missing_and_corrupt_files(tmp_path):
    path = tmp_path / "cfg" / "ui.json"
    assert load_settings(path) == {}
    save_settings({"user": "bob", "methods": ["zoh"]}, path)
    assert load_settings(path) == {"user": "bob", "methods": ["zoh"]}
    path.write_text("{not json")
    assert load_settings(path) == {}
    path.write_text("[1, 2]")
    assert load_settings(path) == {}


# -- a real child: the output reader and the prompt without a newline ----------------------------------


def test_child_process_reads_the_prompt_and_answers(tmp_path):
    script = (
        "import sys\n"
        "print('[fr3_teleop] ready')\n"
        "a = input('[fr3_teleop] [Enter] start (forces on) | (s)kip | (q)uit > ')\n"
        "print('got', repr(a)); sys.exit(10 if a == 's' else 0)\n"
    )
    child = demo_ui.ChildProcess([sys.executable, "-c", script])
    import time

    lines = []
    for _ in range(200):
        lines += child.lines()
        if any(demo_ui.PROMPT_MARK in x for x in lines):
            break
        time.sleep(0.02)
    assert lines[0] == "[fr3_teleop] ready" and demo_ui.PROMPT_MARK in lines[1]
    assert child.send_line("s")
    for _ in range(200):
        if child.poll() is not None:
            break
        time.sleep(0.02)
    assert child.poll() == START_SKIPPED
    assert "got 's'" in child.lines()


# -- the form and the launcher --------------------------------------------------------------------


def form(tmp_path, **kw):
    v = demo_ui.default_values({})
    v.update(user="alice", methods=["zoh", "proxy-rim"], rtts=["0"], seed="5", output_dir=str(tmp_path), sim=True)
    v.update(kw)
    return v


def test_default_values_fill_every_parameter_and_drop_stale_settings():
    v = demo_ui.default_values({"demo": "gone", "methods": ["zoh", "nope"], "params": {"landing": {"rounds": "7"}}})
    assert v["demo"] in demo_ui.DEMOS and v["methods"] == ["zoh"]
    assert v["params"]["landing"]["rounds"] == "7"
    assert set(v["params"]["force-target"]) == {p.name for p in demo_ui.DEMOS["force-target"].params}


def test_form_to_config(tmp_path):
    v = form(tmp_path, rtt_extra="400, 5g")
    v["params"]["landing"]["rounds"] = "3"
    v["demo"] = "landing"
    cfg, errors = demo_ui.form_to_config(v)
    assert errors == [] and cfg.rtts == ["0", "400", "5g"] and cfg.seed == 5 and cfg.params["rounds"] == 3


def test_form_to_config_reports_every_bad_field(tmp_path):
    v = form(tmp_path, seed="x", user="")
    v["params"]["force-target"]["tol_n"] = "wide"
    cfg, errors = demo_ui.form_to_config(v)
    assert cfg is None
    assert any("tol_n" in e for e in errors) and any("seed" in e for e in errors)
    cfg, errors = demo_ui.form_to_config(form(tmp_path, methods=[]))
    assert cfg is None and any("method" in e for e in errors)


def make_launcher(tmp_path, **kw):
    spawn = Spawner(prompt=True)
    launcher = demo_ui.Launcher(tmp_path / "settings.json", spawn=spawn)
    launcher.values = form(tmp_path, **kw)
    return launcher, spawn


def test_launcher_runs_a_session_and_reveals(tmp_path):
    launcher, spawn = make_launcher(tmp_path, practice=False)
    assert launcher.enabled()["start"] and not launcher.enabled()["trial"]
    assert launcher.start() == []
    assert json.loads((tmp_path / "settings.json").read_text())["user"] == "alice"  # saved on start
    launcher.poll()  # the prompt is read
    assert launcher.enabled()["trial"] and not launcher.enabled()["form"]
    headline, _ = launcher.status_text()
    assert "START TRIAL" in headline
    assert launcher.trial()
    spawn.last.code = 0
    launcher.poll()
    assert launcher.reveal.startswith("that was: ")
    assert [r["method"] for r in launcher.rows()][0] != HIDDEN  # revealed once done
    assert launcher.rows()[1]["method"] == HIDDEN
    assert any(kind == "info" for _, kind, _ in launcher.log)


def test_launcher_start_reports_form_errors(tmp_path):
    launcher, _ = make_launcher(tmp_path, user="")
    assert launcher.start() and launcher.runner is None


def test_launcher_shutdown_quits_the_waiting_run(tmp_path):
    launcher, spawn = make_launcher(tmp_path)
    launcher.start()
    launcher.poll()
    launcher.shutdown(timeout_s=1.0, sleep=lambda s: None)
    assert spawn.last.sent == ["q"] and launcher.state == "finished"


# -- the page ---------------------------------------------------------------------------------------

nicegui_testing = pytest.importorskip("nicegui.testing")
pytest_plugins = ["nicegui.testing.user_plugin"]


@pytest.fixture
def anyio_backend():  # the async page tests run on anyio's pytest plugin, on asyncio
    return "asyncio"



@pytest.mark.anyio
async def test_page_start_trial_flow(user, tmp_path):
    launcher, spawn = make_launcher(tmp_path, practice=False, methods=["proxy-rim"])
    demo_ui.register(launcher)
    await user.open("/")
    await user.should_see("FR3 haptic demos")
    await user.should_see("Start session")
    user.find("Start session").click()  # sim: no robot dialog
    launcher.poll()
    await user.should_see("ready: press START TRIAL")
    user.find("START TRIAL").click()
    assert spawn.last.sent == [""]
    spawn.last.code = 0
    launcher.poll()
    await user.should_see("that was: RIM, 0 ms")


@pytest.mark.anyio
async def test_page_asks_before_a_real_robot_session(user, tmp_path):
    launcher, spawn = make_launcher(tmp_path, sim=False)
    demo_ui.register(launcher)
    await user.open("/")
    user.find("Start session").click()
    await user.should_see("Is the workspace clear?")
    assert spawn.procs == []  # nothing launched before the answer
    user.find("Workspace clear: start").click()
    assert len(spawn.procs) == 1
