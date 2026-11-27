"""Visitor games (`games.py`) and the demo registry (`demos.py`): timeline, referee, window frames,
and every demo's command accepted by `fr3_teleop`'s parser."""

from __future__ import annotations

import numpy as np
import pytest
from fr3_haptic import demos
from fr3_haptic.games import COUNTDOWN_S, FORCE_TARGET, LANDING, LEAD_S, Game, GameConfig, Referee, WindowConfig, draw
from fr3_haptic.teleop import build_parser


def test_force_target_timeline_one_round_per_target():
    g = Game(GameConfig(FORCE_TARGET, targets_n=(5.0, 10.0), press_s=8.0, rest_s=4.0))
    assert [r["target_n"] for r in g.rounds] == [5.0, 10.0]
    assert g.rounds[0]["t_start"] == LEAD_S
    assert g.rounds[1]["t_start"] == pytest.approx(LEAD_S + 12.0)
    assert g.duration_s == pytest.approx(LEAD_S + 24.0)
    assert g.round_at(0.0) is None and g.round_at(g.duration_s) is None
    assert g.round_at(LEAD_S + 13.0)[0] == 1


def test_landing_timeline_has_a_countdown():
    g = Game(GameConfig(LANDING, rounds=3, go_s=5.0, rest_s=4.0))
    r = g.rounds[0]
    assert r["t_go"] - r["t_start"] == COUNTDOWN_S
    assert r["t_end"] - r["t_go"] == 5.0
    assert len(g.rounds) == 3


def test_bad_config_raises():
    with pytest.raises(ValueError):
        GameConfig("darts")
    with pytest.raises(ValueError):
        GameConfig(FORCE_TARGET, targets_n=(1.0,), tol_n=2.0)  # the band reaches 0 N


def test_from_args_rebuilds_the_game_of_a_run():
    args = build_parser().parse_args(["--game", "force-target", "--game-targets-n", "4,8", "--game-hold-s", "1.5"])
    g = Game.from_args(args)
    assert g.cfg.targets_n == (4.0, 8.0) and g.cfg.hold_s == 1.5
    meta_args = vars(args)  # as stored in the run's metadata
    assert Game.from_args(meta_args).rounds == g.rounds
    assert Game.from_args(vars(build_parser().parse_args([]))) is None


def run_referee(game: Game, force_of_t, dt: float = 0.01) -> Referee:
    ref = Referee(game)
    for t in np.arange(0.0, game.duration_s, dt):
        ref.update(float(t), force_of_t(t))
    return ref


def test_force_target_round_done_after_a_continuous_hold():
    g = Game(GameConfig(FORCE_TARGET, targets_n=(10.0,), tol_n=2.0, hold_s=2.0, press_s=8.0))
    t_go = g.rounds[0]["t_go"]
    ref = run_referee(g, lambda t: 10.5 if t >= t_go + 1.0 else 0.0)
    assert ref.done_at[0] == pytest.approx(t_go + 3.0, abs=0.02)


def test_force_target_leaving_the_band_restarts_the_hold():
    g = Game(GameConfig(FORCE_TARGET, targets_n=(10.0,), tol_n=2.0, hold_s=2.0, press_s=8.0))
    t_go = g.rounds[0]["t_go"]

    def force(t):  # 1.5 s in the band, an overshoot, then 2 s in the band
        s = t - t_go
        return 10.0 if 0 <= s < 1.5 else 20.0 if 1.5 <= s < 2.0 else 10.0 if 2.0 <= s < 8.0 else 0.0

    ref = run_referee(g, force)
    assert ref.done_at[0] == pytest.approx(t_go + 4.0, abs=0.02)


def test_force_target_never_in_band_is_not_done():
    g = Game(GameConfig(FORCE_TARGET, targets_n=(10.0,), press_s=3.0))
    assert run_referee(g, lambda t: 30.0).done_at == {}


def test_landing_touch_counts_only_after_go():
    g = Game(GameConfig(LANDING, rounds=2, go_s=3.0, touch_n=3.0))
    r0, r1 = g.rounds
    # pushing before GO in round 0 is ignored; the touch is at GO + 0.8 s
    ref = run_referee(g, lambda t: 5.0 if (r0["t_start"] + 1 <= t < r0["t_go"] or t >= r0["t_go"] + 0.8) and t < r1["t_start"] else 0.0)
    assert ref.touch_at[0] == pytest.approx(0.8, abs=0.02)
    assert 1 not in ref.touch_at


@pytest.mark.parametrize("game", [FORCE_TARGET, LANDING])
def test_draw_every_phase(game):
    g = Game(GameConfig(game))
    ref = Referee(g)
    w = WindowConfig()
    for t in (0.0, 1.0, *(r[k] + 0.1 for r in g.rounds for k in ("t_start", "t_go", "t_end")), g.duration_s + 1):
        ref.update(t, 9.0)
        img = draw(g, ref, w, t, True, 9.0, "test")
        assert img.shape == (w.height, w.width, 3)
    assert draw(g, ref, w, 0.0, False, float("nan"), "test").shape == (w.height, w.width, 3)


@pytest.mark.parametrize("name", sorted(demos.DEMOS))
@pytest.mark.parametrize("method", demos.METHODS)
@pytest.mark.parametrize("rtt", demos.RTTS)
def test_every_demo_command_parses(name, method, rtt):
    demo = demos.DEMOS[name]
    argv = demos.teleop_argv(demo, demo.resolve(), method, rtt, user="tester", save=True)
    assert argv[0] == "fr3_teleop"
    args = build_parser().parse_args(argv[3:])  # without the program and --conf
    assert args.method == method and args.operator == "tester" and args.save
    assert args.output_dir.endswith(f"{name}/tester")
    game = Game.from_args(args)
    if game is not None:
        assert args.seconds >= game.duration_s
        assert args.interface_min[2] < demos.SURFACE  # a floor under the table bounds the push
    if method == "proxy-fixed-mass":
        assert args.proxy_mass == demos.M4_MASS


def test_resolve_parses_overrides_and_rejects_unknown():
    demo = demos.DEMOS[FORCE_TARGET]
    p = demo.resolve({"targets_n": "3, 6,9", "tol_n": "1.5"})
    assert p["targets_n"] == "3,6,9" and p["tol_n"] == 1.5
    with pytest.raises(KeyError):
        demo.resolve({"nope": "1"})


def test_conditions_shuffle_is_seeded():
    a = demos.conditions(["zoh", "proxy-rim"], ["0", "850"], shuffle=True, seed=3)
    assert a == demos.conditions(["zoh", "proxy-rim"], ["0", "850"], shuffle=True, seed=3)
    assert sorted(a) == sorted(demos.conditions(["zoh", "proxy-rim"], ["0", "850"], shuffle=False))


def test_landing_hand_on_the_table_at_go_must_lift_first():
    g = Game(GameConfig(LANDING, rounds=1, go_s=3.0, touch_n=3.0))
    r = g.rounds[0]
    # on the table from before GO until GO + 0.5 s, lifted, back down at GO + 1.2 s
    ref = run_referee(g, lambda t: 0.0 if r["t_go"] + 0.5 <= t < r["t_go"] + 1.2 else 5.0)
    assert ref.touch_at[0] == pytest.approx(1.2, abs=0.02)
