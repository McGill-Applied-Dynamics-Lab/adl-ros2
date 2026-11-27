"""Offline scores of the visitor games (`game_scores.py`), on synthetic runs with a known delay."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest
from fr3_haptic import game_scores as gs
from fr3_haptic.games import FORCE_TARGET, LANDING, Game, GameConfig

DT = 0.002


def run_of(game: Game, felt, table, lag: float, method: str = "proxy-rim") -> dict:
    """A run: the felt force on the haptic clock, the robot's table force on the robot's clock,
    each haptic tick's action reaching the robot ``lag`` later."""
    t = np.arange(0.0, game.duration_s, DT)
    rt = np.arange(0.0, game.duration_s + lag + 1.0, DT)
    args = {"operator": "alice", "game": game.cfg.game, "method": method, "feedback_delay_ms": 1e3 * lag,
            "command_delay_ms": 1e3 * lag, "contact_surface": 0.083}
    return {"meta": {"args": args}, "game": game, "dir": Path("run_x"), "surface": 0.083, "t": t,
            "felt": np.array([felt(x) for x in t]), "t_apply": t + lag, "robot_t": rt,
            "table": np.array([table(x) for x in rt]), "robot_z": np.full(len(rt), 0.083),
            "robot_vz": np.full(len(rt), -0.1)}


def ft_game() -> Game:
    return Game(GameConfig(FORCE_TARGET, targets_n=(10.0,), tol_n=2.0, hold_s=2.0, press_s=8.0, rest_s=2.0))


@pytest.mark.parametrize("lag", [0.0, 0.425])
def test_force_target_robot_follows_the_felt_force(lag):
    g = ft_game()
    go = g.rounds[0]["t_go"]
    on = lambda a, b: (lambda x: 10.0 if a <= x < b else 0.0)  # noqa: E731
    row = gs.force_target(run_of(g, on(go + 1, go + 5), on(go + 1 + lag, go + 5 + lag), lag))[0]
    assert row["felt_done"] and row["felt_done_s"] == pytest.approx(3.0, abs=0.01)
    assert row["robot_err_at_felt_hold_N"] == pytest.approx(0.0, abs=0.05)
    assert row["robot_held"] and row["robot_overshoot_N"] == 0.0
    assert row["robot_to_band_s"] == pytest.approx(1.0, abs=0.01)  # on the action's clock: the delay is out


def test_force_target_the_robot_pushed_harder_than_felt():
    g = ft_game()
    go, lag = g.rounds[0]["t_go"], 1.3
    felt = lambda x: 10.0 if go + 1 <= x < go + 5 else 0.0  # noqa: E731
    table = lambda x: 15.0 if go + 1 + lag <= x < go + 5 + lag else 0.0  # noqa: E731
    row = gs.force_target(run_of(g, felt, table, lag, method="zoh"))[0]
    assert row["felt_done"]
    assert row["robot_at_felt_hold_N"] == pytest.approx(15.0, abs=0.05)
    assert row["robot_err_at_felt_hold_N"] == pytest.approx(5.0, abs=0.05)
    assert not row["robot_held"] and row["robot_overshoot_N"] == pytest.approx(3.0)


def landing_game() -> Game:
    return Game(GameConfig(LANDING, rounds=1, go_s=4.0, touch_n=3.0, rest_s=2.0))


def landing_table(go: float, lag: float, t_touch: float, peak: float, on_at_go: bool = False):
    def table(x):
        s = x - (go + lag)  # on the robot's clock, from when GO's actions reach it
        if on_at_go and s < 0.3:
            return 5.0  # resting on the table, lifts at 0.3 s
        if s < t_touch:
            return 0.0
        return peak if s < t_touch + 0.1 else 8.0  # the impact, then a hold
    return table


@pytest.mark.parametrize("lag", [0.0, 1.3])
def test_landing_time_and_peak(lag):
    g = landing_game()
    go = g.rounds[0]["t_go"]
    felt = lambda x: 8.0 if x >= go + 0.7 else 0.0  # noqa: E731
    row = gs.landing(run_of(g, felt, landing_table(go, lag, 0.7, 12.0), lag), gentle_n=15.0)[0]
    assert row["felt_touch_s"] == pytest.approx(0.7, abs=0.01)
    assert row["robot_contact_s"] == pytest.approx(0.7 + lag, abs=0.01)  # GO → the robot touches
    assert row["robot_contact_after_action_s"] == pytest.approx(0.7, abs=0.01)
    assert row["command_delay_s"] == pytest.approx(lag)
    assert row["robot_peak_N"] == pytest.approx(12.0) and row["gentle"]
    assert not row["robot_on_table_at_go"]
    assert not gs.landing(run_of(g, felt, landing_table(go, lag, 0.7, 12.0), lag), gentle_n=10.0)[0]["gentle"]


def test_landing_resting_on_the_table_at_go_needs_a_new_contact():
    g = landing_game()
    go = g.rounds[0]["t_go"]
    row = gs.landing(run_of(g, lambda x: 0.0, landing_table(go, 0.0, 1.0, 20.0, on_at_go=True), 0.0))[0]
    assert row["robot_on_table_at_go"]
    assert row["robot_contact_s"] == pytest.approx(1.0, abs=0.01)  # the new contact, not the one at GO
    assert row["robot_peak_N"] == pytest.approx(20.0) and not row["gentle"]


def test_score_run_and_summary_table():
    g = ft_game()
    go = g.rounds[0]["t_go"]
    on = lambda x: 10.0 if go + 1 <= x < go + 5 else 0.0  # noqa: E731
    rounds, summary = gs.score_run(run_of(g, on, on, 0.0))
    assert rounds[0]["user"] == "alice" and rounds[0]["rtt"] == "0" and rounds[0]["method"] == "proxy-rim"
    assert summary["robot_held"] == 1 and summary["felt_done"] == 1
    lg = landing_game()
    lgo = lg.rounds[0]["t_go"]
    _, s2 = gs.score_run(run_of(lg, lambda x: 0.0, landing_table(lgo, 0.0, 0.5, 9.0), 0.0, method="zoh"))
    t = gs.table([summary, s2])
    assert set(t.demo) == {FORCE_TARGET, LANDING}
    assert t.loc[t.demo == LANDING, "gentle"].item() == 1


def test_conditions_from_the_run_args():
    assert gs.conditions({"args": {"operator": "bob", "game": "landing", "method": "zoh", "feedback_delay_ms": 425,
                                   "command_delay_ms": 425}})["rtt"] == "850"
    assert gs.conditions({"args": {"delay_trace": "5g", "method": "zoh"}})["rtt"] == "5g"


def test_apply_times_first_target_of_each_tick():
    # ticks 0, 0, 2 published at 1.0, 1.1, 1.5: tick 1's action reaches the robot with tick 2's target
    out = gs.apply_times(np.array([0, 0, 2, -1]), np.array([1.0, 1.1, 1.5, 1.6]), 4)
    assert out[:3].tolist() == [1.0, 1.5, 1.5] and np.isnan(out[3])
