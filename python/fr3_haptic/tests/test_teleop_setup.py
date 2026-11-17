"""`fr3_teleop` setup: what is checked before the robot moves, and what a failed setup undoes."""

from __future__ import annotations

import gc

import pytest
from fr3_haptic import teleop
from fr3_haptic.teleop import _SetupUndo


def test_undo_runs_first_steps_then_the_rest_newest_first():
    order = []
    undo = _SetupUndo()
    undo.add(lambda: order.append("robot.shutdown"))
    undo.add(lambda: order.append("plant.close"))
    undo.add(lambda: order.append("freeze"), first=True)
    undo.add(lambda: order.append("live.stop"))
    undo.run()
    assert order == ["freeze", "live.stop", "plant.close", "robot.shutdown"]

    undo.run()  # nothing left
    assert len(order) == 4


def test_undo_keeps_going_after_a_step_raises(capsys):
    order = []
    undo = _SetupUndo()
    undo.add(lambda: order.append("robot.shutdown"))

    def broken():
        raise RuntimeError("ROS context is gone")

    undo.add(broken, first=True)
    undo.run()
    assert order == ["robot.shutdown"]
    assert "ROS context is gone" in capsys.readouterr().out


def test_undo_clear_hands_the_cleanup_over():
    order = []
    undo = _SetupUndo()
    undo.add(lambda: order.append("x"), first=True)
    undo.add(lambda: order.append("y"))
    undo.clear()
    undo.run()
    assert order == []


def test_guide_without_contact_surface_exits_before_the_robot_is_created(monkeypatch):
    def no_robot(*args, **kwargs):
        raise AssertionError("the robot was created before the arguments were checked")

    monkeypatch.setattr(teleop, "Robot", no_robot)
    monkeypatch.setattr(teleop.rclpy, "init", no_robot)
    with pytest.raises(SystemExit, match="--guide needs --contact-surface"):
        teleop.main(["--guide", "tap,hold"])


class _FakeRobot:
    """Just enough of `Robot` to reach the controller switch."""

    def __init__(self, events: list[str]) -> None:
        self.events = events
        self.node = object()
        self.controller_switcher_client = self

    def wait_until_ready(self) -> None:
        pass

    def set_target_streaming(self, enabled: bool) -> None:
        pass

    def switch_controller(self, name: str) -> None:
        self.events.append("switch_controller")

    def shutdown(self) -> None:
        self.events.append("robot.shutdown")


class _FakePlant:
    def __init__(self, events: list[str]) -> None:
        self.events = events

    def close(self) -> None:
        self.events.append("plant.close")


class _FakeBox:
    def __init__(self, events: list[str]) -> None:
        self.events = events

    def close(self) -> None:
        self.events.append("box.close")

    def unlink(self) -> None:
        self.events.append("box.unlink")


def test_a_failure_after_the_controller_switch_releases_the_setup(monkeypatch):
    events: list[str] = []

    class _BrokenParameters:
        def __init__(self, *args, **kwargs) -> None:
            raise RuntimeError("controller parameters unreachable")

    monkeypatch.setattr(teleop.rclpy, "ok", lambda: True)
    monkeypatch.setattr(teleop, "Robot", lambda **kwargs: _FakeRobot(events))
    monkeypatch.setattr(teleop, "PlantMailbox", lambda dim: _FakeBox(events))
    monkeypatch.setattr(teleop, "FR3Plant", lambda *args, **kwargs: _FakePlant(events))
    monkeypatch.setattr(teleop, "ParametersClient", _BrokenParameters)

    assert gc.isenabled()
    with pytest.raises(RuntimeError, match="controller parameters unreachable"):
        teleop.main([])

    assert gc.isenabled()  # the run turns the collector off; a failed setup turns it back on
    # newest first: the plant, then the shared memory, then the ROS side
    assert events == ["switch_controller", "plant.close", "box.close", "box.unlink", "robot.shutdown"]
