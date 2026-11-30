"""Tests of the hole layouts (holes.py) and their use by the gripper demos."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from holes import FACE, LAYOUTS, TIP, layout_for  # noqa: E402


def test_layouts():
    old, new = LAYOUTS["gripper_29"], LAYOUTS["gripper_14"]
    assert old.bottom == frozenset(range(11, 20)) and old.face == frozenset(range(1, 11)) | frozenset(range(20, 30))
    assert new.bottom == frozenset() and new.face == frozenset(range(1, 15))
    assert [g.holes for g in new.groups] == [tuple(range(1, 8)), tuple(range(8, 15))]  # 7 per finger face
    assert new.terminal_aliases() == {"face": (4, 11)}  # No fingertip holes: no "bottom"
    assert old.terminal_aliases() == {"face": (6, 25), "bottom": (15,)}
    assert [color for _, _, color in new.plot_groups()] == ["#0072B2", "#E69F00"]


def test_layout_for():
    assert layout_for("auto", range(1, 15)) is LAYOUTS["gripper_14"]  # From the calibration's holes
    assert layout_for("auto", range(1, 30)) is LAYOUTS["gripper_29"]
    assert layout_for("gripper_29", range(1, 15)) is LAYOUTS["gripper_29"]  # Named: as asked
    other = layout_for("auto", range(1, 9))  # Unknown: one face group of every hole
    assert other.face == frozenset(range(1, 9)) and not other.bottom and other.groups[0].role == FACE
    with pytest.raises(ValueError, match="Unknown hole layout"):
        layout_for("gripper_99", range(1, 15))
    assert TIP in [g.role for g in LAYOUTS["gripper_29"].groups]


def test_main_demo_needs_fingertip_holes():
    demo = pytest.importorskip("wg_gripper_demo")
    pytest.importorskip("arm_client.robot")
    explorer = demo.CubeExplorer(None, None, None, layout=LAYOUTS["gripper_14"])
    with pytest.raises(RuntimeError, match="no fingertip holes"):
        explorer.run((), repetitions=1)


def test_blind_layout_setting(tmp_path):
    blind = pytest.importorskip("wg_gripper_demo_blind")
    path = tmp_path / "blind.yaml"
    path.write_text("layout: gripper_14\n")
    assert blind.load_blind_settings(path).layout == "gripper_14"
    assert blind.BlindSettings().layout == "auto"
