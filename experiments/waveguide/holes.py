"""Where the waveguide's holes are on the gripper: which holes are on the fingers' inner faces, which on the
fingertips. Used by the gripper demos (contacts, the surface search), their live plot and replay_gripper.py.

`layout_for(name, hole_ids)`: the layout called `name` (`LAYOUTS`), or with "auto" the one whose holes are those of
the calibration (`hole_ids`), else one group of every hole, all on a face. Add a layout to `LAYOUTS` for a new
waveguide. Nothing here imports ROS.
"""

from dataclasses import dataclass

FACE, TIP = "face", "tip"
COLORS = ("#0072B2", "#E69F00", "#CC79A7", "#009E73", "#56B4E9", "#D55E00")  # Okabe-Ito, one per group


@dataclass(frozen=True)
class HoleGroup:
    name: str  # Shown on the plots
    holes: tuple[int, ...]
    role: str  # FACE (a finger's inner face: the grasp contacts) or TIP (the fingertips: the surface contact)


@dataclass(frozen=True)
class HoleLayout:
    name: str
    groups: tuple[HoleGroup, ...]

    @property
    def holes(self) -> frozenset[int]:
        return frozenset(h for g in self.groups for h in g.holes)

    @property
    def face(self) -> frozenset[int]:
        """The holes on the fingers' inner faces."""
        return frozenset(h for g in self.groups if g.role == FACE for h in g.holes)

    @property
    def bottom(self) -> frozenset[int]:
        """The holes on the fingertips (empty: none)."""
        return frozenset(h for g in self.groups if g.role == TIP for h in g.holes)

    def plot_groups(self) -> list[tuple[str, tuple[int, ...], str]]:
        """(name, holes, colour) of each group, for the plots."""
        return [(g.name, g.holes, COLORS[k % len(COLORS)]) for k, g in enumerate(self.groups)]

    def terminal_aliases(self) -> dict[str, tuple[int, ...]]:
        """Names for the contacts typed with --input terminal: "face" (the middle hole of each face group) and
        "bottom" (a fingertip hole), when the layout has them."""
        aliases = {}
        faces = [g.holes[len(g.holes) // 2] for g in self.groups if g.role == FACE]
        if faces:
            aliases["face"] = tuple(faces)
        tips = [g.holes for g in self.groups if g.role == TIP]
        if tips:
            aliases["bottom"] = (tips[0][len(tips[0]) // 2],)
        return aliases

    def as_dict(self) -> dict:
        return {"name": self.name, "groups": [{"name": g.name, "holes": list(g.holes), "role": g.role} for g in self.groups]}


def _range(first: int, last: int) -> tuple[int, ...]:
    return tuple(range(first, last + 1))


LAYOUTS = {
    # The first gripper waveguide: one face, across the fingertips, the other face
    "gripper_29": HoleLayout("gripper_29", (
        HoleGroup("finger face (1-10)", _range(1, 10), FACE),
        HoleGroup("fingertips (11-19)", _range(11, 19), TIP),
        HoleGroup("finger face (20-29)", _range(20, 29), FACE),
    )),
    # 7 holes per finger face, none on the fingertips (2026-11-30)
    "gripper_14": HoleLayout("gripper_14", (
        HoleGroup("finger face (1-7)", _range(1, 7), FACE),
        HoleGroup("finger face (8-14)", _range(8, 14), FACE),
    )),
}


def layout_for(name: str, hole_ids) -> HoleLayout:
    """The layout `name`, or for "auto" the layout with exactly the calibration's holes (`hole_ids`), else one face
    group of every hole. ValueError for an unknown name."""
    hole_ids = tuple(int(h) for h in hole_ids)
    if name != "auto":
        if name not in LAYOUTS:
            raise ValueError(f"Unknown hole layout {name!r}: one of {sorted(LAYOUTS)} or auto")
        return LAYOUTS[name]
    for layout in LAYOUTS.values():
        if layout.holes == frozenset(hole_ids):
            return layout
    return HoleLayout(f"{len(hole_ids)} holes", (HoleGroup(f"holes {min(hole_ids)}-{max(hole_ids)}", hole_ids, FACE),))
