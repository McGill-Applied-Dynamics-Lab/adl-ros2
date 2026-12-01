"""The waveguide on the finger pad, its holes coloured by their amplitude: the panel of the grasp videos.

The same scheme as the paper figure (WAVEGUIDE_HOLES_PROJECT paper_analysis/05_gripper_demo.ipynb, `draw_waveguide`):
the U-shaped waveguide (one leg down each side of the pad, the arc around the fingertip), its holes on a uniform
grid, coloured with the paper's sequential map (`cmap_by`, 0 to `max_amplitude`), outlined black when reported
(above `threshold`), the hole numbers at the ends of the legs; a colour bar ("Amplitude") on the right. Same font:
Computer Modern (matplotlib's cmr10 and its cm math, so no LaTeX is needed for each frame) and the paper's tick
style (styles/purelinestyle.mplstyle).

Optional (`trace`): under it, the amplitude of the grasp's holes over time, as the figure's panel (b) (the holes
reported while held, the threshold dashed, the closing / holding / opening shaded), drawn up to the frame's time
(a cursor there); the axes are those of the whole grasp.

`GripperPanel(...).render(amplitudes, lines, t)` returns a BGR image (OpenCV, the video writers). Only the holes and
the text change from one frame to the next: the rest is drawn once (matplotlib blitting).
"""

from dataclasses import dataclass, field

import numpy as np

# The paper's sequential colour map (styles/plot_template.ipynb, cmap_by)
CMAP_BY = ['#FEFBE9', '#FCF7D5', '#F5F3C1', '#EAF0B5', '#DDECBF', '#D0E7CA', '#C2E3D2', '#B5DDD8', '#A8D8DC',
           '#9BD2E1', '#8DCBE4', '#81C4E7', '#7BBCE7', '#7EB2E4', '#88A5DD', '#9398D2', '#9B8AC4', '#9D7DB2',
           '#9A709E', '#906388', '#805770', '#684957', '#46353A']
# The paper's style (purelinestyle.mplstyle) without LaTeX: Computer Modern from matplotlib's own fonts
STYLE = {
    "font.family": "serif", "font.serif": ["cmr10"], "mathtext.fontset": "cm", "axes.unicode_minus": False,
    "axes.formatter.use_mathtext": True, "font.size": 8,
    "axes.linewidth": 0.5, "xtick.direction": "in", "xtick.major.size": 3, "xtick.major.width": 0.5,
    "xtick.minor.size": 1.5, "xtick.minor.width": 0.5, "xtick.minor.visible": True, "xtick.top": True,
    "ytick.direction": "in", "ytick.major.size": 3,
    "ytick.major.width": 0.5, "ytick.minor.size": 1.5, "ytick.minor.width": 0.5, "ytick.minor.visible": True,
    "ytick.right": True, "legend.frameon": False,
}
TUBE, LABEL, UNREPORTED = "0.78", "0.35", "0.6"
LEG_GAP = 3.4  # Distance between the legs, in hole spacings (as the figure's cells)
X_LIM = (-0.65, 1.65)  # The legs at x = 0 and 1, room for the hole numbers
LINE_H = 0.042  # Height of a text line [fraction of the panel]
PHASE_SHADES = {"Closing": "0.95", "Holding": "0.80", "Opening": "0.89"}  # As the figure's panel (b)
TRACE_COLOR_RANGE = (0.5, 1.0)  # Part of cmap_by the trace lines are drawn from (the strongest hole lightest)
DESIGN_HEIGHT_IN = 4.0  # The panel is laid out at this height [in]: the fonts (pt) scale with the video's height


def amplitude_cmap():
    from matplotlib.colors import LinearSegmentedColormap

    return LinearSegmentedColormap.from_list("cmap_by", CMAP_BY)


def amplitude_color(amplitude: float, max_amplitude: float) -> tuple:
    """RGB (0-255) of an amplitude on the colour scale."""
    rgba = amplitude_cmap()(float(np.clip(amplitude / max_amplitude if max_amplitude > 0 else 0.0, 0.0, 1.0)))
    return tuple(int(round(255 * c)) for c in rgba[:3])


def hole_positions(legs, tip_holes=()) -> dict:
    """{hole: (x, y)} on the schematic: the first leg at x = 0, the second at x = 1, from the base (top) to the tip
    (y = 0), one unit apart; fingertip holes, if any, along the arc between the legs (under y = 0)."""
    positions = {}
    for x, leg in zip((0.0, 1.0), legs):
        for k, hole in enumerate(leg):
            positions[int(hole)] = (x, float(len(leg) - 1 - k))
    angles = np.linspace(np.pi, 2 * np.pi, len(tip_holes) + 2)[1:-1]
    for hole, a in zip(tip_holes, angles):
        positions[int(hole)] = (0.5 + 0.5 * np.cos(a), 0.6 * np.sin(a))
    return positions


@dataclass
class Trace:
    """The amplitudes of a grasp over time, for the trace under the drawing (as the figure's panel (b))."""

    t: np.ndarray  # (n,) time [s] (from the start of the grasp)
    series: list  # [(hole, (n,) amplitudes)], the strongest hole first
    spans: list = field(default_factory=list)  # [(start, end, "Closing" / "Holding" / "Opening")] [s]


class GripperPanel:
    """`render(amplitudes, lines, t)`: the panel, `height` x `width` px, BGR uint8."""

    def __init__(self, width: int, height: int, legs, threshold: float, max_amplitude: float, tip: str = "down",
                 tip_holes=(), labels: str = "ends", header_lines: int = 1, trace: Trace | None = None):
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.cm import ScalarMappable
        from matplotlib.colors import Normalize
        from matplotlib.lines import Line2D

        self.size, self.legs = (int(width), int(height)), [tuple(int(h) for h in leg) for leg in legs]
        self.threshold, self.max_amplitude, self.cmap = threshold, max_amplitude, amplitude_cmap()
        self.positions = hole_positions(self.legs, tip_holes)
        self.holes = list(self.positions)
        dpi = height / DESIGN_HEIGHT_IN
        with plt.rc_context(STYLE):
            self.fig = plt.figure(figsize=(width / dpi, height / dpi), dpi=dpi, facecolor="white")
            top = 1.0 - 0.03 - LINE_H * header_lines - 0.03  # Under the text lines
            bottom = 0.40 if trace is not None else 0.08  # Over the legend (and the trace)
            n = max(len(leg) for leg in self.legs)
            # The axes: the legs at x = 0 and 1 (LEG_GAP hole spacings apart), y from -0.9 to n - 0.1; as large as
            # the height or the width (70%, the colour bar on the right) allows
            span_x = X_LIM[1] - X_LIM[0]
            unit_y = min((top - bottom) * height / (n + 0.8), 0.70 * width / (span_x * LEG_GAP))  # Hole spacing [px]
            ax_w, ax_h = span_x * LEG_GAP * unit_y / width, (n + 0.8) * unit_y / height
            ax_bottom = bottom + (top - bottom - ax_h) / 2
            ax = self.fig.add_axes((0.38 - ax_w / 2, ax_bottom, ax_w, ax_h))
            ax.set_xlim(*X_LIM)
            ax.set_ylim(-0.9, n - 1 + 0.9)
            ax.axis("off")
            if tip == "up":
                ax.invert_yaxis()
            unit_pt = unit_y * 72 / dpi  # The hole spacing [pt]
            hole_d = 0.73 * unit_pt  # Hole diameter [pt]: as the figure (s = 22: 4.7 pt holes, 6.4 pt apart)
            self.lw_reported, self.lw_other = 0.28 * hole_d, 0.085 * hole_d
            tube = dict(color=TUBE, lw=0.62 * hole_d, solid_capstyle="round", zorder=0)
            for x in (0.0, 1.0):
                ax.plot([x, x], [n - 1 + 0.6, 0], **tube)
            arc = np.linspace(np.pi, 2 * np.pi, 40)
            ax.plot(0.5 + 0.5 * np.cos(arc), 0.6 * np.sin(arc), **tube)
            xy = np.array([self.positions[h] for h in self.holes])
            self.scatter = ax.scatter(xy[:, 0], xy[:, 1], s=hole_d ** 2, color=self.cmap(0.0),
                                      edgecolors=UNREPORTED, linewidths=self.lw_other, zorder=2, animated=True)
            ends = [leg[0] for leg in self.legs] + [leg[-1] for leg in self.legs]
            for hole in self.holes if labels == "all" else ends:
                if hole not in self.positions:
                    continue
                x, y = self.positions[hole]
                left = x < 0.5
                ax.text(x + (-0.2 if left else 0.2), y, str(hole), ha="right" if left else "left", va="center",
                        color=LABEL, fontsize=7.5)
            cax = self.fig.add_axes((0.80, ax_bottom + 0.25 * ax_h, 0.035, 0.6 * ax_h))
            # Under the colour bar: out of the way of the drawing and the trace
            self.fig.legend(handles=[Line2D([], [], ls="none", marker="o", mfc=self.cmap(0.6), mec="k", mew=1.3, ms=5,
                                            label=f"Reported (${'>'}\\,{threshold:g}$)")],
                            loc="upper center", bbox_to_anchor=(0.79, ax_bottom + 0.2 * ax_h), fontsize=7.5,
                            handletextpad=0.3, borderaxespad=0)
            bar = self.fig.colorbar(ScalarMappable(Normalize(0, max_amplitude), self.cmap), cax=cax, label="Amplitude")
            bar.set_ticks(np.linspace(0, max_amplitude, 6))  # As the figure: 0.0, 0.2, ... 1.0
            bar.ax.yaxis.set_major_formatter("{x:.1f}")
            self.texts = [
                self.fig.text(0.05, 1.0 - 0.03 - LINE_H * k, "", ha="left", va="top", animated=True,
                              fontsize=(9.5 if header_lines == 1 else 8.5) if k == 0 else 7.5,
                              color="black" if k < header_lines - 1 or header_lines == 1 else LABEL)
                for k in range(header_lines)
            ]
            self.ax, self.cursor, self.ax_trace = ax, None, None
            if trace is not None:
                self._draw_trace(trace)
            self.fig.canvas.draw()
            self._background = self.fig.canvas.copy_from_bbox(self.fig.bbox)

    def _draw_trace(self, trace: Trace) -> None:
        from matplotlib.lines import Line2D
        from matplotlib.patches import Patch
        from matplotlib.ticker import MaxNLocator

        ax = self.fig.add_axes((0.15, 0.085, 0.80, 0.215))
        for a, b, name in trace.spans:
            ax.axvspan(a, b, color=PHASE_SHADES.get(name, "0.9"), lw=0, zorder=0)
        colors = self.cmap(np.linspace(*TRACE_COLOR_RANGE, max(len(trace.series), 1)))
        self._trace = trace
        self.trace_lines = [ax.plot([], [], color=color, lw=1.2, zorder=2, animated=True)[0]  # Drawn up to the cursor
                            for (_, values), color in zip(trace.series, colors)]
        ax.axhline(self.threshold, color="k", lw=0.8, ls="--", zorder=3)
        ax.set_xlim(trace.t[0], trace.t[-1])
        top = max([self.threshold * 1.5] + [float(np.nanmax(v)) * 1.1 for _, v in trace.series if len(v)])
        ax.set_ylim(0, top)
        ax.yaxis.set_major_locator(MaxNLocator(nbins=4, steps=[1, 2, 5, 10]))  # 0.1, 0.2, 0.5: exact with .1f
        ax.yaxis.set_major_formatter("{x:.1f}")
        ax.tick_params(axis="x", which="both", direction="in", top=True)
        ax.minorticks_on()
        ax.set_xlabel("Time (s)", labelpad=1)
        ax.set_ylabel("Amplitude")
        handles = [Line2D([], [], color=c, lw=1.2, label=f"Hole {h}") for (h, _), c in zip(trace.series, colors)]
        handles += [Patch(color=PHASE_SHADES[name], label=name) for name in PHASE_SHADES
                    if any(s[2] == name for s in trace.spans)]
        ax.legend(handles=handles, loc="lower left", bbox_to_anchor=(0.0, 1.01), ncol=min(len(handles), 4),
                  fontsize=6.5, handlelength=1.4, columnspacing=0.9, handletextpad=0.4, borderaxespad=0.1)
        self.cursor = ax.axvline(trace.t[0], color="k", lw=1.0, zorder=4, animated=True)
        self.ax_trace = ax

    def render(self, amplitudes: dict, lines=(), t: float | None = None) -> np.ndarray:
        """`amplitudes`: {hole: amplitude} (missing: 0); `lines`: the text on top (the first one the title, the last
        of `header_lines` greyed if more than one); `t`: the trace's cursor [s, its time axis]."""
        a = np.array([float(amplitudes.get(h, 0.0)) for h in self.holes])
        reported = a > self.threshold
        self.scatter.set_facecolors(self.cmap(np.clip(a / self.max_amplitude, 0.0, 1.0)))
        self.scatter.set_edgecolors(["k" if r else UNREPORTED for r in reported])
        self.scatter.set_linewidths([self.lw_reported if r else self.lw_other for r in reported])
        for text, line in zip(self.texts, list(lines) + [""] * len(self.texts)):
            text.set_text(line)
        canvas = self.fig.canvas
        canvas.restore_region(self._background)
        self.ax.draw_artist(self.scatter)
        for text in self.texts:
            self.fig.draw_artist(text)
        if self.cursor is not None:
            trace = self._trace
            k = len(trace.t) if t is None else int(np.searchsorted(trace.t, t, side="right"))
            for line, (_, values) in zip(self.trace_lines, trace.series):
                line.set_data(trace.t[:k], values[:k])
                self.ax_trace.draw_artist(line)
            if t is not None:
                self.cursor.set_xdata([t, t])
                self.ax_trace.draw_artist(self.cursor)
        image = np.asarray(canvas.buffer_rgba())[..., :3]
        return np.ascontiguousarray(image[..., ::-1])

    def hole_centers(self) -> dict:
        """{hole: (x, y)} of the holes in the image [px from the top left]."""
        h = self.size[1]
        return {hole: (x, h - y) for hole, (x, y) in
                zip(self.holes, self.ax.transData.transform([self.positions[k] for k in self.holes]))}

    def close(self) -> None:
        import matplotlib.pyplot as plt

        plt.close(self.fig)
