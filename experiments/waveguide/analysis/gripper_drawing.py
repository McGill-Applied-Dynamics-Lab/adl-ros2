"""The gripper seen from the camera, its holes coloured by their amplitude: the panel of the side-by-side videos.

Two fingers, their gap following the gripper width; on each finger's inner face its holes (`fingers`: base to tip),
placed by their position along the waveguide (`hole_cm`, from the calibration), coloured from white (0) through
orange to vermillion (`max_amplitude`), outlined dark when covered (above `threshold`). Fingertip holes, if any, are
a row under the fingers. Text lines on top, the colour scale at the bottom. Drawn with PIL; `render()` returns a BGR
image (OpenCV, the video writers).
"""

from pathlib import Path

import numpy as np

# The colour scale of replay_gripper.py (white, orange, vermillion; Okabe-Ito)
SCALE = ((0.0, (255, 255, 255)), (0.5, (230, 159, 0)), (1.0, (213, 94, 0)))
BACKGROUND, INK, MUTED, FINGER, COVERED = (255, 255, 255), (34, 34, 34), (107, 107, 107), (205, 205, 205), (40, 40, 40)


def amplitude_color(amplitude: float, max_amplitude: float) -> tuple:
    x = float(np.clip(amplitude / max_amplitude if max_amplitude > 0 else 0.0, 0.0, 1.0))
    for (x0, c0), (x1, c1) in zip(SCALE[:-1], SCALE[1:]):
        if x <= x1:
            f = (x - x0) / (x1 - x0)
            return tuple(int(round(a + f * (b - a))) for a, b in zip(c0, c1))
    return SCALE[-1][1]


def _font(size: int):
    from PIL import ImageFont

    try:
        import matplotlib

        path = Path(matplotlib.get_data_path()) / "fonts" / "ttf" / "DejaVuSans.ttf"
        return ImageFont.truetype(str(path), size)
    except (ImportError, OSError):
        return ImageFont.load_default()


class GripperPanel:
    """`render(amplitudes, width, lines)`: the panel (height x width, BGR uint8)."""

    def __init__(self, width: int, height: int, fingers, hole_cm: dict, threshold: float, max_amplitude: float,
                 tip: str = "down", open_width: float = 0.08, tip_holes=(), header_lines: int = 5):
        self.size, self.fingers, self.tip_holes = (int(width), int(height)), [tuple(f) for f in fingers], tuple(tip_holes)
        self.threshold, self.max_amplitude, self.open_width = threshold, max_amplitude, open_width
        self.tip, self.header_lines = tip, header_lines
        w, h = self.size
        self.font, self.small, self.title_font = _font(max(11, h // 42)), _font(max(9, h // 56)), _font(max(12, h // 34))
        line_h = int(max(12, h // 34) * 1.35)
        self.header = int(0.02 * h) + header_lines * line_h + int(0.02 * h)  # Text lines
        self.footer = int(0.11 * h)  # Colour scale
        tips_row = int(0.07 * h) if self.tip_holes else 0
        self.top, self.bottom = self.header + int(0.08 * h), h - self.footer - tips_row - int(0.04 * h)
        self.finger_w = max(18, int(0.13 * w))
        self.max_gap = int(0.42 * w)

        # Along each finger: s in [0, 1] from the base to the tip, by the holes' positions on the waveguide
        spans = []
        for holes in self.fingers:
            cm = [hole_cm.get(int(hh), float(k)) for k, hh in enumerate(holes)]
            spans.append(abs(cm[-1] - cm[0]) if len(cm) > 1 else 1.0)
        length = max(max(spans), 1e-6) * 1.3  # The finger is longer than its holes: room at both ends
        self.along = {}
        for holes in self.fingers:
            base = hole_cm.get(int(holes[0]), 0.0)
            for k, hole in enumerate(holes):
                d = abs(hole_cm.get(int(hole), base + k) - base)
                self.along[int(hole)] = (0.1 * length + d) / length
        spacing = min((abs(hole_cm.get(int(b), 1.0) - hole_cm.get(int(a), 0.0)) for f in self.fingers
                       for a, b in zip(f[:-1], f[1:])), default=1.0)
        self.radius = int(np.clip(0.42 * spacing / length * (self.bottom - self.top), 4, 0.42 * self.finger_w))
        self._static = self._draw_static()

    def _y(self, s: float) -> float:
        """Image row of the point s (0: finger base, 1: tip)."""
        s = s if self.tip == "down" else 1.0 - s
        return self.top + s * (self.bottom - self.top)

    def _draw_static(self):
        from PIL import Image, ImageDraw

        w, h = self.size
        image = Image.new("RGB", self.size, BACKGROUND)
        draw = ImageDraw.Draw(image)
        # Colour scale
        x0, x1, y0 = int(0.12 * w), int(0.88 * w), h - self.footer + int(0.2 * self.footer)
        bar_h = max(8, int(0.22 * self.footer))
        for x in range(x0, x1):
            draw.line([(x, y0), (x, y0 + bar_h)], fill=amplitude_color((x - x0) / (x1 - x0) * self.max_amplitude,
                                                                       self.max_amplitude))
        draw.rectangle([x0, y0, x1, y0 + bar_h], outline=MUTED)
        xt = x0 + (x1 - x0) * self.threshold / self.max_amplitude
        draw.line([(xt, y0 - 4), (xt, y0 + bar_h + 4)], fill=COVERED, width=2)
        for value, anchor in ((0.0, "lt"), (self.max_amplitude, "rt")):
            draw.text((x0 if value == 0 else x1, y0 + bar_h + 4), f"{value:g}", fill=MUTED, font=self.small, anchor=anchor)
        draw.text((xt, y0 + bar_h + 4), f"covered > {self.threshold:g}", fill=INK, font=self.small, anchor="mt")
        draw.text((w / 2, y0 - 6), "amplitude (1 = a calibration press)", fill=MUTED, font=self.small, anchor="mb")
        return image

    def finger_boxes(self, width_m: float | None) -> list:
        """[(x_left, x_right)] of the two fingers for the gripper width `width_m` (None: half open)."""
        w = self.size[0]
        frac = 0.5 if width_m is None or not np.isfinite(width_m) else float(np.clip(width_m / self.open_width, 0, 1))
        gap = int(2 * self.radius + 4 + frac * (self.max_gap - 2 * self.radius - 4))
        left_inner, right_inner = w // 2 - gap // 2, w // 2 + gap // 2
        return [(left_inner - self.finger_w, left_inner), (right_inner, right_inner + self.finger_w)]

    def hole_centers(self, width_m: float | None) -> dict:
        """{hole: (x, y)} of the face holes on the image, on the inner face of their finger."""
        boxes, centers = self.finger_boxes(width_m), {}
        for side, holes in enumerate(self.fingers):
            x = boxes[side][1] if side == 0 else boxes[side][0]
            for hole in holes:
                centers[int(hole)] = (x, self._y(self.along[int(hole)]))
        return centers

    def render(self, amplitudes: dict, width_m: float | None = None, lines=()) -> np.ndarray:
        """`amplitudes`: {hole: amplitude} (missing: 0); `lines`: text on top (the first one larger)."""
        from PIL import ImageDraw

        image = self._static.copy()
        draw = ImageDraw.Draw(image)
        w, h = self.size
        boxes = self.finger_boxes(width_m)
        y_base, y_tip = self._y(0.0), self._y(1.0)
        y_a, y_b = min(y_base, y_tip), max(y_base, y_tip)
        for x0, x1 in boxes:
            draw.rounded_rectangle([x0, y_a - 0.04 * (y_b - y_a), x1, y_b], radius=self.finger_w // 4, fill=FINGER)
        # The gripper body at the finger bases
        body_y = y_a - 0.04 * (y_b - y_a) if self.tip == "down" else y_b
        body_h = 0.06 * (y_b - y_a)
        draw.rectangle([boxes[0][0] - 6, body_y - body_h, boxes[1][1] + 6, body_y] if self.tip == "down"
                       else [boxes[0][0] - 6, body_y, boxes[1][1] + 6, body_y + body_h], fill=(170, 170, 170))
        centers = self.hole_centers(width_m)
        for side, holes in enumerate(self.fingers):
            for hole in holes:
                x, y = centers[int(hole)]
                self._hole(draw, x, y, amplitudes.get(int(hole), 0.0))
                label_x = boxes[side][0] - 6 if side == 0 else boxes[side][1] + 6
                draw.text((label_x, y), str(hole), fill=MUTED, font=self.small, anchor="rm" if side == 0 else "lm")
        if self.tip_holes:  # A row under the fingers
            n, y = len(self.tip_holes), (y_b if self.tip == "down" else y_a) + (1 if self.tip == "down" else -1) * 0.05 * h
            for k, hole in enumerate(self.tip_holes):
                x = boxes[0][0] + (k + 0.5) / n * (boxes[1][1] - boxes[0][0])
                self._hole(draw, x, y, amplitudes.get(int(hole), 0.0))
                draw.text((x, y + self.radius + 2), str(hole), fill=MUTED, font=self.small, anchor="mt")
        y = int(0.02 * h)
        line_h = (self.header - int(0.04 * h)) // max(1, self.header_lines)
        for k, line in enumerate(lines[: self.header_lines]):
            draw.text((int(0.04 * w), y), line, fill=INK if k < 3 else MUTED, font=self.title_font if k == 0 else self.font)
            y += line_h
        return np.asarray(image)[..., ::-1].copy()

    def _hole(self, draw, x, y, amplitude):
        r = self.radius
        covered = amplitude > self.threshold
        draw.ellipse([x - r, y - r, x + r, y + r], fill=amplitude_color(amplitude, self.max_amplitude),
                     outline=COVERED if covered else MUTED, width=3 if covered else 1)
