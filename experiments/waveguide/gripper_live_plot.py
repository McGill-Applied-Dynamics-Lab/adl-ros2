"""Live plot of the gripper demo (`wg_gripper_demo.py --live-plot`): the hole amplitudes while it runs.

Made from the Teensy's nonneg maps (`touch.PywgTouchSource`; with `--input terminal`, the typed holes at 1). Panels
(look: `sensor.PlotStyle`):
1. Status: what the demo does (its last message), the gripper width and the end-effector height
2. Amplitudes: one bar per hole (1 = a calibration press), in the color of its group (`GROUPS`: the two finger faces
   and the fingertips), vermillion above the threshold (dashed line)
3. History: every hole's amplitude over the last `history_s` (newest on the right)
4. Camera (`camera`, a camera.D435Recorder): its live frames, on the right

Without a touch source (`touch` None, e.g. the blind demo's --no-sensor) only the status and the camera are shown.

Qt runs in the main thread, the demo in another (`wg_gripper_demo.run_with_live_plot`). Closing the window (or
Ctrl+C) stops the demo at its next waveguide check.
"""

import signal
import threading
import time
from collections import deque
from collections.abc import Callable

import numpy as np
from sensor import PLOT_STYLE, PlotStyle, _PlotTools
from touch import TouchSource

# (name, holes, color key of PlotStyle.colors)
GROUPS = (
    ("finger face (1-10)", range(1, 11), "signal"),
    ("fingertips (11-19)", range(11, 20), "reference"),
    ("finger face (20-29)", range(20, 30), "y"),
)


def frame_amplitudes(frame, hole_ids: list[int]) -> np.ndarray:
    """Every hole's amplitude in `frame` (in `hole_ids` order): its nonneg amplitudes, else 1 for the covered holes."""
    if frame.amplitudes:
        by_id = dict(zip(frame.hole_ids, frame.amplitudes))
        return np.array([by_id.get(i, 0.0) for i in hole_ids])
    return np.array([1.0 if i in frame.covered else 0.0 for i in hole_ids])


def show(
    touch: TouchSource,
    hole_ids,
    status: Callable[[], dict],
    stop_event: threading.Event,
    threshold: Callable[[], float],
    style: PlotStyle = PLOT_STYLE,
    history_s: float = 10.0,
    max_amplitude: float = 1.5,
    camera=None,
    groups=None,
) -> None:
    """The live plot (see the module docstring), refreshed at ~30 Hz until the window is closed (or Ctrl+C).
    `status()`: {"message", "width" [m], "z" [m]} (None where not known). `groups`: (name, holes, colour) of the hole
    groups (holes.HoleLayout.plot_groups; default `GROUPS`, the 29-hole waveguide; a colour: hex, or a PlotStyle key). `stop_event` set: the demo ended (the
    window stays open, to look at the last data)."""
    tools = _PlotTools(style, "Waveguide gripper demo")
    pg, QtCore, c, app = tools.pg, tools.QtCore, tools.c, tools.app
    groups = [(name, tuple(holes), c.get(color, color)) for name, holes, color in (groups or GROUPS)]
    hole_ids = [int(i) for i in hole_ids] if touch is not None else []
    x = np.arange(len(hole_ids))

    win = pg.GraphicsLayoutWidget(title="Waveguide gripper demo")
    sensor, columns = touch is not None, (touch is not None) + (camera is not None)
    width, height = style.window_size
    if not sensor:
        width, height = 1000, 650  # The status and the camera only
    elif camera is not None:
        width *= 2  # The camera on the right of the sensor panels
    win.resize(width, height)

    # 1. Status
    status_label = win.addLabel(
        "", row=0, col=0, colspan=max(columns, 1), size=f"{style.status_pt - 6}pt", color=c["foreground"]
    )
    update_camera = None
    if camera is not None:  # 4. Camera, on the right of the sensor panels
        from camera import camera_panel

        update_camera = camera_panel(pg, win, row=1, col=1 if sensor else 0, rowspan=2 if sensor else 1)
    if not sensor:
        _run(app, QtCore, win, lambda: _status(status_label, status(), stop_event, [], True, update_camera, camera))
        return

    # 2. Amplitudes
    bars_plot = win.addPlot(row=1, col=0)
    tools.set_title(bars_plot, "Hole amplitudes (1 = calibration press)")
    tools.style_axes(bars_plot, x_label="Hole", y_label="Amplitude")
    bars_plot.setYRange(0.0, max_amplitude, padding=0.02)
    bars_plot.setXRange(-0.6, len(hole_ids) - 0.4, padding=0.0)
    bars_plot.getAxis("bottom").setTicks([[(k, str(i)) for k, i in enumerate(hole_ids) if i % 5 == 0 or i == hole_ids[0]]])
    group_of = {i: color for _, holes, color in groups for i in holes}
    group_brushes = [pg.mkBrush(tools.tint(group_of.get(i, c["muted"]), 170)) for i in hole_ids]
    touch_brush = pg.mkBrush(c["touch"])
    bars = pg.BarGraphItem(x=x, height=np.zeros(len(x)), width=0.8, brushes=group_brushes, pen=pg.mkPen(None))
    bars_plot.addItem(bars)
    threshold_line = pg.InfiniteLine(angle=0, pen=tools.pen(c["touch"], width=1.5, dashed=True))
    bars_plot.addItem(threshold_line)
    for name, holes, color in groups:
        ks = [k for k, i in enumerate(hole_ids) if i in holes]
        if ks:
            label = tools.text_item(name, color, anchor=(0.5, 0.0), font_=tools.small_font)
            label.setPos((ks[0] + ks[-1]) / 2, max_amplitude)
            bars_plot.addItem(label)

    # 3. History
    history_plot = win.addPlot(row=2, col=0)
    tools.set_title(history_plot, f"History (last {history_s:g} s)")
    tools.style_axes(history_plot, x_label="Time (s)", y_label="Hole")
    history_plot.showGrid(x=False, y=False)
    image = pg.ImageItem(axisOrder="row-major")
    cmap = pg.ColorMap([0.0, 0.5, 1.0], [tools.rgb(c["background"]), tools.rgb(c["reference"]), tools.rgb(c["touch"])])
    image.setLookupTable(cmap.getLookupTable(nPts=256))
    history_plot.addItem(image)
    history_plot.setXRange(-history_s, 0.0, padding=0.0)
    history_plot.setYRange(0, len(hole_ids), padding=0.0)
    history_plot.getAxis("left").setTicks([[(k + 0.5, str(i)) for k, i in enumerate(hole_ids) if i % 5 == 0 or i == hole_ids[0]]])
    for name, holes, color in groups[:-1]:  # Lines between the groups
        ks = [k for k, i in enumerate(hole_ids) if i in holes]
        if ks:
            history_plot.addItem(pg.InfiniteLine(pos=ks[-1] + 1, angle=0, pen=tools.pen(c["muted"], width=1)))

    history: deque[tuple[float, np.ndarray]] = deque()
    last = [None]
    errors = []

    def update():
        try:
            frame = touch.latest()
        except RuntimeError as e:  # The source stopped: shown, the demo reports it
            errors.append(e)
            frame = None
        now = time.monotonic()
        if frame is not None and frame is not last[0]:
            last[0] = frame
            history.append((frame.t, frame_amplitudes(frame, hole_ids)))
        while history and history[0][0] < now - history_s:
            history.popleft()

        level = threshold()
        threshold_line.setPos(level)
        if history:
            amplitudes = history[-1][1]
            brushes = [touch_brush if a > level else b for a, b in zip(amplitudes, group_brushes)]
            bars.setOpts(height=np.minimum(amplitudes, max_amplitude), brushes=brushes)
            times = np.array([t for t, _ in history]) - now
            data = np.array([a for _, a in history]).T  # holes x frames
            image.setImage(data, levels=(0.0, max_amplitude), autoLevels=False)
            t0, t1 = times[0], max(times[-1], times[0] + 1e-3)
            image.setRect(QtCore.QRectF(t0, 0.0, t1 - t0, len(hole_ids)))

        _status(status_label, status(), stop_event, errors, bool(history), update_camera, camera)

    _run(app, QtCore, win, update)


def _status(label, s: dict, stop_event, errors, has_data: bool, update_camera, camera) -> None:
    """The status line (and the camera view, if any)."""
    parts = [s.get("message") or ""]
    if s.get("width") is not None:
        parts.append(f"gripper {s['width'] * 1e3:.1f} mm")
    if s.get("z") is not None:
        parts.append(f"z {s['z']:.3f} m")
    if errors:
        parts = [f"Sensor stopped: {errors[-1]}"]
    elif not has_data:
        parts.append("waiting for the waveguide...")
    if stop_event.is_set():
        parts.append("(demo ended: close the window)")
    label.setText("   |   ".join(p for p in parts if p))
    if update_camera is not None:
        update_camera(camera)


def _run(app, QtCore, win, update) -> None:
    """Shows `win` and calls `update` at ~30 Hz until it is closed (or Ctrl+C)."""
    signal.signal(signal.SIGINT, lambda *_: app.quit())  # Ctrl+C closes the plot (Python runs between the timer ticks)
    timer = QtCore.QTimer()
    timer.timeout.connect(update)
    app.aboutToQuit.connect(timer.stop)  # No update once the window is going
    timer.start(33)
    win.show()
    app.exec()
