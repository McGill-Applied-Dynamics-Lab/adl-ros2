"""Video of the waveguide runs: an Intel RealSense (D435/D435f) colour stream, saved with a timestamp per frame.

`D435Recorder(run_dir).start()` writes, until `stop()`:
- `camera.mp4`: the colour frames (mp4v, at the stream's rate);
- `camera_frames.csv`: one row per video frame, in order: `index`, `t_mono` (CLOCK_MONOTONIC [s] when the frame
  arrived: the clock of the sensor streams' `t_mono`), `t_wall` (the same moment, wall time), `device_ms` (the
  camera's hardware timestamp [ms], steady between frames) and `frame_number` (the camera's; a gap is a dropped frame).

If the camera does not offer the requested mode (on a USB 2 link the D435 has no 1280x720 at 30 fps: typically
640x480 up to 30 fps, 1280x720 at 6 fps), the closest one it offers is used: the requested rate if possible, at the
largest size (`choose_mode`); `camera.py --list` prints the modes. The video is written at the mode used.

To place a video frame on the run's time axis, use `t_mono` (it includes the USB transfer, ~1 frame, the same for
every frame); for smooth timing, fit `t_mono` against `device_ms` (a line) and use the fitted values.

Needs `pyrealsense2` (pip) and OpenCV; nothing here imports ROS. Standalone, to check the camera:
    pixi run -e wg python experiments/waveguide/camera.py --seconds 5 --out /tmp/cam
    pixi run -e wg python experiments/waveguide/camera.py --list          # the colour modes the camera offers
    pixi run -e wg python experiments/waveguide/camera.py --preview --seconds 0   # live view, until it is closed

`latest()` gives the newest frame while it records, for a live view: `camera_panel` puts it in a pyqtgraph layout
(the demos' `--live-plot`), `preview` in a window of its own.
"""

import argparse
import csv
import threading
import time
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class CameraConfig:
    width: int = 1280
    height: int = 720
    fps: int = 30
    serial: str | None = None  # A given camera (`rs-enumerate-devices`); None: the first one
    start_timeout_s: float = 5.0


def choose_mode(modes, width: int, height: int, fps: int) -> tuple[int, int, int]:
    """The (width, height, fps) to use among `modes`: the requested one if offered, else the largest size at the
    requested rate, else the largest size at the highest rate below it, else at the lowest rate above it."""
    modes = sorted(set(modes))
    if not modes:
        raise RuntimeError("The camera offers no colour mode")
    if (width, height, fps) in modes:
        return width, height, fps
    below = [m for m in modes if m[2] < fps]
    if any(m[2] == fps for m in modes):
        rate = fps
    elif below:
        rate = max(m[2] for m in below)
    else:
        rate = min(m[2] for m in modes)
    return max((m for m in modes if m[2] == rate), key=lambda m: m[0] * m[1])


def color_modes(serial: str | None = None) -> tuple[list[tuple[int, int, int]], str]:
    """The colour modes (width, height, fps) of the camera (`serial`, or the first one) in BGR8, and its USB link."""
    import pyrealsense2 as rs

    devices = list(rs.context().query_devices())
    if serial:
        devices = [d for d in devices if d.get_info(rs.camera_info.serial_number) == serial]
    if not devices:
        raise RuntimeError("No RealSense camera found (plugged in? udev rules installed?)")
    device = devices[0]
    usb = device.get_info(rs.camera_info.usb_type_descriptor) if device.supports(rs.camera_info.usb_type_descriptor) else "?"
    modes = []
    for sensor in device.query_sensors():
        for profile in sensor.get_stream_profiles():
            if profile.stream_type() != rs.stream.color:
                continue
            video = profile.as_video_stream_profile()
            # BGR8 is converted from the camera's native formats (YUYV, RGB8): any of them gives a BGR8 mode
            if profile.format() in (rs.format.bgr8, rs.format.rgb8, rs.format.yuyv):
                modes.append((video.width(), video.height(), profile.fps()))
    return sorted(set(modes)), usb


class D435Recorder:
    """Records the colour stream of a RealSense camera to `run_dir` (see the module docstring), from its own thread.

    `pipeline_factory()` returns the object to read frames from (default: a `pyrealsense2.pipeline`); tests give a
    fake one with the same `start(config)`, `wait_for_frames(timeout_ms)` and `stop()`.
    """

    def __init__(self, run_dir, cfg: CameraConfig = CameraConfig(), pipeline_factory=None, writer_factory=None):
        self.run_dir, self.cfg = Path(run_dir), cfg
        self.video_path = self.run_dir / "camera.mp4"
        self.csv_path = self.run_dir / "camera_frames.csv"
        self._pipeline_factory, self._writer_factory = pipeline_factory, writer_factory
        self._stop = threading.Event()
        self._started = threading.Event()
        self._thread = threading.Thread(target=self._run_guarded, name="camera", daemon=True)
        self.n_frames = 0
        self.error: BaseException | None = None
        self.mode = (cfg.width, cfg.height, cfg.fps)  # The mode used (see choose_mode)
        self._latest = None  # (index, t_mono, BGR image) of the newest frame, for a live view
        self._latest_lock = threading.Lock()

    def latest(self):
        """(index, t_mono, BGR image) of the newest frame, or None before the first. Safe from any thread."""
        with self._latest_lock:
            return self._latest

    def start(self) -> "D435Recorder":
        """Starts the camera (blocking until its first frame, or RuntimeError after `start_timeout_s`)."""
        self._thread.start()
        if not self._started.wait(self.cfg.start_timeout_s) or self.error is not None:
            self._stop.set()
            raise RuntimeError(f"Camera did not start: {self.error or 'no frame'} (plugged in? camera.py --list)")
        width, height, fps = self.mode
        print(f"Camera recording {width}x{height} at {fps} fps to {self.video_path}")
        return self

    def stop(self) -> None:
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=5.0)
        if self.n_frames:
            print(f"Camera: {self.n_frames} frames in {self.video_path}")

    def _open(self):
        if self._pipeline_factory is not None:
            return self._pipeline_factory(), None
        import pyrealsense2 as rs

        modes, usb = color_modes(self.cfg.serial)
        self.mode = choose_mode(modes, self.cfg.width, self.cfg.height, self.cfg.fps)
        requested = (self.cfg.width, self.cfg.height, self.cfg.fps)
        if self.mode != requested:
            print(
                f"Camera: {requested[0]}x{requested[1]} at {requested[2]} fps is not offered on this USB {usb} link: "
                f"{self.mode[0]}x{self.mode[1]} at {self.mode[2]} fps instead (camera.py --list)"
            )
        pipeline, config = rs.pipeline(), rs.config()
        if self.cfg.serial:
            config.enable_device(self.cfg.serial)
        config.enable_stream(rs.stream.color, self.mode[0], self.mode[1], rs.format.bgr8, self.mode[2])
        return pipeline, config

    def _writer(self):
        if self._writer_factory is not None:
            return self._writer_factory(self.video_path, self.mode)
        import cv2

        width, height, fps = self.mode
        writer = cv2.VideoWriter(str(self.video_path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (width, height))
        if not writer.isOpened():
            raise RuntimeError(f"Cannot write {self.video_path}")
        return writer

    def _run_guarded(self) -> None:
        try:
            self._run()
        except BaseException as e:  # noqa: BLE001, reported by start()
            self.error = e
            self._started.set()

    def _run(self) -> None:
        import numpy as np

        self.run_dir.mkdir(parents=True, exist_ok=True)
        pipeline, config = self._open()
        pipeline.start(config)
        writer = None
        try:
            with open(self.csv_path, "w", newline="") as f:
                rows = csv.writer(f)
                rows.writerow(["index", "t_mono", "t_wall", "device_ms", "frame_number"])
                while not self._stop.is_set():
                    try:
                        frames = pipeline.wait_for_frames(1000)
                    except RuntimeError:  # No frame within the timeout: try again (or stop)
                        continue
                    t_mono, t_wall = time.monotonic(), time.time()
                    color = frames.get_color_frame()
                    if not color:
                        continue
                    if writer is None:
                        writer = self._writer()
                    image = np.asanyarray(color.get_data())
                    writer.write(image)
                    with self._latest_lock:  # A copy: the camera reuses its buffers
                        self._latest = (self.n_frames, t_mono, image.copy())
                    rows.writerow(
                        [self.n_frames, f"{t_mono:.6f}", f"{t_wall:.6f}", f"{color.get_timestamp():.3f}",
                         color.get_frame_number()]
                    )
                    self.n_frames += 1
                    self._started.set()
        finally:
            if writer is not None:
                writer.release()
            pipeline.stop()


def camera_panel(pg, layout, row: int, col: int, rowspan: int = 1, colspan: int = 1, title: str = "Camera"):
    """A view of the camera in the pyqtgraph `layout` (a GraphicsLayout(Widget)); returns `update(camera)`, to call
    from a Qt timer: it shows the newest frame of `camera` (a D435Recorder, or None: nothing) if it changed."""
    view = layout.addViewBox(row=row, col=col, rowspan=rowspan, colspan=colspan, lockAspect=True, invertY=True)
    view.setMenuEnabled(False)
    view.setMouseEnabled(x=False, y=False)
    image = pg.ImageItem(axisOrder="row-major")
    view.addItem(image)
    label = pg.TextItem(title, anchor=(0, 0), color="w", fill=(0, 0, 0, 140))  # Readable on any image
    view.addItem(label, ignoreBounds=True)
    shown = [None]

    def update(camera) -> None:
        latest = None if camera is None else camera.latest()
        if latest is None or latest[0] == shown[0]:
            return
        shown[0] = latest[0]
        image.setImage(latest[2][..., ::-1], autoLevels=False, levels=(0, 255))  # BGR -> RGB
        label.setText(f"{title}  frame {latest[0]}")
        label.setPos(0, 0)

    return update


def preview(camera, seconds: float | None = None, title: str = "Camera") -> None:
    """A window showing `camera` live until it is closed (or Ctrl+C), or after `seconds`."""
    import signal

    import pyqtgraph as pg
    from pyqtgraph.Qt import QtCore

    app = pg.mkQApp(title)
    win = pg.GraphicsLayoutWidget(title=title)
    width, height, _ = camera.mode
    win.resize(min(width, 1280), min(height, 720) + 20)
    update = camera_panel(pg, win, 0, 0, title=title)
    win.show()
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    timer = QtCore.QTimer()
    timer.timeout.connect(lambda: update(camera))
    app.aboutToQuit.connect(timer.stop)
    timer.start(30)
    if seconds:
        QtCore.QTimer.singleShot(int(seconds * 1000), app.quit)
    app.exec()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--seconds", type=float, default=5.0)
    parser.add_argument("--out", type=Path, default=Path("/tmp/waveguide_camera"))
    parser.add_argument("--width", type=int, default=CameraConfig.width)
    parser.add_argument("--height", type=int, default=CameraConfig.height)
    parser.add_argument("--fps", type=int, default=CameraConfig.fps)
    parser.add_argument("--list", action="store_true", help="print the colour modes the camera offers and exit")
    parser.add_argument("--preview", action="store_true", help="show the frames live (--seconds 0: until closed)")
    args = parser.parse_args()
    if args.list:
        modes, usb = color_modes()
        print(f"USB {usb}; colour modes (width x height @ fps):")
        for width, height, fps in modes:
            print(f"  {width}x{height} @ {fps}")
        return
    camera = D435Recorder(args.out, CameraConfig(args.width, args.height, args.fps)).start()
    t0 = time.monotonic()
    try:
        if args.preview:
            preview(camera, seconds=args.seconds or None)
        else:
            time.sleep(args.seconds)
    except KeyboardInterrupt:
        print()
    finally:
        camera.stop()
    elapsed = time.monotonic() - t0
    print(f"{camera.n_frames} frames ({camera.n_frames / elapsed:.1f}/s): {camera.video_path}, {camera.csv_path}")


if __name__ == "__main__":
    main()
