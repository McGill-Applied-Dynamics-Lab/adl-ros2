"""Touch input of the waveguide demos with on-board processing (gripper, robot body).

For these demos the Teensy processes the echo frames itself (hole detection, multiple holes) and sends,
for each frame, the covered holes with their touch distance and signal amplitude. A `TouchSource` turns
that stream into `TouchFrame`s, and keeps the latest one for the demo loop.

Sources:
- `TeensyTouchSource`: the Teensy running the hole detection itself (TEENSY_BLUETOOTH firmware, `wg_helpers`
  Bluetooth section), over BLE (HC-08) or a serial port. One or two holes per frame ("multi" method)
- `PywgTouchSource`: the nonneg fit through pywg, over the Teensy's USB port (TEENSY_BLUETOOTH_V2 firmware): an
  amplitude for every hole (1 = a calibration press), and the raw frame of every cycle for recording. The fit runs on
  the Teensy, or on the PC from the raw frames (`PywgConfig.processing`, --processing pc)
- `TerminalTouchSource`: covered holes typed in the terminal, to test without the waveguide

Nothing here imports ROS.

Standalone, prints what the Teensy reports (the BLE counterpart of sensor.py's default mode):
    pixi run -e wg python experiments/waveguide/touch.py --sensor-calibration calibration/<file>.npz
    pixi run -e wg python experiments/waveguide/touch.py --input pywg      # V2, USB, default gripper calibration
    pixi run -e wg python experiments/waveguide/touch.py --input pywg --processing pc --phase-deg 20
    pixi run -e wg python experiments/waveguide/touch.py --input terminal
"""

import argparse
import threading
import time
from dataclasses import dataclass, field, replace
from pathlib import Path


@dataclass(frozen=True)
class HoleTouch:
    """A covered hole: its index, the touch distance along the waveguide [cm] and the signal amplitude."""

    idx: int
    distance_cm: float
    amplitude: float


@dataclass(frozen=True)
class TouchFrame:
    """The holes covered at time `t` (CLOCK_MONOTONIC) [s]; empty if nothing is touched.

    With the nonneg method (`PywgTouchSource`), `amplitudes` has one amplitude per hole of `hole_ids` (1 = a
    calibration press), covered or not; the other sources leave both empty.
    """

    holes: tuple[HoleTouch, ...] = ()
    t: float = field(default_factory=time.monotonic)
    amplitudes: tuple[float, ...] = ()
    hole_ids: tuple[int, ...] = ()

    @property
    def covered(self) -> frozenset[int]:
        return frozenset(h.idx for h in self.holes)

    @property
    def amplitude(self) -> float:
        """Largest amplitude of the covered holes, 0 if none."""
        return max((h.amplitude for h in self.holes), default=0.0)

    def covered_any(self, holes) -> bool:
        """Whether any of `holes` (hole ids) is covered."""
        return not self.covered.isdisjoint(holes)

    def peak_amplitude(self, holes=None) -> float:
        """Largest amplitude of `holes` (hole ids; None: all), covered or not; from the covered holes without
        `amplitudes`. 0 if none."""
        if self.amplitudes:
            pairs = zip(self.hole_ids, self.amplitudes)
        else:
            pairs = ((h.idx, h.amplitude) for h in self.holes)
        return max((a for i, a in pairs if holes is None or i in holes), default=0.0)


class TouchSource:
    """Interface of a touch source: `latest()` is the last frame received, without waiting."""

    def start(self) -> None:
        pass

    def latest(self) -> TouchFrame | None:
        """The last frame received, or None if none yet. Raises RuntimeError if the source stopped."""
        raise NotImplementedError

    def close(self) -> None:
        pass


class _ThreadedSource(TouchSource):
    """Runs `_run` in a background thread; an exception there ends the source, `latest()` re-raises it."""

    def __init__(self):
        self._lock = threading.Lock()
        self._frame: TouchFrame | None = None
        self._error: BaseException | None = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run_guarded, daemon=True)

    def start(self) -> None:
        self._thread.start()

    def latest(self) -> TouchFrame | None:
        if self._error is not None:
            raise RuntimeError(f"Touch source stopped: {self._error!r}") from self._error
        with self._lock:
            return self._frame

    def close(self) -> None:
        self._stop.set()

    def _publish(self, frame: TouchFrame) -> None:
        with self._lock:
            self._frame = frame

    def _run_guarded(self) -> None:
        try:
            self._run()
        except BaseException as e:  # noqa: BLE001, reported by latest()
            self._error = e

    def _run(self) -> None:
        raise NotImplementedError


# --- Teensy ---
@dataclass(frozen=True)
class TeensyConfig:
    """On-board detection settings (TEENSY_BLUETOOTH firmware)."""

    link: str = "ble"  # "ble" (HC-08 over Bluetooth) or "serial" (HC-08 bridged to a serial port)
    ble_name: str = "WAVEGUIDE"
    port: str = "/dev/ttyUSB0"  # serial link
    baudrate: int = 115200  # serial link
    # Calibration from wg_helpers.calibrate(), for this waveguide and set-up
    calibration_path: Path = Path(__file__).resolve().parent / "calibration" / "calibration_dummy.npz"
    force_upload: bool = False  # False: upload only if the Teensy has none (it keeps it until a power cycle)
    method: str = "multi"  # wg_helpers.METHODS; "multi" reports one or two holes
    average: int = 1  # Cycles averaged per result (1: a result every cycle, ~20/s)
    background_cycles: int = 10  # Recorded at start, nothing covered
    link_timeout_s: float = 20.0


def frame_from_result(result: dict, t: float | None = None) -> TouchFrame:
    """TouchFrame from a Teensy result packet (`TeensyController.results`). The second hole ("multi") has no
    distance of its own (nan) and the amplitude of the frame."""
    if not result["detected"]:
        return TouchFrame(t=time.monotonic() if t is None else t)
    holes = [HoleTouch(int(result["hole"]), float(result["distance_cm"]), float(result["amplitude"]))]
    if result.get("hole2") is not None:
        holes.append(HoleTouch(int(result["hole2"]), float("nan"), float(result["amplitude"])))
    return TouchFrame(tuple(holes), t=time.monotonic() if t is None else t)


class TeensyTouchSource(_ThreadedSource):
    """Hole detection on board the Teensy (TEENSY_BLUETOOTH firmware), over BLE or a serial port.

    `start()` (blocking, a minute if the calibration is uploaded over BLE) connects, sets the Teensy up and
    records the background: nothing must touch the waveguide then.
    """

    RESULT_TIMEOUT_S = 0.1  # The reader checks the stop event at least this often

    def __init__(self, cfg: TeensyConfig = TeensyConfig()):
        super().__init__()
        if cfg.link not in ("ble", "serial"):
            raise ValueError(f"Unknown link '{cfg.link}', expected 'ble' or 'serial'")
        if cfg.link == "serial" and not Path(cfg.port).exists():
            raise FileNotFoundError(f"Serial port {cfg.port} not found (--port to use another)")
        if not cfg.calibration_path.exists():
            raise FileNotFoundError(f"No calibration at {cfg.calibration_path} (--sensor-calibration)")
        self.cfg = cfg
        self._link = self._teensy = None

    def start(self) -> None:
        import wg_helpers  # Not at the top: scipy, only needed with the Teensy

        cfg = self.cfg
        if cfg.link == "ble":
            print(f"Connecting to {cfg.ble_name} over BLE...")
            self._link = wg_helpers.BLEReceiver(name=cfg.ble_name)
        else:
            print(f"Connecting over {cfg.port}...")
            self._link = wg_helpers.SerialReceiver(cfg.port, cfg.baudrate)
        try:
            self._link.start(timeout=cfg.link_timeout_s)
        except TimeoutError as e:
            raise RuntimeError(f"{e}: {getattr(self._link, 'error', None) or 'no details'}") from None
        self._teensy = wg_helpers.TeensyController(self._link)
        self._teensy.stream(False)  # Still streaming from a previous run: the commands' ACKs get through anyway

        status = self._teensy.status()
        if cfg.force_upload or not (status["config_ok"] and status["templates_ok"]):
            print(f"Uploading the calibration {cfg.calibration_path.name}...")
            self._teensy.upload_calibration(wg_helpers.load_calibration(cfg.calibration_path))
        else:
            print("The Teensy already has a calibration (--upload to replace it)")
        print(f"Recording the background ({cfg.background_cycles} cycles): don't touch the waveguide")
        self._teensy.record_background(cfg.background_cycles)
        self._teensy.set_method(cfg.method)
        self._teensy.set_average(cfg.average)
        self._teensy.stream(True)
        print(f"Teensy streaming ({cfg.method}, {cfg.average} cycle(s) per result)")
        super().start()

    def _run(self) -> None:
        while not self._stop.is_set():
            result = self._link.get("result", timeout=self.RESULT_TIMEOUT_S)
            if result is not None:
                self._publish(frame_from_result(result))

    def close(self) -> None:
        super().close()
        if self._link is None:
            return
        try:
            self._teensy.stream(False)
        except (TimeoutError, RuntimeError) as e:
            print(f"Could not stop the Teensy stream: {e}")
        self._link.stop()


def add_teensy_args(parser: argparse.ArgumentParser, default: TeensyConfig = TeensyConfig()) -> None:
    """Command line options of `TeensyConfig`; `teensy_config(args)` reads them back."""
    group = parser.add_argument_group("Teensy (on-board detection)")
    group.add_argument("--link", choices=["ble", "serial"], default=default.link)
    group.add_argument("--ble-name", default=default.ble_name, help=f"BLE device name (default: {default.ble_name})")
    group.add_argument("--port", default=default.port, help=f"serial link port (default: {default.port})")
    group.add_argument("--baudrate", type=int, default=default.baudrate)
    group.add_argument(
        "--sensor-calibration", type=Path, default=default.calibration_path, help="wg_helpers.calibrate() .npz"
    )
    group.add_argument("--upload", action="store_true", help="upload the calibration even if the Teensy has one")
    group.add_argument("--method", default=default.method, help=f"detection method (default: {default.method})")
    group.add_argument(
        "--average",
        type=int,
        default=default.average,
        choices=range(1, 33),
        metavar="{1..32}",
        help=f"cycles averaged per result on the Teensy (default: {default.average})",
    )


def teensy_config(args: argparse.Namespace, default: TeensyConfig = TeensyConfig()) -> TeensyConfig:
    return replace(
        default,
        link=args.link,
        ble_name=args.ble_name,
        port=args.port,
        baudrate=args.baudrate,
        calibration_path=args.sensor_calibration,
        force_upload=args.upload,
        method=args.method,
        average=args.average,
    )


# --- pywg (V2 firmware, nonneg, over USB) ---
WAVEGUIDE_REPO = Path(__file__).resolve().parents[2] / "external" / "WAVEGUIDE_HOLES_PROJECT"
CAL_FOLDER = Path("/usr/local/data/csirois/git/WAVEGUIDE_HOLES_PROJECT-pywg/sensors/calibration")


@dataclass(frozen=True)
class PywgConfig:
    """nonneg detection through pywg, over the Teensy's USB port (TEENSY_BLUETOOTH_V2 firmware).

    USB carries the commands, the MAP packets and the raw frame of every cycle (`PywgListener.raw_frame`). Bluetooth
    is not used: with SAMPLING_MODE 1-3 (interrupts off while sampling) the HC-08 loses bytes.

    `processing`: where the fit that gives the frames runs. "teensy": on board (MAP packets). "pc":
    `pywg.online.OnlineEstimator` (as `wg live --processing pc`) on the raw frames, against a background recorded from
    them, so every parameter can be changed here; the Teensy's
    maps are still recorded beside it if `teensy_maps`. Without them nothing is sent to the Teensy (no upload): the raw
    frames come as long as the port is open.
    """

    port: str = "auto"  # The Teensy's USB serial port; "auto": the only Teensy, or the one sending frames
    # pywg.calibrate() .npz with template_re / template_im (V2), for this waveguide and set-up
    calibration_path: Path = CAL_FOLDER / "gripper_25-11.npz"
    upload: bool = True  # Over USB an upload takes seconds: always send it, so the Teensy holds this calibration
    phase_deg: float | None = None  # nonneg phase tolerance [deg]; None: pywg.NONNEG_PHASE_DEG
    threshold: float | None = None  # A hole is covered above this amplitude (1 = calibration press); None: pywg's
    average: int = 1  # Cycles averaged per MAP (1: one per cycle, ~20/s)
    background_cycles: int = 10  # Cycles averaged for each background, nothing covered
    link_timeout_s: float = 10.0
    processing: str = "teensy"  # "teensy" or "pc" (see above)
    teensy_maps: bool = True  # processing "pc": also run the Teensy's fit and record its maps (to compare)

    def __post_init__(self):
        if self.processing not in PROCESSING:
            raise ValueError(f"processing must be one of {PROCESSING}, not {self.processing!r}")
        object.__setattr__(self, "calibration_path", Path(self.calibration_path))

    @property
    def uses_teensy(self) -> bool:
        """Whether the Teensy is set up (upload, method, stream) and its maps read."""
        return self.processing == "teensy" or self.teensy_maps


PROCESSING = ("teensy", "pc")


def ordered_usb_link(port: str):
    """A `pywg.UsbLink` stamping every frame and packet with `rx`, its arrival order over USB, and `received` (wall
    time): the frames and the packets go to separate queues, this keeps their order (each map follows its frame)."""
    import pywg

    class OrderedUsbLink(pywg.UsbLink):
        _rx = 0

        def _queue(self, kind, item):  # Called by the reader thread only, in arrival order
            item["rx"], self._rx = self._rx, self._rx + 1
            item.setdefault("received", time.time())
            super()._queue(kind, item)

    return OrderedUsbLink(port)


class PywgListener:
    """What `PywgTouchSource` reports besides the frames, e.g. to record them. Called from its reader thread,
    except `background` (from the thread calling `record_background`). Every method is optional."""

    def calibration(self, cfg: PywgConfig, cal: dict) -> None: ...

    def raw_frame(self, t_mono: float, index: int, samples) -> None: ...

    def map(self, t_mono: float, packet: dict, raw_index: int | None, covered: list[int]) -> None:
        """A Teensy MAP packet."""

    def pc_map(self, t_mono: float, result: dict, raw_index: int, covered: list[int]) -> None:
        """processing "pc": the `pywg.estimate` result of the frame `raw_index` (the last of the averaged ones)."""

    def background(self, t_mono: float, reason: str, cycles: int, samples, source: str = "teensy") -> None:
        """A background recorded: on the Teensy (`source` "teensy", None if not read back) or from the raw frames
        ("pc")."""


class PywgTouchSource(_ThreadedSource):
    """Hole amplitudes from the nonneg fit, on the Teensy (V2 firmware) or on the PC (`PywgConfig.processing`).

    `start()` (blocking, a few seconds) opens the port, uploads the calibration, records the background (nothing must
    touch the waveguide then) and starts the MAP stream. `record_background()` records it again later, e.g. once the
    gripper moved (the waveguide's shape changes its echo). Each frame has every hole's amplitude (`TouchFrame.amplitudes`).
    """

    POLL_S = 0.01  # The reader checks the stop event at least this often
    BACKGROUND_TIMEOUT_S = 5.0  # processing "pc": the background's raw frames must come within this

    def __init__(self, cfg: PywgConfig = PywgConfig(), listener: PywgListener | None = None, link_factory=None):
        """`link_factory(port)`: the link to the Teensy (default `ordered_usb_link`; tests give a fake one)."""
        super().__init__()
        if not cfg.calibration_path.exists():
            raise FileNotFoundError(f"No calibration at {cfg.calibration_path} (--sensor-calibration)")
        self.cfg, self.listener, self._link_factory = cfg, listener or PywgListener(), link_factory
        self._link = self._teensy = self.cal = None
        self.hole_ids: tuple[int, ...] = ()
        self.hole_cm: dict[int, float] = {}
        self.threshold = 0.0
        self.n_raw = self.n_maps = 0
        self._recent_raw: list[tuple[int, int]] = []  # (rx, index) of the last raw frames
        self.phase_deg = 0.0
        self.estimator = None  # processing "pc": a pywg.online.OnlineEstimator, fed by the reader thread

    @property
    def pc_background(self):
        """processing "pc": the background the fit uses (None before the first)."""
        return None if self.estimator is None else self.estimator.background

    def start(self) -> None:
        import pywg  # Not at the top: scipy and pyserial, only needed with the Teensy

        cfg = self.cfg
        self.cal = pywg.load_calibration(cfg.calibration_path)
        if "template_re" not in self.cal:
            raise ValueError(f"{cfg.calibration_path.name} has no templates (template_re): calibrate again for V2")
        self.hole_ids = tuple(int(i) for i in self.cal["hole_ids"])
        self.hole_cm = {int(i): float(d) for i, d in zip(self.cal["hole_ids"], self.cal["hole_cm"])}
        self.threshold = pywg.NONNEG_THRESHOLD if cfg.threshold is None else cfg.threshold
        self.phase_deg = phase_deg = pywg.NONNEG_PHASE_DEG if cfg.phase_deg is None else cfg.phase_deg
        if cfg.processing == "pc":
            from pywg.online import OnlineEstimator

            self.estimator = OnlineEstimator(
                self.cal, phase_deg=phase_deg, threshold=self.threshold, average=cfg.average,
                background_cycles=cfg.background_cycles,
            )

        print(f"Opening the Teensy's USB port ({cfg.port})...")
        self._link = (self._link_factory or ordered_usb_link)(cfg.port)
        try:
            self._link.start(timeout=cfg.link_timeout_s)
        except TimeoutError as e:
            raise RuntimeError(f"{e}: {self._link.error or 'no details'}") from None
        if cfg.uses_teensy:
            self._teensy = pywg.TeensyController(self._link)
            self._teensy.stream(False)  # Still streaming from a previous run
            if self._teensy.detect_firmware() != 2:
                raise RuntimeError("The Teensy runs the version 1 firmware: nonneg needs TEENSY_BLUETOOTH_V2")
            status = self._teensy.status()
            if cfg.upload or not (status["config_ok"] and status["templates_ok"]):
                print(f"Uploading the calibration {cfg.calibration_path.name}...")
                self._teensy.upload_calibration(self.cal)
            else:
                print("Keeping the Teensy's calibration (--no-upload): it must be this one")
            self._teensy.set_nonneg(phase_deg=phase_deg)
            self._teensy.set_method("nonneg")
            self._teensy.set_average(cfg.average)
        self.listener.calibration(cfg, self.cal)
        super().start()  # The reader: a "pc" background is made of the raw frames it reads
        self.record_background("start")
        if cfg.uses_teensy:
            self._teensy.stream(True)
        where = "on the PC" if cfg.processing == "pc" else "on the Teensy"
        also = " (and the Teensy's maps, recorded)" if cfg.processing == "pc" and cfg.teensy_maps else ""
        print(f"nonneg {where}{also}: phase +-{phase_deg:g} deg, {cfg.average} cycle(s) per result")

    def record_background(self, reason: str = "") -> None:
        """Records the background (blocking, ~`background_cycles` cycles): nothing must touch the waveguide. On the
        Teensy (its stream pauses meanwhile) and, with processing "pc", from the next raw frames; the listener gets
        each (the Teensy's: None if not read back)."""
        cycles = self.cfg.background_cycles
        print(f"Recording the background ({cycles} cycles, {reason or 'now'}): don't touch the waveguide")
        pc = self.estimator is not None
        if pc:
            self.estimator.record_background(cycles)  # From the next raw frames, which the reader thread feeds it
        if self._teensy is not None:
            self._teensy.record_background(cycles)
            try:
                raw = self._teensy.request_raw(kind="background", timeout=2.0)[0]
                samples = raw["samples"].astype(float) / max(int(raw.get("n_averaged", cycles)), 1)
            except (TimeoutError, RuntimeError) as e:
                print(f"Could not read the Teensy's background back: {e}")
                samples = None
            self.listener.background(time.monotonic(), reason, cycles, samples, source="teensy")
        if pc:
            if not self.estimator.wait_background(self.BACKGROUND_TIMEOUT_S):
                raise RuntimeError(f"No raw frames from the Teensy for the background in {self.BACKGROUND_TIMEOUT_S} s")
            self.listener.background(time.monotonic(), reason, cycles, self.pc_background, source="pc")

    RECENT_RAW = 64  # Raw frames kept to find a map's frame

    @staticmethod
    def _received(item: dict) -> float:
        """CLOCK_MONOTONIC time [s] at which the link received `item` (now if not stamped)."""
        received = item.get("received")
        return time.monotonic() if received is None else time.monotonic() - (time.time() - received)

    def _drain_raw(self, first: dict | None = None) -> None:
        """Every raw frame queued (after `first`, already taken from the queue): recorded and, with processing "pc",
        fitted (or added to the background being collected)."""
        item = first if first is not None else self._link.get("frame", timeout=0)
        while item is not None:
            t, index = self._received(item), self.n_raw
            self._recent_raw.append((item.get("rx", index), index))
            self.listener.raw_frame(t, index, item["samples"])
            self.n_raw += 1
            if self.estimator is not None:
                self._pc_frame(t, index, item["samples"])
            item = self._link.get("frame", timeout=0)
        del self._recent_raw[: -self.RECENT_RAW]

    def _pc_frame(self, t: float, index: int, samples) -> None:
        """processing "pc": a raw frame into the OnlineEstimator (a result every `average` frames, once there is a
        background)."""
        result = self.estimator.feed(samples)
        if result is None:
            return
        amplitudes = tuple(float(a) for a in result["amplitudes"])
        holes = self._holes(amplitudes)
        self._publish(TouchFrame(holes, t=t, amplitudes=amplitudes, hole_ids=self.hole_ids))
        self.listener.pc_map(t, result, index, [h.idx for h in holes])

    def _holes(self, amplitudes) -> tuple[HoleTouch, ...]:
        """The covered holes: amplitude above the threshold."""
        return tuple(
            HoleTouch(i, self.hole_cm.get(i, float("nan")), a)
            for i, a in zip(self.hole_ids, amplitudes)
            if a > self.threshold
        )

    def _raw_index(self, packet: dict) -> int | None:
        """Each cycle sends its raw frame, then its map: the map's frame is the last one received before it."""
        if "rx" not in packet:
            return self._recent_raw[-1][1] if self._recent_raw else None
        before = [index for rx, index in self._recent_raw if rx < packet["rx"]]
        return before[-1] if before else None

    def _run(self) -> None:
        pc = self.cfg.processing == "pc"
        while not self._stop.is_set():
            if pc:  # Driven by the raw frames; the Teensy's maps (if any) only recorded
                self._drain_raw(self._link.get("frame", timeout=self.POLL_S))
                while (packet := self._link.get("map", timeout=0)) is not None:
                    self._teensy_map(packet, publish=False)
                continue
            self._drain_raw()
            packet = self._link.get("map", timeout=self.POLL_S)
            if packet is None:
                continue
            self._drain_raw()  # The map's frame, if it was queued after the drain above
            self._teensy_map(packet, publish=True)

    def _teensy_map(self, packet: dict, publish: bool) -> None:
        t = self._received(packet)
        amplitudes = tuple(float(a) for a in packet["amplitudes"])
        holes = self._holes(amplitudes)
        if publish:
            self._publish(TouchFrame(holes, t=t, amplitudes=amplitudes, hole_ids=self.hole_ids))
        self.listener.map(t, packet, self._raw_index(packet), [h.idx for h in holes])
        self.n_maps += 1

    def close(self) -> None:
        super().close()
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)  # The last frames reach the listener before the stream stops
        if self._link is None:
            return
        if self._teensy is not None:
            try:
                self._teensy.stream(False)
            except (TimeoutError, RuntimeError) as e:
                print(f"Could not stop the Teensy stream: {e}")
        self._link.stop()


def add_pywg_args(parser: argparse.ArgumentParser, default: PywgConfig = PywgConfig()) -> None:
    """Command line options of `PywgConfig`; `pywg_config(args)` reads them back."""
    group = parser.add_argument_group("Teensy (V2 firmware, nonneg over USB, pywg)")
    group.add_argument("--port", default=default.port, help=f"Teensy USB port (default: {default.port})")
    group.add_argument(
        "--sensor-calibration", type=Path, default=default.calibration_path, help="pywg.calibrate() .npz (V2)"
    )
    group.add_argument("--no-upload", action="store_true", help="keep the calibration the Teensy holds")
    group.add_argument("--phase-deg", type=float, default=default.phase_deg, help="nonneg phase tolerance [deg]")
    group.add_argument(
        "--threshold",
        type=float,
        default=default.threshold,
        help="covered above this amplitude (1 = calibration press)",
    )
    group.add_argument(
        "--average",
        type=int,
        default=default.average,
        choices=range(1, 33),
        metavar="{1..32}",
        help=f"cycles averaged per result (default: {default.average})",
    )
    group.add_argument(
        "--background-cycles", type=int, default=default.background_cycles, help="cycles averaged for a background"
    )
    group.add_argument(
        "--processing",
        choices=PROCESSING,
        default=default.processing,
        help=f"where the fit runs: on the Teensy, or on the PC from the raw frames (default: {default.processing})",
    )
    group.add_argument(
        "--no-teensy-maps", action="store_true", help="--processing pc: do not run the Teensy's fit beside it"
    )


def pywg_config(args: argparse.Namespace, default: PywgConfig = PywgConfig()) -> PywgConfig:
    """The `PywgConfig` of the options of `add_pywg_args` (made with the same `default`, e.g. from a config file)."""
    return replace(
        default,
        port=args.port,
        calibration_path=args.sensor_calibration,
        upload=default.upload and not args.no_upload,
        phase_deg=args.phase_deg,
        threshold=args.threshold,
        average=args.average,
        background_cycles=args.background_cycles,
        processing=args.processing,
        teensy_maps=default.teensy_maps and not args.no_teensy_maps,
    )


# --- Terminal ---
class TerminalTouchSource(_ThreadedSource):
    """Covered holes typed in the terminal, held until the next line.

    `aliases` maps names (e.g. "+x") to holes, so a line can name them instead of their index.
    """

    TAP_S = 0.2  # How long `t ...` covers the holes
    TOUCH_AMPLITUDE = 1.0
    TOUCH_DISTANCE_CM = 0.0

    def __init__(self, aliases: dict[str, tuple[int, ...]] | None = None):
        super().__init__()
        self._aliases = aliases or {}
        self.quit_requested = threading.Event()
        self._publish(TouchFrame())

    def help(self) -> str:
        names = f" or a name in {list(self._aliases)}" if self._aliases else ""
        return f"""Terminal touch input (each line replaces the covered holes):
    <hole> [<hole> ...]     cover these holes until the next line; a hole is an index{names}
    t <hole> [<hole> ...]   tap: cover them for {self.TAP_S} s
    (empty line)            release all
    q                       quit"""

    def parse(self, line: str) -> tuple[frozenset[int], bool] | None:
        """The holes of `line` and whether it is a tap; None for `q`. ValueError if a hole is unknown."""
        parts = line.strip().lower().split()
        if parts in (["q"], ["quit"], ["exit"]):
            return None
        tap = bool(parts) and parts[0] == "t"
        holes = set()
        for part in parts[1:] if tap else parts:
            if part in self._aliases:
                holes.update(self._aliases[part])
            else:
                try:
                    holes.add(int(part))
                except ValueError:
                    raise ValueError(f"Unknown hole '{part}'") from None
        return frozenset(holes), tap

    def latest(self) -> TouchFrame | None:
        # The typed holes stay covered until the next line: they are covered now
        frame = super().latest()
        return None if frame is None else replace(frame, t=time.monotonic())

    def _holes_frame(self, holes: frozenset[int]) -> TouchFrame:
        return TouchFrame(
            tuple(HoleTouch(i, self.TOUCH_DISTANCE_CM, self.TOUCH_AMPLITUDE) for i in sorted(holes)),
        )

    def _run(self) -> None:
        print(self.help())
        while not self._stop.is_set():
            try:
                line = input("touch> ")
            except EOFError:
                line = "q"
            try:
                parsed = self.parse(line)
            except ValueError as e:
                print(e)
                continue
            if parsed is None:
                self._publish(TouchFrame())
                self.quit_requested.set()
                return
            holes, tap = parsed
            self._publish(self._holes_frame(holes))
            if tap:
                time.sleep(self.TAP_S)
                self._publish(TouchFrame())


def main():
    inputs = ["teensy", "pywg", "terminal"]
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--input", choices=inputs, default="teensy")
    # The two Teensy sources have options of the same names (--port, ...): only those of the chosen one. Read
    # --input first with a parser without -h, so that --help lists them
    pre = argparse.ArgumentParser(add_help=False)
    pre.add_argument("--input", choices=inputs, default="teensy")
    chosen, _ = pre.parse_known_args()
    if chosen.input == "pywg":
        add_pywg_args(parser)
    else:
        add_teensy_args(parser)
    args = parser.parse_args()

    try:
        if args.input == "pywg":
            source = PywgTouchSource(pywg_config(args))
        elif args.input == "teensy":
            source = TeensyTouchSource(teensy_config(args))
        else:
            source = TerminalTouchSource()
    except (FileNotFoundError, ValueError) as e:
        parser.exit(1, f"Error: {e}\n")

    # A line when the covered holes change, and the result rate every second
    shown, last, n_frames, t_rate = None, None, 0, time.monotonic()
    try:
        source.start()
        while not getattr(source, "quit_requested", threading.Event()).is_set():
            frame = source.latest()
            if frame is not None and frame is not last:
                last, n_frames = frame, n_frames + 1
                if frame.covered != shown:
                    shown = frame.covered
                    holes = ", ".join(
                        f"{h.idx} ({h.distance_cm:.1f} cm, amplitude {h.amplitude:.2f})" for h in frame.holes
                    )
                    print(f"[{frame.t:.2f}] {holes or 'nothing covered'}")
            if args.input != "terminal" and time.monotonic() - t_rate >= 1.0:
                print(f"  {n_frames / (time.monotonic() - t_rate):.1f} results/s")
                n_frames, t_rate = 0, time.monotonic()
            time.sleep(0.005)
    except KeyboardInterrupt:
        print()
    except (RuntimeError, TimeoutError) as e:
        print(f"Stopping: {e}")
    finally:
        source.close()


if __name__ == "__main__":
    main()
