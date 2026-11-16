import numpy as np
import pytest
from arm_client.teleop import inverse3_teleop as i3mod


class _FakeI3Websocket:
    def __init__(self, uri: str = "ws://localhost:10001", start_ok: bool = True):
        self.uri = uri
        self._start_ok = start_ok
        self._connected = start_ok
        self._position = np.zeros(3)
        self._velocity = np.zeros(3)
        self.last_force = np.zeros(3)
        self.forces = []
        self.stopped = False

    def start(self) -> bool:
        self._connected = self._start_ok
        return self._start_ok

    def stop(self):
        self.stopped = True
        self._connected = False

    def get_state(self):
        return self._position.copy(), self._velocity.copy()

    def apply_force(self, force: np.ndarray):
        self.last_force = np.array(force, dtype=float)
        self.forces.append(self.last_force.copy())

    def is_connected(self) -> bool:
        return self._connected


def _make_device(monkeypatch, config: i3mod.Inverse3Config, fake: _FakeI3Websocket, initial_robot_position=None):
    monkeypatch.setattr(i3mod, "Inverse3Websocket", lambda uri: fake)
    if initial_robot_position is None:
        initial_robot_position = np.zeros(3)
    return i3mod.Inverse3Device(initial_robot_position=initial_robot_position, config=config)


def _identity_origin_config(**kwargs) -> i3mod.Inverse3Config:
    """A config whose I3 origin frame has the orientation of the I3 base frame."""
    return i3mod.Inverse3Config(i3_origin_rpy=[0.0, 0.0, 0.0], **kwargs)


def test_init_rejects_invalid_interface_axis():
    cfg = i3mod.Inverse3Config(interface_axis="bad")
    with pytest.raises(ValueError, match="Invalid interface_axis"):
        i3mod.Inverse3Device(initial_robot_position=np.zeros(3), config=cfg)


def test_init_rejects_bad_rpy_length():
    cfg = i3mod.Inverse3Config(i3_origin_rpy=[0.0, 0.0])
    with pytest.raises(ValueError, match="Invalid i3_origin_rpy length"):
        i3mod.Inverse3Device(initial_robot_position=np.zeros(3), config=cfg)


def test_start_raises_when_device_connection_fails(monkeypatch):
    fake = _FakeI3Websocket(start_ok=False)
    device = _make_device(monkeypatch, i3mod.Inverse3Config(), fake)

    with pytest.raises(RuntimeError, match="Failed to connect"):
        device.start()


def test_stop_sends_zero_force_then_stops(monkeypatch):
    fake = _FakeI3Websocket(start_ok=True)
    fake._position = np.array([0.1, 0.2, 0.3])
    device = _make_device(monkeypatch, i3mod.Inverse3Config(), fake)

    device.start()
    device.apply_force(np.array([0.5, -0.1, 0.2]))
    assert np.linalg.norm(fake.last_force) > 0.0
    device.stop()

    np.testing.assert_allclose(fake.last_force, np.zeros(3))
    assert fake.stopped


def test_apply_force_is_given_in_origin_frame(monkeypatch):
    fake = _FakeI3Websocket()
    # Origin frame yawed +90 deg from the base frame: origin x is base y
    cfg = i3mod.Inverse3Config(i3_origin_rpy=[0.0, 0.0, 90.0], i3_origin_rpy_degrees=True)
    device = _make_device(monkeypatch, cfg, fake)

    device.apply_force(np.array([1.0, 0.0, 0.0]))
    np.testing.assert_allclose(fake.last_force, np.array([0.0, 1.0, 0.0]), atol=1e-12)


def test_apply_force_zero_when_feedback_disabled(monkeypatch):
    fake = _FakeI3Websocket()
    device = _make_device(monkeypatch, _identity_origin_config(enable_force_feedback=False), fake)

    device.apply_force(np.array([10.0, 0.0, 0.0]))
    np.testing.assert_allclose(fake.last_force, np.zeros(3))


def test_position_and_velocity_frames(monkeypatch):
    fake = _FakeI3Websocket()
    cfg = _identity_origin_config(i3_origin=[0.1, -0.2, 0.3], scale=2.0)
    device = _make_device(monkeypatch, cfg, fake, initial_robot_position=np.array([0.5, 0.0, 0.0]))

    fake._position = np.array([1.0, 2.0, 3.0])
    fake._velocity = np.array([0.1, 0.2, 0.3])
    device.update_device_state()

    np.testing.assert_allclose(device.position_base, np.array([1.0, 2.0, 3.0]), atol=1e-7)
    # Origin frame: the base-frame position seen from the workspace center
    np.testing.assert_allclose(device.position_origin, np.array([0.9, 2.2, 2.7]), atol=1e-7)
    # Robot frame: scaled, and offset by the robot's initial position
    np.testing.assert_allclose(device.position_robot, np.array([2.3, 4.4, 5.4]), atol=1e-7)
    np.testing.assert_allclose(device.velocity_origin, np.array([0.1, 0.2, 0.3]), atol=1e-7)
    np.testing.assert_allclose(device.velocity_robot, np.array([0.2, 0.4, 0.6]), atol=1e-7)
