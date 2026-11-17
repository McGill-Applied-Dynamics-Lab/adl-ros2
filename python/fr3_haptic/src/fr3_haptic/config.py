"""Configuration of the local dynamics model."""

from dataclasses import dataclass, field


@dataclass(kw_only=True)
class ModelConfig:
    """Local model estimator settings."""

    urdf_package: str = "franka_rim"
    urdf_relative_path: str = "models/fr3_franka_hand.urdf"
    ee_frame_name: str = "fr3_hand_tcp"
    filter_alpha_q: float = 0.3
    filter_alpha_q_dot: float = 0.2
    filter_alpha_tau: float = 0.2
    # Tool mounted in the gripper. Offset is in the EE frame (e.g. [0, 0, L] for a peg of length L along z).
    tool_tip_offset: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    # Reduce with the end effector's orientation held still (DynModel.J_hold = the 3 rotation rows):
    # what the OSC's orientation control does at low frequency. False: rotation free.
    hold_orientation: bool = False
