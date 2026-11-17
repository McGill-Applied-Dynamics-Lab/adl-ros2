"""Haptic teleoperation of the real FR3, built on ``haptic_teleop`` (adl-python).

The entry point is ``fr3_teleop`` (``fr3_haptic.teleop``). Nothing is imported here, so the
ROS-free submodules (``fr3_haptic.scripted``, ``fr3_haptic.guide``) import without arm_client,
e.g. in the analysis environment.
"""
