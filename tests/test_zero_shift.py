"""A joint zero measured after calibration has to survive the arm's own save."""

from solarian.core.calibration import MotorCalibration
from solarian_edulite_a3.arm import IK_JOINTS, EduliteA3ArmConfig, EduliteA3ArmModule


def _arm() -> EduliteA3ArmModule:
    actuators = {
        name: {"id": i + 1, "port": "can", "model": "rs00" if i < 3 else "el05"}
        for i, name in enumerate(IK_JOINTS)
    }
    return EduliteA3ArmModule(
        EduliteA3ArmConfig(frequency=90, actuators=actuators), name="left_arm"
    )


def _reading(cal: MotorCalibration, raw: int) -> int:
    """Ticks above the window's low end, as the bus reads a raw encoder value."""
    return (raw - cal.homing_offset) - cal.range_min


def test_a_shifted_zero_survives_the_window_rederived_on_save():
    arm = _arm()
    before = MotorCalibration(id=4, drive_mode=0, homing_offset=1273, range_min=0, range_max=0)
    arm._zero_pose_windows({"wrist_flex": before})

    arm._save_calibration({"wrist_flex": arm.shift_zero("wrist_flex", before, -381)})

    saved = arm.calibration["wrist_flex"]
    assert (saved.range_min, saved.range_max) == (before.range_min, before.range_max)
    for raw in (30000, 33000, 36000):
        assert _reading(saved, raw) - _reading(before, raw) == 381
