"""CSP motor parameters from the EDULITE A3 arm config."""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from solarian.core.configs import ActuatorConfig
from solarian_edulite_a3.arm import (
    IK_JOINTS,
    EduliteA3ArmConfig,
    EduliteA3ArmModule,
    csp_motor_params,
)


def config(**fields) -> EduliteA3ArmConfig:
    return EduliteA3ArmConfig(frequency=90, control_mode="csp", **fields)


def test_unset_fields_write_nothing():
    assert csp_motor_params(config()) == {name: {} for name in IK_JOINTS}


def test_one_value_reaches_every_joint_and_a_map_only_its_joints():
    cfg = config(csp_spd_kp=4.0, motor_current_limit={"shoulder_lift": 13.0, "elbow_flex": 6.5})
    params = csp_motor_params(cfg)
    assert all(params[name]["spd_kp"] == 4.0 for name in IK_JOINTS)
    assert params["elbow_flex"]["limit_cur"] == 6.5
    assert params["shoulder_lift"]["limit_cur"] == 13.0
    assert "limit_cur" not in params["shoulder_pan"]


def test_a_misspelt_joint_is_refused():
    with pytest.raises(ValueError, match="elbow"):
        csp_motor_params(config(motor_current_limit={"elbow": 6.5}))


def test_an_actuators_motor_params_are_written_after_the_module_defaults_and_before_enable():
    arm = EduliteA3ArmModule.__new__(EduliteA3ArmModule)
    arm.name = "left_arm"
    arm.cfg = config(csp_loc_kp=40.0)
    arm.actuators = {
        name: SimpleNamespace(
            cfg=ActuatorConfig(port="p", motor_params={"loc_kp": 20.0} if name == "elbow_flex" else {})
        )
        for name in IK_JOINTS
    }
    calls = []
    arm.disable_torque = lambda names: calls.append("disable")
    arm._joint_bus = lambda: None
    arm.configure_components = lambda params, component_names: calls.append((component_names, params))
    arm.enable_torque_holding = lambda: calls.append("enable")
    arm.apply_speed_backstop = lambda: None

    arm.initialize_hardware()

    writes = [call for call in calls if isinstance(call, tuple)]
    elbow = [params["loc_kp"] for names, params in writes if names == ["elbow_flex"]]
    assert elbow == [40.0, 20.0]
    assert calls[-1] == "enable"
    assert calls.count((["elbow_flex"], {"loc_kp": 20.0})) == 1
