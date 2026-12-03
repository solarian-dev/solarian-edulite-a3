"""EDULITE A3 6-DOF arm module (Robstride joints + Mink IK)."""

from __future__ import annotations

import logging
import math
from dataclasses import replace
from typing import Literal

from solarian.core.actuator_module import SPEED_BACKSTOP_MARGIN
from solarian.core.arm_module import ArmModule
from solarian.core.calibration import MotorCalibration
from solarian.core.configs import ModuleConfig
from solarian.core.data import PosData
from solarian.core.ik import CartesianIKActuator, MinkIK
from solarian_edulite_a3 import ARM_MJCF_PATH
from solarian_edulite_a3.gravity import GravityFeedforward
from solarian_robstride.actuator import RobstrideServo
from solarian_robstride.protocol import PROTOCOL_CPR, RunMode, params_for_model

logger = logging.getLogger(__name__)

# Same names as Solarian Arm 1. CAN IDs 1-6 stay in YAML; MinkIK maps 1:1 onto MJCF.
IK_JOINTS = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_yaw",
    "wrist_roll",
]


class EduliteA3ArmConfig(ModuleConfig):
    #: ``mit``: every tick sends each motor its target, velocity, stiffness,
    #: damping and the torque that holds the arm against gravity. ``csp``: the
    #: motors' own position loop, with each actuator's ``motor_params`` as its
    #: gains; the config template carries a tuned set.
    control_mode: Literal["mit", "csp"] = "mit"
    #: MIT stiffness (Nm/rad) and damping (Nm·s/rad): one value for every joint,
    #: or one per joint name. The vendor SDK's defaults.
    mit_kp: float | dict[str, float] = 80.0
    mit_kd: float | dict[str, float] = 4.0
    #: Share of the model's gravity torque sent in MIT mode; 0 leaves it all to Kp.
    gravity_feedforward: float = 1.0
    #: What is bolted to the flange, which the arm's model does not contain:
    #: mass (kg) and centre of mass (m) in the flange frame, +z pointing out.
    tool_mass_kg: float = 0.0
    tool_com: list[float] = [0.0, 0.0, 0.0]
    #: CSP motor parameters: one value for every joint, or a map by joint name in
    #: which a joint left out is not written. ``None`` writes nothing, so the
    #: motor keeps what it has: its factory value after a power cycle, since these
    #: writes are not saved to flash. An actuator's own ``motor_params``
    #: (``limit_cur``, ``loc_kp``, ``spd_kp``, ``spd_ki``) are written after
    #: these and win.
    #: Current cap (A); factory RS00 15.5, EL05 11. It bounds how hard the
    #: position loop pushes into a stop or an obstacle; too low cannot hold the
    #: arm up.
    motor_current_limit: float | dict[str, float] | None = None
    #: Position loop Kp, speed loop Kp and Ki; vendor defaults 40, 6 and 0.02.
    csp_loc_kp: float | dict[str, float] | None = None
    csp_spd_kp: float | dict[str, float] | None = None
    csp_spd_ki: float | dict[str, float] | None = None
    #: Never unlimited on this arm: the motors' own speed cap is derived from it,
    #: and they allow up to 33 (RS00) and 50 (EL05) rad/s.
    max_joint_speed: float = 0.3


#: Robstride ``configure`` key -> the config field that sets it in CSP.
CSP_MOTOR_PARAMS = {
    "limit_cur": "motor_current_limit",
    "loc_kp": "csp_loc_kp",
    "spd_kp": "csp_spd_kp",
    "spd_ki": "csp_spd_ki",
}


def csp_motor_params(cfg: EduliteA3ArmConfig) -> dict[str, dict[str, float]]:
    """Per joint, the CSP parameters the config sets."""
    params: dict[str, dict[str, float]] = {name: {} for name in IK_JOINTS}
    for key, field in CSP_MOTOR_PARAMS.items():
        value = getattr(cfg, field)
        if value is None:
            continue
        if not isinstance(value, dict):
            value = dict.fromkeys(IK_JOINTS, value)
        # A misspelt joint would otherwise leave that motor on its factory value.
        unknown = sorted(set(value) - set(IK_JOINTS))
        if unknown:
            raise ValueError(f"{field}: unknown joints {unknown}; expected some of {IK_JOINTS}")
        for name, v in value.items():
            params[name][key] = float(v)
    return params


def zero_pose_window(
    lo: float, hi: float, drive_mode: int, ticks_per_rad: float
) -> tuple[int, int]:
    """``(range_min, range_max)`` for a joint whose model zero reads mid-encoder.

    The normalized value maps linearly onto the model limits ``[lo, hi]`` (rad),
    and ``drive_mode`` 1 negates it, so with an asymmetric range the window
    depends on the sign as well as on the zero.
    """
    mid = (PROTOCOL_CPR - 1) // 2
    if drive_mode:
        lo, hi = -hi, -lo
    return int(round(mid + lo * ticks_per_rad)), int(round(mid + hi * ticks_per_rad))


class EduliteA3ArmModule(ArmModule):
    """EL-A3 arm: six Robstride joints plus Cartesian IK via mink / MuJoCo."""

    config_class = EduliteA3ArmConfig

    shoulder_pan = RobstrideServo(model="rs00")
    shoulder_lift = RobstrideServo(model="rs00")
    elbow_flex = RobstrideServo(model="rs00")
    wrist_flex = RobstrideServo(model="el05")
    wrist_yaw = RobstrideServo(model="el05")
    wrist_roll = RobstrideServo(model="el05")

    x = CartesianIKActuator()
    y = CartesianIKActuator()
    z = CartesianIKActuator()
    rx = CartesianIKActuator()
    ry = CartesianIKActuator()
    rz = CartesianIKActuator()

    ik_backend = MinkIK(
        mjcf=ARM_MJCF_PATH,
        joints=dict(zip(IK_JOINTS, IK_JOINTS)),
        frame="flange",
        position_cost=1.0,
        orientation_cost=1.0,
    )

    # A caller's speed or acceleration replaces the config's on ArmModule; on
    # this arm the config values are ceilings a caller can only go under.
    def _pose_speed_kwargs(self, max_pos_speed=None, max_rot_speed=None):
        caps = super()._pose_speed_kwargs()
        asked = super()._pose_speed_kwargs(max_pos_speed, max_rot_speed)
        return {key: min(asked[key], caps[key]) for key in asked}

    def _pose_accel_kwargs(self, max_pos_acc=None, max_rot_acc=None):
        caps = super()._pose_accel_kwargs()
        asked = super()._pose_accel_kwargs(max_pos_acc, max_rot_acc)
        return {
            key: asked[key] if caps[key] is None else min(asked[key], caps[key])
            for key in asked
        }

    def moveJ(self, q, speed=None, acceleration=None, t_now=None) -> None:
        # Core caps the speed at max_joint_speed; the default is that cap too.
        speed = self.cfg.max_joint_speed if speed is None else speed
        cap = self.cfg.max_joint_accel
        if acceleration is not None and cap is not None:
            acceleration = min(acceleration, cap)
        super().moveJ(q, speed=speed, acceleration=acceleration, t_now=t_now)

    def _joint_bus(self):
        """The Robstride bus under the IK wrapper, or a proxy to it.

        In sim it is the world's bus, which has none of the Robstride methods.
        """
        port = next(p for p, names in self.actuators_by_port.items() if IK_JOINTS[0] in names)
        return self.module_bus.component_bus_by_port[port].inner_bus

    def _per_joint(self, value: float | dict[str, float]) -> dict[str, float]:
        if isinstance(value, dict):
            return {name: float(value[name]) for name in IK_JOINTS}
        return {name: float(value) for name in IK_JOINTS}

    def initialize(self):
        super().initialize()
        # Run mode and limits only take while the motor is disabled.
        self.disable_torque(IK_JOINTS)
        bus = self._joint_bus()
        if self.cfg.control_mode == "mit" and hasattr(bus, "use_motion_control"):
            kp, kd = self._per_joint(self.cfg.mit_kp), self._per_joint(self.cfg.mit_kd)
            bus.use_motion_control(
                {name: (kp[name], kd[name]) for name in IK_JOINTS},
                GravityFeedforward(
                    self._joint_limits(),
                    tool_mass_kg=self.cfg.tool_mass_kg,
                    tool_com=self.cfg.tool_com,
                    scale=self.cfg.gravity_feedforward,
                ),
            )
        else:
            self.configure_components(
                {"run_mode": int(RunMode.POSITION_CSP)}, component_names=IK_JOINTS
            )
            for name, params in csp_motor_params(self.cfg).items():
                if params:
                    self.configure_components(params, component_names=[name])
                    logger.info("EDULITE A3 '%s' %s: CSP %s", self.name, name, params)
        self.apply_motor_params()
        self.enable_torque_holding()
        # After the enable: a disabled motor ignores a limit_spd write.
        self.apply_speed_backstop()

    def rest_joints(self) -> dict[str, float]:
        """Folded at rest, the model's zero: the upper arm and forearm lie on their stops."""
        return {name: 0.0 for name in IK_JOINTS}

    def apply_speed_backstop(self):
        """Cap every joint at margin x ``max_joint_speed``.

        In CSP the motor enforces it as ``limit_spd``; in MIT the bus bounds how
        far each target may step. The joints are direct drive, so joint and
        motor radians are the same. Cartesian moves are held under
        ``max_joint_speed`` too, so no planned move reaches this cap; a bad
        target or a wrong calibration does.
        """
        limit = SPEED_BACKSTOP_MARGIN * float(self.cfg.max_joint_speed)
        bus = self._joint_bus()
        if hasattr(bus, "set_speed_cap"):
            bus.set_speed_cap(IK_JOINTS, limit)
        else:
            self.configure_components({"limit_spd": limit}, component_names=IK_JOINTS)
        logger.info("EDULITE A3 '%s': motor speed cap %.2f rad/s per joint", self.name, limit)

    def _ticks_per_rad(self, name: str) -> float:
        params = params_for_model(self.actuators[name].cfg.model)
        return (PROTOCOL_CPR - 1) / (params.p_max - params.p_min)

    def _zero_pose_windows(self, calibration: dict[str, MotorCalibration]) -> None:
        limits = self._joint_limits()
        for name in IK_JOINTS:
            entry = calibration.get(name)
            if entry is None:
                continue
            lo, hi = limits[name]
            entry.range_min, entry.range_max = zero_pose_window(
                lo, hi, int(entry.drive_mode), self._ticks_per_rad(name)
            )

    def _save_calibration(self, calibration: dict):
        # The sign check flips drive_mode in place, which moves the window.
        self._zero_pose_windows(calibration)
        super()._save_calibration(calibration)

    def shift_zero(self, name: str, cal: MotorCalibration, ticks: int) -> MotorCalibration:
        # Every save re-derives the window from the model limits, so a shifted
        # window would be lost: the zero lives in homing_offset alone.
        return replace(cal, homing_offset=cal.homing_offset + ticks)

    def calibrate(self) -> None:
        """Calibrate from one pose: the arm folded at rest, which is the model's zero.

        The joints report multi-turn absolute position, so there is nothing to
        sweep: that pose fixes each joint's offset and the model limits fix the
        window around it. Each joint starts from the ``drive_mode`` in its yaml
        (0 if unset); the sign check that ``solarian calibrate`` runs next
        confirms or flips it against the live sim.

        The offsets only hold across power cycles once every motor reports
        -pi..pi after power-up, so a motor still on its factory 0..2pi is
        switched first, and the pose is captured after the power cycle that
        makes the switch take effect.
        """
        self.disable_torque(IK_JOINTS)
        bus = self._joint_bus()
        changed = bus.centre_power_up_positions(IK_JOINTS)
        if changed:
            print(
                "\n=== Step 0: Power-up position range ===\n"
                f"{', '.join(changed)} reported 0..2pi after power-up, so a joint resting\n"
                "just below its zero came up a full turn off. They are now set to -pi..pi\n"
                "and saved, which applies from the next power-up.\n"
                "Leave the arm folded at rest, switch the motor power off and on again."
            )
            input("Press ENTER once the motors are powered again...")
            bus.disconnect()
            bus.connect()
            if still := bus.centre_power_up_positions(IK_JOINTS):
                raise RuntimeError(f"{', '.join(still)} did not keep zero_sta=1 across the power cycle")
        print(
            "\n=== Step 1: Zero pose ===\n"
            "Torque is off: support the arm, it is limp.\n"
            "Fold it to its rest pose: upper arm lowered onto its stop, forearm folded\n"
            "back over it onto its stop, wrist straight and in line with the forearm,\n"
            "pan and roll centred. That is every model joint at 0, the pose the next\n"
            "step shows on screen."
        )
        input("Press ENTER when the arm rests folded...")

        # Folded is every joint's zero and no joint travels past pi, so a reading
        # beyond pi is a turn the motor counted before this power-up.
        mid = (PROTOCOL_CPR - 1) / 2
        raw = bus.read(PosData, IK_JOINTS, normalize=False)
        turned = {
            name: (raw[name] - mid) / self._ticks_per_rad(name)
            for name in IK_JOINTS
            if abs(raw[name] - mid) > math.pi * self._ticks_per_rad(name)
        }
        if turned:
            readings = ", ".join(f"{name} {rad:+.2f} rad" for name, rad in turned.items())
            raise RuntimeError(
                f"Folded, every joint should read within +-pi, but {readings}: the motors "
                "kept a turn count from before. Leave the arm folded, switch the motor "
                "power off for at least 10 s, and run the calibration again."
            )

        offsets = bus.set_half_turn_homings(IK_JOINTS)
        calibration = {
            name: MotorCalibration(
                id=int(self.actuators[name].cfg.id),
                drive_mode=int(self.actuators[name].cfg.drive_mode or 0),
                homing_offset=int(offsets[name]),
                range_min=0,
                range_max=PROTOCOL_CPR - 1,
            )
            for name in IK_JOINTS
        }
        self._save_calibration(calibration)
        self.write_calibration()
        for name in IK_JOINTS:
            entry = self.calibration[name]
            print(
                f"  {name}: center_offset={entry.homing_offset}, "
                f"range {entry.range_min} .. {entry.range_max}, drive_mode={entry.drive_mode}"
            )
