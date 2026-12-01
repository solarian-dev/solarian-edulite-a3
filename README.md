# solarian-edulite-a3

EDULITE A3 arm module for Solarian. Joints use the Solarian Arm 1 names
(`shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`, `wrist_yaw`,
`wrist_roll`). Motors are Robstride RS00 (joints 1-3) and EL05 (joints 4-6) on
one CAN bus; this plugin imports `RobstrideServo` from `solarian-robstride`.
For a gripper, use `Gripper1RobstrideModule` from `solarian-gripper1[robstride]`
on the same adapter.

## Installation

```bash
pip install -e "plugins/solarian-robstride[hardware]"
pip install -e "plugins/solarian-edulite-a3[hardware]"
```

## Modules

| Entry point | Class | Role |
|---|---|---|
| `edulite-a3-arm` | `EduliteA3ArmModule` | 6 joints + Mink IK (`x..rz`) |

`solarian install edulite-a3` copies the arm's default config,
`templates/modules/edulite_a3_arm.yaml`, to `conf/modules/edulite_a3_arm.yaml`.
A module reads `conf/modules/<attribute>.yaml`, so rename the file after the
arm's attribute on your `Robot`: `right_arm.yaml` for the example below, and
one copy per arm on a two-arm robot. Give the gripper's
`conf/modules/<attribute>.yaml` the same `port` so the USB-CAN adapter is
shared.

Attach on a `Robot` the same way Solarian Arm 1 does:

```python
from solarian.core.robot import Robot
from solarian.sim import SceneConfig, ModuleAttachment
from solarian_edulite_a3 import ARM_MJCF_PATH
from solarian_edulite_a3.arm import EduliteA3ArmModule
from solarian_gripper1 import MJCF_ROBSTRIDE_PATH
from solarian_gripper1.gripper_robstride import Gripper1RobstrideModule

class EduliteRobot(Robot):
    right_arm = EduliteA3ArmModule(ik_tcp=Gripper1RobstrideModule.tcp_from_flange)
    right_gripper = Gripper1RobstrideModule()
    scene = SceneConfig(
        attachments=[
            ModuleAttachment(module="right_arm", mjcf=ARM_MJCF_PATH, prefix="arm/"),
            ModuleAttachment(
                module="right_gripper",
                mjcf=MJCF_ROBSTRIDE_PATH,
                parent_site="arm/flange",
                child_site="flange",
                prefix="gripper/",
            ),
        ],
    )
```

## Safety limits

`max_speed`, `max_accel`, `max_joint_speed` and `max_joint_accel` are ceilings
on this arm: a skill that asks for more (teleop, a policy) gets the configured
value. `max_joint_speed` (rad/s, default 0.3) also holds Cartesian moves, which
slow down wherever they would need a faster joint, and it is the `moveJ` speed
when the caller names none. `solarian calibrate-arm` measures all three speeds.

Every joint also has a speed cap below the planner, whatever it is commanded:
1.5 x `max_joint_speed`, set on start and again whenever calibration changes
the speed. In CSP the motor enforces it; in MIT mode the bus does, by bounding
how far each tick's target may move. No planned move reaches it; a bad target
or a wrong calibration does.

Enabling torque holds each joint where it is: in CSP the present position is
latched as the motor's target first, and in MIT mode the first command after
the enable is a hold at the present position.

## Control mode

The config template sets `control_mode: csp`, with each motor's current cap and
loop gains tuned on an EduLite A3 carrying Gripper 1 (see
[Tuned CSP settings](#tuned-csp-settings)). Without a `control_mode` in the
yaml, the arm runs in MIT mode.

`control_mode: mit` drives the joints the way RobStride's own EL-A3 SDK does. Every tick sends each motor a type 1 (MIT) frame: its target,
a velocity, a stiffness Kp, a damping Kd and a torque, and the motor applies
`Kp (target - position) + Kd (velocity - speed) + torque`. The torque is the
model's gravity load at the target pose, so the stiffness only has to correct
small errors, and the velocity is the target's own rate, so the damping does
not brake a planned move.

`control_mode: csp` uses the motors' own position loop instead. It sends no
gravity torque, so the loop's integrator holds the load, and its gains decide
how the arm follows a moving target.

The gripper stays in CSP either way: its motor carries no gravity load, and
the bus only sends MIT frames to the arm joints.

MIT fields (ignored in CSP):

- `mit_kp` (Nm/rad, default 80) and `mit_kd` (Nm·s/rad, default 4): one value
  for every joint, or a map by joint name. These are the vendor's defaults.
  Raise Kp for a stiffer hold; raise Kd if it overshoots.
- `gravity_feedforward` (default 1.0): the share of the model's gravity torque
  sent. 0 leaves gravity to Kp, and the arm sags until the error pays for it.
  A joint whose target is on a limit that gravity presses it against gets none:
  folded at rest, the upper arm and forearm lie on their stops, and holding them
  a hair off with the model's torque would cost the elbow its full load. The
  torque fades back in over the first 0.05 rad off the stop.
- `tool_mass_kg` (default 0) and `tool_com` (m, flange frame, +z out of the
  flange): whatever is bolted to the flange, which the arm's model does not
  contain. Without it the arm droops by the tool's weight over Kp.

The link masses in the MJCF are the vendor's (`el_a3.urdf` in the EL-A3 SDK),
moved into this model's frames, about 1.8 kg for the moving links. The last
link keeps its own small mass: the vendor's includes their gripper, which is
what `tool_mass_kg` describes here.

CSP settings (ignored in MIT) go in each actuator's `motor_params`, under the
motor's own names. They are written while the motor is disabled, before torque
comes on. A setting left out is not written, so the motor keeps what it has:
its factory value after a power cycle, since these writes are not saved to
flash.

- `limit_cur` (A): the CSP current limit, factory RS00 15.5 (the three
  shoulder and elbow motors) and EL05 11 (the wrists). The position loop's
  integrator holds the gravity load and, commanded onto a stop, pushes into it
  up to this limit. Size it from the joint's worst gravity load with some
  margin; too low cannot hold the arm up.
- `loc_kp`, `spd_kp`, `spd_ki`: the position loop's Kp and the speed loop's Kp
  and Ki, vendor defaults 40, 6 and 0.02.

The module-level `motor_current_limit`, `csp_loc_kp`, `csp_spd_kp` and
`csp_spd_ki` set the same values for every joint, or a map by joint name. An
actuator's `motor_params` are written after them and win.

### Tuned CSP settings

The template's values come from an EduLite A3 with Gripper 1 (Robstride) on the
flange, following a replayed cup-arrange policy at 90 Hz:

| Joint | `limit_cur` | `loc_kp` | `spd_kp` | `spd_ki` |
|---|---|---|---|---|
| shoulder_lift | 13.0 | 20 | 6 | 0.02 |
| elbow_flex | 6.5 | 20 | 6 | 0.02 |
| shoulder_pan and the wrists | factory | 40 | 6 | 0.02 |

- `limit_cur` is twice the joint's worst-case gravity load over its range with
  that gripper (6.8 Nm and 3.4 Nm), at a measured ~1.05 Nm/A. Scale it with a
  heavier tool.
- At the vendor's `loc_kp` 40, shoulder_lift and elbow_flex ring at about 4 Hz
  while moving, about 1 degree. A policy that switches to a new action chunk
  every second keeps exciting it, and the arm visibly wiggles. At 20 they track
  without ringing and without added lag; 15 adds about 10 ms of lag for little
  more.
- `spd_kp` 8 buzzes audibly at rest; 4 tracks worse than 6.

Every motor states all three gains, because a motor keeps the last value
written until it is power-cycled: dropping a key from the yaml does not bring
back the vendor value.

Re-run `solarian calibrate-arm` after switching mode or changing gains: the
speeds and latencies it measures depend on how the joints track.

## Calibration

The joints report absolute position, so there is no range sweep.
`solarian calibrate` asks for the arm folded at rest (upper arm lowered onto
its stop, forearm folded back over it, wrist straight, pan and roll centred),
which is every model joint at 0. That pose sets each joint's offset, and the MJCF limits set the window
around it. The sign check that follows confirms each joint's direction against
the live sim; the template's `drive_mode` values are first guesses from the
vendor SDK.

A motor counts turns only while it is powered. After power-up its first
reading falls in the window its `zero_sta` parameter picks: 0..2pi from the
factory, or -pi..pi. On 0..2pi a joint resting a hair below its zero, as the
folded pose puts pan and yaw, powers up a full turn off its offset, and the
next command spins it back. So calibration first sets every joint to -pi..pi
and saves it to the motor, as the vendor's MotorStudio does, and when it had
to change one it asks you to switch the motor power off and on before it
captures the pose. Lift and elbow travel a little past pi, so power the arm up
folded. A switch-off too short to reset a motor keeps its turn count, so when
any joint reads beyond pi at the folded pose, calibration stops and asks for a
longer power cycle rather than save an offset a turn off.

Torque is off while calibrating and the arm is limp: support it.

## Hardware

- Robstride USB-CAN adapter (CH340): see `solarian-robstride` README.
- CAN IDs 1-6 on the arm, ID 7 on the gripper.
- Joint models are declared in `arm.py` (`rs00` for 1-3, `el05` for 4-6);
  change them there if your arm has different motors.
- The MJCF's `wrist_flex` range (-0.67 to 2.35 rad) is wider than the vendor
  SDK's ±1.57 rad. Check the real wrist's stops before trusting the upper end.
