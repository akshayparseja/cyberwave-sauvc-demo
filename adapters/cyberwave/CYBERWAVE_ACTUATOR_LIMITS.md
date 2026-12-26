# Cyberwave actuator schema limits for an AUV (checked 2026-12-22)

Why the SAUVC AUV cannot be propelled by direct actuator commands in Cyberwave's
cloud MuJoCo simulation, and what would unblock it.

## What the universal schema accepts

Tested by patching a test actuator into the AUV twin's `universal_schema.actuators`
(`PATCH /api/v1/twins/{uuid}/universal-schema/batch`) and reading the backend
validation error (`invalid value for type, expected ActuatorType @
$.actuators[*].type`). The test actuator was removed again.

| `type` value | Accepted |
|---|---|
| `position` | yes |
| `velocity` | yes |
| `torque` | yes |
| `motor` | yes |
| `force` | no (400) |
| `thrust` | no (400) |
| `effort`, `current`, `pwm`, `general` | no (400) |

Actuator objects are **joint-bound only**: fields are `name`, `type`, `joint`,
`kp`/`ki`/`kd`, `max_torque`, `gear_ratio`, `torque_constant`, etc. There is no
`site`, `body`, `link`, or wrench field, and no force/torque actuator that acts
on a body or site rather than a joint.

The AUV twin's schema currently has five `torque` actuators, one per thruster
hinge joint (`thruster_d_port_joint_motor`, `thruster_d_stbd_joint_motor`,
`thruster_f_port_joint_motor`, `thruster_f_stbd_joint_motor`,
`thruster_f_top_joint_motor`, `max_torque: 50`). The URDF→MJCF exporter turns
these into `<motor ... joint="...__thruster_*_joint">` elements on the
propeller hinges. Torque on a propeller hinge spins the propeller mesh but
applies no thrust force to the hull.

## Consequences

- **Joint-level control** works: catcher fingers/rods (position actuators),
  thruster hinges (torque motors) all move.
- **Direct actuator / edge teleop** is the right layer for a real AUV (an edge
  driver can map twin commands to thruster PWM/CAN), but in Cyberwave's cloud
  MuJoCo it can only address the actuators present in the exported MJCF, and
  those are joint actuators. There is no direct-actuator path to hull thrust.
- **High-level base primitives** work as a workaround: assigning the built-in
  `Drone Controller` policy (`31528ee5-99a8-4315-b255-35647ed73306`, MuJoCo
  adapter `free_body_velocity`, enabled) to the AUV and setting
  `fixed_base=False` lets `arm` + `takeoff`, `move_forward`, `move_backward`,
  `strafe_left`, `strafe_right`, `ascend`, `descend`, `stop` translate the hull
  in the cloud sim. Live pose comes from `twin.pose`. This is kinematic/velocity
  driving by the policy adapter, not thruster physics.
- No raw MJCF import, external wrench API, buoyancy/gravity setting, or live
  mid-sim pose update is available to replace the exported actuator model.

## Feature request for Cyberwave

To simulate a thruster-driven AUV honestly, one of:

1. a `force`/`thrust` actuator type in the universal schema that targets a
   link/site (e.g. 60 N force along a thruster site's axis), or
2. an external wrench / impulse API on a running simulation, or
3. raw MJCF import so a scene with `<general>`/`<motor site="...">` or
   `<force>`-style actuators can be used, or
4. a body-velocity / live pose update channel that applies to the running body.

A separate local MuJoCo setup (not included in this public repo) models the hull thrusters with five 60 N force actuators on thruster sites and neutral buoyancy via `gravcomp=1`.

## Cyberwave reply (2026-12-26)

"Passed your full list to the product team: thrust on a body, contact settings,
drone hold, live state updates and gravity/buoyancy.

A workaround for now: export your scene and run it in local MuJoCo. There you
can attach thrusters to a site, set gravity and fluid density, and tune contacts
yourself. A hybrid of local MuJoCo and Cyberwave is fine for a Cohort 3
project."

So the gaps are confirmed as platform limitations (not a misconfiguration), and
the endorsed shape for a Cohort 3 project is the hybrid:

- **Cyberwave cloud sim**: scene/twins, asset + catcher schema, aimed cameras
  (`usb_cam1_forward`, `usb_cam2_down`, `usb_cam3_chase`, `overview_cam`), live
  camera frames, VLM detection workflow + alerts, third-person recording.
- **Local MuJoCo setup** (not included in this public repo): 5 x 60 N force
  actuators on thruster sites, gravity -9.81 with `gravcomp=1` neutral buoyancy,
  tunable contacts; produces the pick-and-place clip in the demo video.
