# reBot B601-DM for CAP Harness

Add a six-axis arm with a parallel gripper to [CAP Harness](https://capharness.modilify.tech/en/). A Python task can compute a tool pose, solve inverse kinematics, plan a trajectory or replay saved observations. The plugin computes targets. A separate physics node advances the simulation.

The plugin has **no motor commands**. It cannot enable, home, move or stop a physical arm. Telemetry is read-only and network access is off by default. You can use the model and planner without a device, calibration or telemetry service.

## Install

Use CAP Harness 0.1.7 and the `default` or `compute` environment. The driver uses MuJoCo, NumPy and SciPy. For the [npm distribution](https://www.npmjs.com/package/@modilify/cap-harness), install Node.js 24 or later, Pixi and pnpm. Replace `cap` with `npx @modilify/cap-harness@0.1.7` if needed.

Before starting the web workspace, set `$env:CAP_ENVIRONMENT = 'default'` in PowerShell or `export CAP_ENVIRONMENT=default` in a POSIX shell. Run these commands from the root of [CAP Harness plugins](https://github.com/modilify/CAP-harness-plugins). Review the preview before installing.

```sh
cap plugin preview ./b601_dm
cap plugin add ./b601_dm
cap plugin run @cap-harness/b601-dm check
```

The offline check inspects the driver files and the 26 binary STL meshes. You can also run it directly with `node b601_dm/check.mjs check`. Installing the plugin updates the registry for your current `CAP_HOME`. Reopen a project to see the new module.

## Try a Python task

Open **Hardware** in a new project, add **B601-DM · 71.5 mm** and save the assembly. In **Nodes**, check the Python name. The first instance normally gets `b601_dm1`. Create a task and put this code in `run.py`.

```python
from cap import b601_dm1 as arm

settings = arm.info()
home = settings["home_rad"]
pose = arm.fk(home)
path = arm.plan(settings["zero_rad"], home, opening_goal=0.75)

print([round(m * 1000, 2) for m in pose["xyz_m"]])
print(round(path["duration_s"], 2))
```

The first line gives the tool center point in millimetres, approximately `[295.41, 0.0, 299.62]`. The second gives the planned duration in seconds, `4.02` at the defaults. This task reads the configuration and computes a plan. The simulated arm stays where it was.

## Simulate the trajectory

Add a physics node named `sim`. A Python node name and an assembly instance ID identify different things. To get the full instance ID for your existing arm, substitute your project and node names in `cap node show Gripper b601_dm1 --full` and copy the `instance` value. The module source is `plugin:b601_dm/arm`.

For a physics node called `sim` and a simulation step of 0.002 seconds, replace the instance ID in the following task. Each call advances ten physics steps, or 0.02 seconds. The last call holds the final targets for another 0.4 seconds.

```python
from cap import b601_dm1 as arm, sim

uid = "YOUR_INSTANCE_ID"
start = arm.observe(sim.state()["positions"], instance=uid)
path = arm.plan(
    start["joints_rad"], arm.info()["home_rad"],
    opening_start=start["opening"], opening_goal=0.75,
    dt_s=0.02, instance=uid,
)
for controls in path["controls"]:
    sim.step(controls, steps=10)
final = sim.step(steps=200)
actual = arm.observe(final["positions"], instance=uid)
print([round(m * 1000, 2) for m in actual["xyz_m"]])
print(round(actual["opening"], 3), actual["within_limits"])
```

At the default reference pose, the last line should read `0.75 True`. The first sample is at `dt_s`. The final sample holds the exact requested targets. For multiple arms, merge their controls for each time interval and call `sim.step` once. Each step advances the entire scene. Use `sim.set_state` for direct pose replay.

## Frames and units

- Angles are in radians, positions in metres and quaternions in `[x, y, z, w]` order. Poses are relative to `base_link`. Apply the base transform for world coordinates.
- `tool0` and `gripper_link` share an origin. Local +X points forward. The sixth joint has an X offset of 23.692 mm. The fixed gripper offset is 159.71 mm. This model excludes a camera mount.
- The opening fraction runs from 0 (closed) to 1 (open). The 71.5 mm specification is the travel of **one finger**. Actual fingertip separation depends on the finger geometry. One position actuator drives two opposed slides through a coupling constraint.
- Each instance keeps its own reference pose, planning limits, telemetry port and calibration. Changing these values cannot correct a mismatch in link or gripper geometry.

| Joint | Range (rad) | Default reference (rad) |
| --- | --- | ---: |
| joint1 | −2.8 to 2.8 | 0 |
| joint2 | −3.14 to 0 | −0.496069 |
| joint3 | −3.14 to 0 | −0.423466 |
| joint4 | −1.87 to 1.57 | −0.072602 |
| joint5 | −1.57 to 1.57 | 0 |
| joint6 | −3.14 to 3.14 | 0 |

The zero pose sets all six joints to zero. The reference pose is the default solver seed. Creating a node leaves the simulation state unchanged.

## Planning and observation

| Method | Result |
| --- | --- |
| `info()` | Frames, joint names, travel, limits, zero and reference poses, planning settings and enabled conversions. |
| `fk(joints, frame='tool0', opening=0.0)` | Position and orientation of a link, flange, finger or tool frame. |
| `ik(xyz_m, quat_xyzw=None, seed=None)` | A bounded numerical solution. Omit the quaternion for position only. Check `converged` and the residuals before using `joints_rad`. |
| `diagnostics(joints, opening=0.0)` | Tool Jacobian, singular values, static gravity bias torques and self-contact pairs with penetration depths. |
| `targets(joints, opening=0.0, instance='')` | Seven actuator controls and eight joint positions, optionally prefixed by an instance ID. |
| `plan(start, goal, opening_start=0.0, opening_goal=0.0, dt_s=0.02, instance='')` | Duration, sample interval and synchronized controls with zero endpoint velocity and acceleration. |
| `observe(positions, instance='')` | Joint angles, finger travel, mean opening, tool pose and a `within_limits` flag. Out-of-range measured values remain visible. |

The inverse solver checks position to 10 µm and orientation to 0.0001 rad when supplied. Convergence does not establish clearance. The planner checks the initial pose and each sample against the arm's simplified self-collision geometry. It does not cover motion between samples, the floor, other arms, added tools or obstacles. Joint interpolation can follow a curved tool path.

The default reference limits are 1 rad/s, 2 rad/s² and 0.35 opening fractions per second. Set `joint_speed_rad_s`, `joint_accel_rad_s2` and `opening_speed_s` per instance. Sample intervals range from 0.001 to 0.1 seconds, with up to 4,096 samples. Actual tracking depends on the load, contacts, force limits and simulation step.

## Recorded data and calibration

**ASPIRE observations.** Use `from_aspire(observation, instance='')` for a model-space observation, healthy telemetry or a successful `call.end` record from `device.observe` or `device.telemetry`. It returns targets suitable for replay. `to_aspire(joints, opening)` returns `joint1.pos` through `joint6.pos` in radians and a normalized `gripper.pos`. The angles already include calibration. Applying motor conversion again would count the joint 6 offset twice.

**Read-only feedback.** Pass a saved `dm_debug` snapshot to `telemetry(snapshot)` for offline parsing. With a nonzero `telemetry_port`, `telemetry()` requests `GET /api/state` on IPv4 loopback. It requires all six joints, a connected state and feedback no older than 0.5 seconds. Saved samples use their age at capture. Reported motor angles are uncalibrated. An enabled flag cannot confirm a physical stop.

**LeRobot angles in degrees.** Set `joint_mapping` to a measured mapping with six distinct `motor_names`, scales in `scale_deg_per_rad`, offsets in `offset_deg` and increasing `motor_limits_deg` pairs. `to_motors(joints)` and `from_motors(observation)` convert six joints only. The mapping uses the standard joint 6 zero and does not infer gripper endpoints.

**Damiao angles in radians.** `to_damiao(joints, opening)` and `from_damiao(positions_rad)` require a measured `calibration` using schema `aspire/b601/calibration/1` and `calibrated: true`.

| Field | Meaning |
| --- | --- |
| `joints.joint1` to `joints.joint6` | Each row has a direction of ±1, a positive `scale_rad_per_motor_rad`, an `offset_rad` and ascending `motor_limits_rad`. The driver multiplies the joint angle by the signed scale and adds the offset. |
| `j6_zero_offset_deg` | Optional extra offset applied once to joint 6 in this conversion. |
| `gripper` | Measured `closed_rad` and `open_rad` endpoints and a direction consistent with their difference. |

Both conversions are disabled until configured. They check the intersection of model and motor limits. Keep device-specific settings private when sharing a project.

## Tests

From the repository root, run `python -m unittest discover -s b601_dm/tests` with NumPy, SciPy and MuJoCo installed. The telemetry tests use synthetic data and a temporary loopback server. See the [CAP Harness integration checks](https://github.com/modilify/CAP-harness-plugins#integration-tests) for model export and localized diagnostics.

## Source and license

Plugin software copyright © 2026 Modilify. The software is licensed under the [GNU Affero General Public License, version 3 only](LICENSE) (`AGPL-3.0-only`).

Hardware design copyright © 2026 Seeed Studio Co., Ltd. The [reBot B601-DM v1.1 design](https://github.com/Seeed-Projects/reBot-DevArm/tree/6f7b33f000a8db9ea82499133df804c0210cca63/hardware/reBot_B601_DM) and the modified hardware descriptions in [arm.xml](arm.xml) and [arm/](arm/) are licensed under [CERN-OHL-W-2.0](SOURCE_LICENSE.txt).

On 2026-12-31 Modilify converted `description/reBot_B601_DM_with_gripper.urdf` to MJCF, simplified the meshes and split them by material. This variant uses the 23.692 mm joint 6 offset and 71.5 mm finger travel. The mechanical design uses the April 2026 v1.1 revision. The model adds assembly frames, collision primitives, coupled fingers and actuator settings. The source for these changes is available in [this directory](https://github.com/modilify/CAP-harness-plugins/tree/main/b601_dm).
