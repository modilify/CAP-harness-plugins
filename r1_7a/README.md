# Unitree R1-7A for CAP Harness

This plugin adds two seven-axis arm models and a Python driver to [CAP Harness](https://capharness.modilify.tech/en/). Use the mock backend to develop a task without connecting an arm. For dynamics, load the model in a simulation. Review [serial access](#serial-access) before connecting a physical device.

| Module | Source | First default Python name |
| --- | --- | --- |
| Right arm | `plugin:r1_7a/right` | `r1_7a1` |
| Left arm | `plugin:r1_7a/left` | `r1_7a_left1` |

The models differ in joint axes, link offsets, joint limits and calibration. Select the matching side in **Hardware**. Changing calibration alone cannot change the geometry.

## Install

From the root of [CAP Harness plugins](https://github.com/modilify/CAP-harness-plugins), run the following with CAP Harness 0.1.7. For the [npm distribution](https://www.npmjs.com/package/@modilify/cap-harness), install Node.js 24 or later, Pixi and pnpm. You can replace `cap` with `npx @modilify/cap-harness@0.1.7`.

```sh
cap plugin preview ./r1_7a
cap plugin add ./r1_7a
cap plugin run @cap-harness/r1-7a check
```

Read the preview before installing. The check verifies the presence of driver files, both models, meshes, calibration files and Linux bridges. It also checks the hashes of the vendor libraries. Expect `filesChecked: true` and `hardwareTested: false`. To check a checkout before installing, run `node r1_7a/check.mjs check`. Neither check opens a serial port.

For the web workspace, choose the `default` environment before starting CAP Harness to enable assembly and simulation. In PowerShell, set `$env:CAP_ENVIRONMENT = 'default'`. In a POSIX shell, use `export CAP_ENVIRONMENT=default`. Keep the same `CAP_HOME` for installation and the workspace.

## Try a Python task

1. In a new project, open **Hardware**, add **Unitree R1-7A · Right arm** and save the assembly.
2. Under **Nodes**, check the Python name. Leave the backend set to `mock` and `allow_motion` off. New nodes grant all available methods by default. This example uses only `info`, `goto` and `state`.
3. Create a task in **Tasks**, put the code below in `run.py` and run it. If the node has a different name, change the import.

```python
from cap import r1_7a1 as arm

if arm.info()["backend"] != "mock":
    raise RuntimeError("This example requires the mock backend.")

target = [0.2, 0.35, 0.1, 0.4, 0.16, 0.12, -0.15]
feedback = arm.goto(target)
print([round(angle, 3) for angle in feedback["q"]])
print(arm.state()["mode"])
```

The first line shows the seven requested angles. The second shows seven zeros. `goto` returns the final motion sample and stops before returning control to the task. `state` reads the newer stop sample. The mock driver reports commands in memory. To simulate inertia, gravity or contacts, use the model's actuators in MuJoCo.

## Model and units

The root frame is `base_link`. The joint chain ends at `Link7`. The `mount` frame coincides with `Link7`. Specify an additional transform for a tool center point. The position actuators are `target_J1` through `target_J7`, scoped by the instance ID in an assembly.

All vectors follow J1 through J7. The table gives the model limits from the SDK.

| Joint | Lower (rad) | Upper (rad) | Speed (rad/s) | Torque (N·m) |
| --- | ---: | ---: | ---: | ---: |
| J1 | −2.723 | 2.723 | 18.7 | 60 |
| J2 | 0 | 3.1416 | 18.7 | 60 |
| J3 | −0.349 | 3.491 | 33.4 | 33 |
| J4 | 0 | 3.1415 right, 3.1416 left | 33.4 | 33 |
| J5 | −2.269 | 2.269 | 33.4 | 33 |
| J6 | −0.785 | 0.785 | 37.7 | 10 |
| J7 | −1.571 | 1.571 | 37.7 | 10 |

Each MJCF uses the URDF joint origins, axes, masses, centers of mass and inertia tensors. The simulation uses position gain 60, velocity gain 0.5 and joint damping 2 N·m·s/rad. Convex hulls overlap at zero for three body pairs. The models exclude `base_link`/`Link1`, `Link2`/`Link4` and `Link5`/`Link7` from contact checks. Check base clearance when enabling the floor. A simulation cannot certify collision safety.

## Python interface

### Shared reads

| Method | Result |
| --- | --- |
| `info()` | Side, backend, motion permission, motor IDs, limits, calibration and control settings. |
| `state()` | Latest cached joint feedback in URDF coordinates. |
| `motor_state()` | The same sample in motor coordinates, before calibration. |
| `demo_plan(start, margin=0.05)` | A list of 22 waypoints following the SDK demo sequence. It computes the plan without executing it. |

Feedback includes `q`, `dq`, `tau_est`, `mode`, `timeout`, `error_code`, `warning_code`, temperatures in °C, voltage, per-axis sequence numbers and sample ages in seconds. Inspect `frame`, `ready` and `fresh`. Serial values are `None` before the first sample. A read does not poll the device. The driver treats samples older than 50 ms as stale.

### Exclusive operations

| Method | Behavior |
| --- | --- |
| `stop()` | Sends Stop and waits for two consecutive fresh replies from all seven motors in mode 0, each reporting speed at most 0.05 rad/s in magnitude. |
| `hold(duration_s)`, `zero_torque(duration_s)` | Holds the measured pose or commands zero gains and zero feedforward torque for 0.001 to 60 seconds. |
| `home(hold_s=0.0)`, `goto(q, hold_s=0.0)` | Moves to the model zero pose or a joint target with a bounded reference speed and lead. A hold may last up to 60 seconds. Homing leaves the encoder calibration unchanged. |
| `trajectory(waypoints)` | Executes 1 to 128 targets with synchronized cosine interpolation. Each entry is a joint vector or a mapping with `q` and optional `pause_s` and `speed`. Speed is a fraction from 0.01 to 1. |
| `step(q, dq, tau, kp, kd, duration_s, mode=1)` | Applies a hybrid command for 0.001 to 1 second. Gains and modes can be scalars or seven-element vectors. Mode 0 sends Stop and mode 1 enables field-oriented control (FOC). |
| `stream_open(watchdog_s=0.25)` | Claims the bus, requests Stop, validates initial feedback and starts a watchdog with a timeout of 0.05 to 1 second. |
| `stream_write(q, dq, tau, kp, kd, mode=1)` | Sends a frame and keeps the stream active. A failed write or an expired watchdog triggers a stop attempt and closes the stream. |
| `stream_close()` | Requests a confirmed stop and releases the bus. Close an open stream in a `finally` block. |
| `capture_zero(samples=20)` | Collects 2 to 200 samples with Stop and returns candidate calibration rows without changing any file. |
| `clear_faults()`, `reset_motors()` | Confirms a stop, sends the maintenance command once and requests a fresh stop sample. Feedback describes the resulting state and cannot prove that a reset took effect. |

Single motion calls attempt to stop before releasing the bus. Submit a continuous sequence in one `trajectory` call or use the streaming interface. Do not automatically repeat a command after a communication failure. CAP Harness can block further exclusive calls until you verify the device. Recovery calls `verify()`, which actively sends Stop and checks for fresh feedback, faults and timeouts. Start a new job after recovery.

## Serial access

**A stop can release torque and let an unsupported arm fall.** Follow the manufacturer's operating instructions. Support the arm, clear its workspace and verify the physical emergency stop before any serial operation. Software stop requests and the watchdog cannot replace an emergency stop. The driver provides no collision avoidance, gravity compensation or hard real-time scheduling.

| Platform | Serial transport |
| --- | --- |
| Linux x86-64 and AArch64 | Bundled Unitree motor controller and C++ bridge. |
| Windows | FT232H through an installed FTDI D2XX driver. |
| macOS | A serial device and `pyserial` in the Python environment running the driver. The web package does not bundle `pyserial`. |

- `mock` is the default. The `serial` backend requires an explicit port. Use the matching COM name on Windows or a device path under `/dev/` on Linux and macOS. Keep other processes off the same bus. CAP Harness coordinates access within one runtime.
- Verify the side, baud rate, IDs and calibration against the hardware. The defaults are 6,000,000 baud and motor IDs 0 through 6. IDs must be distinct integers from 0 through 14. The protocol selects gear ratios by motor ID.
- Leave `allow_motion` off until the installation has been checked. This flag blocks physical FOC. Stop, zero sampling, fault clearing, reset and recovery can still affect a serial device.
- With an empty calibration table, the driver reads `config/joint_calib_<side>.txt`. A custom table has seven `[direction, scale, offset]` rows or SDK text with a joint index on each line. The three-column text form omits scale, which defaults to 1. The conversion is `q = direction × scale × motor_q + offset`. Speed and torque use the signed scale alone.
- Defaults are 100 Hz, gains of 60 and 0.5, reference speed limits of 0.3 rad/s for J1–J4 and 0.5 rad/s for J5–J7, a 0.1 rad lead and a 0.2 rad tracking error threshold. These settings limit commands. Actual motion depends on the load, controller and hardware.

## Development

Run the [tests](#tests) from a checkout. To rebuild the Linux bridge for the local architecture, run `sh r1_7a/native/build.sh` from the repository root with a C++17 compiler. Set `CXX` to select a cross-compiler.

The checked-in models are ready to use. To regenerate them, use a clean working copy and the [pinned SDK](https://github.com/unitreerobotics/r1-7a_sdk/tree/a5ba3af1bce75afe3322b9b59d23e563c3b52c71). [step_meshes.py](tools/step_meshes.py) generates visuals for the base and Links 1–6 from STEP geometry registered to the URDF frames. Link 7 uses the URDF mesh. Collision meshes use convex hulls. [models.py](tools/models.py) reads the URDF archive and the existing meshes to write both MJCF files.

### Tests

Run the driver and transport tests from the repository root with Python 3.11 or later and NumPy. The macOS serial test also uses `pyserial`. Linux and macOS serial tests use pseudo-terminals. See the [integration tests](https://github.com/modilify/CAP-harness-plugins#integration-tests) for CAP Harness checks.

```sh
python -m unittest discover -s r1_7a/tests
```

## Source and license

Copyright © 2026 Modilify. The plugin code is licensed under the [GNU Affero General Public License, version 3 only](LICENSE) (`AGPL-3.0-only`).

The [Unitree R1-7A SDK 0.1.0](https://github.com/unitreerobotics/r1-7a_sdk/tree/a5ba3af1bce75afe3322b9b59d23e563c3b52c71) supplies the headers in `native/include`, `libmotor_controller.so.0` for each Linux architecture, the calibration tables and the source geometry and model data. These materials retain the [Unitree BSD 3-Clause notice](LICENSE.Unitree). The bridge source and build script are in [native](native/). CAP Harness is a separate application.
