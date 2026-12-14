# Control the arms

[Project home](../README.md) · [Setup](setup.md) · [Recording](data.md) · [Policy control](policy.md) · [Diagnostics](diagnostics.md)

## Stopping and releasing

**Stopping usually leaves the motors enabled.** Before closing CAN, the controller reads the current pose and asks each enabled motor to hold its position. If that read fails, it falls back to the last validated pose.

Check the terminal for `native position hold confirmed` on every controlled motor. If you see `hold not verified`, treat that motor's state as unknown.

| Active command | Request a stop | What happens next |
| --- | --- | --- |
| `ee` with a browser | **Stop & hold** in the viewer or **Ctrl-C** in the terminal | Control ends. **Hold** alone cancels the target and keeps the session active |
| `ee --headless`, `guide`, `teleop`, `collect`, `latency`, `policy`, live `identify` sampling | **Ctrl-C** or **Space**, **Esc**, **Q** in an interactive terminal | The controller attempts position hold. Saving or analysis may continue |
| `home` during the return | Same terminal controls | An interrupted return skips the disable step. Successful completion releases all seven motors per selected arm |

In browser EE mode, terminal **Space**, **Esc** and **Q** do nothing. Browser **Esc** cancels a drag. Closing or refreshing a tab leaves the controller running.

These are cooperative software stops. A lost CAN connection, sudden power loss or `kill -9` can prevent cleanup. Keep the physical stop accessible. Do not rely on software hold to support a load.

## Choose the motion

Complete [setup](setup.md) first. Clear the entire path, including the elbow, wrist, other arm and camera mounts. A physical command can enable its selected motors during startup without a second prompt.

| Command | Default selection | Gripper | Geometry checked |
| --- | --- | --- | --- |
| [`guide`](#hand-guiding) | Right | Unchanged | None |
| [`teleop`](#teleoperation) | Both | Tracks handles unless excluded | None |
| [`collect`](data.md#record-a-take) | Both required | Tracks handles | None |
| [`latency`](diagnostics.md#tracking-delay) | One required side | Unchanged | None |
| [`ee`](#end-effector-control) | Right, simulated until `--hardware` | Unchanged | Self-contact at the proposed joint target |
| [`policy`](policy.md) | Both required | Tracks policy | Self-contact at each arm's target, checked separately |
| [`identify`](diagnostics.md#gravity-identification) | Right | Keep closed | Workstation model during fixed sweeps, with an exception for entry |
| [`home`](#return-and-disable) | Both | Disabled on success | None |

The EE and policy checks reject modeled penetration over 1 mm between nonadjacent links. They check a single pose with fixed finger geometry. They do not check the path, the table or the other arm. A rejected solution leaves the previous target active. In policy mode both arms keep their previous targets if either solution fails this check.

## Hand guiding

```bash
rebot guide --side right
```

Start with an unloaded, supported arm. During **STARTUP** the controller holds the initial pose for 2 seconds. In **HOLD**, pushing the arm far or fast enough switches to **DRAG**. Once the arm stays still for 0.5 seconds, holding stiffness ramps back in over 0.3 seconds. Use `--side both` for two arms or `--duration 60` for a one-minute session.

The controller limits the sum of gravity compensation, damping and holding torque. If gravity alone exceeds the configured budget, it stops. The default dynamics model assumes an upright base and the modeled tool. A new tool or load changes the required torque. See [gravity identification](diagnostics.md#gravity-identification) if the arm drifts.

`--gravity-scale 0.9` applies an additional multiplier to the operating model. `--calibration` selects a specific profile for a trial.

## Teleoperation

Support the leaders before starting. The program releases their holding torque. Align each leader and follower first, including the gripper. A pose mismatch immediately becomes a tracking demand.

```bash
rebot teleop --side right --no-gripper
```

This controls J1–J6 of the right follower. Omit `--no-gripper` to include motor 7. Run `rebot teleop` for both arms and grippers. Use [`collect`](data.md#record-a-take) when you also need video and measured poses.

For each joint the controller subtracts the leader reference, converts degrees to radians, applies the sign below and clips the result to the follower's travel. For example, a −20° change at leader J3 asks for +20° at follower J3. Moving farther past a limit holds the target at the limit.

| Joint | J1 | J2 | J3 | J4 | J5 | J6 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Leader sign | +1 | +1 | −1 | −1 | −1 | +1 |
| Minimum (°) | −145 | 0 | 0 | −80 | −90 | −130 |
| Maximum (°) | 145 | 170 | 200 | 90 | 90 | 130 |

### Gripper travel and torque

The first 1° of handle travel counts as closed. The remaining stroke maps linearly to the follower's configured opening, reaching full travel at 45°. `--gripper-open-deg` sets the motor travel from closure, up to 270°. For recording, [choose the normalization angle separately](data.md#gripper-scaling).

During tracking the host computes the total gripper torque in motor coordinates. Motor-side proportional and derivative gains are zero during this step.

```text
torque = clip(kp × (effective_target − measured_angle) − kd × velocity, −limit, +limit)
```

The calculation uses radians and radians per second. [Gripper settings](../config/gripper.yaml) specify angles in degrees, default gains of 12 and 0.5, and a 1 N·m motor torque limit. Over the final 5° of commanded travel, the effective target gradually extends up to 1° past closure. This preload leaves the calibrated zero and logged target unchanged.

`--gripper-torque-nm` overrides the tracking limit in `teleop` and `collect`. This limits motor torque during tracking only. It gives no fingertip force guarantee and does not apply to native position hold at startup or exit.

## End-effector control

Start with `rebot ee` in simulation. The tool center point (TCP) defaults to the [gripper mount](data-format.md#end-effector-frame). Coordinates are relative to the selected arm's base.

| Input | Effect |
| --- | --- |
| **T** or **R**, then drag | Translate or rotate. Hold **Shift** to snap to 1 mm or 1° |
| **Set pose** | Enter millimeters and degrees in the browser |
| **F** | Fit the view |
| **Hold** | Replace the goal with the current pose |
| **Stop & hold** | End the session |

The CLI takes **meters** and degrees. `--offset` translates the starting pose in base axes. `--pose` sets absolute XYZ and fixed-axis roll, pitch and yaw, with `R = Rz(yaw) @ Ry(pitch) @ Rx(roll)`. `--tcp-offset` moves the controlled point in local tool axes. `--start-joints` takes six angles in degrees for simulation only.

```bash
rebot ee --headless --offset 0.01 0 0 --duration 2
```

Headless operation requires a target and a duration. At timeout, a final error within 2 mm and 2° returns 0. A missed goal returns 2. An unreachable target can leave the solver at an approximate pose.

For a physical right arm, run `rebot ee --hardware --side right` only after checking the workspace and [stop controls](#stopping-and-releasing). The solver starts at the measured joint angles. The 50 Hz target loop hands solutions directly to a 250 Hz servo thread.

## Return and disable

**Prepare support at the reference pose before starting.** Check the joint-space path and remove anything held by the gripper. The arm loses motor support after a successful return.

```bash
rebot home --side right
```

J1–J6 follow a minimum-jerk trajectory to software zero. Peak planned joint speed defaults to 0.3 rad/s and can be set with `--speed`. Omitting `--side` selects both arms.

All selected arms must remain within 0.05 rad of zero on every joint for 0.5 seconds. The program then closes the motion sessions, sends disable to all seven motors on each selected side and checks each response. Look for **disable confirmed** per motor. If confirmation fails, support the arm and treat the motor state as unknown. Motion logs live in `runs/motion/`.

## Joint and tracking limits

The [joint ranges above](#teleoperation) are relative to software zero. The motor's encodable range can narrow them further. Measured J1–J6 have 0.1 rad tolerance at the limits. This allows small negative readings where J2 and J3 rest against their stops.

Position tracking rejects a target when any J1–J6 error exceeds `max_tracking_error_deg` (45° by default). The check compares continuous angles without wrapping. It excludes the gripper because contact can prevent closure. A target within the threshold can still move the arm quickly. Teleoperation, EE and policy control send direct targets without a host speed ramp.

See [control settings](../config/control.yaml) for timing and gravity budgets, [joint limits](../rebot/model/limits.py) for range checks, and [architecture](architecture.md#feedback-and-failures) for differences in how controllers handle missing feedback.
