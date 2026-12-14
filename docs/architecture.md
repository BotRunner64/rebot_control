# How a target reaches the robot

[Project home](../README.md) · [Control modes](control.md) · [Recorded state](data-format.md) · [Policy messages](policy-link.md)

A leader can publish a new pose while a camera is busy encoding a frame. The motor process needs the **latest complete target**. The recorder needs **every measured sample** to reconstruct motion. Those requirements lead to two different ways of passing data between workers.

```mermaid
flowchart LR
    L[Star Arm serial readers] -->|Latest angles| M[Joint mapping]
    M -->|Latest target pair| A[Arm servo per side]
    A -->|Motor commands| C[CAN bus]
    C -->|Measured joints| A
    A -->|Each completed feedback batch| F[Forward kinematics]
    F -->|Pose and openness| S[30 fps synchronization]
    V[Camera recorders] -->|Video and capture times| S
    S --> R[Continuous recording]
```

This is the `collect` path. If the leader pauses, the servo can reuse its last target. If a recording queue fills, the writer's producer raises an error and the session stops. Dropping arbitrary feedback would leave an unexplained gap in the demonstration.

## Who owns the control loop

| Commands | Target source | Owner of each follower bus |
| --- | --- | --- |
| `guide` | [Gravity, damping and hold](../rebot/model/guiding.py) | Application loop, default 50 Hz |
| `home`, live `identify` | [Minimum-jerk trajectory](../rebot/model/trajectory.py) | Application loop, default 50 Hz |
| `teleop`, `collect`, `latency` | [Leader mapping](../rebot/model/leader_map.py) at 500 Hz | One spawned process per side, 200 Hz |
| Hardware `ee` | [Cartesian IK](../rebot/model/kinematics.py) at 50 Hz | One [ArmWorker](../rebot/runtime/worker.py) thread, 250 Hz |
| `policy` | [Action timeline](../rebot/policy/client.py) at 30 Hz, then dual-arm IK | One ArmWorker thread per side, 250 Hz |

Rates are targets. Read the timing reports for actual frequency, missed ticks and source age. A 500 Hz mapping loop can reuse a serial sample several times.

### Teleoperation processes

[Supervisor](../rebot/apps/teleop.py) spawns one reader per leader, one target mapper and one motor worker per follower. Readers run at the serial link's actual rate. [SharedFrame](../rebot/runtime/ipc.py) publishes both mapped targets together, carrying the older source time. Each motor worker reads its own slice.

The supervisor waits for all devices to be ready, releases the preparation phase, checks recorder readiness when collecting, then releases enable. Workers start tracking only after every selected arm acknowledges enable. A worker failure requests a shared stop. Workers also check the supervisor heartbeat against a 0.5 s timeout.

`collect` forwards measured feedback to the [recording session](../rebot/data/recording.py). `latency` instead attaches a [joint trace](../rebot/apps/latency.py) to one motor worker and computes both tool trajectories after shutdown.

### Cartesian control threads

Each ArmWorker owns CAN while its servo loop is running. The planner reads copied feedback snapshots and replaces the target under a lock. Slow IK leaves the last target in place. The worker joins before the arm session closes.

For policy control, [Robot.state()](../rebot/runtime/robot.py) computes both tool poses and normalizes gripper angles. `Robot.command()` validates the 26-value target, solves both sides and checks each result before publishing either. The [inference worker](../rebot/policy/client.py) allows one pending request. The control loop can keep using the previous chunk while the server predicts the next one.

## One follower session

[Arm](../rebot/runtime/arm.py) owns the transition between raw motor positions and joint angles in radians relative to software zero. [MotorBus](../rebot/devices/robstride.py) implements the RobStride protocol.

| Step | Responsibility |
| --- | --- |
| Enter the context | Open CAN, verify the seven bound motor UIDs, sample the pose and prepare position-hold values |
| `prepare()` | Require MIT mode and set the watchdog parameter to zero so normal exit can retain native hold |
| `enable()` | Read the pose again and enable at the current measured positions |
| Run | Sample and send torque for guiding, follow a trajectory for homing or identification, or call `servo(q)` for position targets |
| Leave the context | Attempt native hold on enabled motors, report each result and close CAN |

[Home](../rebot/apps/home.py) alone opens a separate disable phase after a successful return and after the motion buses close. This ordering prevents hold cleanup from issuing position commands after disable.

### Feedback and failures

A position servo cycle checks J1–J6 tracking error, computes gravity from measured joints and adds host gripper torque when enabled. It sends MIT commands, consumes their replies as feedback, refreshes exit hold and checks tracking error again. The default native J1–J6 gains are `kp = [50, 150, 150, 50, 50, 50]` and `kd = [3, 10, 10, 5, 4, 4]`.

| Path | Missing or delayed feedback |
| --- | --- |
| EE and policy | Strict feedback. One missing reply fails the cycle. Cached sample age and cycle budget use `max_feedback_age_s` (0.08 s by default) |
| Teleoperation family | A failed leader read preserves the last complete target. The 15th consecutive failure stops the session. Follower commands retry only missing motors, with up to 15 attempts and 10 ms per reply window |
| Guiding and trajectories | Reject excessive gaps between samples (`max_sample_gap_s`, default 0.10 s) and commands based on stale samples |

The retry policy is specific to each control path. See [control settings](../config/control.yaml), [console stop handling](../rebot/runtime/console.py) and [operator-visible outcomes](control.md#stopping-and-releasing).

## Where to change behavior

| Change | Start here | Test first |
| --- | --- | --- |
| CLI or new command | [Command registry](../rebot/cli.py) and [application entry points](../rebot/apps/) | [CLI tests](../tests/test_cli.py) |
| Device identity or reference | [Bindings](../rebot/bindings.py), [SocketCAN](../rebot/devices/socketcan.py), [leader serial access](../rebot/devices/stararm.py) | [Followers](../tests/test_arm_setup.py), [leaders](../tests/test_leader_setup.py) |
| Motion limits, tool or gravity | [Limits](../rebot/model/limits.py), [gripper](../rebot/model/gripper.py), [gravity](../rebot/model/gravity.py) | [Limits](../tests/test_limits.py), [gripper](../tests/test_gripper.py), [guide and home](../tests/test_guide_home.py) |
| Identification path or fit | [Workstation layout](../rebot/model/workstation.py), [geometry check](../rebot/model/motion_collision.py), [fit](../rebot/model/gravity_fit.py), [trials](../rebot/model/gravity_trials.py) | [Identification](../tests/test_identify.py) |
| Browser controls | [Viewer backend](../rebot/viewer/), [browser client](../web/viewer/) | [EE viewer](../tests/test_ee_viewer.py) |
| Recording or clip export | [Camera workers](../rebot/media/), [synchronization](../rebot/data/synchronous.py), [editor](../rebot/data/process.py), [contract](../rebot/data/contract.py) | [Recording](../tests/test_recording.py), [export](../tests/test_process.py) |
| Policy timing or logging | [Client](../rebot/policy/client.py), [protocol package](../policy_link/), [debug streams](../rebot/data/debug.py) | [Policy](../tests/test_policy.py), [robot](../tests/test_robot.py) |

For a new command, implement `main(argv=None, prog=None)` under `rebot/apps/` and register the import path in `COMMANDS`. The dispatcher imports the selected module lazily. It reports expected errors with exit code 2 and uncaught keyboard interrupts with 130. Individual commands can handle stops themselves.

Keep numerical work in `model/` and hardware protocols in `devices/`. Take repository paths from [rebot.paths](../rebot/paths.py). Use `system_python()` for GStreamer workers and keep their imports available to the system interpreter. Reuse the Arm lifecycle for follower control. Inject a fake bus and stop signal to test partial startup, failure and shutdown.

## Offline tests

Run these in the [full installation](setup.md#installation) from the checkout root. The tests use [virtual motors](../tests/fakes.py), simulated serial sources, synthetic camera feeds and local sockets. Some tests launch real child processes and loopback servers.

```bash
python -m unittest discover -s tests
PYTHONPATH=. /usr/bin/python3 -m unittest discover -s tests -p 'test_cameras.py'
```

The second command exercises GStreamer cases that can be skipped in Conda. To isolate one subsystem, use a filename pattern such as `python -m unittest discover -s tests -p 'test_teleop.py' -v`.
