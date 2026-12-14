# Run and inspect a policy

[Project home](../README.md) · [Stop controls](control.md#stopping-and-releasing) · [Protocol reference](policy-link.md)

The policy predicts future poses and gripper openings. The controller selects a target at 30 Hz, solves inverse kinematics for both arms, and sends the latest joint targets to two 250 Hz servo workers. A prediction can expire or fail a geometry check before a motor ever sees it.

## Start a rollout

**`rebot policy` drives both physical arms and grippers.** For a hardware-free test, use the [message round trip](policy-link.md#test-messages-offline). Before a live run, check the [bindings](setup.md), arm references, camera views and [workspace clearance](control.md#choose-the-motion). Install the policy dependencies and the data extra if recording.

1. Start the policy server in its own environment. Confirm its task, expected camera names and positive `rtc_prefix_steps`. The controller refuses a server marked `mock`.
2. Match each required camera name to a distinct device with `rebot cameras`, then stop the preview. Use the training instruction and physical gripper scale. The example assumes a local server on port 8000, three specific camera assignments and a bottle-cap policy.
3. Run the command from the controller environment. It checks the server and cameras and waits for any requested recorder before enabling the followers. The motors can be enabled while the client waits for its first prediction.

```bash
rebot policy --host 127.0.0.1 --port 8000 \
  --instruction "Unscrew the bottle cap" \
  --camera top=/dev/video4 --camera left_wrist=/dev/video0 \
  --camera right_wrist=/dev/video2 \
  --gripper-open-deg 270 --duration 10 --record datasets/cap_debug
```

Here `--duration 10` limits the control loop to ten seconds. Startup and saving take additional time. Omit `--record` to skip diagnostics. The policy's `--gripper-open-deg` sets both the physical command range and the state normalization. Match it to the [full-open angle used for recording](data.md#gripper-scaling).

Press **Q**, **Space**, **Esc** or **Ctrl-C** in the terminal to stop. Check for motor hold confirmation, then wait for **Saved episode** if recording.

## When the next prediction takes time

A **chunk** is a sequence of absolute targets with deadlines. During real-time chunking (RTC), a new request includes the targets the controller has already committed to while inference runs. The first request has no prefix. Subsequent requests use the server's declared prefix length.

Consider a three-step prefix and a new chunk with rows at 30 Hz. The commitment ends 100 ms after the observation. Row numbers below start at zero. At each control tick the client chooses the first deadline strictly later than the current time.

| Time since observation | If the reply is ready | Which target can run |
| --- | --- | --- |
| 70 ms | The worker keeps the reply pending | Old chunk, still inside the commitment |
| 100 ms | The client can switch | New row 3, due at about 133 ms. Rows 0–2 have expired |
| 145 ms, if the reply first becomes available now | The client can switch if the chunk still covers this time | New row 4, due at about 167 ms. Row 3 has also expired |

The controller skips expired rows without replaying them. It keeps using the previous chunk while waiting and stops if any stream runs out. A positive `skip` count is therefore expected with a committed prefix. Check the [wire timing rules](policy-link.md#action-replies) before diagnosing transport latency.

### Timing and failure checks

| Setting | Default | What it controls |
| --- | ---: | --- |
| `--replan-steps` | 16 | Next request becomes due 16/30 s after the active observation. Only one request may be pending |
| `--request-timeout` | 1 s | Bounds the pending observation and inference wait. The previous chunk may expire sooner |
| `--camera-max-age` | 0.25 s | Maximum age of a captured image when sampled |
| `--camera-max-skew` | 0.10 s | Maximum absolute difference between each camera time and the observation reference |

Invalid rotations, stale images, exhausted actions, tracking errors and CAN failures end the run and trigger a hold attempt. A self-colliding IK solution instead leaves the previous targets active for both arms.

## Inspect a recorded run

The recorder uses the camera streams feeding the policy, along with measured motor feedback. It synchronizes the continuous streams to 30 fps for [replay and export](data.md#review-and-cut). A saved frame need not be the exact image chosen for a particular asynchronous request.

If control fails after recording starts, the client still tries to finalize the take before reporting the original error. If recording itself fails, inspect `.pending/` for partial data. A successful save confirms that the recording was published, even if the task failed.

Start in `datasets/cap_debug/recordings/<id>/debug/`. The following order separates prediction, selection and tracking.

| File | Question to ask |
| --- | --- |
| `run.json` | Why did the run end? Check `error`, `stop_reason`, timing, policy metadata, arguments, gains and settings |
| `chunks.parquet` | What arrived? Each accepted reply includes its observation time, acceptance time, `inference_ms`, `first_row`, per-stream time offsets and full predicted values |
| `targets.parquet` | Which target did the controller select? Check `chunk`, `row`, both poses and openings, and `sent`. A false value marks a rejected self-colliding target |
| `left_joints.parquet`, `right_joints.parquet` | What did the servos do? Each cycle logs seven measured positions, velocities and torques plus joint targets and feedforward |

`chunk` indexes accepted replies from zero. `row` and `first_row` refer to the left EEF timeline. With matching timestamps across streams, the same row identifies all four predictions. No target rows exist before the first accepted chunk. A true `sent` means the target passed to the workers. Check measured feedback to determine whether it was reached.

Align files by time, since each has its own sampling rate. All debug fields ending in `timestamp_ns` are relative to synchronized frame 0 and can be negative. Stream offsets in a chunk remain relative to its observation. Compare translations in the same arm base and use a relative rotation to measure orientation error.

Joint positions and targets are radians from software zero, including motor 7. For J1–J6, `feedforward` contains gravity torque and the motor adds its own position-loop effort. For motor 7 it contains the full host-computed tracking torque. The `torque` column comes from the motor. [Episode export](data-format.md#files-on-disk) omits these debug files.
