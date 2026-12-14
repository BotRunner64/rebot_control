# Recording and export format

[Project home](../README.md) · [Collect and export](data.md) · [Live policy messages](policy-link.md)

**Frame index is the join key within an episode.** If you keep the interval [0.2 s, 1.2 s) from a 30 fps take, you get recording frames 6 through 35. Exported frame 0 holds the state and all images from frame 6. Exported frame 29 holds those from frame 35. The new timestamps start at zero.

## State layout

Each `observation.state` row holds 26 float32 values on disk. The [Python reader](data.md#check-the-first-episode) returns an array of shape `(frames, 26)` in float64. The same order is used for absolute policy targets inside the controller.

| Quantity | Left slice | Right slice | Meaning |
| --- | --- | --- | --- |
| Translation | `0:3` | `13:16` | x, y, z in meters from that arm's base |
| Rotation | `3:12` | `16:25` | Three columns of the tool-to-base rotation |
| Openness | `12` | `25` | Fraction of full motor travel from closure |

For a single frame `row = state[k]`, the left tool's approach direction expressed in its base frame is simply `row[3:6]`. To map a point from that tool frame into its base frame, use `R = row[3:12].reshape(3, 3, order="F")` and `p_base = R @ p_tool + row[:3]`.

Each arm uses its own `base_link`. The recording contains no transform between the bases. To compute a distance between tools, first transform both positions into one calibrated frame. Keep the bases fixed during collection.

## End-effector frame

Every end-effector (EEF) pose is a 12-value vector.

```text
[x, y, z, R00, R10, R20, R01, R11, R21, R02, R12, R22]
```

The [model](../models/rebot_rs.xml) places `gripper_mount` at the center of the mounting face, 9 mm along link6 +Z. The origin stays fixed as the fingers open. The axes follow the CAD convention.

| Tool axis | Direction in link6 | Meaning |
| --- | --- | --- |
| +X | +Z | Approach, from the mount toward the working end |
| +Y | −Y | Completes the right-handed frame |
| +Z | +X | Back of the palm |

```text
T_link6_from_eef = [[0,  0, 1, 0    ],
                    [0, -1, 0, 0    ],
                    [1,  0, 0, 0.009],
                    [0,  0, 0, 1    ]]
```

Recording, policy control and the default EE viewer use this nominal frame. A custom `ee --tcp-offset` changes the point controlled for that EE session. It does not redefine recorded poses.

### Gripper openness

Subtract the calibrated closed reading from the measured motor 7 angle, divide by the [full-open travel](data.md#gripper-scaling) in the same units and clip to [0, 1]. Zero means closed. One means fully open. Contact that prevents closure remains visible in the recorded state. The ratio measures motor travel, so converting it to fingertip spacing requires a separate model.

## Synchronization

The source clocks are mapped to the controller host's monotonic clock. Devices run independently without a shared hardware trigger.

| Input | Sample timestamp | Value at an output frame |
| --- | --- | --- |
| Each arm's EEF | Latest receive time among J1–J6 | Linear interpolation of position and spherical linear interpolation (SLERP) of rotation |
| Each gripper | Motor 7 receive time | Linear interpolation of openness |
| Each RGB view | Capture timestamp derived from the media stream | Closest frame, choosing the earlier one on a tie |

[Finalization](../rebot/data/synchronous.py) starts frame 0 at the latest first sample across all streams and ends at or before the earliest last sample. Frame `k` is at `k / 30` seconds relative to that origin, rounded to nanoseconds for cutting. A source image can be reused.

Synchronization fails if fewer than two frame times overlap, if interpolation would cross a state gap over 500 ms, or if the nearest image is more than 250 ms away. These rules apply to saved data. [Live observations](policy-link.md#observations) use the latest available samples.

### Video sizes

Each camera produces H.264 video in yuv420p at a constant 30 fps without audio. The decoded aspect ratio selects the output size. Unsupported ratios fail validation.

| Source ratio | 4:3 | 16:9 | 16:10 | 16:13 | 53:30 |
| --- | ---: | ---: | ---: | ---: | ---: |
| Output pixels | 640×480 | 640×360 | 640×400 | 640×520 | 848×480 |

## Files on disk

### Continuous recordings

A completed `collect` or `policy --record` run publishes one directory at `<dataset>/recordings/<id>/` by rename. Incomplete work stays under `.pending/`.

| File | Contents |
| --- | --- |
| `recording.json` | Frame count, source camera names and instruction |
| `frames.parquet` | One `observation.state` and `task` string per synchronized frame |
| `<camera>.mp4` | Synchronized images for one source view |
| `debug/` | [Policy diagnostics](policy.md#inspect-a-recorded-run) only. Excluded from episode export |

### LeRobot v3.0 layouts

Each combination of views and export sizes gets a dataset. Names follow `top`, `left_wrist`, `right_wrist` order with missing views omitted. Equal sizes appear once. Mixed sizes appear in matching camera order.

| Path inside a layout | Lookup |
| --- | --- |
| `meta/info.json` | Feature definitions, fps, counts and file path templates |
| `meta/episodes/` | The plan's stable `episode_id`, numeric `episode_index`, length and file references |
| `data/` | State, `timestamp`, `frame_index`, `episode_index`, global `index` and `task_index` |
| `meta/tasks.parquet` | Instruction text by `task_index` |
| `videos/observation.images.<camera>/` | One file per episode for the named camera |

The final measured frame is retained. The export has no action column. [contract.py](../rebot/data/contract.py) implements the [LOOM-data export contract at feba93d](https://github.com/BotRunner64/LOOM-data/blob/feba93d4df58c3fbbd2ba51a55617c3459c07ade/docs/contract/export-contract.md) locally. No separate LOOM installation is needed.
