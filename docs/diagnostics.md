# Diagnose drift and tracking delay

[Project home](../README.md) · [Control and stopping](control.md#stopping-and-releasing) · [Device setup](setup.md)

| Symptom | Start with | What you learn |
| --- | --- | --- |
| The displayed pose is wrong at rest | [Check the reference](setup.md#set-the-follower-reference) | Whether the model and physical joint angles agree |
| A joint needs extra effort to hold a pose | [Gravity identification](#gravity-identification) | Whether different link mass scales reduce residual torque |
| Two torque signals disagree | [Known payload comparison](#known-payload-comparison) | Whether each signal reproduces a known change in torque |
| A follower trails changes of direction | [Tracking delay](#tracking-delay) | How far the measured tool trajectory lags the mapped target |

Only [offline replay](#offline-replay) runs without hardware. The other procedures move a physical arm. Review the [stop controls](control.md#stopping-and-releasing) first.

## Gravity identification

Close the gripper, remove payloads and clear the elbow and wrist sweep. On a dual-arm bench, bind both arms and keep the other arm stationary. Apply no external support during the measurements. Both sides use the same forward-facing sweep with J1 at zero.

```bash
rebot identify --side right
```

The planned peak speed is 0.8 rad/s by default. `--speed` changes it. The nominal duration printed at startup can increase while the controller waits for each pose to settle. Output goes to `runs/calibration/right/<UTC run ID>/`.

### What the path check covers

1. **Entry from the measured pose.** Check this path yourself. Planning checks joint travel and gravity torque budgets. Geometry preflight skips segments whose destination has stage `entry`.
2. **Fixed sweep.** From the first `transit` or `sample` destination, the [workstation check](../rebot/model/motion_collision.py) samples the planned joint path at steps of at most 0.5° per joint. Modeled penetration over 1 mm triggers an error with the waypoint and parts involved. The model includes nonadjacent links, the table, camera supports and the other arm if bound.
3. **While moving.** The sampling loop also checks measured poses, including during entry. The other arm's pose is a snapshot. Moving it invalidates the comparison. Objects absent from the model and the space between samples remain unchecked.

### Read the result

The first round sweeps J2–J5 through 24 targets. The arm approaches each target from two directions. The fit uses medians from stable windows and averages opposite passes to reduce directional bias. Sixteen pairs train the model and eight check it on held-out poses. It fits link mass scales for J2, J3, J4 and J6. J1, J5 and all centers of mass retain their CAD values.

| File or field | How to interpret it |
| --- | --- |
| `report.json` | Check the workflow `stage` and `status` first, then the fit and warnings |
| `data.jsonl` | Version 3 paired samples, including estimated native position-loop effort and motor-reported torque |
| `calibration.yaml` and `calibrated.urdf` | A usable fit was saved. Insufficient excitation, solver failure or a mass scale at the 0.5 or 2.0 bound can prevent a fit |
| `verified` | True only after both independent checks pass. An accepted fit can still carry warnings |

For an independent comparison, choose `rebot identify --side right --verify` at the start of a new run. This repeats the initial fit, then measures 12 other targets twice with matching position gains. The first pass uses baseline feedforward and the second uses the fitted profile.

Compare `independent_validation` and `hold_comparison` in the report. The latter records the extra PD torque per approach, all-joint RMS values and the maximum vertical drop from arrival through sampling. These are measurements under active position hold.

The default per-axis RMSE threshold is 0.25 N·m (`--max-rmse`). An increase over 0.02 N·m on an axis or pooled RMSE above `max(0.05 N·m, 0.9 × baseline)` also raises a warning. Verification issues leave the saved fit in place. Inspect the warnings and check for cable forces or tool changes before using it.

### Use a profile

Set `RUN` to the directory printed by the completed right-arm run. First try the candidate with a supported, unloaded arm, then stop and inspect the hold.

```bash
rebot guide --side right --calibration "${RUN:?Set RUN to the calibration directory}/calibration.yaml"
```

If the result is suitable, install it for that side. The interactive copy prompts before replacing an existing profile.

```bash
cp -i "${RUN:?Set RUN to the calibration directory}/calibration.yaml" config/gravity.right.local.yaml
```

Use `config/gravity.left.local.yaml` for a left-arm fit. The [loader](../rebot/model/gravity.py) checks the accepted version 2 profile, original model hash, side, motor UIDs and J1–J6 reference angles. An invalid file blocks startup. A missing file selects the CAD model with the configured `gravity_scale`. A loaded profile uses its fitted masses and unit per-joint scales.

This selection applies to `guide`, `home`, teleoperation (including collection and latency), hardware `ee` and `policy`. An explicit `--calibration` takes precedence for `guide` and `home`. Identification always starts from the CAD baseline.

### Offline replay

For a completed version 3 log, choose a fresh output directory. This step does not connect to a robot.

```bash
rebot identify replay "${RUN:?Set RUN to the calibration directory}/data.jsonl" --output runs/replay-right
```

Check `runs/replay-right/report.json` for held-out error, differences between approach directions and differences between torque signals. An accepted fit produces a new `calibration.yaml`.

### Known payload comparison

To check torque sign and scale, measure the same 12 target pairs twice. Use new output paths and keep the arm, tool, joint references, speed and control settings fixed.

```bash
rebot identify payload-empty --side right --output runs/payload-empty
```

After the first run, secure the arm before mounting the known load. Include its fixture in the mass in kilograms and measure the center of mass in **URDF link6 coordinates, in meters**. Set the four shell variables below from those measurements. Check clearance for the load and fixture yourself. The loaded run checks their gravity torque budget while the geometry model still uses the standard gripper.

```bash
rebot identify payload-loaded --side right --empty runs/payload-empty \
  --output runs/payload-loaded --mass-kg "${MASS_KG:?}" \
  --com-m "${COM_X:?}" "${COM_Y:?}" "${COM_Z:?}"
```

In `payload_report.json`, compare predicted, estimated and reported torque changes. Look for gains near +1 on sufficiently excited axes. A gain is `null` when predicted RMS is below 0.05 N·m. This comparison produces a report only. Remove the payload before unloaded identification.

## Tracking delay

Align and support the selected leader and follower. Choose a contact-free region. This uses the usual 200 Hz teleoperation servo on J1–J6 and leaves the gripper alone.

```bash
rebot latency --side right
```

Begin at rest, translate and turn the wrist through several irregular reversals, then pause. Press **Q** to stop and analyze. Repeated identical cycles can produce several plausible correlation peaks.

Look in `runs/latency/right/<UTC run ID>/` or select a new directory with `--output`.

| File | Time and measurement |
| --- | --- |
| `right_joints.csv` | Host monotonic time before each servo call, six mapped targets, measured radians and individual feedback receive times |
| `trace.csv` | Target and measured tool poses from the same forward kinematics. Measurement time is the latest of six joint replies |
| `result.json` | Per-axis correlation and lag, status, and the median `end_to_end_ms` across usable axes |

Positive `lag_ms` means feedback trails the target. The interval starts at the follower servo call, excluding earlier leader sampling. It includes mechanical tracking and feedback transport. Only supply `--feedback-delay-ms` if you measured that delay independently. The report then subtracts it to obtain `execution_delay_ms`.

The [estimator](../rebot/model/latency.py) follows the [UMI cross-correlation method](https://github.com/real-stanford/universal_manipulation_interface/blob/main/umi/common/latency_util.py). It interpolates both tracks on a 1 ms grid over at least two seconds of overlap, normalizes them together and finds the peak. The grid spacing describes the calculation. Accuracy also depends on motion, sampling and repeatability.

Translation is measured in base axes. Rotation vectors use the initial target orientation. The estimator skips rotation across a π discontinuity and rejects axes with too little motion or correlation below 0.85. If no axis is usable, the command returns 2. Inspect the per-axis status before repeating the run.
