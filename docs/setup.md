# Set up a workstation

[Project home](../README.md) · [Physical controls](control.md) · [Camera recording](data.md)

A **binding** identifies the device on each side. A **reference** records the readings at the model's zero pose. If the wrong arm moves in the viewer, check the binding first. If the correct arm appears at the wrong angle, check the reference.

## Installation

Use a Linux checkout with SocketCAN for followers and serial access for leaders. Run these commands from the repository root. Skip environment creation if you followed the [simulation example](../README.md#try-a-1-cm-move-in-simulation).

```bash
conda create -n rebot_control python=3.11
conda activate rebot_control
python -m pip install -e '.[ee,data,policy]' -e ./policy_link
rebot --help
```

| Task | Python installation |
| --- | --- |
| Bind devices, guide, home, teleoperate or measure tracking delay | Base package, `python -m pip install -e .` |
| Solve end-effector poses | Add `ee` for Mink and quadprog |
| Record or export video | Add `data` for PyAV |
| Run a policy | Install `ee`, `policy` and the separate `./policy_link` package. Include `data` for `--record` |

### Cameras

Camera workers use GStreamer through `/usr/bin/python3`. For Ubuntu, install the system packages and preview the devices before recording or running a policy.

```bash
sudo apt install python3-gi gir1.2-gstreamer-1.0 gstreamer1.0-plugins-base \
  gstreamer1.0-plugins-good gstreamer1.0-plugins-ugly gstreamer1.0-libav
rebot cameras
```

To check specific devices, run `rebot cameras --cameras 4 0 2`. Match each image to its physical view. Stop the preview before another program opens the cameras.

## Bind the followers

Use a separate USB-CAN adapter for each arm. Both arms use IDs 1–6 for the joints and 7 for the gripper. Scanning can run `sudo ip link` to bring interfaces up at 1 Mbps. The `arm` subcommands query motors without enabling them or changing hardware zero.

```bash
rebot arm scan
```

Expect seven distinct motor UIDs on each bus. Identify the physical side of each adapter before binding. All channel names and serial ports below are examples. For a single arm, run only the lines for its side.

```bash
rebot arm bind left can0
rebot arm bind right can1
```

The binding records the seven UIDs and the adapter's USB path when available. Run `scan` again after reconnecting or rebooting. If you moved the adapter to a new port or replaced hardware, verify the identities before [replacing a binding](#when-hardware-changes).

## Set the follower reference

Finish the manufacturer's [RS hardware setup](https://wiki.seeedstudio.com/cn/rebot_b601_rs_getting_started/) first. To see the model reference, run `rebot ee` without any target or starting angles. The simulation starts with J1–J6 at zero. Close the simulation with **Stop & hold**.

Support the physical arm in the corresponding reference pose, close the gripper and hold it still. Each calibration starts sampling immediately. The controller takes the median of ten readings and rejects a spread above 2° on any sampled motor.

```bash
rebot arm calibrate left
rebot arm calibrate right
rebot arm read left
rebot arm read right
```

The `raw` line shows motor angles in degrees. At the reference, the seven values on the `relative` line should be near zero. Use `rebot arm read left --watch` for continuous readings.

With both arms calibrated, run `rebot mirror`. It reads both followers without changing motor state. Compare the physical side, joint pose and gripper opening with the display. The viewer can clip angles at model limits, so investigate any clipping with `arm read` before enabling motion.

## Bind and check the leaders

Skip this section for follower-only operation. The scan probes servo IDs 0–7 on CH340/CH341 ports. Binding requires IDs 0–6 and prefers a stable `/dev/serial/by-path/` name.

```bash
rebot leader scan
rebot leader bind left /dev/ttyUSB0
rebot leader bind right /dev/ttyUSB1
```

Put each leader in the pose corresponding to its follower's reference. Close the handle and hold still during capture.

```bash
rebot leader calibrate left
rebot leader calibrate right
```

**Support both leaders before opening a viewer.** Both modes release leader torque at startup. Neither connects to a physical follower.

| Command | What to check |
| --- | --- |
| `rebot leader view` | Both leader models follow the correct physical side |
| `rebot leader view --target rebot` | Each leader drives the expected virtual follower and gripper |
| `rebot leader view --mode hover` | Both leaders hold after settling with handles closed. Opening either handle releases both, as does exit |

Use **Close viewer** or **Ctrl-C** to finish. Before [teleoperation](control.md#teleoperation), align each leader with its follower again. The preview uses model limits and a linear finger display. It cannot verify the physical tracking error or available clearance.

## When hardware changes

| Change | What to do |
| --- | --- |
| USB port, adapter or arm changed | Scan, verify the physical side, then repeat the relevant `bind` command with `--replace`. This removes the previous reference for that side. Calibrate again |
| Entire reference is wrong | Repeat the relevant `calibrate` command with `--replace` at the correct pose |
| Only the follower closure is wrong | Close the gripper and run `rebot arm calibrate right --gripper-only --replace` for the right side |
| Only the leader closure is wrong | Close the handle and run `rebot leader calibrate left --gripper-only --replace` for the left side |

Both closure-only commands preserve J1–J6 and require an existing full calibration. Recheck the result with the corresponding viewer.

### Configuration files

The setup commands write `config/arm.local.yaml` (radians) and `config/leader.local.yaml` (degrees). Git ignores `*.local.yaml`. To use a different file, put the option before the setup subcommand, for example `rebot arm --config config/bench.local.yaml read left`.

[Control settings](../config/control.yaml) and [gripper settings](../config/gripper.yaml) are shared defaults. Optional [gravity profiles](diagnostics.md#use-a-profile) are specific to one side, its UIDs, its six joint references and the original dynamics model. Rebinding does not remove stale gravity files.

## Troubleshooting

| Observation | Next check |
| --- | --- |
| `IDs []` and zero received frames | Check arm power, CAN wiring, common ground and termination. The adapter can have USB power while the motors are off |
| CAN traffic but no matching replies | Check IDs and the RobStride private CAN protocol. Close competing programs and rescan with `rebot arm scan --channel can0` |
| `Bound CAN adapter is missing or ambiguous` | Compare the USB path with the original port and reconnect the correct adapter |
| `motor UIDs or online IDs changed` | Compare all seven IDs and UIDs with the intended arm. Look for a swapped cable or missing motor before rebinding |
| No leader port found | Try `rebot leader scan --port /dev/ttyUSB0` with the actual port and check serial access |
| `motors must already be in MIT mode` | Check mode with the vendor tool. The controller requires MIT mode at startup |
| Pose outside limits | Compare raw, reference and relative angles against the [joint ranges](control.md#joint-and-tracking-limits). Check the physical pose and reference before retrying |
