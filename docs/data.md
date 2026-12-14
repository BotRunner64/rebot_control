# Turn a recording into episodes

[Project home](../README.md) · [Camera setup](setup.md#cameras) · [File format](data-format.md)

Record several attempts at the same task in one take. Later, use the video to keep the attempts you want and remove the resets. One **recording** can produce many **episodes**. The editor applies one instruction to all clips from a recording, so start another take when the task changes.

| Stage | Example path | What it contains |
| --- | --- | --- |
| Record | `datasets/cup/recordings/<id>/` | Continuous measured state and synchronized videos |
| Review | `datasets/cup_loom.plan.json` | Editable clip boundaries, camera names and instructions |
| Export | `datasets/cup_loom/` | One LeRobot v3.0 dataset per camera layout and a copy of the plan |

These are example paths relative to the current directory. Choose a writable disk with room for recording, synchronization and export. Install the [data extra and system GStreamer packages](setup.md#installation).

## Record a take

**This moves both followers and both grippers.** Review [teleoperation](control.md#teleoperation) and [how to stop](control.md#stopping-and-releasing), support the leaders and align each pair. Preview the cameras first with `rebot cameras`, then close the preview. The example assumes camera 4 looks down at the table and camera 0 is on the left wrist. Substitute your device paths.

```bash
rebot collect --dataset datasets/cup --camera-viewer \
  --camera top=/dev/video4 --camera left_wrist=/dev/video0 \
  --instruction "Pick up the cup"
```

1. Pause at the reset pose, perform the task and return to the same pose between attempts. Leave both arms still for a moment on each return. This helps the editor suggest cuts.
2. Press **Q**, **Space**, **Esc** or **Ctrl-C** in the terminal to stop. Check for [motor hold confirmation](control.md#stopping-and-releasing). Closing the preview only closes the view.
3. Wait for **Saved episode**. Although the message says “episode”, the path identifies the entire take. Another run appends a new take. The optional `--episode-id` must be unique.

The optional viewer shows up to 640 px at 10 fps and can drop preview frames. The saved videos and states share a 30 fps timeline. If recording or synchronization fails, inspect `datasets/cup/.pending/<id>/`. The editor reads only finalized recordings.

### Cameras and labels

Supply one to three distinct devices. Use stable device paths such as entries under `/dev/v4l/by-id/` when available. Without `--camera`, collection tries all detected devices. Unnamed inputs become `camera_0`, `camera_1` and so on in enumeration order.

**Keep a source name tied to the same view across takes.** The editor maps each source name once for the entire plan. If enumeration swaps the wrists between runs, renaming `camera_0` changes every recording that uses it. Use explicit names when collecting repeated takes.

You can omit `--instruction` and fill it in later. The placeholder `__pending__` blocks export.

### Gripper scaling

| Option on `collect` | Meaning | Default |
| --- | --- | --- |
| `--gripper-open-deg` | Maximum motor angle commanded from the handle | 270° |
| `--record-gripper-open-deg` | Measured motor travel represented by openness 1 | 270° |

For example, if commanded travel is capped at 180° and physical full opening is 270°, a measured 180° is recorded as 0.667. Use the physical scale again in [policy control](policy.md#start-a-rollout).

## Review and cut

This step is offline. It leaves the source recordings unchanged. Choose a new output directory outside the source tree. Neither directory may contain the other.

```bash
rebot process --dataset datasets/cup --output datasets/cup_loom
```

Open the printed loopback URL (default `http://127.0.0.1:8090`, configurable with `--port`). Select a take, then check the proposed cuts against the video.

1. Fill in **Instruction** for the recording. Edit the name on each video to match `top`, `left_wrist` or `right_wrist`. Each view may appear only once in a take.
2. Review the blue clips and shaded gaps. Drag an edge to trim a clip. **Shift**-drag a shared boundary to adjust both neighboring clips together.
3. Select a clip and choose **Exclude** to drop it. Select a gap and choose **Include** to recover it. Use **S** or double-click the timeline to split a clip.
4. Check the first and last frames of each attempt and choose **Export**. Each retained interval includes its start and excludes its end. Keep at least two synchronized frames per clip.

**Space** toggles playback. **←** and **→** step through frames. Use **Ctrl/⌘+Z** to undo and **Ctrl/⌘+wheel** to zoom. Edits save automatically beside the output. The disposable preview cache lives in `.rebot-preview/` beside the plan.

### How the first cuts are chosen

On the first review of a take, the [reset detector](../rebot/data/reset_detection.py) looks for a sustained still pose beginning within the first 30 seconds. It searches for returns where both arms are within 10 cm and 20° of their respective references and stay still for at least 0.8 seconds. It also trims an estimate of the return motion.

A task pause near the reference can split an attempt. A slow return can leave reset frames in a clip. Review both edges. Once the draft records the automatic pass, reopening it preserves your edits.

## Export again from the saved plan

Keep the plan outside both source and output directories. It records the resolved source path. Reuse the same source and choose a new output name. Existing exports are protected against overwrites.

```bash
rebot process --dataset datasets/cup --output datasets/cup_loom_v2 \
  --plan datasets/cup_loom.plan.json --export
```

Omit `--export` to reopen the same plan for editing. Each successful export includes `processing.json`, a snapshot of the plan used for that export.

## Check the first episode

Pass the layout directory containing `meta/info.json` to the reader. The following example locates the first layout in the original export and works with any supported set of views.

```python
from pathlib import Path
from rebot.data.contract import Dataset

root = Path("datasets/cup_loom")
layout = sorted(root.glob("*/meta/info.json"))[0].parent.parent
dataset = Dataset(layout)
episode = dataset.episodes[0]
state, instructions = dataset.frames(episode)
video, first_frame = dataset.video(episode, dataset.cameras[0])

assert state.shape == (episode["length"], 26)
assert len(instructions) == len(state) and video.is_file()
print(layout.name, episode["episode_id"], state.shape, instructions[0])
print(video, first_frame)
```

For two 4:3 views named `top` and `left_wrist`, the layout is `top+left_wrist_640x480`. Check that the first instruction describes the episode. The [26 state values](data-format.md#state-layout) describe measured motion. Downstream training code constructs actions from future states in the same episode.
