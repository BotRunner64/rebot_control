# Policy link protocol

[Project home](../README.md) · [Run a policy](policy.md) · [Pose convention](data-format.md#end-effector-frame)

`rebot-policy-link/1` carries timestamped tables over WebSocket. The controller sends recent measurements. The server returns future **absolute** measurements it wants the controller to track. Keep model-specific resizing, normalization and relative action conversion on the server.

The [standalone package](../policy_link/rebot_policy_link.py) depends on MessagePack and WebSockets. Install it in each environment that uses the Python implementation.

```bash
python -m pip install -e ./policy_link
```

For a separate server machine, build a wheel with `python -m pip wheel --no-deps ./policy_link -w dist`, transfer the wheel and install it with the server's Python interpreter.

## Exchange

Each binary frame contains one plain MessagePack map. Use native lists, numbers and binary JPEG bytes. The implementation needs no NumPy extensions.

1. The server sends metadata immediately after connection.
2. The controller sends one observation. The server sends one action reply. Repeat with at most one request outstanding.
3. The Python server serializes inference across connections. On an inference or validation error it sends a text frame with the error and closes the connection.

### Metadata

```json
{
  "protocol": "rebot-policy-link/1",
  "state": ["left_eef", "right_eef", "left_gripper", "right_gripper"],
  "rgb": ["top", "left_wrist", "right_wrist"],
  "mock": false,
  "rtc_prefix_steps": 3
}
```

`state` and `rgb` list required input streams. Use unique names containing lowercase letters, digits or underscores. The physical controller supports the four state streams above and requires exactly the advertised camera set. It rejects mock servers and requires a positive integer `rtc_prefix_steps` from a live server. The generic metadata validator alone does not enforce that last requirement.

## Observations

| Field | Meaning |
| --- | --- |
| `timestamp_ns` | Reference time in integer nanoseconds on the controller's monotonic clock |
| `instruction` | Nonempty task string |
| `state` | Map of stream names to pose or openness tables |
| `rgb` | Map of camera names to JPEG tables |
| `action_prefix` | Omitted on the first request. Later requests carry committed targets in the action reply format |

Each table has exactly two equal-length, nonempty lists. Observations allow nondecreasing times. The current client sends the latest row of each stream.

| Name | Time column | Value column and row |
| --- | --- | --- |
| `left_eef`, `right_eef` | `timestamp_ns` | `pose` holds 12 finite numbers per row, XYZ in meters followed by a column-major rotation in that arm's base |
| `left_gripper`, `right_gripper` | `timestamp_ns` | `openness` holds one number per row, from 0 closed to 1 open |
| Each camera | `timestamp_ns` | `jpeg` holds one nonempty byte string per row |

The live client assigns both state tables on each side the earliest receive time in that arm's feedback batch. The earlier of the two arm times becomes the observation reference. Each camera keeps its own sample time. Capture fits images within 640×480 and encodes JPEG at quality 85. The controller forwards the bytes. [Saved recordings](data-format.md#synchronization) have different timing rules.

### Committed action prefix

For a declared length `d`, the client samples the active chunk at the start of each of the next `d` control intervals. It stamps those targets with the corresponding interval ends. All four streams must cover the commitment. At 30 Hz the exact deadlines are given by `link.future_timestamps(t, d, 30)`.

On the server, validate the prefix separately with `link.validate_actions`, then check the four stream names, declared length and expected timestamps. Condition inference on these absolute targets, converting to model coordinates as needed. Return a full chunk on the new observation's time grid. [The switch example](policy.md#when-the-next-prediction-takes-time) shows why the first few rows may never be selected.

## Action replies

A reply contains a `state` map with all four state tables. Each time column must increase strictly and begin after the observation. Use the controller's reference time, including when inference runs on a different host. For 50 rows at 30 Hz, zero-based row `k` is due at the following time.

```text
deadline_ns = timestamp_ns + (k + 1) * 1_000_000_000 // 30
```

The [client](../rebot/policy/client.py) checks finite values and proper rotations, clips openness to [0, 1] and rejects a chunk that is stale, out of order or too short. The earliest stream end must exceed both acceptance time and the scheduled replan time. Leave room for the next prefix as well.

At every tick the client selects the first deadline **strictly later** than now in each stream. It does not interpolate. Coarse spacing repeats a target for multiple ticks and can produce larger jumps.

## Test messages offline

Run this example after installing the controller and protocol package. It creates one valid observation, passes it through the binary codec and a mock hold policy, and checks the returned timeline. It opens no sockets or devices.

```python
from io import BytesIO
from PIL import Image
import rebot_policy_link as link

t = 1_000_000_000
pose = [0.3, 0.0, 0.4, 1, 0, 0, 0, 1, 0, 0, 0, 1]
image = BytesIO()
Image.new("RGB", (16, 16)).save(image, format="JPEG")
meta = link.metadata(rgb=["top"], mock=True)
state = {}
for side in ("left", "right"):
    state[f"{side}_eef"] = {"timestamp_ns": [t], "pose": [pose]}
    state[f"{side}_gripper"] = {"timestamp_ns": [t], "openness": [0.5]}

obs = {
    "timestamp_ns": t,
    "instruction": "Hold this pose",
    "state": state,
    "rgb": {"top": {"timestamp_ns": [t], "jpeg": [image.getvalue()]}},
}
request = link.validate_observation(link.unpack(link.pack(obs)), meta)
reply = link.validate_actions(link.HoldPolicy(latency=0)(request))
assert set(reply["state"]) == set(state)
assert reply["state"]["left_eef"]["timestamp_ns"] == link.future_timestamps(t, 50, 30)
```

To reproduce the [timing example](policy.md#when-the-next-prediction-takes-time), continue in the same Python session. The scheduler uses seconds internally. At 100 ms the third deadline has just expired, so the next row has index 3.

```python
from rebot.policy.client import ActionTimeline, parse_actions

timeline = ActionTimeline()
timeline.accept(parse_actions(reply), observed_at=t / 1e9, now=1.1, replan_after=16 / 30)
assert timeline.sample(1.100)[1] == 3
assert timeline.sample(1.145)[1] == 4
```

For a loopback transport test, start `python -m rebot_policy_link --camera top --port 8001` in another terminal. Create `client = link.PolicyClient("127.0.0.1", 8001)` to send the same observation with `client.infer(obs)`, then call `client.close()`. The physical `rebot policy` command refuses this mock.

To serve a model, implement `infer(observation)` returning the validated reply structure. Pass the callable and `link.metadata(rgb=required_views, rtc_prefix_steps=d)` to `link.serve(infer, meta, host, port)`. Test first requests, prefixed requests and malformed prefixes before connecting the physical controller.
