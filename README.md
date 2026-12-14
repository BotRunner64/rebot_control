# rebot_control

Control a pair of reBot Arm RS (B601-RS) followers from Star Arm leaders or a remote policy. The same end-effector pose describes what you see in the viewer, what you record during a demonstration, and what a policy asks the robot to do next.

For example, move a leader to pick up a cup. The follower tracks a joint target. If the cup keeps the fingers apart, the recording shows the **measured opening** even when the handle is fully closed. You can replay the attempt, trim the reset, and export the remaining frames as one training episode.

## Try a 1 cm move in simulation

From the repository root on Linux, install the controller and its inverse kinematics dependencies. Keep the checkout in place for the models, configuration and browser files.

```bash
conda create -n rebot_control python=3.11
conda activate rebot_control
python -m pip install -e '.[ee]'
rebot ee --headless --offset 0.01 0 0 --duration 2
```

Look for `EE KINEMATIC SIMULATION`, then `TCP error` and `reached`. The target is 10 mm along the arm base's +X axis, with the initial orientation preserved. The solver checks the final error against 2 mm and 2°. This exercise needs no CAN adapter, camera or local calibration.

Run `rebot ee` to try the same model in a browser. Press **T** to translate or **R** to rotate the target. Only `ee` defaults to simulation. **`teleop`, `collect` and `policy` control real hardware.**

## Before moving a physical arm

[Bind and check each side](docs/setup.md) and read [how to stop](docs/control.md#stopping-and-releasing). Commands that drive followers can enable them during startup. Clear the path and arrange support before starting.

- **Stop** with terminal **Ctrl-C**. In the EE viewer you can also use **Stop & hold**. Closing the browser leaves the controller running.
- **Check the result** on the terminal. Normal shutdown attempts to hold the current pose with the controlled motors still enabled. Power loss, a broken bus or a killed process can prevent the hold.
- **Release** only when the return path is clear and support is ready. `rebot home` moves to the software reference and then disables all seven motors per selected arm, including the gripper. Its default is both arms.

## Choose a task

| Goal | Start here | What you can check |
| --- | --- | --- |
| Set up a workstation | [Install, bind and calibrate](docs/setup.md) | IDs, software zero and physical side in the viewer |
| Move an arm | [Guide, teleoperate, set a pose or go home](docs/control.md) | Which joints move, what gets checked and how the command ends |
| Collect demonstrations | [Record, review and export](docs/data.md) | A continuous take cut into 30 fps LeRobot v3.0 episodes |
| Read a dataset | [State and time reference](docs/data-format.md) | The 26 values in a frame, coordinate axes and synchronization |
| Run a policy | [Connect and inspect a rollout](docs/policy.md) | Which predicted targets reached the controller |
| Implement a server | [Policy link](docs/policy-link.md) | Message fields, timestamps and committed action prefixes |
| Investigate drift or lag | [Gravity identification and tracking delay](docs/diagnostics.md) | Which measurements support a calibration or a delay estimate |
| Change the controller | [Architecture and offline tests](docs/architecture.md) | Which process owns each device and where to test a change |

Use `rebot --help` to list commands and `rebot <command> --help` for flags. [Installation options](docs/setup.md#installation) cover recording, cameras and policy support.
