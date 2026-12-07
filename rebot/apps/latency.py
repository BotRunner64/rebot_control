"""Measure one follower arm's TCP tracking delay during Star Arm teleoperation."""

import argparse
from contextlib import contextmanager
import csv
from datetime import datetime, timezone
from functools import partial
import json
import math
from pathlib import Path

import numpy as np

from rebot.apps.teleop import make_plan, teleop
from rebot.bindings import SIDES
from rebot.data.recording import ForwardKinematics
from rebot.model.latency import summarize
from rebot.paths import RUNS


@contextmanager
def joint_trace(directory, side):
    """In the motor process, record each completed servo call and its six replies."""
    with (directory / f"{side}_joints.csv").open("x", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["command_monotonic_s", *(f"j{i}_feedback_monotonic_s" for i in range(1, 7)),
                         *(f"j{i}_target_rad" for i in range(1, 7)), *(f"j{i}_measured_rad" for i in range(1, 7))])

        def write_sample(sent, target, feedback, measured):
            writer.writerow([sent, *(s["received_at"] for s in feedback[:6]), *target[:6], *measured[:6]])

        yield write_sample


def tcp_trace(directory, side):
    """After the arm has stopped, reconstruct target and measured TCPs in the same base frame."""
    fk = ForwardKinematics()
    fields = ["x_m", "y_m", "z_m", *(f"r{r}{c}" for c in range(3) for r in range(3))]
    samples = []
    with ((directory / f"{side}_joints.csv").open(newline="") as raw,
          (directory / "trace.csv").open("x", newline="") as out):
        source, dest = csv.reader(raw), csv.writer(out)
        next(source, None)
        dest.writerow(["command_monotonic_s", "feedback_monotonic_s",
                       *(f"{kind}_{field}" for kind in ("target", "measured") for field in fields)])
        for line in source:
            row = np.asarray(line, dtype=float)
            received = max(row[1:7])
            pose_row = [row[0], received, *fk.pose(row[7:13]), *fk.pose(row[13:19])]
            dest.writerow(pose_row)
            samples.append(pose_row)
    data = np.asarray(samples).reshape(-1, 26)
    return data[:, 0], data[:, 2:14], data[:, 1], data[:, 14:]


def measure(side, output=None, feedback_delay_ms=None):
    if feedback_delay_ms is not None and (not math.isfinite(feedback_delay_ms) or feedback_delay_ms < 0):
        raise ValueError("Feedback delay must be finite and nonnegative.")
    plan = make_plan(side=side, gripper=False)
    run_id = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    directory = Path(output) if output else RUNS / "latency" / side / run_id
    directory.mkdir(parents=True, exist_ok=False)
    print(f"Recording {side} TCP tracking to {directory.resolve()}. Move the leader through several "
          "irregular reversals, then press Q to hold and analyze.", flush=True)
    trajectory = None
    try:
        teleop(plan, trace_factory=partial(joint_trace, directory))
    finally:
        # The workers have released the hardware. Preserve completed cycles even on a device error.
        if (directory / f"{side}_joints.csv").is_file():
            trajectory = tcp_trace(directory, side)
    if trajectory is None:
        print("Stopped before the motor worker opened the recording.")
        return 130
    report = dict(side=side, **summarize(*trajectory, feedback_delay_ms=feedback_delay_ms))
    result = json.dumps(report, indent=2, allow_nan=False)
    (directory / "result.json").write_text(result + "\n")
    print(result)
    return 0 if report["status"] == "ok" else 2


def main(argv=None, prog=None):
    parser = argparse.ArgumentParser(prog=prog, description=__doc__)
    parser.add_argument("--side", choices=SIDES, required=True)
    parser.add_argument("--output", type=Path, help="New run directory (default: runs/latency/<side>/<UTC time>)")
    parser.add_argument("--feedback-delay-ms", type=float, help="Independently measured feedback latency to subtract")
    args = parser.parse_args(argv)
    return measure(args.side, args.output, args.feedback_delay_ms)
