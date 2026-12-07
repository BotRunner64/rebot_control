"""Estimate TCP tracking lag from timestamped teleoperation poses by cross-correlation."""

import numpy as np
from scipy import signal
from scipy.spatial.transform import Rotation


def axis_delay(target, measured, min_span):
    """UMI's shared normalization and signed full correlation on a common 1 ms grid."""
    if np.ptp(target) < min_span or np.ptp(measured) < min_span / 5:
        return {"status": "insufficient motion"}
    both = np.concatenate((target, measured))
    mean, std = both.mean(), both.std()
    target, measured = (target - mean) / std, (measured - mean) / std
    corr = signal.correlate(measured, target, mode="full", method="fft")
    peak = int(np.argmax(corr))
    lag_ms = int(signal.correlation_lags(len(measured), len(target))[peak])
    score = float(corr[peak] / (np.linalg.norm(target) * np.linalg.norm(measured)))
    if score < .85:
        return {"status": "weak correlation", "correlation": score}
    return {"status": "ok", "lag_ms": lag_ms, "correlation": score}


def summarize(command_s, desired, received_s, actual, feedback_delay_ms=None):
    """Estimate each excited axis separately; combine the usable lags by their median."""
    report = {"status": "insufficient samples", "samples": len(command_s),
              "end_to_end_ms": None, "feedback_delay_ms": feedback_delay_ms,
              "execution_delay_ms": None, "axes": {}}
    if len(command_s) < 2:
        return report
    if (np.any(np.diff(command_s) <= 0) or np.any(np.diff(received_s) <= 0)
            or not all(np.isfinite(a).all() for a in (command_s, desired, received_s, actual))):
        raise ValueError("Expected finite trajectories with strictly increasing timestamps.")
    start, end = max(command_s[0], received_s[0]), min(command_s[-1], received_s[-1])
    if end - start < 2:
        report["status"] = "less than two seconds of overlap"
        return report
    grid = np.arange(int((end - start) * 1000)) / 1000 + start
    rotations = [Rotation.from_matrix(p[:, 3:].reshape(-1, 3, 3).transpose(0, 2, 1))
                 for p in (desired, actual)]
    # Relative to one common initial TCP frame. Large turns can cross the rotvec branch cut.
    r_goal, r_state = [(rotations[0][0].inv() * r).as_rotvec() for r in rotations]
    wrapped = any(np.any(np.linalg.norm(np.diff(r, axis=0), axis=1) > np.pi) for r in (r_goal, r_state))
    axes = report["axes"]
    for prefix, goals, states, min_span in (("position", desired[:, :3], actual[:, :3], .001),
                                            ("rotation", r_goal, r_state, np.deg2rad(.2))):
        for i, axis in enumerate("xyz"):
            name = f"{prefix}_{axis}"
            if prefix == "rotation" and wrapped:
                axes[name] = {"status": "rotation vector crosses pi"}
                continue
            target = np.interp(grid, command_s, goals[:, i])
            measured = np.interp(grid, received_s, states[:, i])
            axes[name] = axis_delay(target, measured, min_span)
    valid = [fit["lag_ms"] for fit in axes.values() if fit["status"] == "ok"]
    if valid:
        report["status"] = "ok"
        report["end_to_end_ms"] = float(np.median(valid))
        if feedback_delay_ms is not None:
            report["execution_delay_ms"] = report["end_to_end_ms"] - feedback_delay_ms
    else:
        report["status"] = "no usable motion axes"
    return report
