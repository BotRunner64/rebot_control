import csv
from functools import partial
import json
import multiprocessing as mp
from pathlib import Path
import tempfile
import unittest
from unittest.mock import MagicMock, patch

import numpy as np

from fakes import isolate_config
from rebot.apps import latency, teleop
from rebot.model.latency import summarize
from teleop_fakes import BusFactory, SourceFactory, virtual_bindings


class LatencyTests(unittest.TestCase):
    def test_known_tcp_lag_with_irregular_commands_and_independent_feedback_delay(self):
        sent = np.arange(0, 10, .005)
        received = sent + .002 + .0008 * np.sin(sent * 35)

        def joints(t):
            q = np.radians([0., 60., 90., 0., 20., 0.])
            # Unequal, smooth strokes with still intervals at both ends.
            q[0] += .1 * (np.exp(-((t-3)/.3)**2) - np.exp(-((t-6)/.5)**2))
            return q

        with tempfile.TemporaryDirectory() as folder:
            directory = Path(folder)
            with latency.joint_trace(directory, "right") as record:
                for t, r in zip(sent, received):
                    record(t, joints(t), [{"received_at": r - .00005 * i} for i in range(6)], joints(r - .083))
            trajectory = latency.tcp_trace(directory, "right")
            with (directory / "trace.csv").open() as stream:
                rows = csv.DictReader(stream)
                first = next(rows)
                self.assertEqual(len(first), 26)
                self.assertEqual(float(first["feedback_monotonic_s"]), received[0])
                self.assertIn("measured_r22", first)
            report = summarize(*trajectory, feedback_delay_ms=3)
            self.assertEqual(report["status"], "ok")
            self.assertAlmostEqual(report["axes"]["position_y"]["lag_ms"], 83, delta=2)
            self.assertAlmostEqual(report["axes"]["rotation_z"]["lag_ms"], 83, delta=2)
            self.assertAlmostEqual(report["end_to_end_ms"], 83, delta=2)
            self.assertEqual(report["execution_delay_ms"], report["end_to_end_ms"] - 3)
            self.assertIsNone(summarize(*trajectory)["execution_delay_ms"])

    def test_stationary_virtual_teleoperation_records_only_the_selected_six_axes(self):
        directory = isolate_config(self) / "trial"
        context = mp.get_context("spawn")
        reports, counts = context.Queue(), context.Array("i", 2)
        self.addCleanup(reports.close)
        arms, leaders = virtual_bindings("right")
        virtual_teleop = partial(teleop.teleop, source_factory=SourceFactory(reports),
                                 bus_factory=BusFactory(reports, counts))
        keys = MagicMock()
        keys.__enter__.return_value.pressed.side_effect = lambda: sum(counts) >= 15
        with patch.object(teleop, "select_arms", return_value=arms), \
                patch.object(teleop, "select_leaders", return_value=leaders), \
                patch.object(teleop, "StopKey", return_value=keys), patch.object(latency, "teleop", virtual_teleop):
            self.assertEqual(latency.measure("right", directory), 2)
        snapshots = [reports.get(timeout=2) for _ in range(2)]
        motor = next(item for item in snapshots if item["kind"] == "motor")
        self.assertTrue(motor["closed"])
        self.assertEqual(motor["enabled"], list(range(1, 7)))
        self.assertTrue(all(motor["modes"][i] == 2 for i in motor["enabled"]))
        with (directory / "trace.csv").open() as stream:
            rows = list(csv.DictReader(stream))
        self.assertGreater(len(rows), 1)
        self.assertNotEqual(rows[0]["target_r00"], rows[0]["measured_r00"])
        report = json.loads((directory / "result.json").read_text())
        self.assertEqual(report["samples"], len(rows))
        self.assertIsNone(report["end_to_end_ms"])

    def test_unexcited_signal_and_invalid_feedback_delay(self):
        stamps = np.arange(0, 4, .01)
        pose = np.tile(np.r_[np.zeros(3), np.eye(3).ravel()], (len(stamps), 1))
        self.assertEqual(summarize(stamps, pose, stamps, pose)["status"], "no usable motion axes")
        with patch.object(latency, "make_plan") as plan, self.assertRaises(ValueError):
            latency.measure("left", feedback_delay_ms=-1)
        plan.assert_not_called()

    def test_failed_session_keeps_trajectory_without_publishing_a_calibration(self):
        def interrupted(plan, trace_factory):
            with trace_factory("left") as record:
                record(10., np.zeros(6), [{"received_at": 10.001}] * 6, np.zeros(6))
                raise RuntimeError("lost feedback")

        with tempfile.TemporaryDirectory() as folder, patch.object(latency, "make_plan"), \
                patch.object(latency, "teleop", side_effect=interrupted):
            output = Path(folder) / "run"
            with self.assertRaisesRegex(RuntimeError, "lost feedback"):
                latency.measure("left", output)
            with (output / "trace.csv").open() as trajectory:
                self.assertEqual(len(list(csv.DictReader(trajectory))), 1)
            self.assertFalse((output / "result.json").exists())
