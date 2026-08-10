#!/usr/bin/env python3

import importlib.util
import math
import os
import unittest


SCRIPT_PATH = os.path.join(
    os.path.dirname(os.path.dirname(__file__)),
    "scripts",
    "record_map_waypoint.py",
)
SPEC = importlib.util.spec_from_file_location("record_map_waypoint", SCRIPT_PATH)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class RecordMapWaypointTest(unittest.TestCase):
    def test_circular_yaw_mean_handles_wraparound(self):
        samples = [
            (1.00, 2.00, 1.35, math.radians(179.0)),
            (1.02, 1.98, 1.36, math.radians(-179.0)),
            (0.98, 2.02, 1.34, math.radians(180.0)),
        ]
        summary = MODULE.summarize_samples(samples)
        self.assertAlmostEqual(summary["x"], 1.0)
        self.assertAlmostEqual(summary["y"], 2.0)
        self.assertLess(abs(abs(math.degrees(summary["yaw"])) - 180.0), 0.1)
        self.assertLess(math.degrees(summary["yaw_std"]), 1.0)

    def test_quality_gate_rejects_position_motion(self):
        summary = MODULE.summarize_samples(
            [(0.0, 0.0, 0.0, 0.0), (0.2, 0.0, 0.0, 0.0)] * 10
        )
        error = MODULE.quality_error(summary, 20, 0.03, 0.08, 2.0)
        self.assertIn("position std", error)

    def test_quality_gate_accepts_stable_samples(self):
        samples = [
            (1.0 + index * 0.0002, 2.0, 1.35, math.radians(30.0))
            for index in range(30)
        ]
        summary = MODULE.summarize_samples(samples)
        self.assertEqual(
            MODULE.quality_error(summary, 20, 0.03, 0.08, 2.0), ""
        )


if __name__ == "__main__":
    unittest.main()
