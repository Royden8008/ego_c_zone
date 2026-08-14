#!/usr/bin/env python3

import importlib.util
import os
import threading
import unittest

from std_msgs.msg import String


SCRIPTS_DIR = os.path.join(os.path.dirname(os.path.dirname(__file__)), "scripts")
SCRIPT_PATH = os.path.join(SCRIPTS_DIR, "b_zone_image_recognizer.py")
SPEC = importlib.util.spec_from_file_location("b_zone_image_recognizer", SCRIPT_PATH)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)

BZoneImageRecognizer = MODULE.BZoneImageRecognizer
StableTargetTracker = MODULE.StableTargetTracker


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class BZoneImageRecognizerTest(unittest.TestCase):
    def test_trigger_resets_previous_vote_history(self):
        recognizer = BZoneImageRecognizer.__new__(BZoneImageRecognizer)
        recognizer.lock = threading.RLock()
        recognizer.active_waypoint = "OLD_POINT"
        recognizer.trigger_started = 0.0
        recognizer.tracker = StableTargetTracker(5, 3, 0.0)
        recognizer.tracker.voter.history.extend(["old.jpg", "old.jpg"])
        recognizer.tracker.locked_filename = "old.jpg"
        recognizer.tracker.last_seen_time = 1.0
        recognizer.status_pub = FakePublisher()

        recognizer.trigger_cb(String(data="RECOGNIZE_1"))

        self.assertEqual(recognizer.active_waypoint, "RECOGNIZE_1")
        self.assertGreater(recognizer.trigger_started, 0.0)
        self.assertEqual(list(recognizer.tracker.voter.history), [])
        self.assertIsNone(recognizer.tracker.locked_filename)
        self.assertEqual(recognizer.tracker.last_seen_time, 0.0)
        self.assertEqual(
            recognizer.status_pub.messages[-1].data,
            "RECOGNIZING:RECOGNIZE_1",
        )


if __name__ == "__main__":
    unittest.main()
