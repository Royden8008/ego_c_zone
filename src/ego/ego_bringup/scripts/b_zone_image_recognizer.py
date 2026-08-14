#!/usr/bin/env python3
"""Triggered D435i recognition for course-mission ``recognize`` actions."""

import threading
import time
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace
import sys

import numpy as np
import rospy
from std_msgs.msg import Bool, String

# catkin's development-space wrapper may not put this source directory on
# sys.path. Keep the proven detector implementation as a sibling module.
sys.path.insert(0, str(Path(__file__).resolve().parent))

from d435i_image_detector import (
    KnownImageDetector,
    REFERENCE_LABELS,
    StableTargetTracker,
    configure_motion_exposure,
    import_realsense,
)


class BZoneImageRecognizer:
    def __init__(self):
        self.trigger_topic = rospy.get_param(
            "~trigger_topic", "/course_mission/recognition_trigger")
        self.result_topic = rospy.get_param(
            "~result_topic", "/course_mission/recognition_result")
        self.ready_topic = rospy.get_param(
            "~ready_topic", "/course_mission/recognition_ready")
        self.status_topic = rospy.get_param(
            "~status_topic", "/course_mission/recognition_status")
        self.reference_dir = Path(rospy.get_param("~reference_dir")).resolve()
        self.serial = str(rospy.get_param("~serial", "")).strip()
        self.width = int(rospy.get_param("~width", 1280))
        self.height = int(rospy.get_param("~height", 720))
        self.fps = int(rospy.get_param("~fps", 30))
        self.exposure_us = int(rospy.get_param("~exposure_us", 0))
        self.gain = int(rospy.get_param("~gain", 32))
        self.max_exposure_us = int(
            rospy.get_param("~max_exposure_us", 8000))
        self.warmup_frames = int(rospy.get_param("~warmup_frames", 20))
        self.vote_window = int(rospy.get_param("~vote_window", 5))
        self.required_votes = int(rospy.get_param("~required_votes", 3))
        self.max_trigger_duration = float(
            rospy.get_param("~max_trigger_duration", 12.0))
        self.reconnect_interval = float(rospy.get_param("~reconnect_interval", 2.0))

        self.detector = KnownImageDetector(
            reference_dir=self.reference_dir,
            ratio_test=float(rospy.get_param("~ratio_test", 0.72)),
            min_good_matches=int(rospy.get_param("~min_good_matches", 15)),
            min_inliers=int(rospy.get_param("~min_inliers", 15)),
            min_inlier_ratio=float(rospy.get_param("~min_inlier_ratio", 0.50)),
            min_score_margin=float(rospy.get_param("~min_score_margin", 5.0)),
            min_score_ratio=float(rospy.get_param("~min_score_ratio", 1.50)),
        )
        self.tracker = StableTargetTracker(
            self.vote_window, self.required_votes, 0.0)

        self.lock = threading.RLock()
        self.active_waypoint = ""
        self.trigger_started = 0.0
        self.pipeline = None
        self.rs = None
        self.warmed_frames = 0
        self.last_connect_attempt = 0.0

        self.result_pub = rospy.Publisher(self.result_topic, String, queue_size=1)
        self.ready_pub = rospy.Publisher(
            self.ready_topic, Bool, queue_size=1, latch=True)
        self.status_pub = rospy.Publisher(
            self.status_topic, String, queue_size=1, latch=True)
        rospy.Subscriber(self.trigger_topic, String, self.trigger_cb, queue_size=5)
        rospy.on_shutdown(self.shutdown)

        self.ready_pub.publish(Bool(data=False))
        self.status_pub.publish(String(data="WAITING_FOR_CAMERA"))
        rospy.logwarn(
            "B-zone recognizer ready for triggers: references=%s result=%s",
            self.reference_dir,
            self.result_topic,
        )

    def trigger_cb(self, msg):
        waypoint = msg.data.strip()
        if not waypoint:
            rospy.logwarn("B-zone recognizer ignored an empty trigger")
            return
        with self.lock:
            self.active_waypoint = waypoint
            self.trigger_started = time.monotonic()
            self.tracker.clear()
        self.status_pub.publish(String(data="RECOGNIZING:%s" % waypoint))
        rospy.logwarn("B-zone recognition started at %s", waypoint)

    def connect_camera(self):
        now = time.monotonic()
        if now - self.last_connect_attempt < self.reconnect_interval:
            return False
        self.last_connect_attempt = now
        try:
            self.rs = import_realsense()
            pipeline = self.rs.pipeline()
            config = self.rs.config()
            if self.serial:
                config.enable_device(self.serial)
            config.enable_stream(
                self.rs.stream.color,
                self.width,
                self.height,
                self.rs.format.bgr8,
                self.fps,
            )
            profile = pipeline.start(config)
            configure_motion_exposure(
                profile.get_device(),
                self.rs,
                SimpleNamespace(
                    exposure_us=self.exposure_us,
                    gain=self.gain,
                    max_exposure_us=self.max_exposure_us,
                ),
            )
            self.pipeline = pipeline
            self.warmed_frames = 0
            self.ready_pub.publish(Bool(data=False))
            self.status_pub.publish(String(data="WARMING_UP"))
            rospy.logwarn(
                "D435i color stream opened: %dx%d@%d",
                self.width,
                self.height,
                self.fps,
            )
            return True
        except Exception as exc:  # pyrealsense2 raises several runtime types.
            self.pipeline = None
            self.ready_pub.publish(Bool(data=False))
            self.status_pub.publish(String(data="CAMERA_ERROR:%s" % exc))
            rospy.logerr_throttle(5.0, "Cannot open D435i: %s", exc)
            return False

    def disconnect_camera(self):
        pipeline = self.pipeline
        self.pipeline = None
        if pipeline is not None:
            try:
                pipeline.stop()
            except Exception:
                pass
        self.ready_pub.publish(Bool(data=False))

    def poll_frame(self):
        if self.pipeline is None and not self.connect_camera():
            return None
        try:
            frames = self.pipeline.poll_for_frames()
            if not frames:
                return None
            color = frames.get_color_frame()
            if not color:
                return None
            self.warmed_frames += 1
            if self.warmed_frames >= self.warmup_frames:
                self.ready_pub.publish(Bool(data=True))
                if self.warmed_frames == self.warmup_frames:
                    self.status_pub.publish(String(data="READY"))
                    rospy.logwarn("B-zone recognizer camera is ready")
            return np.asanyarray(color.get_data())
        except Exception as exc:
            rospy.logerr("D435i stream failed: %s", exc)
            self.status_pub.publish(String(data="CAMERA_ERROR:%s" % exc))
            self.disconnect_camera()
            return None

    def process_active_frame(self, frame):
        with self.lock:
            waypoint = self.active_waypoint
            started = self.trigger_started
        if not waypoint:
            return
        if time.monotonic() - started > self.max_trigger_duration:
            with self.lock:
                if self.active_waypoint == waypoint:
                    self.active_waypoint = ""
                    self.tracker.clear()
            self.status_pub.publish(String(data="TIMEOUT:%s" % waypoint))
            rospy.logerr("B-zone recognition timed out at %s", waypoint)
            return

        detection, _, _ = self.detector.detect(frame)
        with self.lock:
            if self.active_waypoint != waypoint:
                return
            stable = self.tracker.update(detection, False, time.monotonic())
            if stable is None:
                return
            self.active_waypoint = ""
            self.tracker.clear()

        label = REFERENCE_LABELS[stable]
        detected_at = datetime.now().astimezone().strftime("%Y-%m-%d %H:%M:%S")
        self.result_pub.publish(String(data=label))
        self.status_pub.publish(String(data="SUCCESS:%s:%s" % (waypoint, label)))
        rospy.logwarn(
            "\n[B区识别成功]\n时间：%s\n航点：%s\n物品：%s",
            detected_at,
            waypoint,
            label,
        )

    def spin(self):
        rate = rospy.Rate(max(30.0, float(self.fps)))
        while not rospy.is_shutdown():
            frame = self.poll_frame()
            if frame is not None and self.warmed_frames >= self.warmup_frames:
                self.process_active_frame(frame)
            rate.sleep()

    def shutdown(self):
        self.disconnect_camera()


if __name__ == "__main__":
    rospy.init_node("b_zone_image_recognizer")
    try:
        BZoneImageRecognizer().spin()
    except (RuntimeError, FileNotFoundError, ValueError) as exc:
        rospy.logfatal("B-zone recognizer initialization failed: %s", exc)
