#!/usr/bin/env python3

import argparse
import datetime
import json
import math
import os
import threading
import time

import rospy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped


def wrap_pi(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(quaternion):
    norm = math.sqrt(
        quaternion.x * quaternion.x
        + quaternion.y * quaternion.y
        + quaternion.z * quaternion.z
        + quaternion.w * quaternion.w
    )
    if not math.isfinite(norm) or norm < 1e-6:
        return None
    x = quaternion.x / norm
    y = quaternion.y / norm
    z = quaternion.z / norm
    w = quaternion.w / norm
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def summarize_samples(samples):
    count = len(samples)
    if count == 0:
        raise ValueError("cannot summarize an empty sample set")

    mean_x = sum(sample[0] for sample in samples) / count
    mean_y = sum(sample[1] for sample in samples) / count
    mean_z = sum(sample[2] for sample in samples) / count
    mean_yaw = math.atan2(
        sum(math.sin(sample[3]) for sample in samples),
        sum(math.cos(sample[3]) for sample in samples),
    )

    def standard_deviation(index, mean):
        return math.sqrt(
            sum((sample[index] - mean) ** 2 for sample in samples) / count
        )

    std_x = standard_deviation(0, mean_x)
    std_y = standard_deviation(1, mean_y)
    std_z = standard_deviation(2, mean_z)
    yaw_std = math.sqrt(
        sum(wrap_pi(sample[3] - mean_yaw) ** 2 for sample in samples) / count
    )
    max_position_excursion = max(
        math.sqrt(
            (sample[0] - mean_x) ** 2
            + (sample[1] - mean_y) ** 2
            + (sample[2] - mean_z) ** 2
        )
        for sample in samples
    )

    return {
        "count": count,
        "x": mean_x,
        "y": mean_y,
        "z": mean_z,
        "yaw": mean_yaw,
        "std_x": std_x,
        "std_y": std_y,
        "std_z": std_z,
        "yaw_std": yaw_std,
        "max_position_excursion": max_position_excursion,
    }


def quality_error(summary, minimum_samples, max_position_std,
                  max_position_excursion, max_yaw_std_deg):
    if summary["count"] < minimum_samples:
        return "only %d samples, need at least %d" % (
            summary["count"], minimum_samples
        )
    largest_position_std = max(
        summary["std_x"], summary["std_y"], summary["std_z"]
    )
    if largest_position_std > max_position_std:
        return "position std %.3fm exceeds %.3fm" % (
            largest_position_std, max_position_std
        )
    if summary["max_position_excursion"] > max_position_excursion:
        return "position excursion %.3fm exceeds %.3fm" % (
            summary["max_position_excursion"], max_position_excursion
        )
    yaw_std_deg = math.degrees(summary["yaw_std"])
    if yaw_std_deg > max_yaw_std_deg:
        return "yaw std %.2fdeg exceeds %.2fdeg" % (
            yaw_std_deg, max_yaw_std_deg
        )
    return ""


class WaypointRecorder:
    def __init__(self, args):
        self.args = args
        self.lock = threading.Lock()
        self.status = {}
        self.status_receive_time = 0.0
        self.samples = []
        self.last_pose_stamp = None
        self.first_sample_time = None
        self.last_sample_time = None
        self.rejection_reason = "waiting for global localization status"

        rospy.Subscriber(
            args.status_topic,
            DiagnosticArray,
            self.status_callback,
            queue_size=10,
        )
        rospy.Subscriber(
            args.pose_topic,
            PoseStamped,
            self.pose_callback,
            queue_size=30,
        )

    def status_callback(self, message):
        for item in message.status:
            if item.name != "fast_lio_global_localization":
                continue
            values = {entry.key: entry.value for entry in item.values}
            with self.lock:
                self.status = values
                self.status_receive_time = time.monotonic()
            return

    def current_status_error(self, now):
        if not self.status:
            return "waiting for global localization status"
        if now - self.status_receive_time > self.args.status_timeout:
            return "global localization status is stale"
        if self.status.get("state", "") != "TRACKING":
            return "global localization state is %s" % self.status.get(
                "state", "UNKNOWN"
            )
        if self.status.get("global_pose_valid", "false").lower() != "true":
            return "global_pose_valid is false"
        if self.status.get("map_id", "") != self.args.map_id:
            return "map ID is %s, expected %s" % (
                self.status.get("map_id", "EMPTY"), self.args.map_id
            )
        if self.status.get("output_frame", "") != self.args.frame:
            return "output frame is %s, expected %s" % (
                self.status.get("output_frame", "EMPTY"), self.args.frame
            )
        return ""

    def pose_callback(self, message):
        now = time.monotonic()
        with self.lock:
            status_error = self.current_status_error(now)
            if status_error:
                self.rejection_reason = status_error
                return
            if message.header.frame_id != self.args.frame:
                self.rejection_reason = "pose frame is %s, expected %s" % (
                    message.header.frame_id, self.args.frame
                )
                return
            stamp_key = (message.header.stamp.secs, message.header.stamp.nsecs)
            if stamp_key == self.last_pose_stamp:
                return
            position = message.pose.position
            yaw = yaw_from_quaternion(message.pose.orientation)
            values = (position.x, position.y, position.z, yaw)
            if yaw is None or not all(math.isfinite(value) for value in values):
                self.rejection_reason = "pose contains an invalid value"
                return
            self.last_pose_stamp = stamp_key
            self.samples.append(values)
            if self.first_sample_time is None:
                self.first_sample_time = now
            self.last_sample_time = now
            self.rejection_reason = ""

    def collect(self):
        wait_deadline = time.monotonic() + self.args.wait_timeout
        rate = rospy.Rate(30.0)
        last_reason = ""
        while not rospy.is_shutdown():
            now = time.monotonic()
            with self.lock:
                first_sample_time = self.first_sample_time
                last_sample_time = self.last_sample_time
                reason = self.rejection_reason
                status_error = self.current_status_error(now)
            if reason and reason != last_reason:
                rospy.loginfo("waypoint recorder: %s", reason)
                last_reason = reason
            if first_sample_time is None:
                if now >= wait_deadline:
                    raise RuntimeError("no valid global pose: %s" % reason)
            else:
                if status_error:
                    raise RuntimeError("collection interrupted: %s" % status_error)
                if reason:
                    raise RuntimeError("collection interrupted: %s" % reason)
                if (
                    last_sample_time is None
                    or now - last_sample_time > self.args.pose_timeout
                ):
                    raise RuntimeError(
                        "collection interrupted: global pose stream timed out"
                    )
                if now - first_sample_time >= self.args.duration:
                    break
            rate.sleep()
        with self.lock:
            return list(self.samples), dict(self.status)


def waypoint_yaml(args, summary, status):
    output_z = summary["z"] if args.z is None else args.z
    lines = [
        "# recorded_at: %s" % datetime.datetime.now().astimezone().isoformat(),
        "# map_id: %s" % status.get("map_id", ""),
        "# samples: %d duration: %.1fs" % (summary["count"], args.duration),
        "# measured_z: %.3f" % summary["z"],
        "# std_xyz_m: [%.4f, %.4f, %.4f] yaw_std_deg: %.2f max_excursion_m: %.4f"
        % (
            summary["std_x"],
            summary["std_y"],
            summary["std_z"],
            math.degrees(summary["yaw_std"]),
            summary["max_position_excursion"],
        ),
        "- name: %s" % json.dumps(args.name),
        "  x: %.3f" % summary["x"],
        "  y: %.3f" % summary["y"],
        "  z: %.3f" % output_z,
        "  yaw_deg: %.2f" % math.degrees(summary["yaw"]),
        "  behavior: %s" % args.behavior,
    ]
    if args.behavior == "pass_through":
        lines.append("  switch_radius: %.3f" % args.switch_radius)
    return "\n".join(lines) + "\n"


def parse_args():
    parser = argparse.ArgumentParser(
        description="Average a stable global_pose interval and emit waypoint YAML."
    )
    parser.add_argument("name", help="waypoint name, for example B_VIEW")
    parser.add_argument("--map-id", required=True, help="expected PCD map ID")
    parser.add_argument("--duration", type=float, default=5.0)
    parser.add_argument("--wait-timeout", type=float, default=20.0)
    parser.add_argument("--status-timeout", type=float, default=2.0)
    parser.add_argument("--pose-timeout", type=float, default=0.5)
    parser.add_argument("--min-samples", type=int, default=20)
    parser.add_argument("--max-position-std", type=float, default=0.03)
    parser.add_argument("--max-position-excursion", type=float, default=0.08)
    parser.add_argument("--max-yaw-std-deg", type=float, default=2.0)
    parser.add_argument("--frame", default="map")
    parser.add_argument(
        "--behavior", choices=("stop", "pass_through"), default="stop"
    )
    parser.add_argument("--switch-radius", type=float, default=0.10)
    parser.add_argument(
        "--z",
        type=float,
        default=None,
        help="override YAML flight z while retaining measured_z in the comment",
    )
    parser.add_argument("--output", help="append accepted YAML to this file")
    parser.add_argument(
        "--pose-topic", default="/global_localization/global_pose"
    )
    parser.add_argument(
        "--status-topic", default="/global_localization/status"
    )
    args = parser.parse_args(rospy.myargv()[1:])
    if (
        args.duration <= 0.0
        or args.wait_timeout <= 0.0
        or args.status_timeout <= 0.0
        or args.pose_timeout <= 0.0
    ):
        parser.error("duration and timeout values must be positive")
    if args.min_samples <= 0:
        parser.error("min-samples must be positive")
    if args.max_position_std <= 0.0 or args.max_position_excursion <= 0.0:
        parser.error("position quality limits must be positive")
    if args.max_yaw_std_deg <= 0.0:
        parser.error("max-yaw-std-deg must be positive")
    return args


def main():
    args = parse_args()
    rospy.init_node("record_map_waypoint", anonymous=True)
    recorder = WaypointRecorder(args)
    rospy.logwarn(
        "recording %s for %.1fs; keep the aircraft level and stationary",
        args.name,
        args.duration,
    )
    try:
        samples, status = recorder.collect()
        summary = summarize_samples(samples)
        error = quality_error(
            summary,
            args.min_samples,
            args.max_position_std,
            args.max_position_excursion,
            args.max_yaw_std_deg,
        )
        if error:
            raise RuntimeError("waypoint rejected: %s" % error)
        output = waypoint_yaml(args, summary, status)
        print("\n" + output)
        if args.output:
            output_path = os.path.abspath(os.path.expanduser(args.output))
            output_directory = os.path.dirname(output_path)
            if output_directory:
                os.makedirs(output_directory, exist_ok=True)
            with open(output_path, "a", encoding="utf-8") as output_file:
                output_file.write(output + "\n")
            rospy.logwarn("accepted waypoint appended to %s", output_path)
    except (RuntimeError, ValueError) as error:
        rospy.logerr("%s", error)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
