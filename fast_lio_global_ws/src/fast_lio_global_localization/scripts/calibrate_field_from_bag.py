#!/usr/bin/env python3

import argparse
import math
import re
import sys

import numpy as np
import rosbag
import yaml


MARKER_PATTERN = re.compile(
    r"^\s*([^,]+)\s*,\s*x\s*=\s*([-+0-9.eE]+)\s*,\s*"
    r"y\s*=\s*([-+0-9.eE]+)\s*,\s*z\s*=\s*([-+0-9.eE]+)\s*$"
)


def parse_args():
    parser = argparse.ArgumentParser(
        description="Fit a fixed T_field_map from validation markers in a ROS bag."
    )
    parser.add_argument("bag")
    parser.add_argument("metadata")
    parser.add_argument("output")
    parser.add_argument(
        "--calibration-points",
        default="P0,P2,P4,P5",
        help="Comma-separated marker names used for fitting; other points are validation only.",
    )
    parser.add_argument("--marker-topic", default="/global_localization/ground_truth_marker")
    parser.add_argument("--pose-topic", default="/global_localization/global_pose")
    parser.add_argument("--window-before", type=float, default=2.5)
    parser.add_argument("--minimum-samples", type=int, default=10)
    parser.add_argument("--field-frame", default="field")
    return parser.parse_args()


def rotation_to_quaternion(rotation):
    trace = float(np.trace(rotation))
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        qw = 0.25 * scale
        qx = (rotation[2, 1] - rotation[1, 2]) / scale
        qy = (rotation[0, 2] - rotation[2, 0]) / scale
        qz = (rotation[1, 0] - rotation[0, 1]) / scale
    else:
        index = int(np.argmax(np.diag(rotation)))
        if index == 0:
            scale = math.sqrt(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]) * 2.0
            qw = (rotation[2, 1] - rotation[1, 2]) / scale
            qx = 0.25 * scale
            qy = (rotation[0, 1] + rotation[1, 0]) / scale
            qz = (rotation[0, 2] + rotation[2, 0]) / scale
        elif index == 1:
            scale = math.sqrt(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]) * 2.0
            qw = (rotation[0, 2] - rotation[2, 0]) / scale
            qx = (rotation[0, 1] + rotation[1, 0]) / scale
            qy = 0.25 * scale
            qz = (rotation[1, 2] + rotation[2, 1]) / scale
        else:
            scale = math.sqrt(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]) * 2.0
            qw = (rotation[1, 0] - rotation[0, 1]) / scale
            qx = (rotation[0, 2] + rotation[2, 0]) / scale
            qy = (rotation[1, 2] + rotation[2, 1]) / scale
            qz = 0.25 * scale
    quaternion = np.array([qx, qy, qz, qw], dtype=float)
    quaternion /= np.linalg.norm(quaternion)
    if quaternion[3] < 0.0:
        quaternion *= -1.0
    return quaternion


def fit_rigid(source, target):
    source_center = np.mean(source, axis=0)
    target_center = np.mean(target, axis=0)
    covariance = (source - source_center).T @ (target - target_center)
    left, _, right_transposed = np.linalg.svd(covariance)
    rotation = right_transposed.T @ left.T
    if np.linalg.det(rotation) < 0.0:
        right_transposed[-1, :] *= -1.0
        rotation = right_transposed.T @ left.T
    translation = target_center - rotation @ source_center
    return rotation, translation


def load_measurements(args):
    poses = []
    markers = []
    with rosbag.Bag(args.bag, "r") as bag:
        for topic, message, stamp in bag.read_messages(
            topics=[args.pose_topic, args.marker_topic]
        ):
            timestamp = stamp.to_sec()
            if topic == args.pose_topic:
                position = message.pose.position
                poses.append((timestamp, np.array([position.x, position.y, position.z], dtype=float)))
                continue
            match = MARKER_PATTERN.match(message.data)
            if not match:
                raise RuntimeError("invalid marker: {!r}".format(message.data))
            markers.append(
                {
                    "name": match.group(1).strip(),
                    "stamp": timestamp,
                    "field": np.array([float(match.group(i)) for i in range(2, 5)], dtype=float),
                }
            )

    for marker in markers:
        samples = [
            position
            for stamp, position in poses
            if marker["stamp"] - args.window_before <= stamp <= marker["stamp"]
        ]
        marker["sample_count"] = len(samples)
        marker["map"] = np.median(np.asarray(samples), axis=0) if samples else None
    return markers


def rounded(values, digits=9):
    return [round(float(value), digits) for value in values]


def main():
    args = parse_args()
    with open(args.metadata, "r", encoding="utf-8") as stream:
        metadata = yaml.safe_load(stream)

    requested = [name.strip() for name in args.calibration_points.split(",") if name.strip()]
    markers = load_measurements(args)
    by_name = {marker["name"]: marker for marker in markers}
    missing = [name for name in requested if name not in by_name]
    if missing:
        raise RuntimeError("calibration markers are missing: {}".format(", ".join(missing)))
    unusable = [
        name
        for name in requested
        if by_name[name]["map"] is None or by_name[name]["sample_count"] < args.minimum_samples
    ]
    if unusable:
        raise RuntimeError("calibration markers have too few valid poses: {}".format(", ".join(unusable)))
    if len(requested) < 3:
        raise RuntimeError("at least three calibration points are required")

    source = np.asarray([by_name[name]["map"] for name in requested])
    target = np.asarray([by_name[name]["field"] for name in requested])
    if np.linalg.matrix_rank(target - np.mean(target, axis=0)) < 2:
        raise RuntimeError("calibration points must not be collinear")
    rotation, translation = fit_rigid(source, target)
    predicted = (rotation @ source.T).T + translation
    residuals = np.linalg.norm(predicted - target, axis=1)
    rmse = float(math.sqrt(np.mean(np.square(residuals))))
    quaternion = rotation_to_quaternion(rotation)

    validations = []
    for marker in markers:
        if marker["map"] is None or marker["sample_count"] < args.minimum_samples:
            validations.append({"name": marker["name"], "valid": False, "sample_count": marker["sample_count"]})
            continue
        estimate = rotation @ marker["map"] + translation
        error = estimate - marker["field"]
        validations.append(
            {
                "name": marker["name"],
                "used_for_calibration": marker["name"] in requested,
                "valid": True,
                "sample_count": marker["sample_count"],
                "field_estimate": rounded(estimate),
                "error_m": rounded(error),
                "horizontal_error_m": round(float(np.linalg.norm(error[:2])), 6),
                "three_dimensional_error_m": round(float(np.linalg.norm(error)), 6),
            }
        )

    output = {
        "schema_version": 1,
        "map_id": metadata["map_id"],
        "pcd_sha256": metadata["pcd_sha256"],
        "raw_frame": metadata["frame_id"],
        "field_frame": args.field_frame,
        "T_field_map": {
            "translation": rounded(translation),
            "quaternion": rounded(quaternion),
        },
        "calibration_point_count": len(requested),
        "calibration_points": requested,
        "calibration_rmse_m": round(rmse, 9),
        "source_bag": args.bag,
        "validation": validations,
    }
    with open(args.output, "w", encoding="utf-8") as stream:
        yaml.safe_dump(output, stream, sort_keys=False, allow_unicode=False)

    print("Wrote {}".format(args.output))
    print("Calibration RMSE: {:.3f} cm".format(rmse * 100.0))
    for item in validations:
        if item["valid"]:
            role = "CAL" if item["used_for_calibration"] else "CHECK"
            print(
                "{:9s} {:5s} XY={:5.2f} cm  3D={:5.2f} cm  samples={}".format(
                    item["name"],
                    role,
                    item["horizontal_error_m"] * 100.0,
                    item["three_dimensional_error_m"] * 100.0,
                    item["sample_count"],
                )
            )
        else:
            print("{:9s} NO_POSE samples={}".format(item["name"], item["sample_count"]))
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exception:
        print("Calibration failed: {}".format(exception), file=sys.stderr)
        sys.exit(1)
