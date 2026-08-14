#!/usr/bin/env python3
"""Use an Intel RealSense D435i to identify one of four known images.

The program performs local SIFT feature matching followed by RANSAC geometric
verification.  Because the decision is based on local features, a reference
image may still be recognized when only a sufficiently textured part is in
view.
"""

from __future__ import annotations

import argparse
import sys
import time
from collections import Counter, deque
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Deque, Optional

import cv2
import numpy as np


REFERENCE_LABELS = {
    "house.png": "房屋",
    "plane.png": "无人机/飞机",
    "car.png": "汽车",
    "ship.png": "轮船",
}

# The D435/D435i RGB sensor exposes manual exposure in 0.1 ms device units,
# although users normally specify shutter time in microseconds.
D435_COLOR_EXPOSURE_UNIT_US = 100.0


@dataclass
class Reference:
    filename: str
    label: str
    image: np.ndarray
    gray: np.ndarray
    keypoints: list
    descriptors: np.ndarray


@dataclass
class Detection:
    reference: Reference
    good_matches: int
    inliers: int
    inlier_ratio: float
    reference_coverage: float
    frame_coverage: float
    score: float
    polygon: Optional[np.ndarray]


class KnownImageDetector:
    def __init__(
        self,
        reference_dir: Path,
        ratio_test: float = 0.72,
        min_good_matches: int = 15,
        min_inliers: int = 15,
        min_inlier_ratio: float = 0.50,
        min_reference_coverage: float = 0.002,
        min_frame_coverage: float = 0.0005,
        min_score_margin: float = 5.0,
        min_score_ratio: float = 1.50,
        ransac_threshold: float = 5.0,
        max_frame_width: int = 960,
    ) -> None:
        if not hasattr(cv2, "SIFT_create"):
            raise RuntimeError("当前 OpenCV 不包含 SIFT，请安装 opencv-contrib-python。")

        self.sift = cv2.SIFT_create(
            nfeatures=2500,
            contrastThreshold=0.02,
            edgeThreshold=10,
        )
        self.matcher = cv2.BFMatcher(cv2.NORM_L2)
        self.ratio_test = ratio_test
        self.min_good_matches = min_good_matches
        self.min_inliers = min_inliers
        self.min_inlier_ratio = min_inlier_ratio
        self.min_reference_coverage = min_reference_coverage
        self.min_frame_coverage = min_frame_coverage
        self.min_score_margin = min_score_margin
        self.min_score_ratio = min_score_ratio
        self.ransac_threshold = ransac_threshold
        self.max_frame_width = max_frame_width
        self.references = self._load_references(reference_dir)

    def _load_references(self, reference_dir: Path) -> list[Reference]:
        references: list[Reference] = []
        missing: list[str] = []

        for filename, label in REFERENCE_LABELS.items():
            path = reference_dir / filename
            if not path.is_file():
                missing.append(str(path))
                continue

            image = cv2.imread(str(path), cv2.IMREAD_COLOR)
            if image is None:
                raise RuntimeError(f"无法读取参考图片：{path}")

            gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            keypoints, descriptors = self.sift.detectAndCompute(gray, None)
            if descriptors is None or len(keypoints) < self.min_good_matches:
                raise RuntimeError(f"参考图片特征点太少：{path}")

            references.append(
                Reference(
                    filename=filename,
                    label=label,
                    image=image,
                    gray=gray,
                    keypoints=keypoints,
                    descriptors=descriptors,
                )
            )

        if missing:
            raise FileNotFoundError("缺少参考图片：\n  " + "\n  ".join(missing))
        return references

    def _resize_frame(self, frame: np.ndarray) -> tuple[np.ndarray, float]:
        height, width = frame.shape[:2]
        if self.max_frame_width <= 0 or width <= self.max_frame_width:
            return frame, 1.0
        scale = self.max_frame_width / float(width)
        resized = cv2.resize(
            frame,
            (self.max_frame_width, int(round(height * scale))),
            interpolation=cv2.INTER_AREA,
        )
        return resized, scale

    def detect(
        self,
        frame: np.ndarray,
        preferred_filename: Optional[str] = None,
    ) -> tuple[Optional[Detection], list[Detection], np.ndarray]:
        """Detect a reference image.

        Once a target has been confirmed, ``preferred_filename`` enables a
        more tolerant re-acquisition threshold for that target only.  Other
        classes still use the strict acquisition thresholds.
        """
        working_frame, scale = self._resize_frame(frame)
        gray = cv2.cvtColor(working_frame, cv2.COLOR_BGR2GRAY)
        frame_keypoints, frame_descriptors = self.sift.detectAndCompute(gray, None)

        if frame_descriptors is None or len(frame_keypoints) < 6:
            return None, [], working_frame

        candidates: list[Detection] = []
        for reference in self.references:
            tracking_target = reference.filename == preferred_filename
            # Partial views contain fewer distinctive descriptors.  The more
            # permissive ratio is guarded below by RANSAC and spatial support.
            ratio_test = max(self.ratio_test, 0.82) if tracking_target else self.ratio_test
            min_good_matches = max(6, self.min_good_matches - 4) if tracking_target else self.min_good_matches
            min_inliers = max(6, self.min_inliers - 4) if tracking_target else self.min_inliers
            min_inlier_ratio = min(self.min_inlier_ratio, 0.30) if tracking_target else self.min_inlier_ratio
            min_reference_coverage = (
                min(self.min_reference_coverage, 0.0005)
                if tracking_target
                else self.min_reference_coverage
            )
            min_frame_coverage = (
                min(self.min_frame_coverage, 0.0002)
                if tracking_target
                else self.min_frame_coverage
            )

            pairs = self.matcher.knnMatch(reference.descriptors, frame_descriptors, k=2)
            good = [
                first
                for pair in pairs
                if len(pair) == 2
                for first, second in [pair]
                if first.distance < ratio_test * second.distance
            ]
            if len(good) < min_good_matches:
                continue

            source_points = np.float32(
                [reference.keypoints[m.queryIdx].pt for m in good]
            ).reshape(-1, 1, 2)
            destination_points = np.float32(
                [frame_keypoints[m.trainIdx].pt for m in good]
            ).reshape(-1, 1, 2)

            homography, mask = cv2.findHomography(
                source_points,
                destination_points,
                cv2.RANSAC,
                self.ransac_threshold,
            )
            if homography is None or mask is None:
                continue

            inliers = int(mask.ravel().sum())
            inlier_ratio = inliers / float(len(good))
            normal_match = inliers >= min_inliers and inlier_ratio >= min_inlier_ratio
            # Allow initial recognition from a narrow visible strip.  A small
            # set needs a high inlier ratio; a larger set can tolerate repeated
            # textures lowering that ratio.
            strong_partial_match = tracking_target and (
                (inliers >= 8 and inlier_ratio >= 0.40)
                or (inliers >= 15 and inlier_ratio >= 0.18)
            )
            if not normal_match and not strong_partial_match:
                continue

            inlier_mask = mask.ravel().astype(bool)
            reference_coverage = self._point_coverage(
                source_points.reshape(-1, 2)[inlier_mask],
                reference.gray.shape,
            )
            frame_coverage = self._point_coverage(
                destination_points.reshape(-1, 2)[inlier_mask],
                working_frame.shape,
            )
            if strong_partial_match:
                min_reference_coverage = min(min_reference_coverage, 0.0005)
                min_frame_coverage = min(min_frame_coverage, 0.0002)
            if reference_coverage < min_reference_coverage or frame_coverage < min_frame_coverage:
                continue

            polygon = self._project_reference(reference, homography, working_frame.shape)
            # With only a narrow part visible, extrapolating all four corners
            # can be unstable even though the local inliers are correct.  A
            # locked target may therefore be re-acquired from locally
            # consistent inliers without requiring a full-image polygon.
            if polygon is None and not strong_partial_match:
                continue
            # Inliers dominate the score; a small contribution from all good
            # matches helps distinguish two otherwise similar candidates.
            score = float(inliers) + 0.15 * len(good) + 2.0 * inlier_ratio
            candidates.append(
                Detection(
                    reference=reference,
                    good_matches=len(good),
                    inliers=inliers,
                    inlier_ratio=inlier_ratio,
                    reference_coverage=reference_coverage,
                    frame_coverage=frame_coverage,
                    score=score,
                    polygon=polygon,
                )
            )

        candidates.sort(key=lambda item: item.score, reverse=True)
        if not candidates:
            return None, candidates, working_frame

        best = candidates[0]
        if len(candidates) > 1:
            margin = best.score - candidates[1].score
            score_ratio = best.score / max(candidates[1].score, 1e-6)
            if margin < self.min_score_margin or score_ratio < self.min_score_ratio:
                return None, candidates, working_frame

        # polygon is expressed in resized-frame coordinates, so no scale
        # conversion is needed for the returned display frame.
        _ = scale
        return best, candidates, working_frame

    @staticmethod
    def _point_coverage(points: np.ndarray, image_shape: tuple) -> float:
        """Return the fraction of an image covered by the points' convex hull."""
        if len(points) < 3:
            return 0.0
        hull = cv2.convexHull(np.float32(points).reshape(-1, 1, 2))
        hull_area = abs(float(cv2.contourArea(hull)))
        height, width = image_shape[:2]
        return hull_area / float(max(1, width * height))

    @staticmethod
    def _project_reference(
        reference: Reference,
        homography: np.ndarray,
        frame_shape: tuple,
    ) -> Optional[np.ndarray]:
        height, width = reference.gray.shape
        corners = np.float32(
            [[0, 0], [width - 1, 0], [width - 1, height - 1], [0, height - 1]]
        ).reshape(-1, 1, 2)
        try:
            polygon = cv2.perspectiveTransform(corners, homography)
        except cv2.error:
            return None

        if not np.isfinite(polygon).all():
            return None

        # Reject wildly unstable homographies while allowing a target to be
        # partly outside the image boundary.
        frame_height, frame_width = frame_shape[:2]
        limit = 8.0 * max(frame_width, frame_height)
        if np.max(np.abs(polygon)) > limit:
            return None

        contour = np.float32(polygon).reshape(-1, 2)
        if not cv2.isContourConvex(contour):
            return None
        projected_area = abs(float(cv2.contourArea(contour)))
        frame_area = float(frame_width * frame_height)
        if projected_area < 0.0005 * frame_area or projected_area > 25.0 * frame_area:
            return None
        return polygon


class TemporalVoter:
    def __init__(self, window: int, required_votes: int) -> None:
        if required_votes > window:
            raise ValueError("required_votes 不能大于 window")
        self.history: Deque[Optional[str]] = deque(maxlen=window)
        self.required_votes = required_votes

    def update(
        self,
        detection: Optional[Detection],
        skip_empty_frame: bool = False,
    ) -> Optional[str]:
        _ = skip_empty_frame
        current_filename = detection.reference.filename if detection else None
        self.history.append(current_filename)

        # Historical frames may confirm the CURRENT frame, but can never keep
        # an old class alive after it has disappeared from the current frame.
        if current_filename is None:
            return None
        votes = sum(item == current_filename for item in self.history)
        return current_filename if votes >= self.required_votes else None

    def current(self) -> Optional[str]:
        counts = Counter(item for item in self.history if item is not None)
        if not counts:
            return None
        filename, votes = counts.most_common(1)[0]
        return filename if votes >= self.required_votes else None

    def clear(self) -> None:
        self.history.clear()


class StableTargetTracker:
    """Confirm the current frame without carrying stale classes forward."""

    def __init__(self, window: int, required_votes: int, hold_seconds: float) -> None:
        self.voter = TemporalVoter(window, required_votes)
        self.hold_seconds = hold_seconds
        self.locked_filename: Optional[str] = None
        self.last_seen_time = 0.0

    def update(
        self,
        detection: Optional[Detection],
        blurry: bool,
        now: float,
    ) -> Optional[str]:
        _ = (blurry, now, self.hold_seconds)
        voted = self.voter.update(detection)
        detected_filename = detection.reference.filename if detection else None
        if detected_filename is None:
            self.locked_filename = None
            self.last_seen_time = 0.0
            return None
        self.locked_filename = voted
        return voted

    def clear(self) -> None:
        """Discard all evidence from the previous recognition trigger."""
        self.voter.clear()
        self.locked_filename = None
        self.last_seen_time = 0.0


def sharpness_score(frame: np.ndarray) -> float:
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    return float(cv2.Laplacian(gray, cv2.CV_64F).var())


def draw_detection(
    frame: np.ndarray,
    detection: Optional[Detection],
    stable_filename: Optional[str],
    held: bool = False,
    sharpness: Optional[float] = None,
) -> np.ndarray:
    output = frame.copy()
    if detection and detection.polygon is not None:
        polygon = np.int32(np.round(detection.polygon))
        cv2.polylines(output, [polygon], True, (0, 255, 0), 3, cv2.LINE_AA)

    if stable_filename:
        label = REFERENCE_LABELS[stable_filename]
        state = "HOLD" if held else "LIVE"
        text = f"Detected: {label} ({stable_filename}) [{state}]"
        color = (0, 255, 0)
    else:
        text = "Detected: unknown"
        color = (0, 180, 255)
    cv2.putText(output, text, (15, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.75, color, 2)
    if sharpness is not None:
        cv2.putText(
            output,
            f"Sharpness: {sharpness:.1f}",
            (15, 67),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (255, 255, 255),
            2,
        )
    return output


def print_detection(detection: Detection) -> None:
    print_category(detection.reference.label)


def print_category(category: str) -> None:
    timestamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    print(f"[{timestamp}] {category}", flush=True)


def run_image_mode(detector: KnownImageDetector, image_path: Path, display: bool) -> int:
    frame = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
    if frame is None:
        print(f"错误：无法读取测试图片 {image_path}", file=sys.stderr)
        return 2

    detection, candidates, display_frame = detector.detect(frame)
    if detection is None:
        print_category("unknown")
        return_code = 1
    else:
        print_detection(detection)
        return_code = 0

    if display:
        output = draw_detection(
            display_frame,
            detection,
            detection.reference.filename if detection else None,
        )
        cv2.imshow("D435i known image detector", output)
        cv2.waitKey(0)
        cv2.destroyAllWindows()
    return return_code


def import_realsense():
    try:
        import pyrealsense2 as rs
    except ImportError as exc:
        raise RuntimeError(
            "没有安装 pyrealsense2。请先安装 Intel RealSense SDK 的 Python 绑定。"
        ) from exc
    return rs


def list_devices() -> int:
    rs = import_realsense()
    devices = rs.context().query_devices()
    if len(devices) == 0:
        print("没有发现 RealSense 设备。")
        return 1
    for index, device in enumerate(devices):
        name = device.get_info(rs.camera_info.name)
        serial = device.get_info(rs.camera_info.serial_number)
        print(f"[{index}] {name}, 序列号：{serial}")
    return 0


def configure_motion_exposure(device, rs, args: argparse.Namespace) -> None:
    """Use a short color exposure to reduce motion blur when supported."""
    try:
        sensor = device.first_color_sensor()
    except RuntimeError:
        return

    try:
        if args.exposure_us > 0:
            if sensor.supports(rs.option.enable_auto_exposure):
                sensor.set_option(rs.option.enable_auto_exposure, 0.0)
            if args.gain >= 0 and sensor.supports(rs.option.gain):
                gain_range = sensor.get_option_range(rs.option.gain)
                gain = min(max(float(args.gain), gain_range.min), gain_range.max)
                sensor.set_option(rs.option.gain, gain)
            if sensor.supports(rs.option.exposure):
                exposure_range = sensor.get_option_range(rs.option.exposure)
                exposure_units = float(args.exposure_us) / D435_COLOR_EXPOSURE_UNIT_US
                exposure_units = min(
                    max(exposure_units, exposure_range.min),
                    exposure_range.max,
                )
                sensor.set_option(rs.option.exposure, exposure_units)
            return

        if args.max_exposure_us <= 0:
            return

        if sensor.supports(rs.option.enable_auto_exposure):
            sensor.set_option(rs.option.enable_auto_exposure, 1.0)

        limit_option = getattr(rs.option, "auto_exposure_limit", None)
        toggle_option = getattr(rs.option, "auto_exposure_limit_toggle", None)
        if limit_option is None or not sensor.supports(limit_option):
            return

        if toggle_option is not None and sensor.supports(toggle_option):
            sensor.set_option(toggle_option, 1.0)
        limit_range = sensor.get_option_range(limit_option)
        limit = min(max(float(args.max_exposure_us), limit_range.min), limit_range.max)
        sensor.set_option(limit_option, limit)
    except RuntimeError:
        # Exposure optimization is useful but must never prevent detection.
        pass


def run_camera_mode(detector: KnownImageDetector, args: argparse.Namespace) -> int:
    rs = import_realsense()
    pipeline = rs.pipeline()
    config = rs.config()
    if args.serial:
        config.enable_device(args.serial)
    config.enable_stream(
        rs.stream.color,
        args.width,
        args.height,
        rs.format.bgr8,
        args.fps,
    )

    try:
        profile = pipeline.start(config)
    except RuntimeError as exc:
        print(f"无法启动 RealSense：{exc}", file=sys.stderr)
        print("可运行 --list-devices 检查设备。", file=sys.stderr)
        return 2

    device = profile.get_device()
    configure_motion_exposure(device, rs, args)

    tracker = StableTargetTracker(
        args.vote_window,
        args.required_votes,
        args.hold_seconds,
    )
    try:
        # Let auto exposure settle before making decisions.
        for _ in range(args.warmup_frames):
            pipeline.wait_for_frames(timeout_ms=5000)

        while True:
            frames = pipeline.wait_for_frames(timeout_ms=5000)
            color_frame = frames.get_color_frame()
            if not color_frame:
                continue

            frame = np.asanyarray(color_frame.get_data())
            # Always use strict current-frame detection.  Reusing a previous
            # class as a preferred target could keep that class alive after it
            # has physically left the camera view.
            detection, candidates, display_frame = detector.detect(frame)
            _ = candidates

            now = time.monotonic()
            sharpness = sharpness_score(display_frame) if args.display else None
            stable = tracker.update(detection, False, now)
            held = stable is not None and (
                detection is None or detection.reference.filename != stable
            )

            current_output = REFERENCE_LABELS[stable] if stable else "unknown"
            print_category(current_output)

            if args.display:
                output = draw_detection(
                    display_frame,
                    detection,
                    stable,
                    held=held,
                    sharpness=sharpness,
                )
                cv2.imshow("D435i known image detector", output)
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27):
                    break

    except KeyboardInterrupt:
        pass
    except RuntimeError as exc:
        print(f"相机取流失败：{exc}", file=sys.stderr)
        return 2
    finally:
        pipeline.stop()
        if args.display:
            cv2.destroyAllWindows()

    return 0


def build_argument_parser() -> argparse.ArgumentParser:
    script_dir = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(
        description="使用 D435i 识别 house/plane/car/ship 四张指定图片。"
    )
    parser.add_argument(
        "--reference-dir",
        type=Path,
        default=script_dir,
        help="四张参考图片所在目录（默认：程序所在目录）",
    )
    parser.add_argument("--image", type=Path, help="不用相机，检测一张本地测试图片")
    parser.add_argument("--list-devices", action="store_true", help="列出 RealSense 设备")
    parser.add_argument("--serial", help="指定 RealSense 相机序列号")
    parser.add_argument("--width", type=int, default=1280, help="彩色流宽度")
    parser.add_argument("--height", type=int, default=720, help="彩色流高度")
    parser.add_argument("--fps", type=int, default=30, help="彩色流帧率")
    parser.add_argument("--display", action="store_true", help="显示检测画面和目标轮廓")
    parser.add_argument("--warmup-frames", type=int, default=20, help="自动曝光预热帧数")
    parser.add_argument("--vote-window", type=int, default=5, help="多帧确认窗口")
    parser.add_argument("--required-votes", type=int, default=3, help="确认当前类别所需票数")
    parser.add_argument(
        "--hold-seconds",
        type=float,
        default=0.0,
        help=argparse.SUPPRESS,
    )
    parser.add_argument(
        "--blur-threshold",
        type=float,
        default=45.0,
        help=argparse.SUPPRESS,
    )
    parser.add_argument(
        "--max-exposure-us",
        type=float,
        default=8000.0,
        help="自动曝光时间上限，减小飞行拖影；0表示不限制",
    )
    parser.add_argument(
        "--exposure-us",
        type=float,
        default=0.0,
        help="手动曝光时间；大于0时覆盖自动曝光上限设置",
    )
    parser.add_argument(
        "--gain",
        type=float,
        default=32.0,
        help="手动曝光时使用的彩色传感器增益；负数表示保持当前值",
    )
    parser.add_argument("--ratio-test", type=float, default=0.72, help="SIFT匹配比例阈值")
    parser.add_argument("--min-good-matches", type=int, default=15, help="最少初始匹配点")
    parser.add_argument("--min-inliers", type=int, default=15, help="最少RANSAC内点")
    parser.add_argument("--min-inlier-ratio", type=float, default=0.50, help="最小内点比例")
    parser.add_argument("--min-score-margin", type=float, default=5.0, help="最佳和次佳最小分差")
    parser.add_argument("--min-score-ratio", type=float, default=1.50, help="最佳和次佳最小得分比")
    return parser


def main() -> int:
    parser = build_argument_parser()
    args = parser.parse_args()

    if args.vote_window < 1 or args.required_votes < 1:
        parser.error("投票窗口和所需票数必须大于0")
    if args.required_votes > args.vote_window:
        parser.error("--required-votes 不能大于 --vote-window")
    if args.hold_seconds < 0 or args.blur_threshold < 0:
        parser.error("保持时间和模糊阈值不能为负数")

    if args.list_devices:
        try:
            return list_devices()
        except RuntimeError as exc:
            print(f"错误：{exc}", file=sys.stderr)
            return 2

    try:
        detector = KnownImageDetector(
            reference_dir=args.reference_dir.resolve(),
            ratio_test=args.ratio_test,
            min_good_matches=args.min_good_matches,
            min_inliers=args.min_inliers,
            min_inlier_ratio=args.min_inlier_ratio,
            min_score_margin=args.min_score_margin,
            min_score_ratio=args.min_score_ratio,
        )
    except (FileNotFoundError, RuntimeError, ValueError) as exc:
        print(f"初始化失败：{exc}", file=sys.stderr)
        return 2

    if args.image:
        return run_image_mode(detector, args.image, args.display)
    return run_camera_mode(detector, args)


if __name__ == "__main__":
    raise SystemExit(main())
