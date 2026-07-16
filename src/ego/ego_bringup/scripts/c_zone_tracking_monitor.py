#!/usr/bin/env python3

import math
import threading

import numpy as np
import rospy
import sensor_msgs.point_cloud2 as point_cloud2
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from mavros_msgs.msg import PositionTarget
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from traj_utils.msg import Bspline


class BsplineTrajectory:
    def __init__(self, msg):
        self.order = int(msg.order)
        self.traj_id = int(msg.traj_id)
        self.start_time = msg.start_time
        self.knots = np.asarray(msg.knots, dtype=np.float64)
        self.points = np.asarray(
            [[point.x, point.y, point.z] for point in msg.pos_pts],
            dtype=np.float64,
        )

        expected_knots = len(self.points) + self.order + 1
        if self.order < 1 or len(self.knots) != expected_knots:
            raise ValueError(
                "invalid B-spline dimensions: order=%d points=%d knots=%d expected=%d"
                % (self.order, len(self.points), len(self.knots), expected_knots)
            )
        if not np.all(np.isfinite(self.knots)) or not np.all(np.isfinite(self.points)):
            raise ValueError("B-spline contains non-finite values")

        self.u_start = float(self.knots[self.order])
        self.u_end = float(self.knots[len(self.knots) - self.order - 1])
        self.duration = self.u_end - self.u_start
        if self.duration <= 0.0:
            raise ValueError("B-spline duration must be positive")

    def evaluate(self, time_from_start):
        u = min(max(float(time_from_start) + self.u_start, self.u_start), self.u_end)
        k = self.order
        while k + 1 < len(self.knots) and self.knots[k + 1] < u:
            k += 1
        k = min(k, len(self.points) - 1)

        first = k - self.order
        values = [self.points[first + index].copy() for index in range(self.order + 1)]
        for level in range(1, self.order + 1):
            for index in range(self.order, level - 1, -1):
                left_index = index + k - self.order
                right_index = index + 1 + k - level
                denominator = self.knots[right_index] - self.knots[left_index]
                alpha = 0.0 if abs(denominator) < 1e-12 else (
                    (u - self.knots[left_index]) / denominator
                )
                values[index] = (1.0 - alpha) * values[index - 1] + alpha * values[index]
        return values[self.order]


class CZoneTrackingMonitor:
    def __init__(self):
        self.ego_odom_topic = rospy.get_param("~ego_odom_topic", "/Odometry")
        self.mavros_odom_topic = rospy.get_param(
            "~mavros_odom_topic", "/mavros/local_position/odom"
        )
        self.setpoint_topic = rospy.get_param(
            "~setpoint_topic", "/mavros/setpoint_raw/local"
        )
        self.bspline_topic = rospy.get_param(
            "~bspline_topic", "/drone_0_planning/bspline"
        )
        self.inflated_cloud_topic = rospy.get_param(
            "~inflated_cloud_topic",
            "/drone_0_ego_planner_node/grid_map/occupancy_inflate",
        )
        self.diagnostics_topic = rospy.get_param(
            "~diagnostics_topic", "/c_zone_tracking_monitor/diagnostics"
        )
        self.output_rate = max(1.0, float(rospy.get_param("~output_rate", 5.0)))
        self.input_timeout = max(0.1, float(rospy.get_param("~input_timeout", 0.5)))
        self.projection_window = max(
            0.5, float(rospy.get_param("~projection_window", 5.0))
        )
        self.projection_step = max(
            0.01, float(rospy.get_param("~projection_step", 0.05))
        )
        self.max_cloud_points = max(
            1000, int(rospy.get_param("~max_cloud_points", 200000))
        )

        self.lock = threading.Lock()
        self.ego_odom = None
        self.ego_odom_time = rospy.Time(0)
        self.mavros_odom = None
        self.mavros_odom_time = rospy.Time(0)
        self.setpoint = None
        self.setpoint_time = rospy.Time(0)
        self.trajectory = None
        self.inflated_points = None
        self.inflated_cloud_time = rospy.Time(0)
        self.inflated_cloud_frame = ""
        self.last_timer_time = rospy.Time(0)

        self.diagnostics_pub = rospy.Publisher(
            self.diagnostics_topic, DiagnosticArray, queue_size=10
        )
        rospy.Subscriber(
            self.ego_odom_topic, Odometry, self.ego_odom_callback, queue_size=1
        )
        rospy.Subscriber(
            self.mavros_odom_topic,
            Odometry,
            self.mavros_odom_callback,
            queue_size=1,
        )
        rospy.Subscriber(
            self.setpoint_topic,
            PositionTarget,
            self.setpoint_callback,
            queue_size=1,
        )
        rospy.Subscriber(
            self.bspline_topic, Bspline, self.bspline_callback, queue_size=1
        )
        rospy.Subscriber(
            self.inflated_cloud_topic,
            PointCloud2,
            self.inflated_cloud_callback,
            queue_size=1,
        )
        rospy.Timer(rospy.Duration(1.0 / self.output_rate), self.timer_callback)

        rospy.logwarn(
            "c_zone_tracking_monitor ready: diagnostics=%s (record-only, no control action)",
            self.diagnostics_topic,
        )

    @staticmethod
    def odom_position(msg):
        position = msg.pose.pose.position
        return np.asarray([position.x, position.y, position.z], dtype=np.float64)

    @staticmethod
    def finite_distance(first, second):
        if first is None or second is None:
            return math.nan
        distance = float(np.linalg.norm(first - second))
        return distance if math.isfinite(distance) else math.nan

    def ego_odom_callback(self, msg):
        with self.lock:
            self.ego_odom = msg
            self.ego_odom_time = rospy.Time.now()

    def mavros_odom_callback(self, msg):
        with self.lock:
            self.mavros_odom = msg
            self.mavros_odom_time = rospy.Time.now()

    def setpoint_callback(self, msg):
        with self.lock:
            self.setpoint = msg
            self.setpoint_time = rospy.Time.now()

    def bspline_callback(self, msg):
        try:
            trajectory = BsplineTrajectory(msg)
        except ValueError as error:
            rospy.logwarn_throttle(1.0, "tracking monitor rejected B-spline: %s", error)
            return
        with self.lock:
            self.trajectory = trajectory

    def inflated_cloud_callback(self, msg):
        try:
            points = np.asarray(
                list(point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)),
                dtype=np.float32,
            )
        except (ValueError, TypeError) as error:
            rospy.logwarn_throttle(1.0, "cannot read inflated occupancy cloud: %s", error)
            return

        if points.size == 0:
            points = np.empty((0, 3), dtype=np.float32)
        else:
            points = points.reshape((-1, 3))
            if len(points) > self.max_cloud_points:
                stride = int(math.ceil(float(len(points)) / self.max_cloud_points))
                points = points[::stride]

        with self.lock:
            self.inflated_points = points
            self.inflated_cloud_time = rospy.Time.now()
            self.inflated_cloud_frame = msg.header.frame_id

    def trajectory_metrics(self, trajectory, actual, now):
        planned_time = min(
            max((now - trajectory.start_time).to_sec(), 0.0), trajectory.duration
        )
        planned_position = trajectory.evaluate(planned_time)

        lower = max(0.0, planned_time - self.projection_window)
        upper = min(trajectory.duration, planned_time + self.projection_window)
        sample_times = np.arange(lower, upper + 0.5 * self.projection_step, self.projection_step)
        if sample_times.size == 0 or sample_times[-1] < upper:
            sample_times = np.append(sample_times, upper)
        sample_positions = np.asarray(
            [trajectory.evaluate(sample_time) for sample_time in sample_times]
        )
        distances_sq = np.sum((sample_positions - actual) ** 2, axis=1)
        nearest_index = int(np.argmin(distances_sq))
        nearest_time = float(sample_times[nearest_index])

        refine_step = self.projection_step / 10.0
        refine_lower = max(lower, nearest_time - self.projection_step)
        refine_upper = min(upper, nearest_time + self.projection_step)
        refine_times = np.arange(refine_lower, refine_upper + 0.5 * refine_step, refine_step)
        refine_positions = np.asarray(
            [trajectory.evaluate(sample_time) for sample_time in refine_times]
        )
        refine_distances_sq = np.sum((refine_positions - actual) ** 2, axis=1)
        refine_index = int(np.argmin(refine_distances_sq))
        nearest_time = float(refine_times[refine_index])
        nearest_position = refine_positions[refine_index]

        phase_error = nearest_time - planned_time
        arc_lower = min(planned_time, nearest_time)
        arc_upper = max(planned_time, nearest_time)
        if arc_upper - arc_lower < 1e-9:
            along_track_error = 0.0
        else:
            arc_step = min(0.02, max(0.005, self.projection_step / 2.0))
            arc_times = np.arange(arc_lower, arc_upper + 0.5 * arc_step, arc_step)
            if arc_times[-1] < arc_upper:
                arc_times = np.append(arc_times, arc_upper)
            arc_positions = np.asarray(
                [trajectory.evaluate(sample_time) for sample_time in arc_times]
            )
            arc_length = float(np.sum(np.linalg.norm(np.diff(arc_positions, axis=0), axis=1)))
            along_track_error = math.copysign(arc_length, phase_error)

        return {
            "planned_time_s": planned_time,
            "nearest_time_s": nearest_time,
            "phase_error_s": phase_error,
            "position_error_m": self.finite_distance(actual, planned_position),
            "cross_track_error_m": self.finite_distance(actual, nearest_position),
            "along_track_error_m": along_track_error,
        }

    @staticmethod
    def value(name, value):
        if isinstance(value, float):
            text = "nan" if not math.isfinite(value) else "%.6f" % value
        else:
            text = str(value)
        return KeyValue(key=name, value=text)

    def timer_callback(self, _event):
        now = rospy.Time.now()
        with self.lock:
            if self.last_timer_time != rospy.Time(0) and now < self.last_timer_time:
                self.ego_odom = None
                self.ego_odom_time = rospy.Time(0)
                self.mavros_odom = None
                self.mavros_odom_time = rospy.Time(0)
                self.setpoint = None
                self.setpoint_time = rospy.Time(0)
                self.trajectory = None
                self.inflated_points = None
                self.inflated_cloud_time = rospy.Time(0)
                self.inflated_cloud_frame = ""
                rospy.logwarn("tracking monitor reset after ROS time moved backwards")
            self.last_timer_time = now

            ego_odom = self.ego_odom
            ego_time = self.ego_odom_time
            mavros_odom = self.mavros_odom
            mavros_time = self.mavros_odom_time
            setpoint = self.setpoint
            setpoint_time = self.setpoint_time
            trajectory = self.trajectory
            inflated_points = self.inflated_points
            cloud_time = self.inflated_cloud_time
            cloud_frame = self.inflated_cloud_frame

        ego_age = (now - ego_time).to_sec() if ego_time != rospy.Time(0) else math.inf
        mavros_age = (
            (now - mavros_time).to_sec() if mavros_time != rospy.Time(0) else math.inf
        )
        setpoint_age = (
            (now - setpoint_time).to_sec() if setpoint_time != rospy.Time(0) else math.inf
        )
        cloud_age = (
            (now - cloud_time).to_sec() if cloud_time != rospy.Time(0) else math.inf
        )

        status = DiagnosticStatus()
        status.name = "c_zone_tracking_monitor/tracking"
        status.hardware_id = "c_zone"

        missing = []
        if ego_odom is None or ego_age > self.input_timeout:
            missing.append("ego odom")
        if mavros_odom is None or mavros_age > self.input_timeout:
            missing.append("mavros odom")
        if trajectory is None:
            missing.append("B-spline")
        if missing:
            status.level = DiagnosticStatus.STALE
            status.message = "waiting for " + ", ".join(missing)
        else:
            status.level = DiagnosticStatus.OK
            status.message = "record-only tracking metrics"

        ego_position = self.odom_position(ego_odom) if ego_odom is not None else None
        mavros_position = (
            self.odom_position(mavros_odom) if mavros_odom is not None else None
        )
        metrics = {
            "planned_time_s": math.nan,
            "nearest_time_s": math.nan,
            "phase_error_s": math.nan,
            "position_error_m": math.nan,
            "cross_track_error_m": math.nan,
            "along_track_error_m": math.nan,
        }
        if ego_position is not None and trajectory is not None:
            metrics = self.trajectory_metrics(trajectory, ego_position, now)

        obstacle_distance = math.nan
        if ego_position is not None and inflated_points is not None and len(inflated_points) > 0:
            obstacle_distance = float(
                np.sqrt(np.min(np.sum((inflated_points - ego_position) ** 2, axis=1)))
            )

        setpoint_position = None
        if setpoint is not None:
            setpoint_position = np.asarray(
                [setpoint.position.x, setpoint.position.y, setpoint.position.z],
                dtype=np.float64,
            )

        ego_speed = math.nan
        if ego_odom is not None:
            velocity = ego_odom.twist.twist.linear
            ego_speed = math.sqrt(velocity.x ** 2 + velocity.y ** 2 + velocity.z ** 2)

        status.values = [
            self.value("traj_id", trajectory.traj_id if trajectory is not None else -1),
            self.value("planned_time_s", metrics["planned_time_s"]),
            self.value("nearest_time_s", metrics["nearest_time_s"]),
            self.value("phase_error_s_positive_ahead", metrics["phase_error_s"]),
            self.value("along_track_error_m_positive_ahead", metrics["along_track_error_m"]),
            self.value("cross_track_error_m", metrics["cross_track_error_m"]),
            self.value("actual_to_planned_position_m", metrics["position_error_m"]),
            self.value("actual_to_inflated_voxel_center_m", obstacle_distance),
            self.value(
                "ego_to_mavros_position_m",
                self.finite_distance(ego_position, mavros_position),
            ),
            self.value(
                "mavros_to_setpoint_position_m",
                self.finite_distance(mavros_position, setpoint_position),
            ),
            self.value("ego_speed_mps", ego_speed),
            self.value("ego_odom_age_s", ego_age),
            self.value("mavros_odom_age_s", mavros_age),
            self.value("setpoint_age_s", setpoint_age),
            self.value("inflated_cloud_age_s", cloud_age),
            self.value("inflated_cloud_frame", cloud_frame),
            self.value("inflated_cloud_points", 0 if inflated_points is None else len(inflated_points)),
            self.value("control_action_enabled", False),
        ]

        output = DiagnosticArray()
        output.header.stamp = now
        output.status = [status]
        self.diagnostics_pub.publish(output)

        if not missing:
            rospy.loginfo_throttle(
                1.0,
                "C tracking: position=%.3fm along=%+.3fm phase=%+.2fs cross=%.3fm obstacle=%s",
                metrics["position_error_m"],
                metrics["along_track_error_m"],
                metrics["phase_error_s"],
                metrics["cross_track_error_m"],
                "nan" if not math.isfinite(obstacle_distance) else "%.3fm" % obstacle_distance,
            )


if __name__ == "__main__":
    rospy.init_node("c_zone_tracking_monitor")
    CZoneTrackingMonitor()
    rospy.spin()
