#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import os
import re
import threading
from datetime import datetime

import rospy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped, TransformStamped
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import CommandBool, SetMode
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Empty, Float64MultiArray, String, UInt64MultiArray
from traj_utils.msg import CourseGoal


def as_bool(value):
    if isinstance(value, str):
        return value.strip().lower() in ("true", "1", "yes", "on")
    return bool(value)


def wrap_pi(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quat(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def finite(*values):
    return all(math.isfinite(value) for value in values)


class CourseMissionManager:
    WAIT_READY = "WAIT_READY"
    TAKEOFF = "TAKEOFF"
    ADAPTER_HANDOVER = "ADAPTER_HANDOVER"
    LOAD_WAYPOINT = "LOAD_WAYPOINT"
    SEND_GOAL = "SEND_GOAL"
    FLYING = "FLYING"
    RUN_ACTION = "RUN_ACTION"
    PAUSE_HOLD = "PAUSE_HOLD"
    SENSOR_FAULT_HOLD = "SENSOR_FAULT_HOLD"
    LAND = "LAND"
    FAILED = "FAILED"
    ABORT = "ABORT"
    DONE = "DONE"

    def __init__(self):
        self.loop_rate = float(rospy.get_param("~loop_rate", 30.0))
        self.mission_enabled = as_bool(rospy.get_param("~mission_enabled", False))
        self.control_approved = as_bool(rospy.get_param("~control_approved", False))
        self.expected_map_id = str(rospy.get_param("~map_id", "")).strip()
        self.expected_map_sha = str(rospy.get_param("~pcd_sha256", "")).strip().lower()
        self.map_frame = str(rospy.get_param("~frame_id", "map")).strip()
        self.local_frame = str(rospy.get_param("~local_frame", "camera_init")).strip()
        raw_waypoints = rospy.get_param("~waypoints", [])

        self.mavros_odom_topic = rospy.get_param(
            "~mavros_odom_topic", "/mavros/local_position/odom")
        self.ego_odom_topic = rospy.get_param("~ego_odom_topic", "/Odometry")
        self.cloud_topic = rospy.get_param("~cloud_topic", "/cloud_registered")
        self.goal_topic = rospy.get_param("~goal_topic", "/course_mission/goal")
        self.setpoint_topic = rospy.get_param(
            "~setpoint_topic", "/mavros/setpoint_raw/local")
        self.accepted_transform_topic = rospy.get_param(
            "~accepted_transform_topic", "/global_localization/accepted_transform")
        self.global_pose_topic = rospy.get_param(
            "~global_pose_topic", "/global_localization/global_pose")
        self.global_status_topic = rospy.get_param(
            "~global_status_topic", "/global_localization/status")
        self.adapter_enabled_param = rospy.get_param(
            "~adapter_enabled_param", "/position_cmd_adapter/enabled")
        self.force_hold_topic = rospy.get_param(
            "~force_hold_topic", "/position_cmd_adapter/force_hold")
        self.ego_stop_topic = rospy.get_param(
            "~ego_stop_topic", "/drone_0_planning/stop")
        self.height_corridor_topic = rospy.get_param(
            "~height_corridor_topic", "/course_mission/flight_height_corridor")
        self.height_corridor_ack_topic = rospy.get_param(
            "~height_corridor_ack_topic",
            "/course_mission/flight_height_corridor_applied")
        self.goal_trajectory_ack_topic = rospy.get_param(
            "~goal_trajectory_ack_topic", "/course_mission/goal_trajectory_ack")
        self.adapter_executing_goal_topic = rospy.get_param(
            "~adapter_executing_goal_topic",
            "/position_cmd_adapter/executing_goal")
        self.recognition_trigger_topic = rospy.get_param(
            "~recognition_trigger_topic", "/course_mission/recognition_trigger")
        self.recognition_result_topic = rospy.get_param(
            "~recognition_result_topic", "/course_mission/recognition_result")
        self.recognition_summary_dir = os.path.expanduser(str(rospy.get_param(
            "~recognition_summary_dir", "~/ego_ws_liuxin/flight_logs")))

        self.takeoff_delay = float(rospy.get_param("~takeoff_delay", 5.0))
        self.takeoff_timeout = float(rospy.get_param("~takeoff_timeout", 20.0))
        self.takeoff_z = float(rospy.get_param("~takeoff_z", 1.35))
        self.altitude_tol = float(rospy.get_param("~altitude_tol", 0.05))
        self.takeoff_settle_time = float(rospy.get_param("~takeoff_settle_time", 0.5))
        self.takeoff_vertical_speed_max = float(
            rospy.get_param("~takeoff_vertical_speed_max", 0.15))
        self.initial_z_abs_limit = float(rospy.get_param("~initial_z_abs_limit", 0.15))
        self.flight_z_min = float(rospy.get_param("~flight_z_min", 0.8))
        self.flight_z_max = float(rospy.get_param("~flight_z_max", 1.8))
        self.handover_z_margin = float(rospy.get_param("~handover_z_margin", 0.10))
        self.adapter_handover_time = float(
            rospy.get_param("~adapter_handover_time", 0.5))
        self.adapter_handover_timeout = float(
            rospy.get_param("~adapter_handover_timeout", 2.0))
        self.goal_prestream_time = float(rospy.get_param("~goal_prestream_time", 0.8))
        self.goal_activation_timeout = float(
            rospy.get_param("~goal_activation_timeout", 5.0))
        self.goal_publish_rate = float(rospy.get_param("~goal_publish_rate", 5.0))
        self.setpoint_timeout = float(rospy.get_param("~setpoint_timeout", 0.5))
        self.land_timeout = float(rospy.get_param("~land_timeout", 60.0))

        self.odom_timeout = float(rospy.get_param("~odom_timeout", 0.5))
        self.cloud_timeout = float(rospy.get_param("~cloud_timeout", 1.0))
        self.velocity_timeout = float(rospy.get_param("~velocity_timeout", 0.3))
        self.velocity_fault_hold_delay = float(
            rospy.get_param("~velocity_fault_hold_delay", 0.5))
        self.navigation_sensor_fault_hold_delay = float(
            rospy.get_param("~navigation_sensor_fault_hold_delay", 0.3))
        self.require_cloud = as_bool(rospy.get_param("~require_cloud", True))
        self.frame_error_limit = float(rospy.get_param("~frame_error_limit", 1.0))
        self.frame_yaw_error_limit = math.radians(
            float(rospy.get_param("~frame_yaw_error_limit_deg", 8.0)))

        self.global_status_timeout = float(
            rospy.get_param("~global_status_timeout", 1.5))
        self.global_pose_timeout = float(rospy.get_param("~global_pose_timeout", 0.5))
        self.global_transform_timeout = float(
            rospy.get_param("~global_transform_timeout", 5.0))
        self.local_only_transform_max_age = float(
            rospy.get_param("~local_only_transform_max_age", 30.0))
        self.global_fault_hold_delay = float(
            rospy.get_param("~global_fault_hold_delay", 1.0))
        self.global_recovery_settle = float(
            rospy.get_param("~global_recovery_settle", 1.0))
        self.pause_timeout = float(rospy.get_param("~pause_timeout", 30.0))
        self.goal_refresh_distance = float(
            rospy.get_param("~goal_refresh_distance", 0.05))
        self.goal_refresh_yaw = math.radians(
            float(rospy.get_param("~goal_refresh_yaw_deg", 2.0)))
        self.goal_refresh_min_interval = float(
            rospy.get_param("~goal_refresh_min_interval", 1.0))
        self.goal_refresh_jump_limit = float(
            rospy.get_param("~goal_refresh_jump_limit", 0.20))
        self.planning_map_size_x = float(
            rospy.get_param("~planning_map_size_x", 30.0))
        self.planning_map_size_y = float(
            rospy.get_param("~planning_map_size_y", 30.0))
        self.planning_boundary_margin = float(
            rospy.get_param("~planning_boundary_margin", 2.0))
        self.height_corridor_margin = float(
            rospy.get_param("~height_corridor_margin", 0.15))
        self.height_corridor_ack_timeout = float(
            rospy.get_param("~height_corridor_ack_timeout", 1.0))
        self.stop_horizontal_speed_max = float(
            rospy.get_param("~stop_horizontal_speed_max", 0.10))
        self.stop_vertical_speed_max = float(
            rospy.get_param("~stop_vertical_speed_max", 0.05))
        self.pass_through_speed = float(
            rospy.get_param("~pass_through_speed", 0.12))
        self.pass_through_lateral_tolerance = float(
            rospy.get_param("~pass_through_lateral_tolerance", 0.08))
        self.planning_max_vel = float(
            rospy.get_param("~planning_max_vel", 0.30))
        if (
                not finite(
                    self.height_corridor_margin,
                    self.height_corridor_ack_timeout,
                    self.goal_activation_timeout,
                    self.stop_horizontal_speed_max,
                    self.stop_vertical_speed_max,
                    self.pass_through_speed,
                    self.pass_through_lateral_tolerance,
                    self.planning_max_vel,
                )
                or self.height_corridor_margin <= 0.0
                or self.height_corridor_ack_timeout <= 0.0
                or self.goal_activation_timeout <= self.goal_prestream_time
                or self.stop_horizontal_speed_max <= 0.0
                or self.stop_vertical_speed_max <= 0.0
                or self.pass_through_speed <= 0.0
                or self.pass_through_lateral_tolerance <= 0.0
                or self.planning_max_vel <= 0.0):
            raise rospy.ROSInitException(
                "invalid height corridor or stop speed configuration")
        self.waypoints = self.validate_waypoints(raw_waypoints)
        self.validate_planning_bounds_config()

        self.state = self.WAIT_READY
        self.state_enter_time = rospy.Time.now()
        self.last_log_state = None
        self.failure_reason = ""
        self.ego_stop_sent = False
        self.pending_async_fault = ""
        self.global_lock = threading.RLock()

        self.mavros_state = State()
        self.mavros_odom = None
        self.ego_odom = None
        self.global_pose = None
        self.last_mavros_odom_time = rospy.Time(0)
        self.last_ego_odom_time = rospy.Time(0)
        self.last_cloud_time = rospy.Time(0)
        self.last_global_pose_time = rospy.Time(0)
        self.last_global_status_time = rospy.Time(0)
        self.last_valid_velocity_stamp = rospy.Time(0)
        self.ego_velocity_valid = False
        self.velocity_invalid_since = rospy.Time(0)
        self.navigation_sensor_invalid_since = {}
        self.last_valid_mavros_hold_pose = None
        self.sensor_fault_direct_hold = False

        self.global_status = {}
        self.global_epoch = None
        self.global_epoch_start_stamp = rospy.Time(0)
        self.accepted_transform = None
        self.accepted_transform_stamp = rospy.Time(0)
        self.accepted_transform_receive_time = rospy.Time(0)
        self.accepted_transform_epoch = None
        self.pending_accepted_transforms = {}
        self.pending_accepted_statuses = {}

        self.adapter_fault = False
        self.adapter_active = False
        self.adapter_holding = True
        self.last_setpoint_time = rospy.Time(0)
        self.last_mode_request = rospy.Time(0)
        self.last_arm_request = rospy.Time(0)
        self.last_land_mode_request = rospy.Time(0)
        self.last_goal_publish_time = rospy.Time(0)
        self.goal_prestream_start_time = rospy.Time(0)

        self.takeoff_target = None
        self.hold_pose = None
        self.takeoff_ready_since = rospy.Time(0)
        self.waypoint_index = -1
        self.current_waypoint = None
        self.local_goal = None
        self.local_goal_yaw = 0.0
        self.goal_transform_stamp = rospy.Time(0)
        self.last_goal_refresh_time = rospy.Time(0)
        self.waypoint_start_time = rospy.Time(0)
        self.waypoint_start_index = -1
        self.goal_reached_since = rospy.Time(0)
        self.global_invalid_since = rospy.Time(0)
        self.global_recovered_since = rospy.Time(0)
        self.active_height_corridor = (self.flight_z_min, self.flight_z_max)
        self.height_corridor_generation = 0
        self.pending_height_corridor_generation = 0
        self.height_corridor_publish_time = rospy.Time(0)
        self.height_corridor_ack_generation = 0
        self.height_corridor_ack_bounds = None
        self.goal_trajectory_ids = {}
        self.adapter_executing_goal = (0, 0, 0)
        self.goal_sequence = 0
        self.pending_goal_id = 0
        self.current_terminal_velocity = (0.0, 0.0, 0.0)
        self.lookahead_goal = None
        self.lookahead_terminal_velocity = (0.0, 0.0, 0.0)
        self.lookahead_stop_at_goal = True
        self.pass_through_center = None
        self.pass_through_direction = None
        self.pass_through_approach_seen = False
        self.hot_switch_pending = False

        self.action_hold_pose = None
        self.action_yaw_ready_since = rospy.Time(0)
        self.recognition_trigger_time = rospy.Time(0)
        self.last_recognition_time = rospy.Time(0)
        self.last_recognition_result = ""
        self.last_recognition_wall_time = ""
        self.recognition_results = []
        self.recognition_actions_started = 0
        self.recognition_summary_printed = False
        session_stamp = datetime.now().astimezone().strftime("%Y%m%d_%H%M%S")
        self.recognition_summary_path = os.path.join(
            self.recognition_summary_dir,
            "b_zone_recognition_%s.txt" % session_stamp,
        )

        self.setpoint_pub = rospy.Publisher(
            self.setpoint_topic, PositionTarget, queue_size=20)
        self.goal_pub = rospy.Publisher(
            self.goal_topic, CourseGoal, queue_size=1, latch=True)
        self.force_hold_pub = rospy.Publisher(
            self.force_hold_topic, Bool, queue_size=1, latch=True)
        self.ego_stop_pub = rospy.Publisher(self.ego_stop_topic, Empty, queue_size=1)
        self.height_corridor_pub = rospy.Publisher(
            self.height_corridor_topic, Float64MultiArray, queue_size=1, latch=True)
        self.recognition_trigger_pub = rospy.Publisher(
            self.recognition_trigger_topic, String, queue_size=1)
        self.state_pub = rospy.Publisher("~state", String, queue_size=1, latch=True)
        self.waypoint_pub = rospy.Publisher(
            "~current_waypoint", String, queue_size=1, latch=True)
        self.done_pub = rospy.Publisher("~done", Bool, queue_size=1, latch=True)
        self.failed_pub = rospy.Publisher("~failed", Bool, queue_size=1, latch=True)

        rospy.Subscriber("/mavros/state", State, self.state_cb, queue_size=10)
        rospy.Subscriber(
            self.mavros_odom_topic, Odometry, self.mavros_odom_cb, queue_size=20)
        rospy.Subscriber(self.ego_odom_topic, Odometry, self.ego_odom_cb, queue_size=20)
        rospy.Subscriber(self.cloud_topic, PointCloud2, self.cloud_cb, queue_size=2)
        rospy.Subscriber(
            self.setpoint_topic, PositionTarget, self.setpoint_cb, queue_size=30)
        rospy.Subscriber(
            self.accepted_transform_topic, TransformStamped,
            self.accepted_transform_cb, queue_size=5)
        rospy.Subscriber(
            self.global_pose_topic, PoseStamped, self.global_pose_cb, queue_size=20)
        rospy.Subscriber(
            self.global_status_topic, DiagnosticArray, self.global_status_cb, queue_size=10)
        rospy.Subscriber(
            self.recognition_result_topic, String, self.recognition_result_cb, queue_size=10)
        rospy.Subscriber(
            self.height_corridor_ack_topic, Float64MultiArray,
            self.height_corridor_ack_cb, queue_size=5)
        rospy.Subscriber(
            self.goal_trajectory_ack_topic, UInt64MultiArray,
            self.goal_trajectory_ack_cb, queue_size=10)
        rospy.Subscriber(
            self.adapter_executing_goal_topic, UInt64MultiArray,
            self.adapter_executing_goal_cb, queue_size=10)
        rospy.Subscriber(
            "/position_cmd_adapter/fault", Bool, self.adapter_fault_cb, queue_size=1)
        rospy.Subscriber(
            "/position_cmd_adapter/active", Bool, self.adapter_active_cb, queue_size=1)
        rospy.Subscriber(
            "/position_cmd_adapter/holding", Bool, self.adapter_holding_cb, queue_size=1)

        rospy.set_param(self.adapter_enabled_param, False)
        self.force_hold_pub.publish(Bool(data=False))
        rospy.on_shutdown(self.on_shutdown)
        self.publish_status(done=False, failed=False)

        rospy.logwarn("course_mission_manager waiting for MAVROS services")
        rospy.wait_for_service("/mavros/cmd/arming")
        rospy.wait_for_service("/mavros/set_mode")
        self.arming_client = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
        self.set_mode_client = rospy.ServiceProxy("/mavros/set_mode", SetMode)
        rospy.logwarn(
            "course_mission_manager ready: map=%s waypoints=%d",
            self.expected_map_id,
            len(self.waypoints),
        )

    def validate_waypoints(self, raw_waypoints):
        if not self.mission_enabled:
            raise rospy.ROSInitException(
                "course mission is disabled; fill the waypoint YAML and set mission_enabled: true")
        if not self.expected_map_id:
            raise rospy.ROSInitException("waypoint YAML map_id is empty")
        if not re.match(r"^[0-9a-fA-F]{64}$", self.expected_map_sha):
            raise rospy.ROSInitException("waypoint YAML pcd_sha256 must contain 64 hex characters")
        if self.map_frame not in ("map", "field"):
            raise rospy.ROSInitException("waypoint frame_id must be map or field")
        if not isinstance(raw_waypoints, list) or not raw_waypoints:
            raise rospy.ROSInitException("waypoints must be a non-empty YAML list")

        result = []
        names = set()
        for index, raw in enumerate(raw_waypoints):
            if not isinstance(raw, dict):
                raise rospy.ROSInitException("waypoint %d must be a YAML dictionary" % index)
            waypoint = dict(raw)
            name = str(waypoint.get("name", "WP_%02d" % index)).strip()
            if not name or name in names:
                raise rospy.ROSInitException("waypoint names must be non-empty and unique: %s" % name)
            names.add(name)
            try:
                x = float(waypoint["x"])
                y = float(waypoint["y"])
                z = float(waypoint["z"])
                yaw_deg = float(waypoint.get("yaw_deg", 0.0))
            except (KeyError, TypeError, ValueError) as exc:
                raise rospy.ROSInitException("invalid coordinates for %s: %s" % (name, exc))
            if not finite(x, y, z, yaw_deg):
                raise rospy.ROSInitException("non-finite coordinate in waypoint %s" % name)

            behavior = str(waypoint.get("behavior", "stop")).strip().lower()
            action = str(waypoint.get("action", "none")).strip().lower()
            if behavior not in ("stop", "pass_through"):
                raise rospy.ROSInitException("unsupported behavior for %s: %s" % (name, behavior))
            if action not in ("none", "recognize", "land"):
                raise rospy.ROSInitException("unsupported action for %s: %s" % (name, action))
            if behavior == "pass_through" and action != "none":
                raise rospy.ROSInitException("pass_through waypoint %s cannot run an action" % name)

            waypoint.update({
                "name": name,
                "x": x,
                "y": y,
                "z": z,
                "yaw_deg": yaw_deg,
                "behavior": behavior,
                "action": action,
                "align_yaw": as_bool(waypoint.get("align_yaw", action == "recognize")),
                "hold_entry_yaw": as_bool(
                    waypoint.get("hold_entry_yaw", False)),
                "tolerance_xy": float(waypoint.get("tolerance_xy", 0.15)),
                "tolerance_z": float(waypoint.get("tolerance_z", 0.12)),
                "settle_time": float(waypoint.get("settle_time", 0.5)),
                "timeout": float(waypoint.get("timeout", 45.0)),
                "switch_radius": float(waypoint.get("switch_radius", 0.35)),
                "yaw_tolerance_deg": float(waypoint.get("yaw_tolerance_deg", 5.0)),
                "yaw_settle_time": float(waypoint.get("yaw_settle_time", 0.5)),
                "yaw_timeout": float(waypoint.get("yaw_timeout", 10.0)),
                "action_timeout": float(waypoint.get("action_timeout", 5.0)),
                "height_corridor_margin": float(
                    waypoint.get("height_corridor_margin", self.height_corridor_margin)),
                "stop_horizontal_speed_max": float(
                    waypoint.get(
                        "stop_horizontal_speed_max", self.stop_horizontal_speed_max)),
                "stop_vertical_speed_max": float(
                    waypoint.get(
                        "stop_vertical_speed_max", self.stop_vertical_speed_max)),
                "pass_through_speed": float(
                    waypoint.get("pass_through_speed", self.pass_through_speed)),
                "pass_through_lateral_tolerance": float(
                    waypoint.get(
                        "pass_through_lateral_tolerance",
                        self.pass_through_lateral_tolerance)),
                "allow_local_odom_only": as_bool(
                    waypoint.get("allow_local_odom_only", False)),
            })
            for key in (
                    "tolerance_xy", "tolerance_z", "settle_time", "timeout",
                    "switch_radius", "yaw_tolerance_deg", "yaw_settle_time",
                    "yaw_timeout", "action_timeout", "height_corridor_margin",
                    "stop_horizontal_speed_max", "stop_vertical_speed_max"):
                if waypoint[key] < 0.0 or not math.isfinite(waypoint[key]):
                    raise rospy.ROSInitException("invalid %s for waypoint %s" % (key, name))
            if (
                    waypoint["height_corridor_margin"] <= 0.0
                    or waypoint["stop_horizontal_speed_max"] <= 0.0
                    or waypoint["stop_vertical_speed_max"] <= 0.0):
                raise rospy.ROSInitException(
                    "height corridor and stop speed limits must be positive for %s" % name)
            if waypoint["pass_through_speed"] <= 0.0 or not math.isfinite(
                    waypoint["pass_through_speed"]):
                raise rospy.ROSInitException(
                    "pass_through_speed must be positive for %s" % name)
            if (
                    waypoint["pass_through_lateral_tolerance"] <= 0.0
                    or not math.isfinite(
                        waypoint["pass_through_lateral_tolerance"])):
                raise rospy.ROSInitException(
                    "pass-through lateral tolerance must be positive for %s" % name)
            if (
                    behavior == "pass_through"
                    and waypoint["pass_through_speed"] > self.planning_max_vel):
                raise rospy.ROSInitException(
                    "pass_through_speed exceeds EGO max_vel for %s" % name)
            if waypoint["hold_entry_yaw"] and behavior != "pass_through":
                raise rospy.ROSInitException(
                    "hold_entry_yaw is only supported for pass_through waypoint %s"
                    % name)
            result.append(waypoint)

        if result[-1]["action"] != "land":
            raise rospy.ROSInitException("the final waypoint must use action: land")
        for index, waypoint in enumerate(result):
            if waypoint["behavior"] == "pass_through" and index == len(result) - 1:
                raise rospy.ROSInitException("the final waypoint cannot be pass_through")
        return result

    def validate_planning_bounds_config(self):
        if (
            not finite(
                self.planning_map_size_x,
                self.planning_map_size_y,
                self.planning_boundary_margin,
            )
            or self.planning_map_size_x <= 0.0
            or self.planning_map_size_y <= 0.0
            or self.planning_boundary_margin < 0.0
        ):
            raise rospy.ROSInitException("invalid EGO planning map bounds")
        if self.planning_boundary_margin >= 0.5 * min(
            self.planning_map_size_x, self.planning_map_size_y
        ):
            raise rospy.ROSInitException(
                "planning_boundary_margin leaves no usable EGO XY area"
            )

    def state_cb(self, msg):
        previous_mode = self.mavros_state.mode
        self.mavros_state = msg
        if previous_mode == "OFFBOARD" and msg.mode != "OFFBOARD":
            if self.state == self.LAND and msg.mode == "AUTO.LAND":
                return
            self.abort("PX4 mode exited OFFBOARD: %s" % (msg.mode or "UNKNOWN"))

    def mavros_odom_cb(self, msg):
        pose = self.validated_odom_pose(msg)
        if pose is None:
            rospy.logerr_throttle(
                1.0, "course mission rejecting invalid MAVROS odometry")
            return
        self.mavros_odom = msg
        self.last_mavros_odom_time = rospy.Time.now()
        self.last_valid_mavros_hold_pose = pose

    def ego_odom_cb(self, msg):
        self.ego_odom = msg
        self.last_ego_odom_time = rospy.Time.now()
        velocity = msg.twist.twist.linear
        self.ego_velocity_valid = (
            finite(velocity.x, velocity.y, velocity.z)
            and msg.header.stamp != rospy.Time(0)
        )
        if self.ego_velocity_valid:
            self.last_valid_velocity_stamp = msg.header.stamp

    def cloud_cb(self, _msg):
        self.last_cloud_time = rospy.Time.now()

    def setpoint_cb(self, _msg):
        self.last_setpoint_time = rospy.Time.now()

    def adapter_fault_cb(self, msg):
        self.adapter_fault = bool(msg.data)

    def adapter_active_cb(self, msg):
        self.adapter_active = bool(msg.data)

    def adapter_holding_cb(self, msg):
        self.adapter_holding = bool(msg.data)

    def height_corridor_ack_cb(self, msg):
        if len(msg.data) != 3 or not finite(*msg.data):
            rospy.logerr_throttle(1.0, "course mission rejecting malformed height corridor ack")
            return
        generation_value, lower, upper = msg.data
        generation = int(round(generation_value))
        if generation < 1 or abs(generation_value - generation) > 1e-6:
            rospy.logerr_throttle(1.0, "course mission rejecting invalid height corridor ack generation")
            return
        if generation < self.height_corridor_ack_generation:
            return
        self.height_corridor_ack_generation = generation
        self.height_corridor_ack_bounds = (lower, upper)

    def height_corridor_is_applied(self):
        if self.pending_height_corridor_generation < 1:
            return False
        if self.height_corridor_ack_generation != self.pending_height_corridor_generation:
            return False
        if self.height_corridor_ack_bounds is None:
            return False
        return all(
            abs(actual - expected) <= 1e-6
            for actual, expected in zip(
                self.height_corridor_ack_bounds, self.active_height_corridor))

    def goal_trajectory_ack_cb(self, msg):
        if len(msg.data) != 3:
            rospy.logerr_throttle(1.0, "course mission rejecting malformed goal trajectory ack")
            return
        generation = int(msg.data[0])
        goal_id = int(msg.data[1])
        trajectory_id = int(msg.data[2])
        if generation < 1 or goal_id < 1 or trajectory_id < 1:
            rospy.logerr_throttle(1.0, "course mission rejecting invalid goal trajectory ack")
            return
        previous = self.goal_trajectory_ids.get(generation)
        if previous is not None:
            if goal_id < previous[0]:
                return
            if goal_id == previous[0] and trajectory_id <= previous[1]:
                return
        self.goal_trajectory_ids[generation] = (goal_id, trajectory_id)

    def current_goal_trajectory_is_ready(self):
        acknowledgement = self.goal_trajectory_ids.get(
            self.pending_height_corridor_generation)
        return (
            acknowledgement is not None
            and acknowledgement[0] == self.pending_goal_id
        )

    def adapter_executing_goal_cb(self, msg):
        if len(msg.data) != 3:
            rospy.logerr_throttle(
                1.0, "course mission rejecting malformed adapter executing goal")
            return
        generation, goal_id, trajectory_id = (int(value) for value in msg.data)
        if generation < 0 or goal_id < 0 or trajectory_id < 0:
            rospy.logerr_throttle(
                1.0, "course mission rejecting invalid adapter executing goal")
            return
        self.adapter_executing_goal = (generation, goal_id, trajectory_id)

    def current_goal_is_executing(self):
        acknowledgement = self.goal_trajectory_ids.get(
            self.pending_height_corridor_generation)
        return (
            acknowledgement is not None
            and acknowledgement[0] == self.pending_goal_id
            and self.adapter_executing_goal == (
                self.pending_height_corridor_generation,
                self.pending_goal_id,
                acknowledgement[1],
            )
        )

    @staticmethod
    def stamp_key(stamp):
        return (stamp.secs, stamp.nsecs)

    def flight_uses_local_frame(self):
        return self.state in (
            self.TAKEOFF,
            self.ADAPTER_HANDOVER,
            self.LOAD_WAYPOINT,
            self.SEND_GOAL,
            self.FLYING,
            self.RUN_ACTION,
            self.PAUSE_HOLD,
        )

    def clear_global_solution_locked(self):
        self.accepted_transform = None
        self.accepted_transform_stamp = rospy.Time(0)
        self.accepted_transform_receive_time = rospy.Time(0)
        self.accepted_transform_epoch = None
        self.global_pose = None
        self.pending_accepted_transforms.clear()
        self.pending_accepted_statuses.clear()

    def prune_pending_global_updates_locked(self):
        for cache in (
            self.pending_accepted_transforms,
            self.pending_accepted_statuses,
        ):
            while len(cache) > 20:
                del cache[sorted(cache.keys())[0]]

    def status_identity_matches(self, values):
        return (
            values.get("map_id", "") == self.expected_map_id
            and values.get("map_sha256", "").lower() == self.expected_map_sha
            and values.get("output_frame", "") == self.map_frame
        )

    def status_control_permission_matches(self, values):
        return (
            self.control_approved
            and values.get("control_approved", "false").lower() == "true"
            and values.get("shadow_mode", "true").lower() == "false"
        )

    def try_commit_global_update_locked(self, key):
        transform_entry = self.pending_accepted_transforms.get(key)
        status_entry = self.pending_accepted_statuses.get(key)
        if transform_entry is None or status_entry is None:
            return False
        transform, stamp, receive_time = transform_entry
        values, epoch = status_entry
        if (
            epoch != self.global_epoch
            or not self.status_identity_matches(values)
            or not self.status_control_permission_matches(values)
            or values.get("accepted_updated_this_frame", "false").lower() != "true"
            or values.get("global_pose_valid", "false").lower() != "true"
        ):
            self.pending_accepted_transforms.pop(key, None)
            self.pending_accepted_statuses.pop(key, None)
            return False
        if (
            self.global_epoch_start_stamp != rospy.Time(0)
            and stamp < self.global_epoch_start_stamp
        ):
            self.pending_accepted_transforms.pop(key, None)
            self.pending_accepted_statuses.pop(key, None)
            return False
        self.accepted_transform = transform
        self.accepted_transform_stamp = stamp
        self.accepted_transform_receive_time = receive_time
        self.accepted_transform_epoch = epoch
        self.pending_accepted_transforms.pop(key, None)
        self.pending_accepted_statuses.pop(key, None)
        return True

    def accepted_transform_cb(self, msg):
        if msg.header.frame_id != self.map_frame or msg.child_frame_id != self.local_frame:
            rospy.logerr_throttle(
                1.0,
                "rejecting accepted transform frames %s -> %s; expected %s -> %s",
                msg.header.frame_id,
                msg.child_frame_id,
                self.map_frame,
                self.local_frame,
            )
            return
        t = msg.transform.translation
        q = msg.transform.rotation
        if not finite(t.x, t.y, t.z, q.x, q.y, q.z, q.w):
            return
        norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
        if abs(norm - 1.0) > 0.05 or msg.header.stamp == rospy.Time(0):
            return
        key = self.stamp_key(msg.header.stamp)
        with self.global_lock:
            self.pending_accepted_transforms[key] = (
                (t.x, t.y, t.z, yaw_from_quat(q)),
                msg.header.stamp,
                rospy.Time.now(),
            )
            self.try_commit_global_update_locked(key)
            self.prune_pending_global_updates_locked()

    def global_pose_cb(self, msg):
        if msg.header.frame_id != self.map_frame:
            rospy.logerr_throttle(
                1.0, "rejecting global pose frame %s; expected %s",
                msg.header.frame_id, self.map_frame)
            return
        p = msg.pose.position
        q = msg.pose.orientation
        if not finite(p.x, p.y, p.z, q.x, q.y, q.z, q.w):
            return
        with self.global_lock:
            if (
                self.global_epoch_start_stamp != rospy.Time(0)
                and msg.header.stamp < self.global_epoch_start_stamp
            ):
                return
            self.global_pose = msg
            self.last_global_pose_time = rospy.Time.now()

    def global_status_cb(self, msg):
        for item in msg.status:
            if item.name != "fast_lio_global_localization":
                continue
            values = {entry.key: entry.value for entry in item.values}
            state = values.get("state", "")
            epoch_text = values.get("localization_epoch", "")
            try:
                epoch = int(epoch_text) if epoch_text else None
            except ValueError:
                epoch = None
            with self.global_lock:
                epoch_changed = (
                    epoch is not None
                    and self.global_epoch is not None
                    and epoch != self.global_epoch
                )
                if epoch_changed:
                    old_epoch = self.global_epoch
                    self.clear_global_solution_locked()
                    self.global_epoch_start_stamp = msg.header.stamp
                    if self.flight_uses_local_frame():
                        self.pending_async_fault = (
                            "global localization epoch changed %d -> %d"
                            % (old_epoch, epoch)
                        )
                if epoch is not None:
                    if self.global_epoch is None:
                        self.global_epoch_start_stamp = msg.header.stamp
                    self.global_epoch = epoch
                if state in ("RESETTING", "FROZEN"):
                    self.clear_global_solution_locked()
                self.global_status = values
                self.last_global_status_time = rospy.Time.now()
                if (
                    epoch is not None
                    and msg.header.stamp != rospy.Time(0)
                    and values.get(
                        "accepted_updated_this_frame", "false"
                    ).lower()
                    == "true"
                ):
                    key = self.stamp_key(msg.header.stamp)
                    self.pending_accepted_statuses[key] = (values, epoch)
                    self.try_commit_global_update_locked(key)
                    self.prune_pending_global_updates_locked()
            return

    def recognition_result_cb(self, msg):
        self.last_recognition_result = msg.data.strip()
        self.last_recognition_time = rospy.Time.now()
        self.last_recognition_wall_time = (
            datetime.now().astimezone().strftime("%Y-%m-%d %H:%M:%S")
        )

    def recognition_summary_text(self, mission_state):
        lines = [
            "================ B区识别结果 ================",
        ]
        if self.recognition_results:
            for index, result in enumerate(self.recognition_results, 1):
                lines.append(
                    "%d. %s | %s | %s"
                    % (
                        index,
                        result["waypoint"],
                        result["time"],
                        result["label"],
                    )
                )
            lines.append("识别成功：%d 个" % len(self.recognition_results))
        else:
            lines.append("没有获得有效识别结果")
        lines.append("任务状态：%s" % mission_state)
        lines.append("==============================================")
        return "\n".join(lines)

    def write_recognition_summary(self, mission_state):
        if self.recognition_actions_started <= 0 and not self.recognition_results:
            return
        try:
            os.makedirs(self.recognition_summary_dir, exist_ok=True)
            temporary_path = self.recognition_summary_path + ".tmp"
            with open(temporary_path, "w", encoding="utf-8") as stream:
                stream.write(self.recognition_summary_text(mission_state))
                stream.write("\n")
            os.replace(temporary_path, self.recognition_summary_path)
        except OSError as exc:
            rospy.logerr_throttle(
                5.0, "cannot save B-zone recognition summary: %s", exc)

    def record_recognition_result(self, waypoint, label, detected_at):
        result = {
            "waypoint": waypoint,
            "label": label,
            "time": detected_at or datetime.now().astimezone().strftime(
                "%Y-%m-%d %H:%M:%S"),
        }
        self.recognition_results.append(result)
        self.write_recognition_summary("IN_PROGRESS")

    def print_recognition_summary(self, mission_state):
        if self.recognition_summary_printed:
            return
        if self.recognition_actions_started <= 0 and not self.recognition_results:
            return
        self.recognition_summary_printed = True
        self.write_recognition_summary(mission_state)
        rospy.logwarn("\n%s", self.recognition_summary_text(mission_state))
        rospy.logwarn(
            "B区识别结果已保存：%s", self.recognition_summary_path)

    def on_shutdown(self):
        state = getattr(self, "state", "SHUTDOWN")
        self.print_recognition_summary(state)

    def fresh(self, stamp, timeout):
        return (
            stamp != rospy.Time(0)
            and -0.05 <= (rospy.Time.now() - stamp).to_sec() <= timeout
        )

    def velocity_is_fresh(self):
        return (
            self.ego_velocity_valid
            and self.fresh(self.last_valid_velocity_stamp, self.velocity_timeout)
            and self.fresh(self.last_ego_odom_time, self.velocity_timeout)
        )

    def map_identity_matches(self):
        return (
            self.global_status.get("map_id", "") == self.expected_map_id
            and self.global_status.get("map_sha256", "").lower() == self.expected_map_sha
            and self.global_status.get("output_frame", "") == self.map_frame
        )

    def control_permission_matches(self):
        return self.status_control_permission_matches(self.global_status)

    def global_ready(self, allow_stale=False):
        with self.global_lock:
            if not self.fresh(self.last_global_status_time, self.global_status_timeout):
                return False
            if (
                not self.map_identity_matches()
                or not self.control_permission_matches()
                or self.accepted_transform is None
                or self.global_epoch is None
                or self.accepted_transform_epoch != self.global_epoch
            ):
                return False
            source_age = (rospy.Time.now() - self.accepted_transform_stamp).to_sec()
            max_age = (
                self.local_only_transform_max_age
                if allow_stale
                else self.global_transform_timeout
            )
            if source_age < -0.05 or source_age > max_age:
                return False
            if allow_stale:
                return True
            return (
                self.global_status.get("global_pose_valid", "false").lower()
                == "true"
            )

    def global_pose_is_fresh(self):
        with self.global_lock:
            return (
                self.global_pose is not None
                and self.global_pose.header.stamp >= self.accepted_transform_stamp
                and self.fresh(self.last_global_pose_time, self.global_pose_timeout)
                and self.global_ready(False)
            )

    def ready_inputs(self):
        if not self.mavros_state.connected:
            rospy.loginfo_throttle(2.0, "course mission waiting for MAVROS")
            return False
        if not self.fresh(self.last_mavros_odom_time, self.odom_timeout):
            rospy.loginfo_throttle(2.0, "course mission waiting for MAVROS odom")
            return False
        if not self.fresh(self.last_ego_odom_time, self.odom_timeout):
            rospy.loginfo_throttle(2.0, "course mission waiting for FAST-LIO odom")
            return False
        if self.require_cloud and not self.fresh(self.last_cloud_time, self.cloud_timeout):
            rospy.loginfo_throttle(2.0, "course mission waiting for registered cloud")
            return False
        if not self.velocity_is_fresh():
            rospy.loginfo_throttle(1.0, "course mission waiting for valid FAST-LIO velocity")
            return False
        if not self.control_approved:
            rospy.logerr_throttle(
                2.0,
                "course mission control is not approved; pass control_approved:=true explicitly",
            )
            return False
        if not self.global_ready(False):
            rospy.loginfo_throttle(
                1.0,
                "course mission waiting for control-approved global localization: "
                "state=%s valid=%s shadow=%s approved=%s",
                self.global_status.get("state", "NONE"),
                self.global_status.get("global_pose_valid", "false"),
                self.global_status.get("shadow_mode", "unknown"),
                self.global_status.get("control_approved", "false"),
            )
            return False
        return True

    def frame_consistency_ok(self):
        mp = self.mavros_odom.pose.pose.position
        ep = self.ego_odom.pose.pose.position
        position_error = math.sqrt(
            (mp.x - ep.x) ** 2 + (mp.y - ep.y) ** 2 + (mp.z - ep.z) ** 2)
        yaw_error = abs(wrap_pi(
            yaw_from_quat(self.mavros_odom.pose.pose.orientation)
            - yaw_from_quat(self.ego_odom.pose.pose.orientation)))
        if position_error <= self.frame_error_limit and yaw_error <= self.frame_yaw_error_limit:
            return True
        self.failure_reason = (
            "MAVROS and FAST-LIO local frames mismatch: %.2fm %.1fdeg"
            % (position_error, math.degrees(yaw_error)))
        return False

    def capture_initial_pose(self):
        mp = self.mavros_odom.pose.pose.position
        ep = self.ego_odom.pose.pose.position
        if abs(mp.z) > self.initial_z_abs_limit or abs(ep.z) > self.initial_z_abs_limit:
            self.failure_reason = (
                "initial local z must be near zero: MAVROS %.2f EGO %.2f limit %.2f"
                % (mp.z, ep.z, self.initial_z_abs_limit))
            return False
        min_takeoff = self.flight_z_min + self.handover_z_margin
        max_takeoff = self.flight_z_max - self.handover_z_margin
        if not min_takeoff <= self.takeoff_z <= max_takeoff:
            self.failure_reason = (
                "takeoff z %.2f outside handover range [%.2f, %.2f]"
                % (self.takeoff_z, min_takeoff, max_takeoff))
            return False
        yaw = yaw_from_quat(self.mavros_odom.pose.pose.orientation)
        self.takeoff_target = (mp.x, mp.y, self.takeoff_z, yaw)
        self.hold_pose = self.takeoff_target
        return True

    def transform_waypoint(self, waypoint):
        with self.global_lock:
            transform = self.accepted_transform
        if transform is None:
            return None
        tx, ty, tz, transform_yaw = transform
        dx = waypoint["x"] - tx
        dy = waypoint["y"] - ty
        cosine = math.cos(transform_yaw)
        sine = math.sin(transform_yaw)
        local_x = cosine * dx + sine * dy
        local_y = -sine * dx + cosine * dy
        local_z = waypoint["z"] - tz
        local_yaw = wrap_pi(math.radians(waypoint["yaw_deg"]) - transform_yaw)
        if not finite(local_x, local_y, local_z, local_yaw):
            return None
        return (local_x, local_y, local_z), local_yaw

    def local_goal_validation_error(self, waypoint, local_goal):
        if not self.flight_z_min <= local_goal[2] <= self.flight_z_max:
            return (
                "waypoint %s local z %.2f outside [%.2f, %.2f]"
                % (
                    waypoint["name"],
                    local_goal[2],
                    self.flight_z_min,
                    self.flight_z_max,
                )
            )
        x_limit = 0.5 * self.planning_map_size_x - self.planning_boundary_margin
        y_limit = 0.5 * self.planning_map_size_y - self.planning_boundary_margin
        if abs(local_goal[0]) > x_limit or abs(local_goal[1]) > y_limit:
            return (
                "waypoint %s local XY (%.2f, %.2f) outside EGO safe bounds "
                "x=[%.2f, %.2f] y=[%.2f, %.2f]"
                % (
                    waypoint["name"],
                    local_goal[0],
                    local_goal[1],
                    -x_limit,
                    x_limit,
                    -y_limit,
                    y_limit,
                )
            )
        return ""

    def validate_route_in_current_local_frame(self):
        for waypoint in self.waypoints:
            converted = self.transform_waypoint(waypoint)
            if converted is None:
                self.failure_reason = (
                    "cannot transform route waypoint %s" % waypoint["name"]
                )
                return False
            error = self.local_goal_validation_error(waypoint, converted[0])
            if error:
                self.failure_reason = error
                return False
        return True

    def load_waypoint(self):
        if self.waypoint_index < 0 or self.waypoint_index >= len(self.waypoints):
            self.fail("waypoint index outside configured route")
            return False
        waypoint = self.waypoints[self.waypoint_index]
        if self.waypoint_start_index != self.waypoint_index:
            self.waypoint_start_index = self.waypoint_index
            self.waypoint_start_time = rospy.Time.now()
        allow_stale = waypoint["allow_local_odom_only"]
        if not self.global_ready(allow_stale):
            self.enter_pause("global localization unavailable while loading %s" % waypoint["name"])
            return False
        converted = self.transform_waypoint(waypoint)
        if converted is None:
            self.enter_pause("unable to transform waypoint %s" % waypoint["name"])
            return False
        local_goal, local_yaw = converted
        validation_error = self.local_goal_validation_error(waypoint, local_goal)
        if validation_error:
            self.fail(validation_error)
            return False
        if waypoint.get("hold_entry_yaw", False):
            if not self.fresh(self.last_mavros_odom_time, self.odom_timeout):
                self.enter_sensor_fault_hold(
                    "cannot capture fresh entry yaw for %s" % waypoint["name"])
                return False
            entry_pose = self.validated_odom_pose(self.mavros_odom)
            if entry_pose is None:
                self.enter_sensor_fault_hold(
                    "cannot capture valid entry yaw for %s" % waypoint["name"])
                return False
            local_yaw = entry_pose[3]
            rospy.logwarn(
                "course %s locking pass-through entry yaw %.1fdeg",
                waypoint["name"], math.degrees(local_yaw))
        if self.ego_odom is not None:
            segment_start_z = self.ego_odom.pose.pose.position.z
        elif self.local_goal is not None:
            segment_start_z = self.local_goal[2]
        else:
            segment_start_z = self.takeoff_z

        terminal_velocity = (0.0, 0.0, 0.0)
        self.lookahead_goal = None
        self.lookahead_terminal_velocity = (0.0, 0.0, 0.0)
        self.lookahead_stop_at_goal = True
        self.pass_through_center = None
        self.pass_through_direction = None
        self.pass_through_approach_seen = False
        corridor_extra_z = []
        if waypoint["behavior"] == "pass_through":
            next_converted = self.transform_waypoint(
                self.waypoints[self.waypoint_index + 1])
            if next_converted is None:
                self.enter_pause(
                    "unable to transform waypoint after %s" % waypoint["name"])
                return False
            next_goal = next_converted[0]
            direction = tuple(
                next_goal[index] - local_goal[index] for index in range(3))
            distance = math.sqrt(sum(value * value for value in direction))
            if distance < 1e-3:
                self.fail("pass_through waypoint %s overlaps its next waypoint" % waypoint["name"])
                return False
            speed = waypoint["pass_through_speed"]
            terminal_velocity = tuple(speed * value / distance for value in direction)
            next_waypoint = self.waypoints[self.waypoint_index + 1]
            self.lookahead_goal = tuple(next_goal)
            self.lookahead_stop_at_goal = next_waypoint["behavior"] == "stop"
            if next_waypoint["behavior"] == "pass_through":
                following_converted = self.transform_waypoint(
                    self.waypoints[self.waypoint_index + 2])
                if following_converted is None:
                    self.enter_pause(
                        "unable to transform waypoint after %s"
                        % next_waypoint["name"])
                    return False
                next_direction = tuple(
                    following_converted[0][index] - next_goal[index]
                    for index in range(3))
                next_distance = math.sqrt(
                    sum(value * value for value in next_direction))
                if next_distance < 1e-3:
                    self.fail(
                        "pass_through waypoint %s overlaps its next waypoint"
                        % next_waypoint["name"])
                    return False
                next_speed = next_waypoint["pass_through_speed"]
                self.lookahead_terminal_velocity = tuple(
                    next_speed * value / next_distance
                    for value in next_direction)
            if waypoint["allow_local_odom_only"]:
                switch_center = local_goal
                switch_direction = direction
            else:
                switch_center = (waypoint["x"], waypoint["y"], waypoint["z"])
                switch_direction = (
                    next_waypoint["x"] - waypoint["x"],
                    next_waypoint["y"] - waypoint["y"],
                    next_waypoint["z"] - waypoint["z"],
                )
            switch_norm = math.sqrt(sum(value * value for value in switch_direction))
            if switch_norm < 1e-3:
                self.fail(
                    "pass_through switch direction is invalid for %s"
                    % waypoint["name"])
                return False
            self.pass_through_center = tuple(switch_center)
            self.pass_through_direction = tuple(
                value / switch_norm for value in switch_direction)

            # One corridor covers the whole consecutive pass-through chain, so
            # changing the target does not force the adapter to hover in the gate.
            for index in range(self.waypoint_index + 1, len(self.waypoints)):
                following = self.transform_waypoint(self.waypoints[index])
                if following is None:
                    self.enter_pause(
                        "unable to transform pass-through continuation %s"
                        % self.waypoints[index]["name"])
                    return False
                corridor_extra_z.append(following[0][2])
                if self.waypoints[index]["behavior"] != "pass_through":
                    break
        self.current_waypoint = waypoint
        self.local_goal = local_goal
        self.local_goal_yaw = local_yaw
        self.current_terminal_velocity = terminal_velocity
        self.goal_transform_stamp = self.accepted_transform_stamp
        self.last_goal_refresh_time = rospy.Time.now()
        self.goal_reached_since = rospy.Time(0)
        self.last_goal_publish_time = rospy.Time(0)
        self.goal_prestream_start_time = rospy.Time(0)
        self.goal_sequence += 1
        self.pending_goal_id = self.goal_sequence
        if self.hot_switch_pending:
            lower, upper = self.active_height_corridor
            required_z = [segment_start_z, local_goal[2]] + corridor_extra_z
            if any(value < lower or value > upper for value in required_z):
                self.enter_sensor_fault_hold(
                    "pass-through continuation leaves active height corridor")
                return False
            rospy.logwarn(
                "course hot-switch reuses corridor generation=%d for %s goal_id=%d",
                self.pending_height_corridor_generation, waypoint["name"],
                self.pending_goal_id)
        else:
            if not self.publish_height_corridor(
                    segment_start_z, local_goal[2], waypoint, corridor_extra_z):
                return False
        self.waypoint_pub.publish(String(data=waypoint["name"]))
        rospy.logwarn(
            "course waypoint %d/%d %s map=(%.2f,%.2f,%.2f,%.1fdeg) "
            "local=(%.2f,%.2f,%.2f,%.1fdeg) behavior=%s action=%s local_only=%s",
            self.waypoint_index + 1,
            len(self.waypoints),
            waypoint["name"],
            waypoint["x"], waypoint["y"], waypoint["z"], waypoint["yaw_deg"],
            local_goal[0], local_goal[1], local_goal[2], math.degrees(local_yaw),
            waypoint["behavior"], waypoint["action"],
            waypoint["allow_local_odom_only"],
        )
        return True

    def publish_height_corridor(self, start_z, goal_z, waypoint, extra_z=()):
        margin = waypoint["height_corridor_margin"]
        corridor_z = [start_z, goal_z] + list(extra_z)
        lower = max(self.flight_z_min, min(corridor_z) - margin)
        upper = min(self.flight_z_max, max(corridor_z) + margin)
        if not finite(lower, upper) or lower >= upper:
            self.fail(
                "invalid height corridor for %s: [%.2f, %.2f]"
                % (waypoint["name"], lower, upper))
            return False
        self.active_height_corridor = (lower, upper)
        self.height_corridor_generation += 1
        self.pending_height_corridor_generation = self.height_corridor_generation
        self.height_corridor_publish_time = rospy.Time.now()
        self.height_corridor_ack_bounds = None
        self.height_corridor_pub.publish(Float64MultiArray(data=[
            float(self.pending_height_corridor_generation), lower, upper]))
        rospy.logwarn(
            "course segment height corridor %s generation=%d: %.2f <= z <= %.2f",
            waypoint["name"], self.pending_height_corridor_generation, lower, upper)
        return True

    def make_position_sp(self, x, y, z, yaw):
        message = PositionTarget()
        message.header.stamp = rospy.Time.now()
        message.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        message.type_mask = (
            PositionTarget.IGNORE_VX
            | PositionTarget.IGNORE_VY
            | PositionTarget.IGNORE_VZ
            | PositionTarget.IGNORE_AFX
            | PositionTarget.IGNORE_AFY
            | PositionTarget.IGNORE_AFZ
            | PositionTarget.FORCE
            | PositionTarget.IGNORE_YAW_RATE
        )
        message.position.x = x
        message.position.y = y
        message.position.z = z
        message.yaw = yaw
        return message

    def publish_position(self, pose):
        self.setpoint_pub.publish(self.make_position_sp(*pose))

    @staticmethod
    def validated_odom_pose(odom):
        if odom is None:
            return None
        position = odom.pose.pose.position
        orientation = odom.pose.pose.orientation
        if not finite(
            position.x,
            position.y,
            position.z,
            orientation.x,
            orientation.y,
            orientation.z,
            orientation.w,
        ):
            return None
        quaternion_norm = math.sqrt(
            orientation.x * orientation.x
            + orientation.y * orientation.y
            + orientation.z * orientation.z
            + orientation.w * orientation.w
        )
        if abs(quaternion_norm - 1.0) > 0.05:
            return None
        yaw = yaw_from_quat(orientation)
        if not math.isfinite(yaw):
            return None
        return (position.x, position.y, position.z, yaw)

    def capture_hold_pose(self, require_fresh=True):
        if require_fresh and not self.fresh(
            self.last_mavros_odom_time, self.odom_timeout
        ):
            return False
        pose = self.validated_odom_pose(self.mavros_odom)
        if pose is None:
            return False
        self.hold_pose = pose
        return True

    def publish_hold(self):
        if self.hold_pose is None:
            self.capture_hold_pose()
        if self.hold_pose is not None:
            self.publish_position(self.hold_pose)

    def publish_goal(self):
        goal = CourseGoal()
        goal.header.stamp = rospy.Time.now()
        goal.header.frame_id = "world"
        goal.generation = self.pending_height_corridor_generation
        goal.goal_id = self.pending_goal_id
        goal.x = self.local_goal[0]
        goal.y = self.local_goal[1]
        goal.z = self.local_goal[2]
        goal.yaw = self.local_goal_yaw
        goal.stop_at_goal = self.current_waypoint["behavior"] == "stop"
        goal.terminal_velocity_x = self.current_terminal_velocity[0]
        goal.terminal_velocity_y = self.current_terminal_velocity[1]
        goal.terminal_velocity_z = self.current_terminal_velocity[2]
        goal.hold_yaw = self.current_waypoint.get("hold_entry_yaw", False)
        goal.has_lookahead = self.lookahead_goal is not None
        if self.lookahead_goal is not None:
            goal.lookahead_x = self.lookahead_goal[0]
            goal.lookahead_y = self.lookahead_goal[1]
            goal.lookahead_z = self.lookahead_goal[2]
        goal.lookahead_stop_at_goal = self.lookahead_stop_at_goal
        goal.lookahead_terminal_velocity_x = self.lookahead_terminal_velocity[0]
        goal.lookahead_terminal_velocity_y = self.lookahead_terminal_velocity[1]
        goal.lookahead_terminal_velocity_z = self.lookahead_terminal_velocity[2]
        goal.pass_through_tolerance = self.current_waypoint.get(
            "pass_through_lateral_tolerance",
            self.pass_through_lateral_tolerance)
        self.goal_pub.publish(goal)

    def request_offboard_and_arm(self):
        now = rospy.Time.now()
        if (
                self.mavros_state.mode != "OFFBOARD"
                and (now - self.last_mode_request) > rospy.Duration(2.0)):
            try:
                self.set_mode_client(custom_mode="OFFBOARD")
                rospy.logwarn("course mission request OFFBOARD")
            except rospy.ServiceException as exc:
                rospy.logwarn_throttle(2.0, "set OFFBOARD failed: %s", exc)
            self.last_mode_request = now
            return
        if (
                self.mavros_state.mode == "OFFBOARD"
                and not self.mavros_state.armed
                and (now - self.last_arm_request) > rospy.Duration(1.0)):
            try:
                self.arming_client(value=True)
                rospy.logwarn("course mission request arm")
            except rospy.ServiceException as exc:
                rospy.logwarn_throttle(2.0, "arming failed: %s", exc)
            self.last_arm_request = now

    def altitude_reached(self):
        if not self.fresh(self.last_mavros_odom_time, self.odom_timeout):
            self.takeoff_ready_since = rospy.Time(0)
            return False
        if not self.fresh(self.last_ego_odom_time, self.odom_timeout):
            self.takeoff_ready_since = rospy.Time(0)
            return False
        mp = self.mavros_odom.pose.pose.position
        ep = self.ego_odom.pose.pose.position
        vz = self.mavros_odom.twist.twist.linear.z
        ready = (
            abs(mp.z - self.takeoff_z) <= self.altitude_tol
            and abs(ep.z - self.takeoff_z) <= self.altitude_tol
            and abs(vz) <= self.takeoff_vertical_speed_max
        )
        if not ready:
            self.takeoff_ready_since = rospy.Time(0)
            rospy.loginfo_throttle(
                1.0, "course takeoff settling: mavros_z=%.2f ego_z=%.2f target=%.2f vz=%.2f",
                mp.z, ep.z, self.takeoff_z, vz)
            return False
        if self.takeoff_ready_since == rospy.Time(0):
            self.takeoff_ready_since = rospy.Time.now()
            return self.takeoff_settle_time <= 0.0
        return (
            rospy.Time.now() - self.takeoff_ready_since).to_sec() >= self.takeoff_settle_time

    def monitor_velocity_or_hold(self, context):
        if self.velocity_is_fresh():
            self.velocity_invalid_since = rospy.Time(0)
            return True
        now = rospy.Time.now()
        if self.velocity_invalid_since == rospy.Time(0):
            self.velocity_invalid_since = now
        invalid_age = (now - self.velocity_invalid_since).to_sec()
        rospy.logerr_throttle(
            0.5, "course velocity invalid in %s for %.2fs", context, invalid_age)
        if invalid_age >= self.velocity_fault_hold_delay:
            self.enter_sensor_fault_hold(
                "FAST-LIO velocity invalid in %s" % context)
        return False

    def monitor_navigation_inputs_or_hold(self, context):
        checks = (
            (
                "MAVROS odom",
                self.fresh(self.last_mavros_odom_time, self.odom_timeout),
            ),
            (
                "FAST-LIO odom",
                self.fresh(self.last_ego_odom_time, self.odom_timeout),
            ),
            (
                "registered cloud",
                not self.require_cloud
                or self.fresh(self.last_cloud_time, self.cloud_timeout),
            ),
        )
        now = rospy.Time.now()
        for sensor_name, valid in checks:
            if valid:
                self.navigation_sensor_invalid_since.pop(sensor_name, None)
                continue
            invalid_since = self.navigation_sensor_invalid_since.setdefault(
                sensor_name, now
            )
            invalid_age = (now - invalid_since).to_sec()
            rospy.logerr_throttle(
                0.5,
                "course %s stale in %s for %.2fs",
                sensor_name,
                context,
                invalid_age,
            )
            if invalid_age >= self.navigation_sensor_fault_hold_delay:
                self.enter_sensor_fault_hold(
                    "%s stale in %s" % (sensor_name, context)
                )
            return False
        return self.monitor_velocity_or_hold(context)

    def waypoint_error(self):
        waypoint = self.current_waypoint
        if waypoint is None or self.local_goal is None:
            return float("inf"), float("inf"), "none"
        if not waypoint["allow_local_odom_only"]:
            if not self.global_pose_is_fresh():
                return float("inf"), float("inf"), "global_invalid"
            with self.global_lock:
                position = self.global_pose.pose.position
                return (
                    math.hypot(
                        position.x - waypoint["x"], position.y - waypoint["y"]
                    ),
                    abs(position.z - waypoint["z"]),
                    "map",
                )
        if self.ego_odom is None:
            return float("inf"), float("inf"), "none"
        position = self.ego_odom.pose.pose.position
        return (
            math.hypot(position.x - self.local_goal[0], position.y - self.local_goal[1]),
            abs(position.z - self.local_goal[2]),
            "local",
        )

    def waypoint_position_reached(self, dxy, z_error):
        if self.current_waypoint["behavior"] == "pass_through":
            return math.hypot(dxy, z_error) <= self.current_waypoint["switch_radius"]
        return (
            dxy <= self.current_waypoint["tolerance_xy"]
            and z_error <= self.current_waypoint["tolerance_z"]
        )

    def pass_through_switch_status(self):
        if self.pass_through_center is None or self.pass_through_direction is None:
            return False, False, float("-inf"), float("inf"), float("inf")
        if self.current_waypoint["allow_local_odom_only"]:
            if self.ego_odom is None:
                return False, False, float("-inf"), float("inf"), float("inf")
            source = self.ego_odom.pose.pose.position
        else:
            if not self.global_pose_is_fresh():
                return False, False, float("-inf"), float("inf"), float("inf")
            with self.global_lock:
                source = self.global_pose.pose.position
        position = (source.x, source.y, source.z)
        offset = tuple(
            position[index] - self.pass_through_center[index]
            for index in range(3))
        signed_distance = sum(
            offset[index] * self.pass_through_direction[index]
            for index in range(3))
        lateral_vector = tuple(
            offset[index] - signed_distance * self.pass_through_direction[index]
            for index in range(3))
        lateral_distance = math.sqrt(sum(value * value for value in lateral_vector))
        center_distance = math.sqrt(sum(value * value for value in offset))
        if signed_distance < 0.0:
            self.pass_through_approach_seen = True
        crossed_plane = signed_distance >= 0.0
        switch_ready = (
            self.pass_through_approach_seen
            and crossed_plane
            and lateral_distance
            <= self.current_waypoint["pass_through_lateral_tolerance"])
        missed_plane = (
            self.pass_through_approach_seen
            and crossed_plane
            and lateral_distance
            > self.current_waypoint["pass_through_lateral_tolerance"])
        return (
            switch_ready,
            missed_plane,
            signed_distance,
            lateral_distance,
            center_distance,
        )

    def stop_velocity_status(self):
        if not self.velocity_is_fresh() or self.ego_odom is None:
            return False, float("inf"), float("inf")
        velocity = self.ego_odom.twist.twist.linear
        horizontal_speed = math.hypot(velocity.x, velocity.y)
        vertical_speed = abs(velocity.z)
        ready = (
            horizontal_speed <= self.current_waypoint["stop_horizontal_speed_max"]
            and vertical_speed <= self.current_waypoint["stop_vertical_speed_max"]
        )
        return ready, horizontal_speed, vertical_speed

    def maybe_refresh_goal(self):
        waypoint = self.current_waypoint
        if waypoint is None or waypoint["allow_local_odom_only"]:
            return False
        if not self.global_ready(False):
            return False
        if self.accepted_transform_stamp <= self.goal_transform_stamp:
            return False
        if (
                rospy.Time.now() - self.last_goal_refresh_time).to_sec() < self.goal_refresh_min_interval:
            return False
        converted = self.transform_waypoint(waypoint)
        if converted is None:
            return False
        new_goal, transformed_yaw = converted
        # A pass-through entry yaw is captured in the local flight frame. A
        # later global-map correction may move the local goal position, but it
        # must not rotate the already aligned aircraft inside the gate.
        new_yaw = (
            self.local_goal_yaw
            if waypoint.get("hold_entry_yaw", False)
            else transformed_yaw
        )
        validation_error = self.local_goal_validation_error(waypoint, new_goal)
        if validation_error:
            self.enter_sensor_fault_hold(validation_error)
            return True
        shift = math.sqrt(sum(
            (new_goal[index] - self.local_goal[index]) ** 2 for index in range(3)))
        yaw_shift = abs(wrap_pi(new_yaw - self.local_goal_yaw))
        if shift > self.goal_refresh_jump_limit:
            self.enter_sensor_fault_hold(
                "accepted global correction jumped active goal by %.2fm" % shift)
            return True
        if shift >= self.goal_refresh_distance or yaw_shift >= self.goal_refresh_yaw:
            if waypoint["behavior"] == "stop":
                refresh_dxy = math.hypot(
                    new_goal[0] - self.local_goal[0],
                    new_goal[1] - self.local_goal[1])
                refresh_dz = abs(new_goal[2] - self.local_goal[2])
                if (
                        refresh_dxy <= waypoint["tolerance_xy"]
                        and refresh_dz <= waypoint["tolerance_z"]
                        and yaw_shift < self.goal_refresh_yaw):
                    # This map correction is smaller than the accuracy already
                    # accepted for this stop point. Keep the active local target;
                    # repeated corrections are still compared with that frozen
                    # target, so a later cumulative shift can trigger a refresh.
                    self.goal_transform_stamp = self.accepted_transform_stamp
                    self.last_goal_refresh_time = rospy.Time.now()
                    rospy.logwarn(
                        "ignoring %s goal refresh within waypoint tolerance: "
                        "dxy=%.3fm dz=%.3fm",
                        waypoint["name"], refresh_dxy, refresh_dz)
                    return False
                dxy, z_error, source = self.waypoint_error()
                if (
                        source in ("map", "local")
                        and self.waypoint_position_reached(dxy, z_error)):
                    # The aircraft is already inside this stop point's allowed
                    # position range. Keep the existing trajectory for settling
                    # instead of asking EGO to plan an unsupported centimetre-scale
                    # move, but retain the latest yaw for the following action.
                    self.local_goal_yaw = new_yaw
                    self.goal_transform_stamp = self.accepted_transform_stamp
                    self.last_goal_refresh_time = rospy.Time.now()
                    rospy.logwarn(
                        "ignoring small %s goal position refresh while already "
                        "inside tolerance: shift=%.3fm dxy=%.3fm z=%.3fm",
                        waypoint["name"], shift, dxy, z_error)
                    return False
            rospy.logwarn(
                "refreshing %s local goal after accepted correction: shift=%.3fm yaw=%.1fdeg",
                waypoint["name"], shift, math.degrees(yaw_shift))
            self.local_goal = new_goal
            self.local_goal_yaw = new_yaw
            if waypoint["behavior"] == "pass_through":
                next_converted = self.transform_waypoint(
                    self.waypoints[self.waypoint_index + 1])
                if next_converted is None:
                    self.enter_sensor_fault_hold(
                        "cannot refresh pass-through continuation")
                    return True
                direction = tuple(
                    next_converted[0][index] - new_goal[index]
                    for index in range(3))
                distance = math.sqrt(sum(value * value for value in direction))
                if distance < 1e-3:
                    self.enter_sensor_fault_hold(
                        "refreshed pass-through target overlaps its continuation")
                    return True
                speed = waypoint["pass_through_speed"]
                self.current_terminal_velocity = tuple(
                    speed * value / distance for value in direction)
                self.lookahead_goal = tuple(next_converted[0])
                next_waypoint = self.waypoints[self.waypoint_index + 1]
                self.lookahead_stop_at_goal = (
                    next_waypoint["behavior"] == "stop")
                self.lookahead_terminal_velocity = (0.0, 0.0, 0.0)
                if next_waypoint["behavior"] == "pass_through":
                    following_converted = self.transform_waypoint(
                        self.waypoints[self.waypoint_index + 2])
                    if following_converted is None:
                        self.enter_sensor_fault_hold(
                            "cannot refresh pass-through lookahead")
                        return True
                    next_direction = tuple(
                        following_converted[0][index]
                        - self.lookahead_goal[index]
                        for index in range(3))
                    next_distance = math.sqrt(
                        sum(value * value for value in next_direction))
                    if next_distance < 1e-3:
                        self.enter_sensor_fault_hold(
                            "refreshed pass-through lookahead overlaps its continuation")
                        return True
                    next_speed = next_waypoint["pass_through_speed"]
                    self.lookahead_terminal_velocity = tuple(
                        next_speed * value / next_distance
                        for value in next_direction)
            self.goal_transform_stamp = self.accepted_transform_stamp
            self.last_goal_refresh_time = rospy.Time.now()
            self.goal_sequence += 1
            self.pending_goal_id = self.goal_sequence
            current_z = (
                self.ego_odom.pose.pose.position.z
                if self.ego_odom is not None else new_goal[2])
            extra_z = (
                (self.lookahead_goal[2],)
                if self.lookahead_goal is not None else ())
            if not self.publish_height_corridor(
                    current_z, new_goal[2], waypoint, extra_z):
                return True
            self.last_goal_publish_time = rospy.Time(0)
            # This refresh creates a new goal/corridor handshake. Its activation
            # timeout must start here instead of inheriting the previous goal's age.
            self.goal_prestream_start_time = rospy.Time(0)
            self.transition(self.SEND_GOAL)
            return True
        self.goal_transform_stamp = self.accepted_transform_stamp
        return False

    def complete_waypoint(self):
        waypoint = self.current_waypoint
        rospy.logwarn("course waypoint complete: %s", waypoint["name"])
        if waypoint["action"] == "land":
            if not self.capture_hold_pose():
                self.fail("cannot capture a valid landing hold pose")
                return
            self.transition(self.LAND)
            return
        if waypoint["align_yaw"] or waypoint["action"] == "recognize":
            if not self.capture_hold_pose():
                self.fail("cannot capture a valid action hold pose")
                return
            self.action_hold_pose = (
                self.hold_pose[0], self.hold_pose[1], self.hold_pose[2], self.local_goal_yaw)
            self.action_yaw_ready_since = rospy.Time(0)
            self.recognition_trigger_time = rospy.Time(0)
            rospy.set_param(self.adapter_enabled_param, False)
            self.transition(self.RUN_ACTION)
            return
        self.hot_switch_pending = waypoint["behavior"] == "pass_through"
        self.waypoint_index += 1
        self.transition(self.LOAD_WAYPOINT)

    def run_action(self):
        waypoint = self.current_waypoint
        rospy.set_param(self.adapter_enabled_param, False)
        self.force_hold_pub.publish(Bool(data=False))
        self.publish_position(self.action_hold_pose)
        actual_yaw = yaw_from_quat(self.mavros_odom.pose.pose.orientation)
        yaw_error = abs(wrap_pi(actual_yaw - self.action_hold_pose[3]))
        yaw_tolerance = math.radians(waypoint["yaw_tolerance_deg"])
        if yaw_error <= yaw_tolerance:
            if self.action_yaw_ready_since == rospy.Time(0):
                self.action_yaw_ready_since = rospy.Time.now()
        else:
            self.action_yaw_ready_since = rospy.Time(0)
        yaw_ready = (
            self.action_yaw_ready_since != rospy.Time(0)
            and (rospy.Time.now() - self.action_yaw_ready_since).to_sec()
            >= waypoint["yaw_settle_time"]
        )
        if not yaw_ready:
            rospy.loginfo_throttle(
                0.5, "course action %s aligning yaw: error=%.1fdeg",
                waypoint["name"], math.degrees(yaw_error))
            if self.state_age() > waypoint["yaw_timeout"]:
                self.fail("yaw alignment timeout at %s" % waypoint["name"])
            return
        if waypoint["action"] == "recognize":
            if self.recognition_trigger_time == rospy.Time(0):
                self.recognition_trigger_time = rospy.Time.now()
                self.last_recognition_result = ""
                self.last_recognition_wall_time = ""
                self.recognition_actions_started += 1
                self.recognition_trigger_pub.publish(String(data=waypoint["name"]))
                rospy.logwarn("course recognition triggered at %s", waypoint["name"])
                return
            if (
                    self.last_recognition_time > self.recognition_trigger_time
                    and self.last_recognition_result):
                rospy.logwarn(
                    "course recognition result at %s: %s",
                    waypoint["name"], self.last_recognition_result)
                self.record_recognition_result(
                    waypoint["name"],
                    self.last_recognition_result,
                    self.last_recognition_wall_time,
                )
            else:
                if (
                    rospy.Time.now() - self.recognition_trigger_time
                ).to_sec() > waypoint["action_timeout"]:
                    self.fail("recognition timeout at %s" % waypoint["name"])
                return
        self.waypoint_index += 1
        rospy.set_param(self.adapter_enabled_param, True)
        self.transition(self.LOAD_WAYPOINT)

    def enter_pause(self, reason):
        self.failure_reason = reason
        rospy.logerr("course mission pause: %s", reason)
        rospy.set_param(self.adapter_enabled_param, True)
        self.force_hold_pub.publish(Bool(data=True))
        self.global_recovered_since = rospy.Time(0)
        self.transition(self.PAUSE_HOLD)

    def enter_sensor_fault_hold(self, reason):
        self.failure_reason = reason
        rospy.logerr("course mission sensor fault hold: %s", reason)
        self.sensor_fault_direct_hold = self.state == self.TAKEOFF
        if self.sensor_fault_direct_hold:
            if self.last_valid_mavros_hold_pose is not None:
                self.hold_pose = self.last_valid_mavros_hold_pose
            rospy.set_param(self.adapter_enabled_param, False)
            self.force_hold_pub.publish(Bool(data=False))
            self.publish_hold()
        else:
            rospy.set_param(self.adapter_enabled_param, True)
            self.force_hold_pub.publish(Bool(data=True))
        self.transition(self.SENSOR_FAULT_HOLD)

    def cancel_ego_target(self, reason):
        if self.ego_stop_sent:
            return
        self.ego_stop_pub.publish(Empty())
        self.ego_stop_sent = True
        rospy.logwarn("course mission permanently stopped EGO: %s", reason)

    def fail(self, reason):
        self.failure_reason = reason
        rospy.logerr("course mission FAILED: %s", reason)
        rospy.set_param(self.adapter_enabled_param, False)
        self.force_hold_pub.publish(Bool(data=False))
        if not self.capture_hold_pose(require_fresh=True):
            if self.last_valid_mavros_hold_pose is not None:
                self.hold_pose = self.last_valid_mavros_hold_pose
                rospy.logerr(
                    "course mission cannot refresh FAILED hold from MAVROS odom; "
                    "using the last verified MAVROS pose"
                )
            else:
                rospy.logerr(
                    "course mission has no verified MAVROS pose for FAILED hold; "
                    "keeping the previous setpoint"
                )
        self.publish_status(done=False, failed=True)
        self.transition(self.FAILED)

    def abort(self, reason):
        if self.state in (self.ABORT, self.DONE):
            return
        self.failure_reason = reason
        rospy.logerr("course mission ABORT: %s", reason)
        rospy.set_param(self.adapter_enabled_param, False)
        self.force_hold_pub.publish(Bool(data=False))
        self.cancel_ego_target(reason)
        self.publish_status(done=False, failed=True)
        self.transition(self.ABORT)

    def state_age(self):
        return (rospy.Time.now() - self.state_enter_time).to_sec()

    def waypoint_age(self):
        if self.waypoint_start_time == rospy.Time(0):
            return 0.0
        return (rospy.Time.now() - self.waypoint_start_time).to_sec()

    def transition(self, new_state):
        rospy.logwarn("course_mission_manager: %s -> %s", self.state, new_state)
        self.state = new_state
        self.state_enter_time = rospy.Time.now()
        if new_state == self.LAND:
            self.cancel_ego_target("mission entered LAND")
        self.publish_status()
        if new_state in (self.DONE, self.FAILED, self.ABORT):
            self.print_recognition_summary(new_state)

    def publish_status(self, done=None, failed=None):
        self.state_pub.publish(String(data=self.state))
        if done is not None:
            self.done_pub.publish(Bool(data=bool(done)))
        if failed is not None:
            self.failed_pub.publish(Bool(data=bool(failed)))

    def step(self):
        if self.state != self.last_log_state:
            rospy.logwarn("course_mission_manager state: %s", self.state)
            self.last_log_state = self.state

        if self.pending_async_fault and self.state not in (
            self.SENSOR_FAULT_HOLD,
            self.LAND,
            self.FAILED,
            self.ABORT,
            self.DONE,
        ):
            reason = self.pending_async_fault
            self.pending_async_fault = ""
            self.enter_sensor_fault_hold(reason)
            return

        if self.state == self.WAIT_READY:
            rospy.set_param(self.adapter_enabled_param, False)
            self.force_hold_pub.publish(Bool(data=False))
            if not self.ready_inputs():
                return
            if not self.frame_consistency_ok():
                self.fail(self.failure_reason)
                return
            if not self.capture_initial_pose():
                self.fail(self.failure_reason)
                return
            if not self.validate_route_in_current_local_frame():
                self.fail(self.failure_reason)
                return
            self.transition(self.TAKEOFF)
            return

        if self.state == self.TAKEOFF:
            if not self.monitor_navigation_inputs_or_hold(self.TAKEOFF):
                if (
                    self.state == self.TAKEOFF
                    and self.last_valid_mavros_hold_pose is not None
                ):
                    self.publish_position(self.last_valid_mavros_hold_pose)
                return
            self.publish_position(self.takeoff_target)
            if self.state_age() >= self.takeoff_delay:
                self.request_offboard_and_arm()
            if (
                    self.mavros_state.mode == "OFFBOARD"
                    and self.mavros_state.armed
                    and self.altitude_reached()
                    and self.velocity_is_fresh()):
                rospy.set_param(self.adapter_enabled_param, True)
                self.transition(self.ADAPTER_HANDOVER)
                return
            if self.state_age() > self.takeoff_delay + self.takeoff_timeout:
                self.fail("takeoff timeout")
            return

        if self.state == self.ADAPTER_HANDOVER:
            rospy.set_param(self.adapter_enabled_param, True)
            if self.adapter_fault:
                self.fail("adapter fault during handover")
                return
            if self.mavros_state.mode != "OFFBOARD" or not self.mavros_state.armed:
                self.fail("lost OFFBOARD during adapter handover")
                return
            if not self.monitor_navigation_inputs_or_hold(self.ADAPTER_HANDOVER):
                return
            if (
                    self.adapter_active and self.adapter_holding
                    and self.state_age() >= self.adapter_handover_time):
                self.waypoint_index = 0
                self.transition(self.LOAD_WAYPOINT)
                return
            if self.state_age() > self.adapter_handover_timeout:
                self.fail("adapter handover timeout")
            return

        if self.state == self.LOAD_WAYPOINT:
            rospy.set_param(self.adapter_enabled_param, True)
            self.force_hold_pub.publish(Bool(data=not self.hot_switch_pending))
            if self.waypoint_index >= len(self.waypoints):
                self.fail("route ended without land action")
                return
            if not self.monitor_navigation_inputs_or_hold(self.LOAD_WAYPOINT):
                return
            if self.load_waypoint():
                self.transition(self.SEND_GOAL)
            return

        if self.state == self.SEND_GOAL:
            rospy.set_param(self.adapter_enabled_param, True)
            if self.adapter_fault:
                self.fail("adapter fault while sending EGO goal")
                return
            if self.mavros_state.mode != "OFFBOARD" or not self.mavros_state.armed:
                self.fail("lost OFFBOARD while sending EGO goal")
                return
            if not self.monitor_navigation_inputs_or_hold(self.SEND_GOAL):
                return
            now = rospy.Time.now()
            if not self.height_corridor_is_applied():
                self.force_hold_pub.publish(Bool(data=not self.hot_switch_pending))
                if (
                        self.height_corridor_publish_time != rospy.Time(0)
                        and (now - self.height_corridor_publish_time).to_sec()
                        >= self.height_corridor_ack_timeout):
                    self.enter_sensor_fault_hold(
                        "EGO height corridor generation %d apply timeout"
                        % self.pending_height_corridor_generation)
                    return
                rospy.logwarn_throttle(
                    0.5,
                    "course waiting for EGO height corridor generation %d ack",
                    self.pending_height_corridor_generation)
                return

            self.force_hold_pub.publish(Bool(data=False))
            if self.goal_prestream_start_time == rospy.Time(0):
                self.goal_prestream_start_time = now
                rospy.logwarn(
                    "course height corridor generation %d confirmed; releasing goal",
                    self.pending_height_corridor_generation)
            if (
                    self.last_goal_publish_time == rospy.Time(0)
                    or (now - self.last_goal_publish_time).to_sec()
                    >= 1.0 / max(self.goal_publish_rate, 1.0)):
                self.publish_goal()
                self.last_goal_publish_time = now
            goal_activation_age = (now - self.goal_prestream_start_time).to_sec()
            if goal_activation_age >= self.goal_activation_timeout:
                self.enter_sensor_fault_hold(
                    "adapter did not execute a valid EGO command for corridor generation %d"
                    % self.pending_height_corridor_generation)
                return
            goal_ready = self.current_goal_trajectory_is_ready()
            goal_executing = self.current_goal_is_executing()
            required_prestream = 0.0 if self.hot_switch_pending else self.goal_prestream_time
            if (
                    goal_activation_age >= required_prestream
                    and goal_ready
                    and goal_executing
                    and self.adapter_active
                    and not self.adapter_holding):
                self.goal_reached_since = rospy.Time(0)
                self.global_invalid_since = rospy.Time(0)
                if self.hot_switch_pending:
                    rospy.logwarn(
                        "course pass-through hot-switch active: %s",
                        self.current_waypoint["name"])
                self.hot_switch_pending = False
                self.transition(self.FLYING)
            elif goal_activation_age >= required_prestream:
                rospy.logwarn_throttle(
                    0.5,
                    "course waiting for EGO trajectory acknowledgement and exact "
                    "adapter goal execution: expected=(%d,%d) actual=%s",
                    self.pending_height_corridor_generation,
                    self.pending_goal_id,
                    str(self.adapter_executing_goal))
            return

        if self.state == self.FLYING:
            if self.adapter_fault:
                self.fail("position_cmd_adapter fault")
                return
            if not self.monitor_navigation_inputs_or_hold(self.FLYING):
                return
            if self.mavros_state.mode != "OFFBOARD" or not self.mavros_state.armed:
                self.fail("lost OFFBOARD/armed during waypoint flight")
                return
            if (rospy.Time.now() - self.last_setpoint_time).to_sec() > self.setpoint_timeout:
                self.fail("setpoint stream timeout during waypoint flight")
                return

            if not self.current_waypoint["allow_local_odom_only"]:
                if self.global_ready(False):
                    self.global_invalid_since = rospy.Time(0)
                    if self.maybe_refresh_goal():
                        return
                else:
                    if self.global_invalid_since == rospy.Time(0):
                        self.global_invalid_since = rospy.Time.now()
                    if (
                        (rospy.Time.now() - self.global_invalid_since).to_sec()
                        >= self.global_fault_hold_delay
                    ):
                        self.enter_pause("global localization lost during %s"
                                         % self.current_waypoint["name"])
                        return

            dxy, z_error, source = self.waypoint_error()
            rospy.loginfo_throttle(
                0.5,
                "course goal %s error: dxy=%.2fm z=%.2fm source=%s",
                self.current_waypoint["name"], dxy, z_error, source)
            if self.current_waypoint["behavior"] == "pass_through":
                (switch_ready, missed_plane, signed_distance,
                 lateral_distance, center_distance) = (
                    self.pass_through_switch_status())
                rospy.loginfo_throttle(
                    0.5,
                    "course pass-through %s: center=%.2fm plane=%.2fm "
                    "lateral=%.2fm switch=%s",
                    self.current_waypoint["name"], center_distance,
                    signed_distance, lateral_distance, switch_ready)
                if missed_plane:
                    next_name = self.waypoints[self.waypoint_index + 1]["name"]
                    rospy.logerr(
                        "course pass-through %s crossed center plane with %.2fm "
                        "lateral error (limit %.2fm); continuing to %s instead "
                        "of holding inside the gate",
                        self.current_waypoint["name"],
                        lateral_distance,
                        self.current_waypoint["pass_through_lateral_tolerance"],
                        next_name,
                    )
                    self.complete_waypoint()
                    return
                if switch_ready:
                    self.complete_waypoint()
                    return
            else:
                velocity_ready, horizontal_speed, vertical_speed = (
                    self.stop_velocity_status())
                rospy.loginfo_throttle(
                    0.5,
                    "course stop %s speed: horizontal=%.3fm/s vertical=%.3fm/s ready=%s",
                    self.current_waypoint["name"], horizontal_speed,
                    vertical_speed, velocity_ready)
                if (
                        self.waypoint_position_reached(dxy, z_error)
                        and velocity_ready):
                    if self.goal_reached_since == rospy.Time(0):
                        self.goal_reached_since = rospy.Time.now()
                    if (
                        (rospy.Time.now() - self.goal_reached_since).to_sec()
                        >= self.current_waypoint["settle_time"]
                    ):
                        self.complete_waypoint()
                        return
                else:
                    self.goal_reached_since = rospy.Time(0)
            if self.waypoint_age() > self.current_waypoint["timeout"]:
                self.fail("waypoint timeout: %s" % self.current_waypoint["name"])
            return

        if self.state == self.RUN_ACTION:
            if self.mavros_state.mode != "OFFBOARD" or not self.mavros_state.armed:
                self.fail("lost OFFBOARD during waypoint action")
                return
            if not self.monitor_navigation_inputs_or_hold(self.RUN_ACTION):
                return
            self.run_action()
            return

        if self.state == self.PAUSE_HOLD:
            rospy.set_param(self.adapter_enabled_param, True)
            self.force_hold_pub.publish(Bool(data=True))
            if not self.monitor_navigation_inputs_or_hold(self.PAUSE_HOLD):
                return
            if self.global_ready(False):
                if self.global_recovered_since == rospy.Time(0):
                    self.global_recovered_since = rospy.Time.now()
                if (
                    (rospy.Time.now() - self.global_recovered_since).to_sec()
                    >= self.global_recovery_settle
                ):
                    self.force_hold_pub.publish(Bool(data=False))
                    self.last_goal_publish_time = rospy.Time(0)
                    self.transition(self.LOAD_WAYPOINT)
                    return
            else:
                self.global_recovered_since = rospy.Time(0)
            if self.state_age() > self.pause_timeout:
                self.fail("global localization recovery timeout")
            return

        if self.state == self.SENSOR_FAULT_HOLD:
            if self.sensor_fault_direct_hold:
                rospy.set_param(self.adapter_enabled_param, False)
                self.force_hold_pub.publish(Bool(data=False))
                self.publish_hold()
            else:
                rospy.set_param(self.adapter_enabled_param, True)
                self.force_hold_pub.publish(Bool(data=True))
            rospy.logerr_throttle(
                2.0, "course SENSOR_FAULT_HOLD: %s; use RC to take over",
                self.failure_reason)
            return

        if self.state == self.LAND:
            rospy.set_param(self.adapter_enabled_param, False)
            self.force_hold_pub.publish(Bool(data=False))
            if self.mavros_state.mode == "AUTO.LAND":
                if not self.mavros_state.armed:
                    self.publish_status(done=True, failed=False)
                    self.transition(self.DONE)
                else:
                    rospy.loginfo_throttle(5.0, "course AUTO.LAND active")
                return
            self.publish_hold()
            now = rospy.Time.now()
            if (now - self.last_land_mode_request) > rospy.Duration(1.0):
                try:
                    response = self.set_mode_client(custom_mode="AUTO.LAND")
                    rospy.logwarn(
                        "course AUTO.LAND request: accepted=%s",
                        getattr(response, "mode_sent", False))
                except rospy.ServiceException as exc:
                    rospy.logwarn_throttle(2.0, "set AUTO.LAND failed: %s", exc)
                self.last_land_mode_request = now
            if self.state_age() > self.land_timeout:
                self.fail("AUTO.LAND timeout")
            return

        if self.state == self.FAILED:
            rospy.set_param(self.adapter_enabled_param, False)
            self.force_hold_pub.publish(Bool(data=False))
            if self.mavros_state.mode == "OFFBOARD" and self.mavros_state.armed:
                self.publish_hold()
            rospy.logerr_throttle(5.0, "course FAILED: %s", self.failure_reason)
            return

        if self.state == self.ABORT:
            rospy.set_param(self.adapter_enabled_param, False)
            self.force_hold_pub.publish(Bool(data=False))
            return

        if self.state == self.DONE:
            self.publish_status(done=True, failed=False)

    def spin(self):
        rate = rospy.Rate(self.loop_rate)
        while not rospy.is_shutdown():
            self.step()
            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("course_mission_manager")
    CourseMissionManager().spin()
