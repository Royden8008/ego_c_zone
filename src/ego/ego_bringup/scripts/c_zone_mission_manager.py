#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math

import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import CommandBool, SetMode
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Empty, String


def yaw_from_quat(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def wrap_pi(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def distance_xy(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


class CZoneMissionManager:
    WAIT_READY = "WAIT_READY"
    TAKEOFF = "TAKEOFF"
    ADAPTER_HOLD = "ADAPTER_HOLD"
    SEND_GOAL = "SEND_GOAL"
    EGO_FLIGHT = "EGO_FLIGHT"
    SENSOR_FAULT_HOLD = "SENSOR_FAULT_HOLD"
    LAND = "LAND"
    HOLD = "HOLD"
    DONE = "DONE"
    FAILED = "FAILED"

    def __init__(self):
        self.mavros_odom_topic = rospy.get_param(
            "~mavros_odom_topic", "/mavros/local_position/odom")
        self.ego_odom_topic = rospy.get_param("~ego_odom_topic", "/Odometry")
        self.cloud_topic = rospy.get_param("~cloud_topic", "/cloud_registered")
        self.goal_topic = rospy.get_param("~goal_topic", "/move_base_simple/goal")
        self.setpoint_topic = rospy.get_param(
            "~setpoint_topic", "/mavros/setpoint_raw/local")
        self.adapter_enabled_param = rospy.get_param(
            "~adapter_enabled_param", "/position_cmd_adapter/enabled")
        self.force_hold_topic = rospy.get_param(
            "~force_hold_topic", "/position_cmd_adapter/force_hold")
        self.ego_stop_topic = rospy.get_param(
            "~ego_stop_topic", "/drone_0_planning/stop")

        self.loop_rate = float(rospy.get_param("~loop_rate", 30.0))
        self.takeoff_delay = float(rospy.get_param("~takeoff_delay", 5.0))
        self.takeoff_timeout = float(rospy.get_param("~takeoff_timeout", 20.0))
        self.cruise_z = float(rospy.get_param("~cruise_z", 1.35))
        self.altitude_tol = float(rospy.get_param("~altitude_tol", 0.05))
        self.flight_z_min = float(rospy.get_param("~flight_z_min", 1.15))
        self.flight_z_max = float(rospy.get_param("~flight_z_max", 1.50))
        self.handover_z_margin = float(rospy.get_param("~handover_z_margin", 0.10))
        self.takeoff_settle_time = float(rospy.get_param("~takeoff_settle_time", 0.5))
        self.takeoff_vertical_speed_max = float(
            rospy.get_param("~takeoff_vertical_speed_max", 0.15))
        self.initial_z_abs_limit = float(rospy.get_param("~initial_z_abs_limit", 0.15))
        self.goal_tolerance = float(rospy.get_param("~goal_tolerance", 0.35))
        self.goal_z_tolerance = float(rospy.get_param("~goal_z_tolerance", 0.35))
        self.goal_settle = float(rospy.get_param("~goal_settle", 1.0))
        self.goal_timeout = float(rospy.get_param("~goal_timeout", 90.0))
        self.adapter_handover_time = float(
            rospy.get_param("~adapter_handover_time", 0.5))
        self.adapter_handover_timeout = float(
            rospy.get_param("~adapter_handover_timeout", 2.0))
        self.goal_prestream_time = float(rospy.get_param("~goal_prestream_time", 0.8))
        self.goal_publish_rate = float(rospy.get_param("~goal_publish_rate", 5.0))
        self.land_after_goal = self.param_bool("~land_after_goal", True)
        self.land_timeout = float(rospy.get_param("~land_timeout", 60.0))
        self.setpoint_timeout = float(rospy.get_param("~setpoint_timeout", 0.5))
        self.require_velocity_valid = self.param_bool("~require_velocity_valid", True)
        self.velocity_timeout = float(rospy.get_param("~velocity_timeout", 0.3))
        self.velocity_fault_hold_delay = float(
            rospy.get_param("~velocity_fault_hold_delay", 0.5))

        self.require_cloud = self.param_bool("~require_cloud", True)
        self.cloud_timeout = float(rospy.get_param("~cloud_timeout", 1.0))
        self.odom_timeout = float(rospy.get_param("~odom_timeout", 0.5))
        self.require_frame_consistency = self.param_bool(
            "~require_frame_consistency", True)
        self.frame_error_limit = float(rospy.get_param("~frame_error_limit", 1.0))
        self.frame_yaw_error_limit = math.radians(
            float(rospy.get_param("~frame_yaw_error_limit_deg", 20.0)))

        self.goal_mode = str(rospy.get_param("~goal_mode", "relative")).strip().lower()
        self.goal_dx = float(rospy.get_param("~goal_dx", 4.0))
        self.goal_dy = float(rospy.get_param("~goal_dy", 0.0))
        self.goal_dyaw = math.radians(float(rospy.get_param("~goal_dyaw_deg", 0.0)))
        self.goal_x = float(rospy.get_param("~goal_x", 4.0))
        self.goal_y = float(rospy.get_param("~goal_y", 0.0))
        self.goal_yaw = float(rospy.get_param("~goal_yaw", 0.0))
        self.goal_frame = rospy.get_param("~goal_frame", "world")

        self.state = self.WAIT_READY
        self.state_enter_time = rospy.Time.now()
        self.last_log_state = None
        self.last_mode_request = rospy.Time(0)
        self.last_arm_request = rospy.Time(0)
        self.last_land_mode_request = rospy.Time(0)
        self.last_goal_publish_time = rospy.Time(0)
        self.last_setpoint_time = rospy.Time(0)
        self.goal_reached_time = rospy.Time(0)
        self.takeoff_ready_since = rospy.Time(0)

        self.mavros_state = State()
        self.mavros_odom = None
        self.ego_odom = None
        self.last_mavros_odom_time = rospy.Time(0)
        self.last_ego_odom_time = rospy.Time(0)
        self.last_cloud_time = rospy.Time(0)
        self.last_valid_velocity_stamp = rospy.Time(0)
        self.ego_velocity_valid = False
        self.velocity_invalid_since = rospy.Time(0)
        self.adapter_fault = False
        self.adapter_active = False
        self.adapter_holding = True

        self.init_mavros = None
        self.init_ego = None
        self.takeoff_target = None
        self.ego_takeoff_target_z = None
        self.resolved_goal = None
        self.hold_pose = None
        self.failure_reason = ""
        self.ego_stop_sent = False

        self.setpoint_pub = rospy.Publisher(
            self.setpoint_topic, PositionTarget, queue_size=20)
        self.goal_pub = rospy.Publisher(self.goal_topic, PoseStamped, queue_size=1, latch=True)
        self.state_pub = rospy.Publisher("~state", String, queue_size=1, latch=True)
        self.done_pub = rospy.Publisher("~done", Bool, queue_size=1, latch=True)
        self.failed_pub = rospy.Publisher("~failed", Bool, queue_size=1, latch=True)
        self.force_hold_pub = rospy.Publisher(
            self.force_hold_topic, Bool, queue_size=1, latch=True)
        self.ego_stop_pub = rospy.Publisher(
            self.ego_stop_topic, Empty, queue_size=1)

        rospy.Subscriber("/mavros/state", State, self.state_cb, queue_size=10)
        rospy.Subscriber(self.mavros_odom_topic, Odometry, self.mavros_odom_cb, queue_size=20)
        rospy.Subscriber(self.ego_odom_topic, Odometry, self.ego_odom_cb, queue_size=20)
        rospy.Subscriber(self.cloud_topic, PointCloud2, self.cloud_cb, queue_size=2)
        rospy.Subscriber(self.setpoint_topic, PositionTarget, self.setpoint_cb, queue_size=30)
        rospy.Subscriber("/position_cmd_adapter/fault", Bool, self.adapter_fault_cb, queue_size=1)
        rospy.Subscriber("/position_cmd_adapter/active", Bool, self.adapter_active_cb, queue_size=1)
        rospy.Subscriber("/position_cmd_adapter/holding", Bool, self.adapter_holding_cb, queue_size=1)

        rospy.set_param(self.adapter_enabled_param, False)
        self.force_hold_pub.publish(Bool(data=False))
        self.publish_status(done=False, failed=False)

        rospy.logwarn("c_zone_mission_manager waiting for MAVROS services")
        rospy.wait_for_service("/mavros/cmd/arming")
        rospy.wait_for_service("/mavros/set_mode")
        self.arming_client = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
        self.set_mode_client = rospy.ServiceProxy("/mavros/set_mode", SetMode)
        rospy.logwarn("c_zone_mission_manager ready")

    @staticmethod
    def param_bool(name, default=False):
        value = rospy.get_param(name, default)
        if isinstance(value, str):
            return value.strip().lower() in ("true", "1", "yes", "on")
        return bool(value)

    def state_cb(self, msg):
        previous_mode = self.mavros_state.mode
        self.mavros_state = msg
        if previous_mode == "OFFBOARD" and msg.mode != "OFFBOARD":
            self.cancel_ego_target(
                "PX4 mode exited OFFBOARD: %s" % (msg.mode or "UNKNOWN")
            )

    def mavros_odom_cb(self, msg):
        self.mavros_odom = msg
        self.last_mavros_odom_time = rospy.Time.now()

    def ego_odom_cb(self, msg):
        self.ego_odom = msg
        self.last_ego_odom_time = rospy.Time.now()
        linear = msg.twist.twist.linear
        self.ego_velocity_valid = all(
            math.isfinite(v) for v in (linear.x, linear.y, linear.z)
        ) and msg.header.stamp != rospy.Time(0)
        if self.ego_velocity_valid:
            self.last_valid_velocity_stamp = msg.header.stamp

    def cloud_cb(self, _msg):
        self.last_cloud_time = rospy.Time.now()

    def velocity_is_fresh(self):
        if not self.require_velocity_valid:
            return True
        if not self.ego_velocity_valid or self.last_valid_velocity_stamp == rospy.Time(0):
            return False
        now = rospy.Time.now()
        source_age = (now - self.last_valid_velocity_stamp).to_sec()
        receive_age = (now - self.last_ego_odom_time).to_sec()
        return -0.05 <= source_age <= self.velocity_timeout and receive_age <= self.velocity_timeout

    def velocity_ready_for(self, transition_name):
        if self.velocity_is_fresh():
            return True
        rospy.logerr_throttle(
            0.5,
            "C mission blocking %s: /Odometry velocity invalid or stale",
            transition_name,
        )
        return False

    def monitor_velocity_or_hold(self, context):
        if self.velocity_is_fresh():
            self.velocity_invalid_since = rospy.Time(0)
            return True

        now = rospy.Time.now()
        if self.velocity_invalid_since == rospy.Time(0):
            self.velocity_invalid_since = now
        invalid_age = (now - self.velocity_invalid_since).to_sec()
        rospy.logerr_throttle(
            0.5,
            "C mission velocity invalid in %s for %.2fs; hold threshold %.2fs",
            context,
            invalid_age,
            self.velocity_fault_hold_delay,
        )
        if invalid_age >= self.velocity_fault_hold_delay:
            rospy.set_param(self.adapter_enabled_param, True)
            self.force_hold_pub.publish(Bool(data=True))
            self.failure_reason = (
                "FAST-LIO velocity invalid or stale in %s" % context
            )
            self.publish_status(done=False, failed=True)
            self.transition(self.SENSOR_FAULT_HOLD)
        return False

    def setpoint_cb(self, _msg):
        self.last_setpoint_time = rospy.Time.now()

    def adapter_fault_cb(self, msg):
        self.adapter_fault = bool(msg.data)

    def adapter_active_cb(self, msg):
        self.adapter_active = bool(msg.data)

    def adapter_holding_cb(self, msg):
        self.adapter_holding = bool(msg.data)

    def publish_status(self, done=None, failed=None):
        self.state_pub.publish(String(data=self.state))
        if done is not None:
            self.done_pub.publish(Bool(data=bool(done)))
        if failed is not None:
            self.failed_pub.publish(Bool(data=bool(failed)))

    def transition(self, new_state):
        rospy.logwarn("c_zone_mission_manager: %s -> %s", self.state, new_state)
        self.state = new_state
        self.state_enter_time = rospy.Time.now()
        if new_state in (self.LAND, self.DONE):
            self.cancel_ego_target("mission entered %s" % new_state)
        self.publish_status()

    def cancel_ego_target(self, reason):
        if self.ego_stop_sent:
            return
        self.ego_stop_pub.publish(Empty())
        self.ego_stop_sent = True
        rospy.logwarn("C mission cancelled EGO target: %s", reason)

    def state_age(self):
        return (rospy.Time.now() - self.state_enter_time).to_sec()

    def fresh(self, stamp, timeout):
        return stamp != rospy.Time(0) and (rospy.Time.now() - stamp).to_sec() <= timeout

    def ready_inputs(self):
        if not self.mavros_state.connected:
            rospy.loginfo_throttle(2.0, "C mission waiting for MAVROS connection")
            return False
        if not self.fresh(self.last_mavros_odom_time, self.odom_timeout):
            rospy.loginfo_throttle(2.0, "C mission waiting for fresh %s", self.mavros_odom_topic)
            return False
        if not self.fresh(self.last_ego_odom_time, self.odom_timeout):
            rospy.loginfo_throttle(2.0, "C mission waiting for fresh %s", self.ego_odom_topic)
            return False
        if self.require_cloud and not self.fresh(self.last_cloud_time, self.cloud_timeout):
            rospy.loginfo_throttle(2.0, "C mission waiting for fresh %s", self.cloud_topic)
            return False
        if not self.velocity_is_fresh():
            rospy.loginfo_throttle(
                1.0, "C mission waiting for finite, fresh velocity in %s", self.ego_odom_topic)
            return False
        return True

    def frame_consistency_ok(self):
        if not self.require_frame_consistency:
            return True
        mp = self.mavros_odom.pose.pose.position
        ep = self.ego_odom.pose.pose.position
        pos_err = math.sqrt((mp.x - ep.x) ** 2 + (mp.y - ep.y) ** 2 + (mp.z - ep.z) ** 2)
        myaw = yaw_from_quat(self.mavros_odom.pose.pose.orientation)
        eyaw = yaw_from_quat(self.ego_odom.pose.pose.orientation)
        yaw_err = abs(wrap_pi(myaw - eyaw))
        if pos_err <= self.frame_error_limit and yaw_err <= self.frame_yaw_error_limit:
            rospy.loginfo(
                "C mission frame check ok: pos_err=%.2fm yaw_err=%.1fdeg",
                pos_err,
                math.degrees(yaw_err),
            )
            return True
        self.failure_reason = (
            "EGO /Odometry and MAVROS local odom mismatch: "
            "pos_err=%.2fm yaw_err=%.1fdeg" % (pos_err, math.degrees(yaw_err))
        )
        rospy.logerr("%s", self.failure_reason)
        return False

    def capture_initial_pose(self):
        mp = self.mavros_odom.pose.pose.position
        myaw = yaw_from_quat(self.mavros_odom.pose.pose.orientation)
        ep = self.ego_odom.pose.pose.position
        eyaw = yaw_from_quat(self.ego_odom.pose.pose.orientation)

        self.init_mavros = (mp.x, mp.y, mp.z, myaw)
        self.init_ego = (ep.x, ep.y, ep.z, eyaw)
        self.takeoff_target = (mp.x, mp.y, self.cruise_z, myaw)
        self.ego_takeoff_target_z = self.cruise_z
        self.resolved_goal = self.resolve_goal()
        self.hold_pose = self.takeoff_target

        if abs(mp.z) > self.initial_z_abs_limit or abs(ep.z) > self.initial_z_abs_limit:
            self.failure_reason = (
                "absolute height requires near-zero initial z: MAVROS %.2fm EGO %.2fm limit %.2fm"
                % (mp.z, ep.z, self.initial_z_abs_limit)
            )
            return False

        if self.handover_z_margin < 0.0 or self.flight_z_min >= self.flight_z_max:
            self.failure_reason = (
                "invalid flight height configuration: min %.2fm max %.2fm margin %.2fm"
                % (self.flight_z_min, self.flight_z_max, self.handover_z_margin)
            )
            return False

        min_handover_z = self.flight_z_min + self.handover_z_margin
        max_handover_z = self.flight_z_max - self.handover_z_margin
        if min_handover_z >= max_handover_z:
            self.failure_reason = (
                "invalid handover height range: min %.2fm max %.2fm"
                % (min_handover_z, max_handover_z)
            )
            return False
        if not min_handover_z <= self.takeoff_target[2] <= max_handover_z:
            self.failure_reason = (
                "MAVROS takeoff target z %.2fm outside handover range [%.2f, %.2f]m"
                % (self.takeoff_target[2], min_handover_z, max_handover_z)
            )
            return False
        if not min_handover_z <= self.ego_takeoff_target_z <= max_handover_z:
            self.failure_reason = (
                "EGO takeoff target z %.2fm outside handover range [%.2f, %.2f]m"
                % (self.ego_takeoff_target_z, min_handover_z, max_handover_z)
            )
            return False

        rospy.set_param("~resolved_goal_x", self.resolved_goal[0])
        rospy.set_param("~resolved_goal_y", self.resolved_goal[1])
        rospy.set_param("~resolved_goal_yaw", self.resolved_goal[2])
        rospy.set_param("~takeoff_target_z", self.takeoff_target[2])

        rospy.logwarn(
            "C mission initial MAVROS=(%.2f,%.2f,%.2f,%.1fdeg) "
            "EGO=(%.2f,%.2f,%.2f,%.1fdeg)",
            mp.x,
            mp.y,
            mp.z,
            math.degrees(myaw),
            ep.x,
            ep.y,
            ep.z,
            math.degrees(eyaw),
        )
        rospy.logwarn(
            "C mission resolved goal: mode=%s x=%.2f y=%.2f yaw=%.1fdeg cruise_z=%.2f",
            self.goal_mode,
            self.resolved_goal[0],
            self.resolved_goal[1],
            math.degrees(self.resolved_goal[2]),
            self.cruise_z,
        )
        return True

    def resolve_goal(self):
        mode = self.goal_mode
        if mode in ("abs", "absolute"):
            return self.goal_x, self.goal_y, self.goal_yaw
        if mode not in ("rel", "relative"):
            rospy.logwarn("Unsupported goal_mode=%s, falling back to relative", mode)

        ox, oy, _oz, oyaw = self.init_ego
        cy = math.cos(oyaw)
        sy = math.sin(oyaw)
        gx = ox + cy * self.goal_dx - sy * self.goal_dy
        gy = oy + sy * self.goal_dx + cy * self.goal_dy
        gyaw = wrap_pi(oyaw + self.goal_dyaw)
        return gx, gy, gyaw

    def make_position_sp(self, x, y, z, yaw):
        sp = PositionTarget()
        sp.header.stamp = rospy.Time.now()
        sp.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        sp.type_mask = (
            PositionTarget.IGNORE_VX
            | PositionTarget.IGNORE_VY
            | PositionTarget.IGNORE_VZ
            | PositionTarget.IGNORE_AFX
            | PositionTarget.IGNORE_AFY
            | PositionTarget.IGNORE_AFZ
            | PositionTarget.FORCE
            | PositionTarget.IGNORE_YAW_RATE
        )
        sp.position.x = x
        sp.position.y = y
        sp.position.z = z
        sp.yaw = yaw
        return sp

    def publish_position(self, x, y, z, yaw):
        self.setpoint_pub.publish(self.make_position_sp(x, y, z, yaw))

    def publish_hold(self):
        if self.hold_pose is None and self.mavros_odom is not None:
            p = self.mavros_odom.pose.pose.position
            yaw = yaw_from_quat(self.mavros_odom.pose.pose.orientation)
            self.hold_pose = (p.x, p.y, p.z, yaw)
        if self.hold_pose is not None:
            self.publish_position(*self.hold_pose)

    def capture_hold_pose(self):
        if self.mavros_odom is None:
            return
        p = self.mavros_odom.pose.pose.position
        yaw = yaw_from_quat(self.mavros_odom.pose.pose.orientation)
        self.hold_pose = (p.x, p.y, p.z, yaw)

    def publish_goal(self):
        gx, gy, gyaw = self.resolved_goal
        goal = PoseStamped()
        goal.header.stamp = rospy.Time.now()
        goal.header.frame_id = self.goal_frame
        goal.pose.position.x = gx
        goal.pose.position.y = gy
        goal.pose.position.z = 0.0
        goal.pose.orientation.z = math.sin(gyaw * 0.5)
        goal.pose.orientation.w = math.cos(gyaw * 0.5)
        self.goal_pub.publish(goal)

    def request_offboard_and_arm(self):
        now = rospy.Time.now()
        if (
            self.mavros_state.mode != "OFFBOARD"
            and (now - self.last_mode_request) > rospy.Duration(2.0)
        ):
            try:
                self.set_mode_client(custom_mode="OFFBOARD")
                rospy.logwarn("C mission request OFFBOARD")
            except rospy.ServiceException as exc:
                rospy.logwarn_throttle(2.0, "set OFFBOARD failed: %s", exc)
            self.last_mode_request = now
            return

        if (
            self.mavros_state.mode == "OFFBOARD"
            and not self.mavros_state.armed
            and (now - self.last_arm_request) > rospy.Duration(1.0)
        ):
            try:
                self.arming_client(value=True)
                rospy.logwarn("C mission request arm")
            except rospy.ServiceException as exc:
                rospy.logwarn_throttle(2.0, "arming failed: %s", exc)
            self.last_arm_request = now

    def altitude_reached(self):
        if self.mavros_odom is None or self.ego_odom is None or self.takeoff_target is None:
            self.takeoff_ready_since = rospy.Time(0)
            return False

        if (
            not self.fresh(self.last_mavros_odom_time, self.odom_timeout)
            or not self.fresh(self.last_ego_odom_time, self.odom_timeout)
        ):
            self.takeoff_ready_since = rospy.Time(0)
            rospy.logwarn_throttle(1.0, "C mission takeoff waiting for fresh MAVROS/EGO odom")
            return False

        now = rospy.Time.now()
        mavros_z = self.mavros_odom.pose.pose.position.z
        ego_z = self.ego_odom.pose.pose.position.z
        vz = self.mavros_odom.twist.twist.linear.z
        min_handover_z = self.flight_z_min + self.handover_z_margin
        max_handover_z = self.flight_z_max - self.handover_z_margin
        ready = (
            abs(mavros_z - self.takeoff_target[2]) <= self.altitude_tol
            and abs(ego_z - self.ego_takeoff_target_z) <= self.altitude_tol
            and min_handover_z <= mavros_z <= max_handover_z
            and min_handover_z <= ego_z <= max_handover_z
            and abs(vz) <= self.takeoff_vertical_speed_max
        )

        if not ready:
            self.takeoff_ready_since = rospy.Time(0)
            rospy.loginfo_throttle(
                1.0,
                "C mission takeoff settling: mavros_z=%.2f target=%.2f ego_z=%.2f "
                "ego_target=%.2f range=[%.2f,%.2f] vz=%.2f",
                mavros_z,
                self.takeoff_target[2],
                ego_z,
                self.ego_takeoff_target_z,
                min_handover_z,
                max_handover_z,
                vz,
            )
            return False

        if self.takeoff_ready_since == rospy.Time(0):
            self.takeoff_ready_since = now
            return self.takeoff_settle_time <= 0.0

        return (now - self.takeoff_ready_since).to_sec() >= self.takeoff_settle_time

    def goal_reached(self):
        if self.ego_odom is None or self.mavros_odom is None or self.resolved_goal is None:
            return False
        ep = self.ego_odom.pose.pose.position
        mp = self.mavros_odom.pose.pose.position
        dxy = distance_xy((ep.x, ep.y), self.resolved_goal)
        z_err = abs(mp.z - self.takeoff_target[2])
        rospy.loginfo_throttle(
            0.5,
            "C mission goal actual_ego=(%.2f,%.2f,%.2f) mavros_z=%.2f "
            "target=(%.2f,%.2f,%.2f) dxy=%.2fm z_err=%.2fm",
            ep.x,
            ep.y,
            ep.z,
            mp.z,
            self.resolved_goal[0],
            self.resolved_goal[1],
            self.takeoff_target[2],
            dxy,
            z_err,
        )
        return dxy <= self.goal_tolerance and z_err <= self.goal_z_tolerance

    def fail(self, reason):
        self.failure_reason = reason
        rospy.logerr("C mission failed: %s", reason)
        rospy.set_param(self.adapter_enabled_param, False)
        self.force_hold_pub.publish(Bool(data=False))
        self.capture_hold_pose()
        self.publish_status(done=False, failed=True)
        self.transition(self.FAILED)

    def step(self):
        if self.state != self.last_log_state:
            rospy.logwarn("c_zone_mission_manager state: %s", self.state)
            self.last_log_state = self.state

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
            self.publish_status(done=False, failed=False)
            self.transition(self.TAKEOFF)
            rospy.logwarn("C mission: %.1fs later request OFFBOARD + arm; RC ready", self.takeoff_delay)
            return

        if self.state == self.TAKEOFF:
            self.publish_position(*self.takeoff_target)
            if self.state_age() >= self.takeoff_delay:
                self.request_offboard_and_arm()

            if (
                self.mavros_state.mode == "OFFBOARD"
                and self.mavros_state.armed
                and self.altitude_reached()
                and self.velocity_ready_for("TAKEOFF -> ADAPTER_HOLD")
            ):
                rospy.set_param(self.adapter_enabled_param, True)
                self.transition(self.ADAPTER_HOLD)
                return

            if self.state_age() > self.takeoff_delay + self.takeoff_timeout:
                self.fail("takeoff timeout")
            return

        if self.state == self.ADAPTER_HOLD:
            rospy.set_param(self.adapter_enabled_param, True)
            if self.adapter_fault:
                self.fail("position_cmd_adapter fault during handover")
                return
            if self.mavros_state.mode != "OFFBOARD" or not self.mavros_state.armed:
                self.fail(
                    "lost OFFBOARD/armed during adapter handover: mode=%s armed=%s"
                    % (self.mavros_state.mode, self.mavros_state.armed)
                )
                return
            if not self.monitor_velocity_or_hold(self.ADAPTER_HOLD):
                return
            if (
                self.adapter_active
                and self.adapter_holding
                and self.state_age() >= self.adapter_handover_time
                and self.velocity_ready_for("ADAPTER_HOLD -> SEND_GOAL")
            ):
                self.last_goal_publish_time = rospy.Time(0)
                self.ego_stop_sent = False
                self.transition(self.SEND_GOAL)
                return
            if self.state_age() > self.adapter_handover_timeout:
                self.fail(
                    "adapter handover timeout: active=%s holding=%s"
                    % (self.adapter_active, self.adapter_holding)
                )
            return

        if self.state == self.SEND_GOAL:
            rospy.set_param(self.adapter_enabled_param, True)
            if self.adapter_fault:
                self.fail("position_cmd_adapter fault before EGO flight")
                return
            if self.mavros_state.mode != "OFFBOARD" or not self.mavros_state.armed:
                self.fail(
                    "lost OFFBOARD/armed while sending goal: mode=%s armed=%s"
                    % (self.mavros_state.mode, self.mavros_state.armed)
                )
                return
            if not self.monitor_velocity_or_hold(self.SEND_GOAL):
                return
            now = rospy.Time.now()
            if (
                self.last_goal_publish_time == rospy.Time(0)
                or (now - self.last_goal_publish_time).to_sec() >= 1.0 / max(self.goal_publish_rate, 1.0)
            ):
                self.publish_goal()
                self.last_goal_publish_time = now

            if self.state_age() >= self.goal_prestream_time:
                self.goal_reached_time = rospy.Time(0)
                self.transition(self.EGO_FLIGHT)
            return

        if self.state == self.EGO_FLIGHT:
            if self.adapter_fault:
                self.fail("position_cmd_adapter fault")
                return
            if not self.monitor_velocity_or_hold(self.EGO_FLIGHT):
                return
            if self.mavros_state.mode != "OFFBOARD" or not self.mavros_state.armed:
                self.fail(
                    "lost OFFBOARD/armed during EGO flight: mode=%s armed=%s"
                    % (self.mavros_state.mode, self.mavros_state.armed)
                )
                return
            setpoint_age = (rospy.Time.now() - self.last_setpoint_time).to_sec()
            if setpoint_age > self.setpoint_timeout:
                self.fail("no setpoint during EGO flight for %.2fs" % setpoint_age)
                return
            if self.goal_reached():
                if self.goal_reached_time == rospy.Time(0):
                    self.goal_reached_time = rospy.Time.now()
                if (rospy.Time.now() - self.goal_reached_time).to_sec() >= self.goal_settle:
                    rospy.logwarn("C mission reached goal; disabling adapter")
                    rospy.set_param(self.adapter_enabled_param, False)
                    self.capture_hold_pose()
                    if self.land_after_goal:
                        self.transition(self.LAND)
                    else:
                        self.transition(self.HOLD)
                return
            self.goal_reached_time = rospy.Time(0)
            if self.state_age() > self.goal_timeout:
                self.fail("EGO goal timeout")
            return

        if self.state == self.SENSOR_FAULT_HOLD:
            rospy.set_param(self.adapter_enabled_param, True)
            self.force_hold_pub.publish(Bool(data=True))
            rospy.logerr_throttle(
                2.0,
                "C mission SENSOR_FAULT_HOLD: %s; switch RC mode to take over",
                self.failure_reason,
            )
            return

        if self.state == self.LAND:
            rospy.set_param(self.adapter_enabled_param, False)
            self.force_hold_pub.publish(Bool(data=False))
            if self.mavros_state.mode == "AUTO.LAND":
                if not self.mavros_state.armed:
                    rospy.logwarn("C mission land complete: disarmed")
                    self.publish_status(done=True, failed=False)
                    self.transition(self.DONE)
                else:
                    rospy.loginfo_throttle(5.0, "C mission AUTO.LAND active; PX4 landing")
                return

            self.publish_hold()
            now = rospy.Time.now()
            if (now - self.last_land_mode_request) > rospy.Duration(1.0):
                try:
                    resp = self.set_mode_client(custom_mode="AUTO.LAND")
                    if getattr(resp, "mode_sent", False):
                        rospy.logwarn("C mission AUTO.LAND request accepted")
                    else:
                        rospy.logwarn_throttle(2.0, "C mission AUTO.LAND request rejected")
                except rospy.ServiceException as exc:
                    rospy.logwarn_throttle(2.0, "set AUTO.LAND failed: %s", exc)
                self.last_land_mode_request = now

            if self.state_age() > self.land_timeout:
                self.fail("AUTO.LAND timeout")
            return

        if self.state == self.HOLD:
            rospy.set_param(self.adapter_enabled_param, False)
            self.publish_hold()
            rospy.loginfo_throttle(5.0, "C mission HOLD; switch RC mode to take over")
            return

        if self.state == self.FAILED:
            rospy.set_param(self.adapter_enabled_param, False)
            self.publish_hold()
            rospy.logerr_throttle(5.0, "C mission FAILED: %s", self.failure_reason)
            return

        if self.state == self.DONE:
            self.publish_status(done=True, failed=False)
            return

    def spin(self):
        rate = rospy.Rate(self.loop_rate)
        while not rospy.is_shutdown():
            self.step()
            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("c_zone_mission_manager")
    CZoneMissionManager().spin()
