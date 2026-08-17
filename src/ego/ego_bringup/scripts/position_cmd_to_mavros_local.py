#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math

import rospy
from mavros_msgs.msg import PositionTarget
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from std_msgs.msg import Bool, Float64MultiArray, UInt64MultiArray


def clamp(value, lo, hi):
    return max(lo, min(hi, value))


def yaw_from_quat(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def valid_quaternion(q):
    values = (q.x, q.y, q.z, q.w)
    if not finite3(values[:3]) or not math.isfinite(q.w):
        return False
    norm = math.sqrt(sum(value * value for value in values))
    return 0.5 <= norm <= 1.5


def finite3(values):
    return all(math.isfinite(v) for v in values)


def norm3(values):
    return math.sqrt(sum(v * v for v in values))


def rotate_child_vector_to_parent(values, orientation):
    """Rotate an Odometry child-frame vector into its header frame."""
    if not finite3(values) or not valid_quaternion(orientation):
        return None

    q_norm = math.sqrt(sum(value * value for value in (
        orientation.x, orientation.y, orientation.z, orientation.w)))
    x = orientation.x / q_norm
    y = orientation.y / q_norm
    z = orientation.z / q_norm
    w = orientation.w / q_norm
    rotation = (
        (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w),
         2.0 * (x * z + y * w)),
        (2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z),
         2.0 * (y * z - x * w)),
        (2.0 * (x * z - y * w), 2.0 * (y * z + x * w),
         1.0 - 2.0 * (x * x + y * y)),
    )
    return [
        sum(rotation[row][column] * values[column] for column in range(3))
        for row in range(3)
    ]


class PositionCmdToMavrosLocal:
    def __init__(self):
        self.enabled = bool(rospy.get_param("~enabled", False))
        self.cmd_topic = rospy.get_param("~cmd_topic", "/position_cmd")
        self.odom_topic = rospy.get_param("~odom_topic", "/mavros/local_position/odom")
        self.setpoint_topic = rospy.get_param(
            "~setpoint_topic", "/mavros/setpoint_raw/local")
        self.output_rate = float(rospy.get_param("~output_rate", 30.0))
        self.command_timeout = float(rospy.get_param("~command_timeout", 0.35))
        self.odom_timeout = float(rospy.get_param("~odom_timeout", 0.5))
        self.max_vel = float(rospy.get_param("~max_vel", 0.7))
        self.max_acc = float(rospy.get_param("~max_acc", 0.5))
        self.command_limit_tolerance = float(
            rospy.get_param("~command_limit_tolerance", 0.01))
        self.max_command_position_jump = float(
            rospy.get_param("~max_command_position_jump", 0.15))
        self.max_replan_start_error = float(
            rospy.get_param("~max_replan_start_error", 0.15))
        self.max_command_velocity_jump = float(
            rospy.get_param("~max_command_velocity_jump", 0.15))
        self.min_z = float(rospy.get_param("~min_z", 0.2))
        self.max_z = float(rospy.get_param("~max_z", 1.8))
        self.hold_height_tolerance = float(
            rospy.get_param("~hold_height_tolerance", 0.05))
        self.expected_frame = rospy.get_param("~expected_frame", "world")
        self.initial_error_limit = float(
            rospy.get_param("~initial_error_limit", 1.5))
        self.reject_large_initial_error = bool(
            rospy.get_param("~reject_large_initial_error", True))
        self.use_velocity_feedforward = bool(
            rospy.get_param("~use_velocity_feedforward", False))
        self.use_accel_feedforward = bool(
            rospy.get_param("~use_accel_feedforward", False))
        self.force_hold_topic = rospy.get_param(
            "~force_hold_topic", "/position_cmd_adapter/force_hold")
        self.height_corridor_ack_topic = str(rospy.get_param(
            "~height_corridor_ack_topic", "")).strip()
        self.goal_trajectory_ack_topic = str(rospy.get_param(
            "~goal_trajectory_ack_topic", "")).strip()
        self.executing_goal_topic = str(rospy.get_param(
            "~executing_goal_topic", "")).strip()
        self.height_corridor_tolerance = float(
            rospy.get_param("~height_corridor_tolerance", 0.01))

        numeric_configuration = (
            self.output_rate,
            self.command_timeout,
            self.odom_timeout,
            self.max_vel,
            self.max_acc,
            self.command_limit_tolerance,
            self.max_command_position_jump,
            self.max_replan_start_error,
            self.max_command_velocity_jump,
            self.min_z,
            self.max_z,
            self.height_corridor_tolerance,
        )
        if (
                not all(math.isfinite(value) for value in numeric_configuration)
                or self.output_rate <= 0.0
                or self.command_timeout <= 0.0
                or self.odom_timeout <= 0.0
                or self.max_vel <= 0.0
                or self.max_acc <= 0.0
                or self.command_limit_tolerance < 0.0
                or self.max_command_position_jump <= 0.0
                or self.max_replan_start_error <= 0.0
                or self.max_command_velocity_jump <= 0.0
                or self.height_corridor_tolerance < 0.0
                or self.min_z >= self.max_z):
            raise rospy.ROSInitException(
                "invalid position_cmd_adapter safety configuration")
        if bool(self.height_corridor_ack_topic) != bool(self.goal_trajectory_ack_topic):
            raise rospy.ROSInitException(
                "height corridor and goal trajectory acknowledgement topics must be enabled together")

        self.odom = None
        self.last_cmd = None
        self.last_cmd_time = rospy.Time(0)
        self.last_odom_time = rospy.Time(0)
        self.last_sp_pos = None
        self.last_sp_vel = [0.0, 0.0, 0.0]
        self.last_sp_trajectory_id = None
        self.hold_pose = None
        self.frame_warned = False
        self.initial_frame_ok = False
        self.force_hold = False
        self.command_fault_latched = False
        self.timeout_hold_active = False
        self.active_height_corridor = None
        self.active_height_corridor_generation = 0
        self.corridor_transition_pending = False
        self.goal_trajectory_ids = {}
        self.acknowledged_goal_trajectories = {}
        self.executing_goal_id = 0
        self.executing_trajectory_id = None

        self.pub = rospy.Publisher(self.setpoint_topic, PositionTarget, queue_size=20)
        self.active_pub = rospy.Publisher("~active", Bool, queue_size=1, latch=True)
        self.holding_pub = rospy.Publisher("~holding", Bool, queue_size=1, latch=True)
        self.fault_pub = rospy.Publisher("~fault", Bool, queue_size=1, latch=True)
        self.executing_goal_pub = (
            rospy.Publisher(
                self.executing_goal_topic, UInt64MultiArray,
                queue_size=1, latch=True)
            if self.executing_goal_topic else None)

        rospy.Subscriber(self.cmd_topic, PositionCommand, self.cmd_cb, queue_size=20)
        rospy.Subscriber(self.odom_topic, Odometry, self.odom_cb, queue_size=20)
        rospy.Subscriber(self.force_hold_topic, Bool, self.force_hold_cb, queue_size=1)
        if self.height_corridor_ack_topic:
            rospy.Subscriber(
                self.height_corridor_ack_topic, Float64MultiArray,
                self.height_corridor_ack_cb, queue_size=5)
            rospy.Subscriber(
                self.goal_trajectory_ack_topic, UInt64MultiArray,
                self.goal_trajectory_ack_cb, queue_size=10)

        self.active_pub.publish(Bool(data=False))
        self.holding_pub.publish(Bool(data=True))
        self.fault_pub.publish(Bool(data=False))
        self.publish_executing_goal()
        rospy.logwarn(
            "position_cmd_adapter ready: enabled=%s cmd=%s odom=%s setpoint=%s",
            self.enabled, self.cmd_topic, self.odom_topic, self.setpoint_topic)

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        if not finite3((p.x, p.y, p.z)) or not valid_quaternion(msg.pose.pose.orientation):
            rospy.logerr_throttle(1.0, "position_cmd_adapter rejecting invalid MAVROS odometry")
            return
        self.odom = msg
        self.last_odom_time = rospy.Time.now()
        if self.hold_pose is None:
            self.capture_hold_from_odom(require_height_band=self.force_hold)

    def cmd_cb(self, msg):
        if msg.header.frame_id and msg.header.frame_id != self.expected_frame and not self.frame_warned:
            rospy.logwarn(
                "position_cmd frame_id=%s, expected %s; verify EGO world and MAVROS local frame alignment",
                msg.header.frame_id, self.expected_frame)
            self.frame_warned = True
        self.last_cmd = msg
        self.last_cmd_time = rospy.Time.now()

    def force_hold_cb(self, msg):
        requested = bool(msg.data)
        if requested and not self.force_hold:
            if self.capture_hold_from_odom(require_height_band=True):
                self.last_sp_pos = list(self.hold_pose[0])
                self.last_sp_vel = [0.0, 0.0, 0.0]
                self.last_sp_trajectory_id = None
                self.fault_pub.publish(Bool(data=False))
                rospy.logerr("position_cmd_adapter forced hold at current MAVROS pose")
            else:
                self.fault_pub.publish(Bool(data=True))
                rospy.logerr(
                    "position_cmd_adapter forced hold could not capture fresh valid MAVROS pose; keeping last verified setpoint")
        elif not requested and self.force_hold:
            self.last_sp_pos = None
            self.last_sp_vel = [0.0, 0.0, 0.0]
            self.last_sp_trajectory_id = None
            self.executing_goal_id = 0
            self.executing_trajectory_id = None
            self.publish_executing_goal()
            self.initial_frame_ok = False
            rospy.logwarn("position_cmd_adapter forced hold released")
        self.force_hold = requested

    def height_corridor_ack_cb(self, msg):
        if len(msg.data) != 3 or not finite3(msg.data):
            rospy.logerr_throttle(1.0, "position_cmd_adapter rejecting malformed corridor ack")
            return
        generation_value, lower, upper = msg.data
        generation = int(round(generation_value))
        if (
                generation < 1
                or abs(generation_value - generation) > 1e-6
                or lower >= upper
                or lower < self.min_z
                or upper > self.max_z):
            rospy.logerr_throttle(1.0, "position_cmd_adapter rejecting invalid corridor ack")
            return
        if generation < self.active_height_corridor_generation:
            return
        if (
                generation == self.active_height_corridor_generation
                and self.active_height_corridor is not None
                and (
                    abs(lower - self.active_height_corridor[0]) > 1e-6
                    or abs(upper - self.active_height_corridor[1]) > 1e-6)):
            rospy.logerr_throttle(
                1.0, "position_cmd_adapter rejecting changed bounds for corridor generation")
            return
        if generation > self.active_height_corridor_generation:
            self.corridor_transition_pending = True
            self.executing_goal_id = 0
            self.executing_trajectory_id = None
            self.goal_trajectory_ids = {
                key: value for key, value in self.goal_trajectory_ids.items()
                if key >= generation
            }
            self.acknowledged_goal_trajectories = {
                key: value
                for key, value in self.acknowledged_goal_trajectories.items()
                if key >= generation
            }
            if self.capture_hold_from_odom(require_height_band=True):
                self.last_sp_pos = list(self.hold_pose[0])
                self.last_sp_vel = [0.0, 0.0, 0.0]
                self.last_sp_trajectory_id = None
        self.active_height_corridor_generation = generation
        self.active_height_corridor = (lower, upper)
        if self.corridor_transition_pending:
            self.publish_executing_goal()
        rospy.logwarn(
            "position_cmd_adapter applied corridor generation %d: %.2f <= z <= %.2f; "
            "waiting for a trajectory acknowledged for this generation",
            generation, lower, upper)

    def goal_trajectory_ack_cb(self, msg):
        if len(msg.data) != 3:
            rospy.logerr_throttle(
                1.0, "position_cmd_adapter rejecting malformed goal trajectory ack")
            return
        generation = int(msg.data[0])
        goal_id = int(msg.data[1])
        trajectory_id = int(msg.data[2])
        if generation < 1 or goal_id < 1 or trajectory_id < 1:
            rospy.logerr_throttle(
                1.0, "position_cmd_adapter rejecting invalid goal trajectory ack")
            return
        if generation < self.active_height_corridor_generation:
            return
        previous = self.goal_trajectory_ids.get(generation)
        if previous is not None:
            if goal_id < previous[0]:
                return
            if goal_id == previous[0] and trajectory_id <= previous[1]:
                return
        self.goal_trajectory_ids[generation] = (goal_id, trajectory_id)
        acknowledged = self.acknowledged_goal_trajectories.setdefault(
            generation, {})
        acknowledged[trajectory_id] = goal_id
        if len(acknowledged) > 8:
            newest_ids = sorted(acknowledged)[-8:]
            self.acknowledged_goal_trajectories[generation] = {
                key: acknowledged[key] for key in newest_ids
            }
        rospy.logwarn(
            "position_cmd_adapter received goal trajectory ack: generation=%d "
            "goal_id=%d trajectory_id=%d",
            generation, goal_id, trajectory_id)

    def odom_is_fresh(self):
        return (
            self.odom is not None
            and self.last_odom_time != rospy.Time(0)
            and (rospy.Time.now() - self.last_odom_time).to_sec() <= self.odom_timeout
        )

    def capture_hold_from_odom(self, require_height_band=False):
        if not self.odom_is_fresh():
            return False
        p = self.odom.pose.pose.position
        q = self.odom.pose.pose.orientation
        if not finite3((p.x, p.y, p.z)) or not valid_quaternion(q):
            return False
        if require_height_band and not (
            self.min_z - self.hold_height_tolerance
            <= p.z
            <= self.max_z + self.hold_height_tolerance
        ):
            rospy.logerr(
                "position_cmd_adapter refusing forced hold height %.2fm outside [%.2f, %.2f]m",
                p.z,
                self.min_z - self.hold_height_tolerance,
                self.max_z + self.hold_height_tolerance,
            )
            return False
        yaw = yaw_from_quat(self.odom.pose.pose.orientation)
        z = p.z if require_height_band else clamp(p.z, self.min_z, self.max_z)
        self.hold_pose = ([p.x, p.y, z], yaw)
        return True

    def command_is_fresh(self, now):
        return (
            self.last_cmd is not None
            and (now - self.last_cmd_time).to_sec() <= self.command_timeout
        )

    def command_matches_current_goal_trajectory(self, cmd):
        if cmd is None:
            return False
        if cmd.trajectory_flag != PositionCommand.TRAJECTORY_STATUS_READY:
            return False
        acknowledgement = self.goal_trajectory_ids.get(
            self.active_height_corridor_generation)
        acknowledged = self.acknowledged_goal_trajectories.get(
            self.active_height_corridor_generation, {})
        return (
            acknowledgement is not None
            and acknowledged.get(int(cmd.trajectory_id)) == acknowledgement[0]
        )

    def publish_executing_goal(self):
        if self.executing_goal_pub is None:
            return
        self.executing_goal_pub.publish(UInt64MultiArray(data=[
            int(self.active_height_corridor_generation),
            int(self.executing_goal_id),
            int(self.executing_trajectory_id or 0),
        ]))

    def set_executing_goal(self, goal_id, trajectory_id):
        goal_id = int(goal_id)
        trajectory_id = int(trajectory_id)
        if (
                self.executing_goal_id == goal_id
                and self.executing_trajectory_id == trajectory_id):
            return
        self.executing_goal_id = goal_id
        self.executing_trajectory_id = trajectory_id
        generation = self.active_height_corridor_generation
        acknowledged = self.acknowledged_goal_trajectories.get(generation)
        if acknowledged is not None:
            self.acknowledged_goal_trajectories[generation] = {
                candidate_trajectory_id: candidate_goal_id
                for candidate_trajectory_id, candidate_goal_id
                in acknowledged.items()
                if (
                    candidate_goal_id > goal_id
                    or (
                        candidate_goal_id == goal_id
                        and candidate_trajectory_id >= trajectory_id
                    )
                )
            }
        self.publish_executing_goal()

    def command_is_authorized_for_course_goal(self, cmd):
        if not self.goal_trajectory_ack_topic:
            return True
        if cmd is None:
            return False
        trajectory_id = int(cmd.trajectory_id)
        if (
                self.executing_goal_id > 0
                and self.executing_trajectory_id is not None
                and trajectory_id == self.executing_trajectory_id):
            return True
        if not self.command_matches_current_goal_trajectory(cmd):
            return False
        generation = self.active_height_corridor_generation
        acknowledged = self.acknowledged_goal_trajectories.get(generation, {})
        goal_id = acknowledged.get(trajectory_id)
        if goal_id is None:
            return False
        if goal_id < self.executing_goal_id:
            return False
        if (
                goal_id == self.executing_goal_id
                and self.executing_trajectory_id is not None
                and trajectory_id < self.executing_trajectory_id):
            return False
        self.set_executing_goal(goal_id, trajectory_id)
        return True

    def command_passes_initial_check(self, cmd):
        if self.initial_frame_ok or not self.reject_large_initial_error:
            self.initial_frame_ok = True
            return True
        if self.odom is None:
            return False
        op = self.odom.pose.pose.position
        err = norm3([
            cmd.position.x - op.x,
            cmd.position.y - op.y,
            cmd.position.z - op.z,
        ])
        if err > self.initial_error_limit:
            rospy.logerr_throttle(
                1.0,
                "position_cmd initial error %.2fm > %.2fm; holding. Check frame/origin before enabling C-zone flight.",
                err, self.initial_error_limit)
            self.fault_pub.publish(Bool(data=True))
            return False
        self.initial_frame_ok = True
        self.fault_pub.publish(Bool(data=False))
        return True

    def replan_start_is_close_to_actual(self, cmd, pos):
        if (
                cmd.trajectory_flag != PositionCommand.TRAJECTORY_STATUS_READY
                or (
                    self.last_sp_trajectory_id is not None
                    and int(cmd.trajectory_id) == self.last_sp_trajectory_id
                )
                or not self.odom_is_fresh()):
            return False

        if self.goal_trajectory_ack_topic:
            acknowledged_trajectory = self.command_matches_current_goal_trajectory(cmd)
            executing_trajectory = (
                self.executing_trajectory_id is not None
                and int(cmd.trajectory_id) == self.executing_trajectory_id)
            if not (acknowledged_trajectory or executing_trajectory):
                return False

        actual = self.odom.pose.pose.position
        if not finite3((actual.x, actual.y, actual.z)):
            return False
        return norm3([
            pos[0] - actual.x,
            pos[1] - actual.y,
            pos[2] - actual.z,
        ]) <= self.max_replan_start_error

    def replan_velocity_is_close_to_actual(self, cmd, vel):
        if not self.odom_is_fresh():
            return False
        actual_child = self.odom.twist.twist.linear
        actual_world = rotate_child_vector_to_parent(
            (actual_child.x, actual_child.y, actual_child.z),
            self.odom.pose.pose.orientation)
        if actual_world is None:
            return False
        return norm3([
            vel[index] - actual_world[index] for index in range(3)
        ]) <= self.max_command_velocity_jump

    def command_validation_error(self, cmd):
        pos = [cmd.position.x, cmd.position.y, cmd.position.z]
        vel = [cmd.velocity.x, cmd.velocity.y, cmd.velocity.z]
        acc = [cmd.acceleration.x, cmd.acceleration.y, cmd.acceleration.z]
        if cmd.trajectory_flag not in (
                PositionCommand.TRAJECTORY_STATUS_READY,
                PositionCommand.TRAJECTORY_STATUS_COMPLETED):
            return "unsupported trajectory status %d" % cmd.trajectory_flag
        if not finite3(pos):
            return "non-finite position"
        if not finite3(vel):
            return "non-finite velocity"
        if self.use_accel_feedforward and not finite3(acc):
            return "non-finite acceleration"
        if not math.isfinite(cmd.yaw):
            return "non-finite yaw"
        if not self.min_z <= pos[2] <= self.max_z:
            return "command z %.3f outside [%.3f, %.3f]" % (
                pos[2], self.min_z, self.max_z)
        if self.height_corridor_ack_topic:
            if self.active_height_corridor is None:
                return "no applied height corridor"
            lower, upper = self.active_height_corridor
            if not (
                    lower - self.height_corridor_tolerance
                    <= pos[2]
                    <= upper + self.height_corridor_tolerance):
                return "command z %.3f outside active corridor [%.3f, %.3f]" % (
                    pos[2], lower, upper)
        if norm3(vel) > self.max_vel + self.command_limit_tolerance:
            return "command speed %.3f exceeds %.3f" % (norm3(vel), self.max_vel)
        if (
                self.use_accel_feedforward
                and norm3(acc) > self.max_acc + self.command_limit_tolerance):
            return "command acceleration %.3f exceeds %.3f" % (
                norm3(acc), self.max_acc)
        if self.last_sp_pos is not None:
            position_jump = norm3([
                pos[index] - self.last_sp_pos[index] for index in range(3)
            ])
            valid_replan_handover = self.replan_start_is_close_to_actual(cmd, pos)
            if (
                    position_jump > self.max_command_position_jump
                    and not valid_replan_handover):
                return "command position jump %.3f exceeds %.3f" % (
                    position_jump, self.max_command_position_jump)
            velocity_jump = norm3([
                vel[index] - self.last_sp_vel[index] for index in range(3)
            ])
            expected_terminal_hold = (
                cmd.trajectory_flag == PositionCommand.TRAJECTORY_STATUS_COMPLETED
                and self.last_sp_trajectory_id is not None
                and int(cmd.trajectory_id) == self.last_sp_trajectory_id
                and norm3(vel) <= self.command_limit_tolerance
            )
            if (
                    velocity_jump > self.max_command_velocity_jump
                    and not expected_terminal_hold
                    and not (
                        valid_replan_handover
                        and self.replan_velocity_is_close_to_actual(cmd, vel)
                    )):
                return "command velocity jump %.3f exceeds %.3f" % (
                    velocity_jump, self.max_command_velocity_jump)
        return ""

    def latch_command_fault(self, reason):
        if not self.command_fault_latched:
            if self.capture_hold_from_odom(require_height_band=True):
                self.last_sp_pos = list(self.hold_pose[0])
                self.last_sp_vel = [0.0, 0.0, 0.0]
                self.last_sp_trajectory_id = None
            self.command_fault_latched = True
            rospy.logerr("position_cmd_adapter command fault latched: %s", reason)
        self.fault_pub.publish(Bool(data=True))

    def make_position_target(self, pos, yaw, vel=None, acc=None):
        msg = PositionTarget()
        msg.header.stamp = rospy.Time.now()
        msg.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        msg.type_mask = (
            PositionTarget.IGNORE_VX
            | PositionTarget.IGNORE_VY
            | PositionTarget.IGNORE_VZ
            | PositionTarget.IGNORE_AFX
            | PositionTarget.IGNORE_AFY
            | PositionTarget.IGNORE_AFZ
            | PositionTarget.FORCE
            | PositionTarget.IGNORE_YAW_RATE
        )
        if self.use_velocity_feedforward and vel is not None:
            msg.type_mask &= ~(
                PositionTarget.IGNORE_VX
                | PositionTarget.IGNORE_VY
                | PositionTarget.IGNORE_VZ
            )
            msg.velocity.x, msg.velocity.y, msg.velocity.z = vel
        if self.use_accel_feedforward and acc is not None:
            msg.type_mask &= ~(
                PositionTarget.IGNORE_AFX
                | PositionTarget.IGNORE_AFY
                | PositionTarget.IGNORE_AFZ
                | PositionTarget.FORCE
            )
            msg.acceleration_or_force.x, msg.acceleration_or_force.y, msg.acceleration_or_force.z = acc
        msg.position.x, msg.position.y, msg.position.z = pos
        msg.yaw = yaw
        return msg

    def desired_from_cmd(self, cmd):
        pos = [cmd.position.x, cmd.position.y, cmd.position.z]
        vel = [cmd.velocity.x, cmd.velocity.y, cmd.velocity.z]
        acc = [cmd.acceleration.x, cmd.acceleration.y, cmd.acceleration.z]
        if self.command_validation_error(cmd):
            return None
        yaw = cmd.yaw if math.isfinite(cmd.yaw) else (
            self.hold_pose[1] if self.hold_pose is not None else 0.0)
        if not self.use_accel_feedforward:
            acc = [0.0, 0.0, 0.0]
        return pos, vel, acc, yaw

    def begin_command_hold(self):
        if self.timeout_hold_active:
            return
        if self.capture_hold_from_odom(require_height_band=True):
            self.last_sp_pos = list(self.hold_pose[0])
            self.last_sp_vel = [0.0, 0.0, 0.0]
            self.last_sp_trajectory_id = None
        self.timeout_hold_active = True

    def step(self, _event):
        self.enabled = bool(rospy.get_param("~enabled", self.enabled))
        now = rospy.Time.now()
        if not self.enabled:
            self.active_pub.publish(Bool(data=False))
            self.last_sp_pos = None
            self.last_sp_vel = [0.0, 0.0, 0.0]
            self.last_sp_trajectory_id = None
            self.set_executing_goal(0, 0)
            self.initial_frame_ok = False
            self.command_fault_latched = False
            self.timeout_hold_active = False
            self.fault_pub.publish(Bool(data=False))
            self.capture_hold_from_odom()
            return

        if self.last_sp_pos is None and self.capture_hold_from_odom(
                require_height_band=self.force_hold):
            self.last_sp_pos = list(self.hold_pose[0])
            self.last_sp_vel = [0.0, 0.0, 0.0]

        if self.corridor_transition_pending and not self.force_hold:
            cmd_fresh = self.command_is_fresh(now)
            new_trajectory = self.command_matches_current_goal_trajectory(self.last_cmd)
            validation_error = (
                self.command_validation_error(self.last_cmd)
                if cmd_fresh and new_trajectory else "")
            if (
                    cmd_fresh
                    and new_trajectory
                    and not validation_error):
                acknowledgement = self.goal_trajectory_ids[
                    self.active_height_corridor_generation]
                self.set_executing_goal(
                    acknowledgement[0], acknowledgement[1])
                self.corridor_transition_pending = False
                self.last_sp_pos = None
                self.last_sp_vel = [0.0, 0.0, 0.0]
                self.last_sp_trajectory_id = None
                self.initial_frame_ok = False
                rospy.logwarn(
                    "position_cmd_adapter corridor generation %d received its first valid "
                    "new trajectory command: trajectory_id=%d",
                    self.active_height_corridor_generation,
                    int(self.last_cmd.trajectory_id))
            else:
                wait_reason = (
                    "command stale" if not cmd_fresh
                    else "trajectory not acknowledged or not ready"
                    if not new_trajectory
                    else validation_error)
                rospy.logwarn_throttle(
                    0.5,
                    "position_cmd_adapter waiting for a valid new trajectory in corridor "
                    "generation %d: expected_id=%s current_id=%s fresh=%s reason=%s",
                    self.active_height_corridor_generation,
                    str(self.goal_trajectory_ids.get(
                        self.active_height_corridor_generation)),
                    str(int(self.last_cmd.trajectory_id))
                    if self.last_cmd is not None else "none",
                    cmd_fresh, wait_reason)

        if self.force_hold or self.corridor_transition_pending:
            if self.hold_pose is None and not self.capture_hold_from_odom(
                    require_height_band=True):
                rospy.logerr_throttle(1.0, "position_cmd_adapter forced hold waiting for odom")
                return
            pos, yaw = self.hold_pose
            self.last_sp_pos = list(pos)
            self.last_sp_vel = [0.0, 0.0, 0.0]
            self.last_sp_trajectory_id = None
            self.pub.publish(self.make_position_target(pos, yaw))
            self.active_pub.publish(Bool(data=True))
            self.holding_pub.publish(Bool(data=True))
            return

        if self.command_fault_latched:
            if self.hold_pose is None:
                self.capture_hold_from_odom(require_height_band=True)
            if self.hold_pose is not None:
                pos, yaw = self.hold_pose
                self.pub.publish(self.make_position_target(pos, yaw))
                self.active_pub.publish(Bool(data=True))
                self.holding_pub.publish(Bool(data=True))
            return

        cmd_fresh = self.command_is_fresh(now)
        if (
                cmd_fresh
                and not self.command_is_authorized_for_course_goal(self.last_cmd)):
            # The setpoint sent during this gap is a zero-velocity hold. Make
            # that actual output the validation baseline for the next
            # acknowledged recovery trajectory, rather than retaining a
            # stale moving velocity from the previous trajectory.
            self.begin_command_hold()
            rospy.logwarn_throttle(
                0.5,
                "position_cmd_adapter ignoring stale/unacknowledged trajectory: "
                "generation=%d executing_goal=%d executing_trajectory=%s "
                "received_trajectory=%s expected=%s",
                self.active_height_corridor_generation,
                self.executing_goal_id,
                str(self.executing_trajectory_id),
                str(int(self.last_cmd.trajectory_id)),
                str(self.goal_trajectory_ids.get(
                    self.active_height_corridor_generation)))
            if self.last_sp_pos is not None and self.hold_pose is not None:
                self.pub.publish(self.make_position_target(
                    self.last_sp_pos, self.hold_pose[1]))
                self.active_pub.publish(Bool(data=True))
                self.holding_pub.publish(Bool(data=True))
            return

        if cmd_fresh and self.command_passes_initial_check(self.last_cmd):
            validation_error = self.command_validation_error(self.last_cmd)
            if validation_error:
                self.latch_command_fault(validation_error)
                return
            desired = self.desired_from_cmd(self.last_cmd)
            if desired is not None:
                pos_des, vel_des, acc_des, yaw = desired
                self.last_sp_pos = list(pos_des)
                self.last_sp_vel = list(vel_des)
                self.last_sp_trajectory_id = int(self.last_cmd.trajectory_id)
                self.hold_pose = (list(pos_des), yaw)
                self.timeout_hold_active = False
                self.fault_pub.publish(Bool(data=False))
                self.pub.publish(
                    self.make_position_target(pos_des, yaw, vel_des, acc_des))
                self.active_pub.publish(Bool(data=True))
                self.holding_pub.publish(Bool(data=False))
                return

        self.begin_command_hold()
        if self.hold_pose is not None:
            pos, yaw = self.hold_pose
            self.pub.publish(self.make_position_target(pos, yaw))
            self.active_pub.publish(Bool(data=True))
            self.holding_pub.publish(Bool(data=True))
            rospy.logwarn_throttle(
                1.0, "position_cmd_adapter holding: cmd_fresh=%s enabled=%s",
                cmd_fresh, self.enabled)
        else:
            rospy.logwarn_throttle(1.0, "position_cmd_adapter enabled but waiting for odom")

    def spin(self):
        rospy.Timer(rospy.Duration(1.0 / max(self.output_rate, 1.0)), self.step)
        rospy.spin()


def main():
    rospy.init_node("position_cmd_adapter")
    PositionCmdToMavrosLocal().spin()


if __name__ == "__main__":
    main()
