#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math

import rospy
from mavros_msgs.msg import PositionTarget
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from std_msgs.msg import Bool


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


def limit_vec(values, max_norm):
    n = norm3(values)
    if n <= max_norm or n < 1e-9:
        return values
    scale = max_norm / n
    return [v * scale for v in values]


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

        self.odom = None
        self.last_cmd = None
        self.last_cmd_time = rospy.Time(0)
        self.last_odom_time = rospy.Time(0)
        self.last_pub_time = rospy.Time(0)
        self.last_sp_pos = None
        self.last_sp_vel = [0.0, 0.0, 0.0]
        self.hold_pose = None
        self.frame_warned = False
        self.initial_frame_ok = False
        self.force_hold = False

        self.pub = rospy.Publisher(self.setpoint_topic, PositionTarget, queue_size=20)
        self.active_pub = rospy.Publisher("~active", Bool, queue_size=1, latch=True)
        self.holding_pub = rospy.Publisher("~holding", Bool, queue_size=1, latch=True)
        self.fault_pub = rospy.Publisher("~fault", Bool, queue_size=1, latch=True)

        rospy.Subscriber(self.cmd_topic, PositionCommand, self.cmd_cb, queue_size=20)
        rospy.Subscriber(self.odom_topic, Odometry, self.odom_cb, queue_size=20)
        rospy.Subscriber(self.force_hold_topic, Bool, self.force_hold_cb, queue_size=1)

        self.active_pub.publish(Bool(data=False))
        self.holding_pub.publish(Bool(data=True))
        self.fault_pub.publish(Bool(data=False))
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
                self.fault_pub.publish(Bool(data=False))
                rospy.logerr("position_cmd_adapter forced hold at current MAVROS pose")
            else:
                self.fault_pub.publish(Bool(data=True))
                rospy.logerr(
                    "position_cmd_adapter forced hold could not capture fresh valid MAVROS pose; keeping last verified setpoint")
        elif not requested and self.force_hold:
            self.last_sp_pos = None
            self.last_sp_vel = [0.0, 0.0, 0.0]
            self.initial_frame_ok = False
            rospy.logwarn("position_cmd_adapter forced hold released")
        self.force_hold = requested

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

    def capture_hold_from_last_command(self):
        if self.last_cmd is not None:
            desired = self.desired_from_cmd(self.last_cmd)
            if desired is not None:
                pos, _vel, _acc, yaw = desired
                self.hold_pose = (list(pos), yaw)
                return True
        if self.last_sp_pos is not None:
            yaw = self.hold_pose[1] if self.hold_pose is not None else 0.0
            self.hold_pose = (list(self.last_sp_pos), yaw)
            return True
        return self.capture_hold_from_odom()

    def command_is_fresh(self, now):
        return (
            self.last_cmd is not None
            and (now - self.last_cmd_time).to_sec() <= self.command_timeout
        )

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

    def limited_position(self, desired_pos, dt):
        if self.last_sp_pos is None:
            self.last_sp_pos = list(desired_pos)
            self.last_sp_vel = [0.0, 0.0, 0.0]
            return list(desired_pos), [0.0, 0.0, 0.0]

        delta = [desired_pos[i] - self.last_sp_pos[i] for i in range(3)]
        raw_vel = [delta[i] / max(dt, 1e-3) for i in range(3)]
        vel = limit_vec(raw_vel, self.max_vel)
        dv = [vel[i] - self.last_sp_vel[i] for i in range(3)]
        dv = limit_vec(dv, self.max_acc * max(dt, 1e-3))
        vel = [self.last_sp_vel[i] + dv[i] for i in range(3)]
        pos = [self.last_sp_pos[i] + vel[i] * dt for i in range(3)]
        pos[2] = clamp(pos[2], self.min_z, self.max_z)
        self.last_sp_pos = list(pos)
        self.last_sp_vel = list(vel)
        return pos, vel

    def desired_from_cmd(self, cmd):
        pos = [cmd.position.x, cmd.position.y, cmd.position.z]
        vel = [cmd.velocity.x, cmd.velocity.y, cmd.velocity.z]
        acc = [cmd.acceleration.x, cmd.acceleration.y, cmd.acceleration.z]
        if not finite3(pos):
            return None
        pos[2] = clamp(pos[2], self.min_z, self.max_z)
        if not finite3(vel):
            vel = [0.0, 0.0, 0.0]
        if not finite3(acc):
            acc = [0.0, 0.0, 0.0]
        vel = limit_vec(vel, self.max_vel)
        yaw = cmd.yaw if math.isfinite(cmd.yaw) else (
            self.hold_pose[1] if self.hold_pose is not None else 0.0)
        return pos, vel, acc, yaw

    def step(self, _event):
        self.enabled = bool(rospy.get_param("~enabled", self.enabled))
        now = rospy.Time.now()
        if not self.enabled:
            self.active_pub.publish(Bool(data=False))
            self.last_sp_pos = None
            self.last_sp_vel = [0.0, 0.0, 0.0]
            self.initial_frame_ok = False
            self.capture_hold_from_odom()
            return

        dt = 1.0 / max(self.output_rate, 1.0)
        if self.last_pub_time != rospy.Time(0):
            dt = clamp((now - self.last_pub_time).to_sec(), 0.005, 0.2)
        self.last_pub_time = now
        if self.last_sp_pos is None and self.capture_hold_from_odom(
                require_height_band=self.force_hold):
            self.last_sp_pos = list(self.hold_pose[0])
            self.last_sp_vel = [0.0, 0.0, 0.0]

        if self.force_hold:
            if self.hold_pose is None and not self.capture_hold_from_odom(
                    require_height_band=True):
                rospy.logerr_throttle(1.0, "position_cmd_adapter forced hold waiting for odom")
                return
            pos, yaw = self.hold_pose
            self.last_sp_pos = list(pos)
            self.last_sp_vel = [0.0, 0.0, 0.0]
            self.pub.publish(self.make_position_target(pos, yaw))
            self.active_pub.publish(Bool(data=True))
            self.holding_pub.publish(Bool(data=True))
            return

        cmd_fresh = self.command_is_fresh(now)
        if cmd_fresh and self.command_passes_initial_check(self.last_cmd):
            desired = self.desired_from_cmd(self.last_cmd)
            if desired is not None:
                pos_des, vel_des, acc_des, yaw = desired
                pos, vel = self.limited_position(pos_des, dt)
                self.hold_pose = (list(pos), yaw)
                self.pub.publish(self.make_position_target(pos, yaw, vel, acc_des))
                self.active_pub.publish(Bool(data=True))
                self.holding_pub.publish(Bool(data=False))
                return

        if self.capture_hold_from_last_command():
            pos, yaw = self.hold_pose
            pos, _vel = self.limited_position(pos, dt)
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
