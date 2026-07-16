#!/usr/bin/env python3

import math

import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry


def yaw_from_quat(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def wrap_pi(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class ConfiguredGoalPublisher:
    def __init__(self):
        self.goal_topic = rospy.get_param("~goal_topic", "/move_base_simple/goal")
        self.odom_topic = rospy.get_param("~odom_topic", "/Odometry")
        self.adapter_enabled_param = rospy.get_param(
            "~adapter_enabled_param", "/position_cmd_adapter/enabled"
        )

        self.require_odom = rospy.get_param("~require_odom", True)
        self.odom_timeout = rospy.get_param("~odom_timeout", 0.5)
        self.wait_for_adapter_enabled = rospy.get_param("~wait_for_adapter_enabled", True)
        self.publish_count = int(rospy.get_param("~publish_count", 5))
        self.publish_rate = float(rospy.get_param("~publish_rate", 5.0))

        self.last_odom_time = None
        self.latest_pose = None
        self.origin_pose = None
        self.auto_sent = False
        self.last_goal_info = None

        self.pub = rospy.Publisher(self.goal_topic, PoseStamped, queue_size=1, latch=True)
        if self.require_odom:
            self.odom_sub = rospy.Subscriber(self.odom_topic, Odometry, self.odom_cb, queue_size=1)

    def odom_cb(self, msg):
        self.last_odom_time = rospy.Time.now()
        p = msg.pose.pose.position
        self.latest_pose = (p.x, p.y, p.z, yaw_from_quat(msg.pose.pose.orientation))

    def odom_ready(self):
        if not self.require_odom:
            return True
        if self.last_odom_time is None:
            return False
        return (rospy.Time.now() - self.last_odom_time).to_sec() <= self.odom_timeout

    def adapter_ready(self):
        if not self.wait_for_adapter_enabled:
            return True
        return bool(rospy.get_param(self.adapter_enabled_param, False))

    def goal_mode(self):
        mode = str(rospy.get_param("~goal_mode", "relative")).strip().lower()
        if mode in ("rel", "relative"):
            return "relative"
        if mode in ("abs", "absolute"):
            return "absolute"
        rospy.logwarn_throttle(
            2.0,
            "Unsupported ~goal_mode=%s, falling back to relative",
            mode,
        )
        return "relative"

    def lock_origin_if_needed(self):
        if self.origin_pose is not None:
            return True
        if self.latest_pose is None:
            return False

        self.origin_pose = self.latest_pose
        x, y, z, yaw = self.origin_pose
        rospy.set_param("~origin_locked", True)
        rospy.set_param("~origin_x", x)
        rospy.set_param("~origin_y", y)
        rospy.set_param("~origin_z", z)
        rospy.set_param("~origin_yaw", yaw)
        rospy.logwarn(
            "Locked C-zone relative goal origin: x=%.2f y=%.2f z=%.2f yaw=%.1fdeg",
            x,
            y,
            z,
            math.degrees(yaw),
        )
        return True

    def reset_origin_if_requested(self):
        if not bool(rospy.get_param("~reset_origin", False)):
            return
        self.origin_pose = None
        self.auto_sent = False
        rospy.set_param("~reset_origin", False)
        rospy.set_param("~origin_locked", False)
        rospy.set_param("~last_goal_sent", False)
        rospy.logwarn("Reset C-zone relative goal origin; next send will lock fresh odom")

    def make_goal(self):
        mode = self.goal_mode()
        frame_id = rospy.get_param("~goal_frame", "world")
        z = float(rospy.get_param("~goal_z", 0.0))

        if mode == "absolute":
            x = float(rospy.get_param("~goal_x", 4.0))
            y = float(rospy.get_param("~goal_y", 0.0))
            yaw = float(rospy.get_param("~goal_yaw", 0.0))
            info = {
                "mode": mode,
                "x": x,
                "y": y,
                "z": z,
                "yaw": yaw,
            }
        else:
            if not self.lock_origin_if_needed():
                raise RuntimeError("relative goal requires fresh odom before origin lock")

            dx = float(rospy.get_param("~goal_dx", 4.0))
            dy = float(rospy.get_param("~goal_dy", 0.0))
            dyaw = math.radians(float(rospy.get_param("~goal_dyaw_deg", 0.0)))
            ox, oy, _oz, oyaw = self.origin_pose
            cy = math.cos(oyaw)
            sy = math.sin(oyaw)
            x = ox + cy * dx - sy * dy
            y = oy + sy * dx + cy * dy
            yaw = wrap_pi(oyaw + dyaw)
            info = {
                "mode": mode,
                "dx": dx,
                "dy": dy,
                "dyaw": dyaw,
                "x": x,
                "y": y,
                "z": z,
                "yaw": yaw,
            }

        rospy.set_param("~last_goal_mode", mode)
        rospy.set_param("~last_goal_x", x)
        rospy.set_param("~last_goal_y", y)
        rospy.set_param("~last_goal_z", z)
        rospy.set_param("~last_goal_yaw", yaw)
        self.last_goal_info = info

        goal = PoseStamped()
        goal.header.stamp = rospy.Time.now()
        goal.header.frame_id = frame_id
        goal.pose.position.x = x
        goal.pose.position.y = y
        goal.pose.position.z = z
        goal.pose.orientation.z = math.sin(yaw * 0.5)
        goal.pose.orientation.w = math.cos(yaw * 0.5)
        return goal

    def publish_goal(self):
        goal = self.make_goal()
        rate = rospy.Rate(self.publish_rate)
        for _ in range(max(1, self.publish_count)):
            if rospy.is_shutdown():
                return
            goal.header.stamp = rospy.Time.now()
            self.pub.publish(goal)
            rate.sleep()

        self.auto_sent = True
        rospy.set_param("~send_goal", False)
        rospy.set_param("~last_goal_sent", True)
        if self.last_goal_info and self.last_goal_info["mode"] == "relative":
            rospy.logwarn(
                "Published C-zone relative goal to %s: d=(%.2f,%.2f,%.1fdeg) "
                "-> frame=%s x=%.2f y=%.2f z=%.2f yaw=%.1fdeg",
                self.goal_topic,
                self.last_goal_info["dx"],
                self.last_goal_info["dy"],
                math.degrees(self.last_goal_info["dyaw"]),
                goal.header.frame_id,
                goal.pose.position.x,
                goal.pose.position.y,
                goal.pose.position.z,
                math.degrees(self.last_goal_info["yaw"]),
            )
        else:
            rospy.logwarn(
                "Published C-zone absolute goal to %s: frame=%s x=%.2f y=%.2f z=%.2f yaw=%.1fdeg",
                self.goal_topic,
                goal.header.frame_id,
                goal.pose.position.x,
                goal.pose.position.y,
                goal.pose.position.z,
                math.degrees(self.last_goal_info["yaw"] if self.last_goal_info else 0.0),
            )

    def spin(self):
        rate = rospy.Rate(10.0)
        rospy.set_param("~last_goal_sent", False)
        rospy.set_param("~send_goal", rospy.get_param("~send_goal", False))
        rospy.set_param("~origin_locked", False)

        while not rospy.is_shutdown():
            self.reset_origin_if_requested()
            auto_send = bool(rospy.get_param("~auto_send_goal", True))
            manual_send = bool(rospy.get_param("~send_goal", False))
            should_send = manual_send or (auto_send and not self.auto_sent)

            if should_send:
                if not self.adapter_ready():
                    rospy.loginfo_throttle(
                        2.0,
                        "C-zone goal is configured; waiting for %s=true",
                        self.adapter_enabled_param,
                    )
                elif not self.odom_ready():
                    rospy.loginfo_throttle(
                        2.0,
                        "C-zone goal is configured; waiting for fresh odom on %s",
                        self.odom_topic,
                    )
                else:
                    self.publish_goal()

            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("c_zone_goal_publisher")
    ConfiguredGoalPublisher().spin()
