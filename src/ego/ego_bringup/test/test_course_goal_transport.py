#!/usr/bin/env python3

import threading
import unittest

import rospy
import rostest
from traj_utils.msg import CourseGoal


class CourseGoalTransportTest(unittest.TestCase):
    def test_generation_survives_real_ros_transport(self):
        topic = "/test/course_goal_transport"
        received = []
        event = threading.Event()

        def callback(message):
            received.append(message)
            event.set()

        subscriber = rospy.Subscriber(topic, CourseGoal, callback, queue_size=1)
        publisher = rospy.Publisher(topic, CourseGoal, queue_size=1, latch=True)

        deadline = rospy.Time.now() + rospy.Duration(3.0)
        while publisher.get_num_connections() < 1 and rospy.Time.now() < deadline:
            rospy.sleep(0.01)
        self.assertGreaterEqual(publisher.get_num_connections(), 1)

        message = CourseGoal()
        message.header.stamp = rospy.Time.now()
        message.header.seq = 999
        message.header.frame_id = "world"
        message.generation = 42
        message.goal_id = 7
        message.x = 1.0
        message.y = 2.0
        message.z = 1.35
        message.yaw = 0.25
        message.stop_at_goal = False
        message.terminal_velocity_x = 0.12
        message.hold_yaw = True
        message.has_lookahead = True
        message.lookahead_x = 2.0
        message.lookahead_y = 2.1
        message.lookahead_z = 1.36
        message.lookahead_stop_at_goal = True
        message.pass_through_tolerance = 0.08
        publisher.publish(message)

        self.assertTrue(event.wait(3.0), "timed out waiting for CourseGoal")
        self.assertEqual(received[-1].generation, 42)
        self.assertEqual(received[-1].goal_id, 7)
        self.assertNotEqual(received[-1].header.seq, 999)
        self.assertAlmostEqual(received[-1].z, 1.35)
        self.assertFalse(received[-1].stop_at_goal)
        self.assertAlmostEqual(received[-1].terminal_velocity_x, 0.12)
        self.assertTrue(received[-1].hold_yaw)
        self.assertTrue(received[-1].has_lookahead)
        self.assertAlmostEqual(received[-1].lookahead_x, 2.0)
        self.assertTrue(received[-1].lookahead_stop_at_goal)
        self.assertAlmostEqual(received[-1].pass_through_tolerance, 0.08)

        subscriber.unregister()
        publisher.unregister()


if __name__ == "__main__":
    rospy.init_node("test_course_goal_transport")
    rostest.rosrun(
        "ego_bringup", "course_goal_transport", CourseGoalTransportTest)
