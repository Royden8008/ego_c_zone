#!/usr/bin/env python3

import importlib.util
import math
import os
import tempfile
import threading
import unittest
from unittest import mock

import rospy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped, TransformStamped
from mavros_msgs.msg import State
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray, UInt64MultiArray
from traj_utils.msg import CourseGoal


SCRIPT_PATH = os.path.join(
    os.path.dirname(os.path.dirname(__file__)),
    "scripts",
    "course_mission_manager.py",
)
SPEC = importlib.util.spec_from_file_location("course_mission_manager", SCRIPT_PATH)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)
CourseMissionManager = MODULE.CourseMissionManager


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def make_status(stamp, epoch, state="TRACKING", accepted=True):
    values = {
        "state": state,
        "localization_epoch": str(epoch),
        "map_id": "test_map",
        "map_sha256": "a" * 64,
        "output_frame": "map",
        "shadow_mode": "false",
        "control_approved": "true",
        "accepted_updated_this_frame": "true" if accepted else "false",
        "global_pose_valid": "true" if accepted else "false",
    }
    item = DiagnosticStatus(name="fast_lio_global_localization")
    item.values = [KeyValue(key=key, value=value) for key, value in values.items()]
    message = DiagnosticArray()
    message.header.stamp = stamp
    message.status = [item]
    return message


class CourseMissionManagerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rospy.rostime.set_rostime_initialized(True)

    def bare_manager(self):
        manager = CourseMissionManager.__new__(CourseMissionManager)
        manager.expected_map_id = "test_map"
        manager.expected_map_sha = "a" * 64
        manager.map_frame = "map"
        manager.local_frame = "camera_init"
        manager.control_approved = True
        manager.global_lock = threading.RLock()
        manager.global_status = {}
        manager.global_epoch = None
        manager.global_epoch_start_stamp = rospy.Time(0)
        manager.accepted_transform = None
        manager.accepted_transform_stamp = rospy.Time(0)
        manager.accepted_transform_receive_time = rospy.Time(0)
        manager.accepted_transform_epoch = None
        manager.pending_accepted_transforms = {}
        manager.pending_accepted_statuses = {}
        manager.global_pose = None
        manager.last_global_pose_time = rospy.Time(0)
        manager.last_global_status_time = rospy.Time(0)
        manager.last_valid_mavros_hold_pose = None
        manager.mavros_odom = None
        manager.last_mavros_odom_time = rospy.Time(0)
        manager.odom_timeout = 0.5
        manager.sensor_fault_direct_hold = False
        manager.pending_async_fault = ""
        manager.state = manager.WAIT_READY
        manager.ego_odom = None
        manager.local_goal = None
        manager.takeoff_z = 1.35
        manager.flight_z_min = 0.4
        manager.flight_z_max = 1.75
        manager.height_corridor_pub = FakePublisher()
        manager.active_height_corridor = (0.4, 1.75)
        manager.height_corridor_generation = 0
        manager.pending_height_corridor_generation = 0
        manager.height_corridor_publish_time = rospy.Time(0)
        manager.height_corridor_ack_generation = 0
        manager.height_corridor_ack_bounds = None
        manager.goal_trajectory_ids = {}
        manager.adapter_executing_goal = (0, 0, 0)
        manager.goal_sequence = 0
        manager.pending_goal_id = 0
        manager.current_terminal_velocity = (0.0, 0.0, 0.0)
        manager.lookahead_goal = None
        manager.lookahead_terminal_velocity = (0.0, 0.0, 0.0)
        manager.lookahead_stop_at_goal = True
        manager.pass_through_lateral_tolerance = 0.08
        manager.pass_through_center = None
        manager.pass_through_direction = None
        manager.pass_through_approach_seen = False
        manager.hot_switch_pending = False
        manager.goal_prestream_start_time = rospy.Time(0)
        manager.recognition_results = []
        manager.recognition_actions_started = 0
        manager.recognition_summary_printed = False
        return manager

    def test_recognition_summary_accepts_one_or_multiple_results(self):
        manager = self.bare_manager()
        with tempfile.TemporaryDirectory() as directory:
            manager.recognition_summary_dir = directory
            manager.recognition_summary_path = os.path.join(
                directory, "recognition.txt")
            manager.recognition_actions_started = 1
            manager.record_recognition_result(
                "B_VIEW_1", "汽车", "2026-08-12 10:00:01")

            with open(manager.recognition_summary_path, encoding="utf-8") as stream:
                one_result_summary = stream.read()

            self.assertIn(
                "1. B_VIEW_1 | 2026-08-12 10:00:01 | 汽车",
                one_result_summary,
            )
            self.assertIn("识别成功：1 个", one_result_summary)

            manager.recognition_actions_started = 2
            manager.record_recognition_result(
                "B_VIEW_2", "飞机", "2026-08-12 10:00:02")

            with open(manager.recognition_summary_path, encoding="utf-8") as stream:
                summary = stream.read()

        self.assertIn("1. B_VIEW_1 | 2026-08-12 10:00:01 | 汽车", summary)
        self.assertIn("2. B_VIEW_2 | 2026-08-12 10:00:02 | 飞机", summary)
        self.assertIn("识别成功：2 个", summary)

    def test_transform_and_status_must_share_stamp_and_epoch(self):
        manager = self.bare_manager()
        transform = TransformStamped()
        transform.header.stamp = rospy.Time(20)
        transform.header.frame_id = "map"
        transform.child_frame_id = "camera_init"
        transform.transform.rotation.w = 1.0
        transform.transform.translation.x = 2.0
        manager.accepted_transform_cb(transform)
        manager.global_status_cb(make_status(rospy.Time(19), 7))
        self.assertIsNone(manager.accepted_transform)

        manager.global_status_cb(make_status(rospy.Time(20), 7))
        self.assertEqual(manager.accepted_transform_epoch, 7)
        self.assertAlmostEqual(manager.accepted_transform[0], 2.0)

    def test_epoch_change_during_flight_requests_nonrecovering_hold(self):
        manager = self.bare_manager()
        manager.state = manager.FLYING
        manager.global_epoch = 3
        manager.accepted_transform = (1.0, 2.0, 0.0, 0.0)
        manager.global_status_cb(
            make_status(rospy.Time(30), 4, state="RESETTING", accepted=False)
        )
        self.assertIsNone(manager.accepted_transform)
        self.assertIn("epoch changed 3 -> 4", manager.pending_async_fault)
        manager.last_log_state = manager.FLYING
        entered = []
        manager.enter_sensor_fault_hold = entered.append
        manager.step()
        self.assertEqual(entered, ["global localization epoch changed 3 -> 4"])

    def test_normal_waypoint_never_falls_back_to_local_odom(self):
        manager = self.bare_manager()
        manager.current_waypoint = {
            "x": 4.0,
            "y": 2.0,
            "z": 1.3,
            "allow_local_odom_only": False,
        }
        manager.local_goal = (0.0, 0.0, 1.3)
        manager.ego_odom = Odometry()
        manager.global_pose_is_fresh = lambda: False
        dxy, z_error, source = manager.waypoint_error()
        self.assertTrue(math.isinf(dxy))
        self.assertTrue(math.isinf(z_error))
        self.assertEqual(source, "global_invalid")

    def test_route_bounds_include_margin(self):
        manager = self.bare_manager()
        manager.flight_z_min = 0.8
        manager.flight_z_max = 1.8
        manager.planning_map_size_x = 36.0
        manager.planning_map_size_y = 36.0
        manager.planning_boundary_margin = 2.0
        waypoint = {"name": "EDGE"}
        self.assertEqual(
            manager.local_goal_validation_error(waypoint, (15.9, 0.0, 1.3)), ""
        )
        self.assertIn(
            "outside EGO safe bounds",
            manager.local_goal_validation_error(waypoint, (16.1, 0.0, 1.3)),
        )

    def test_navigation_sensor_loss_enters_nonrecovering_hold(self):
        manager = self.bare_manager()
        now = rospy.Time.now()
        manager.last_mavros_odom_time = now - rospy.Duration(2.0)
        manager.last_ego_odom_time = now
        manager.last_cloud_time = now
        manager.odom_timeout = 0.5
        manager.cloud_timeout = 0.5
        manager.require_cloud = True
        manager.navigation_sensor_fault_hold_delay = 0.0
        manager.navigation_sensor_invalid_since = {}
        entered = []
        manager.enter_sensor_fault_hold = entered.append
        self.assertFalse(manager.monitor_navigation_inputs_or_hold(manager.FLYING))
        self.assertEqual(entered, ["MAVROS odom stale in FLYING"])

    def test_takeoff_sensor_debounce_holds_last_verified_pose(self):
        manager = self.bare_manager()
        manager.state = manager.TAKEOFF
        manager.last_log_state = manager.TAKEOFF
        manager.last_valid_mavros_hold_pose = (1.0, 2.0, 0.7, 0.1)
        manager.monitor_navigation_inputs_or_hold = lambda _context: False
        published = []
        manager.publish_position = published.append

        manager.step()

        self.assertEqual(published, [manager.last_valid_mavros_hold_pose])

    def test_takeoff_sensor_fault_uses_direct_manager_hold(self):
        manager = self.bare_manager()
        manager.state = manager.TAKEOFF
        manager.adapter_enabled_param = "/test/adapter"
        manager.force_hold_pub = FakePublisher()
        manager.last_valid_mavros_hold_pose = (1.0, 2.0, 0.8, 0.2)
        manager.hold_pose = (1.0, 2.0, 1.3, 0.2)
        published = []
        manager.publish_position = published.append
        manager.transition = lambda state: setattr(manager, "state", state)

        with mock.patch.object(MODULE.rospy, "set_param") as set_param:
            manager.enter_sensor_fault_hold("MAVROS odom stale in TAKEOFF")

        self.assertTrue(manager.sensor_fault_direct_hold)
        self.assertEqual(manager.state, manager.SENSOR_FAULT_HOLD)
        self.assertEqual(manager.hold_pose, manager.last_valid_mavros_hold_pose)
        self.assertEqual(published, [manager.last_valid_mavros_hold_pose])
        self.assertFalse(manager.force_hold_pub.messages[-1].data)
        set_param.assert_called_with(manager.adapter_enabled_param, False)

    def test_failed_state_rejects_stale_odom_for_hold_capture(self):
        manager = self.bare_manager()
        manager.state = manager.FLYING
        manager.adapter_enabled_param = "/test/adapter"
        manager.force_hold_pub = FakePublisher()
        manager.mavros_odom = Odometry()
        manager.mavros_odom.pose.pose.orientation.w = 1.0
        manager.mavros_odom.pose.pose.position.x = 9.0
        manager.last_mavros_odom_time = rospy.Time.now() - rospy.Duration(2.0)
        manager.odom_timeout = 0.5
        manager.last_valid_mavros_hold_pose = (1.0, 2.0, 0.9, 0.3)
        manager.hold_pose = (4.0, 5.0, 1.3, 0.0)
        manager.publish_status = lambda **_kwargs: None
        manager.transition = lambda state: setattr(manager, "state", state)

        with mock.patch.object(MODULE.rospy, "set_param"):
            manager.fail("test failure")

        self.assertEqual(manager.state, manager.FAILED)
        self.assertEqual(manager.hold_pose, manager.last_valid_mavros_hold_pose)

    def test_reloading_same_waypoint_does_not_reset_timeout(self):
        manager = self.bare_manager()
        waypoint = {
            "name": "WP0",
            "x": 1.0,
            "y": 0.0,
            "z": 1.3,
            "yaw_deg": 0.0,
            "behavior": "stop",
            "action": "none",
            "allow_local_odom_only": False,
            "height_corridor_margin": 0.15,
        }
        manager.waypoints = [waypoint]
        manager.waypoint_index = 0
        manager.waypoint_start_index = 0
        manager.waypoint_start_time = rospy.Time(5)
        manager.global_ready = lambda _allow_stale: True
        manager.transform_waypoint = lambda _waypoint: ((1.0, 0.0, 1.3), 0.0)
        manager.local_goal_validation_error = lambda _waypoint, _goal: ""
        manager.accepted_transform_stamp = rospy.Time(4)
        manager.waypoint_pub = FakePublisher()
        manager.goal_reached_since = rospy.Time(0)
        manager.last_goal_publish_time = rospy.Time(0)
        self.assertTrue(manager.load_waypoint())
        self.assertEqual(manager.waypoint_start_time, rospy.Time(5))
        corridor = manager.height_corridor_pub.messages[-1].data
        self.assertEqual(corridor[0], 1.0)
        self.assertAlmostEqual(corridor[1], 1.15)
        self.assertAlmostEqual(corridor[2], 1.5)

    def test_height_corridor_requires_matching_generation_and_bounds(self):
        manager = self.bare_manager()
        manager.pending_height_corridor_generation = 3
        manager.active_height_corridor = (1.20, 1.50)

        manager.height_corridor_ack_cb(
            Float64MultiArray(data=[2.0, 1.20, 1.50]))
        self.assertFalse(manager.height_corridor_is_applied())

        manager.height_corridor_ack_cb(
            Float64MultiArray(data=[3.0, 1.20, 1.49]))
        self.assertFalse(manager.height_corridor_is_applied())

        manager.height_corridor_ack_cb(
            Float64MultiArray(data=[3.0, 1.20, 1.50]))
        self.assertTrue(manager.height_corridor_is_applied())

    def test_published_goal_carries_independent_height_corridor_generation(self):
        manager = self.bare_manager()
        manager.pending_height_corridor_generation = 4
        manager.local_goal = (1.0, 2.0, 1.35)
        manager.local_goal_yaw = 0.3
        manager.current_waypoint = {"behavior": "stop"}
        manager.goal_pub = FakePublisher()

        manager.publish_goal()

        goal = manager.goal_pub.messages[-1]
        self.assertIsInstance(goal, CourseGoal)
        self.assertEqual(goal.generation, 4)
        self.assertEqual(goal.header.frame_id, "world")
        self.assertAlmostEqual(goal.z, 1.35)
        self.assertAlmostEqual(goal.yaw, 0.3)
        self.assertTrue(goal.stop_at_goal)
        self.assertAlmostEqual(goal.terminal_velocity_x, 0.0)
        self.assertFalse(goal.hold_yaw)
        self.assertFalse(goal.has_lookahead)

    def test_goal_trajectory_ack_must_match_current_goal_id(self):
        manager = self.bare_manager()
        manager.pending_height_corridor_generation = 5
        manager.pending_goal_id = 13
        manager.goal_trajectory_ack_cb(UInt64MultiArray(data=[5, 12, 20]))
        self.assertFalse(manager.current_goal_trajectory_is_ready())
        manager.goal_trajectory_ack_cb(UInt64MultiArray(data=[5, 13, 21]))
        self.assertTrue(manager.current_goal_trajectory_is_ready())
        self.assertFalse(manager.current_goal_is_executing())
        manager.adapter_executing_goal_cb(UInt64MultiArray(data=[5, 13, 21]))
        self.assertTrue(manager.current_goal_is_executing())
        manager.adapter_executing_goal_cb(UInt64MultiArray(data=[5, 12, 20]))
        self.assertFalse(manager.current_goal_is_executing())

    def test_pass_through_goal_keeps_velocity_toward_next_waypoint(self):
        manager = self.bare_manager()
        manager.waypoints = [
            {
                "name": "CENTER", "x": 1.0, "y": 0.0, "z": 1.2,
                "yaw_deg": 0.0, "behavior": "pass_through", "action": "none",
                "allow_local_odom_only": False, "height_corridor_margin": 0.15,
                "pass_through_speed": 0.12,
                "hold_entry_yaw": True,
                "pass_through_lateral_tolerance": 0.08,
            },
            {
                "name": "AFTER", "x": 2.0, "y": 0.0, "z": 1.2,
                "yaw_deg": 0.0, "behavior": "stop", "action": "land",
                "allow_local_odom_only": False, "height_corridor_margin": 0.15,
                "pass_through_speed": 0.12,
            },
        ]
        manager.waypoint_index = 0
        manager.waypoint_start_index = -1
        manager.waypoint_start_time = rospy.Time(0)
        manager.global_ready = lambda _allow_stale: True
        manager.transform_waypoint = lambda waypoint: (
            (waypoint["x"], waypoint["y"], waypoint["z"]), 0.0)
        manager.local_goal_validation_error = lambda _waypoint, _goal: ""
        manager.accepted_transform_stamp = rospy.Time(4)
        manager.waypoint_pub = FakePublisher()
        manager.goal_reached_since = rospy.Time(0)
        manager.last_goal_publish_time = rospy.Time(0)
        manager.last_goal_refresh_time = rospy.Time(0)
        manager.goal_pub = FakePublisher()
        manager.mavros_odom = Odometry()
        manager.mavros_odom.pose.pose.orientation.z = math.sin(0.35)
        manager.mavros_odom.pose.pose.orientation.w = math.cos(0.35)
        manager.last_mavros_odom_time = rospy.Time.now()

        self.assertTrue(manager.load_waypoint())
        manager.publish_goal()
        goal = manager.goal_pub.messages[-1]
        self.assertFalse(goal.stop_at_goal)
        self.assertAlmostEqual(goal.terminal_velocity_x, 0.12)
        self.assertAlmostEqual(goal.terminal_velocity_y, 0.0)
        self.assertAlmostEqual(goal.terminal_velocity_z, 0.0)
        self.assertTrue(goal.hold_yaw)
        self.assertAlmostEqual(goal.yaw, 0.70)
        self.assertTrue(goal.has_lookahead)
        self.assertAlmostEqual(goal.lookahead_x, 2.0)
        self.assertAlmostEqual(goal.lookahead_y, 0.0)
        self.assertAlmostEqual(goal.lookahead_z, 1.2)
        self.assertTrue(goal.lookahead_stop_at_goal)
        self.assertAlmostEqual(goal.lookahead_terminal_velocity_x, 0.0)
        self.assertAlmostEqual(goal.pass_through_tolerance, 0.08)

    def test_stop_waypoint_requires_fresh_low_velocity(self):
        manager = self.bare_manager()
        manager.current_waypoint = {
            "stop_horizontal_speed_max": 0.10,
            "stop_vertical_speed_max": 0.05,
        }
        manager.ego_odom = Odometry()
        manager.ego_odom.twist.twist.linear.x = 0.06
        manager.ego_odom.twist.twist.linear.y = 0.02
        manager.ego_odom.twist.twist.linear.z = -0.04
        now = rospy.Time.now()
        manager.ego_velocity_valid = True
        manager.last_valid_velocity_stamp = now
        manager.last_ego_odom_time = now
        manager.velocity_timeout = 0.3
        ready, horizontal, vertical = manager.stop_velocity_status()
        self.assertTrue(ready)
        self.assertLess(horizontal, 0.10)
        self.assertAlmostEqual(vertical, 0.04)

        manager.ego_odom.twist.twist.linear.z = -0.08
        ready, _horizontal, vertical = manager.stop_velocity_status()
        self.assertFalse(ready)
        self.assertAlmostEqual(vertical, 0.08)

    def test_global_refresh_does_not_rotate_locked_entry_yaw(self):
        manager = self.bare_manager()
        manager.current_waypoint = {
            "name": "ANY_GATE_CENTER",
            "allow_local_odom_only": False,
            "hold_entry_yaw": True,
        }
        manager.local_goal = (1.0, 2.0, 1.3)
        manager.local_goal_yaw = 0.70
        manager.goal_transform_stamp = rospy.Time(1)
        manager.accepted_transform_stamp = rospy.Time(2)
        manager.last_goal_refresh_time = rospy.Time(0)
        manager.goal_refresh_min_interval = 0.0
        manager.goal_refresh_jump_limit = 0.2
        manager.goal_refresh_distance = 0.05
        manager.goal_refresh_yaw = math.radians(2.0)
        manager.global_ready = lambda _allow_stale: True
        manager.transform_waypoint = lambda _waypoint: (
            manager.local_goal, 1.50)
        manager.local_goal_validation_error = lambda _waypoint, _goal: ""

        self.assertFalse(manager.maybe_refresh_goal())
        self.assertAlmostEqual(manager.local_goal_yaw, 0.70)
        self.assertEqual(manager.goal_transform_stamp, rospy.Time(2))

    def test_global_refresh_restarts_goal_activation_timeout(self):
        manager = self.bare_manager()
        manager.state = manager.FLYING
        manager.current_waypoint = {
            "name": "RECOGNIZE_1",
            "allow_local_odom_only": False,
            "hold_entry_yaw": False,
            "behavior": "stop",
            "height_corridor_margin": 0.12,
            "tolerance_xy": 0.10,
            "tolerance_z": 0.10,
        }
        manager.local_goal = (1.0, 2.0, 1.3)
        manager.local_goal_yaw = 0.0
        manager.goal_transform_stamp = rospy.Time(1)
        manager.accepted_transform_stamp = rospy.Time(2)
        manager.last_goal_refresh_time = rospy.Time(0)
        manager.goal_refresh_min_interval = 0.0
        manager.goal_refresh_jump_limit = 0.2
        manager.goal_refresh_distance = 0.05
        manager.goal_refresh_yaw = math.radians(2.0)
        manager.goal_prestream_start_time = rospy.Time(10)
        manager.last_goal_publish_time = rospy.Time(10)
        manager.global_ready = lambda _allow_stale: True
        manager.transform_waypoint = lambda _waypoint: (
            (1.12, 2.0, 1.3), 0.0)
        manager.local_goal_validation_error = lambda _waypoint, _goal: ""
        manager.waypoint_error = lambda: (0.30, 0.01, "map")
        manager.transition = lambda state: setattr(manager, "state", state)

        self.assertTrue(manager.maybe_refresh_goal())
        self.assertEqual(manager.state, manager.SEND_GOAL)
        self.assertEqual(manager.goal_prestream_start_time, rospy.Time(0))
        self.assertEqual(manager.last_goal_publish_time, rospy.Time(0))
        self.assertEqual(manager.pending_goal_id, 1)
        self.assertEqual(manager.pending_height_corridor_generation, 1)

    def test_stop_goal_ignores_map_correction_within_waypoint_tolerance(self):
        manager = self.bare_manager()
        manager.state = manager.FLYING
        manager.current_waypoint = {
            "name": "RECOGNIZE_1",
            "allow_local_odom_only": False,
            "hold_entry_yaw": False,
            "behavior": "stop",
            "tolerance_xy": 0.11,
            "tolerance_z": 0.10,
        }
        manager.local_goal = (3.669, -1.574, 1.351)
        manager.local_goal_yaw = 0.0
        manager.goal_transform_stamp = rospy.Time(1)
        manager.accepted_transform_stamp = rospy.Time(2)
        manager.last_goal_refresh_time = rospy.Time(0)
        manager.goal_refresh_min_interval = 0.0
        manager.goal_refresh_jump_limit = 0.2
        manager.goal_refresh_distance = 0.05
        manager.goal_refresh_yaw = math.radians(2.0)
        manager.global_ready = lambda _allow_stale: True
        manager.transform_waypoint = lambda _waypoint: (
            (3.671, -1.574, 1.300), 0.0)
        manager.local_goal_validation_error = lambda _waypoint, _goal: ""
        manager.waypoint_error = lambda: (0.18, 0.05, "map")

        self.assertFalse(manager.maybe_refresh_goal())
        self.assertEqual(manager.state, manager.FLYING)
        self.assertEqual(manager.local_goal, (3.669, -1.574, 1.351))
        self.assertEqual(manager.goal_transform_stamp, rospy.Time(2))
        self.assertEqual(manager.pending_goal_id, 0)

    def test_stop_goal_inside_tolerance_ignores_small_position_refresh(self):
        manager = self.bare_manager()
        manager.state = manager.FLYING
        manager.current_waypoint = {
            "name": "RECOGNIZE_1",
            "allow_local_odom_only": False,
            "hold_entry_yaw": False,
            "behavior": "stop",
            "tolerance_xy": 0.11,
            "tolerance_z": 0.10,
        }
        manager.local_goal = (1.0, 2.0, 1.3)
        manager.local_goal_yaw = 0.0
        manager.goal_transform_stamp = rospy.Time(1)
        manager.accepted_transform_stamp = rospy.Time(2)
        manager.last_goal_refresh_time = rospy.Time(0)
        manager.goal_refresh_min_interval = 0.0
        manager.goal_refresh_jump_limit = 0.2
        manager.goal_refresh_distance = 0.05
        manager.goal_refresh_yaw = math.radians(2.0)
        manager.goal_prestream_start_time = rospy.Time(10)
        manager.global_ready = lambda _allow_stale: True
        manager.transform_waypoint = lambda _waypoint: (
            (1.06, 2.0, 1.3), 0.10)
        manager.local_goal_validation_error = lambda _waypoint, _goal: ""
        manager.waypoint_error = lambda: (0.08, 0.05, "map")

        self.assertFalse(manager.maybe_refresh_goal())
        self.assertEqual(manager.state, manager.FLYING)
        self.assertEqual(manager.goal_transform_stamp, rospy.Time(2))
        self.assertEqual(manager.goal_prestream_start_time, rospy.Time(10))
        self.assertEqual(manager.pending_goal_id, 0)
        self.assertEqual(manager.pending_height_corridor_generation, 0)
        self.assertAlmostEqual(manager.local_goal_yaw, 0.10)

    def test_pass_through_waits_until_actual_crosses_center_plane(self):
        manager = self.bare_manager()
        manager.current_waypoint = {
            "allow_local_odom_only": False,
            "switch_radius": 0.10,
            "pass_through_lateral_tolerance": 0.08,
        }
        manager.pass_through_center = (1.0, 0.0, 1.3)
        manager.pass_through_direction = (1.0, 0.0, 0.0)
        manager.global_pose = PoseStamped()
        manager.global_pose.pose.position.x = 0.75
        manager.global_pose.pose.position.y = 0.05
        manager.global_pose.pose.position.z = 1.3
        manager.global_pose_is_fresh = lambda: True

        ready, missed, signed, lateral, distance = (
            manager.pass_through_switch_status())

        self.assertFalse(ready)
        self.assertFalse(missed)
        self.assertAlmostEqual(signed, -0.25)
        self.assertAlmostEqual(lateral, 0.05)
        self.assertGreater(distance, manager.current_waypoint["switch_radius"])

        manager.global_pose.pose.position.x = 1.01
        ready, missed, signed, lateral, _distance = (
            manager.pass_through_switch_status())
        self.assertTrue(ready)
        self.assertFalse(missed)
        self.assertAlmostEqual(signed, 0.01)
        self.assertAlmostEqual(lateral, 0.05)

    def test_pass_through_detects_crossing_plane_outside_lateral_limit(self):
        manager = self.bare_manager()
        manager.current_waypoint = {
            "allow_local_odom_only": False,
            "switch_radius": 0.10,
            "pass_through_lateral_tolerance": 0.08,
        }
        manager.pass_through_center = (1.0, 0.0, 1.3)
        manager.pass_through_direction = (1.0, 0.0, 0.0)
        manager.global_pose = PoseStamped()
        manager.global_pose.pose.position.x = 0.95
        manager.global_pose.pose.position.y = 0.09
        manager.global_pose.pose.position.z = 1.3
        manager.global_pose_is_fresh = lambda: True

        ready, missed, _signed, _lateral, _distance = (
            manager.pass_through_switch_status())
        self.assertFalse(ready)
        self.assertFalse(missed)

        manager.global_pose.pose.position.x = 1.05

        ready, missed, _signed, lateral, _distance = (
            manager.pass_through_switch_status())

        self.assertFalse(ready)
        self.assertTrue(missed)
        self.assertAlmostEqual(lateral, 0.09)

    def test_pass_through_missed_plane_continues_to_next_waypoint(self):
        manager = self.bare_manager()
        manager.state = manager.FLYING
        manager.current_waypoint = {
            "name": "GATE_CENTER",
            "behavior": "pass_through",
            "action": "none",
            "align_yaw": False,
            "allow_local_odom_only": False,
            "pass_through_lateral_tolerance": 0.08,
            "timeout": 45.0,
        }
        manager.waypoints = [
            manager.current_waypoint,
            {"name": "GATE_AFTER", "behavior": "stop"},
        ]
        manager.waypoint_index = 0
        manager.last_log_state = manager.FLYING
        manager.pending_async_fault = ""
        manager.monitor_navigation_inputs_or_hold = lambda _state: True
        manager.adapter_fault = False
        manager.mavros_state = State()
        manager.mavros_state.mode = "OFFBOARD"
        manager.mavros_state.armed = True
        manager.last_setpoint_time = rospy.Time.now()
        manager.setpoint_timeout = 0.5
        manager.global_ready = lambda _allow_stale: True
        manager.global_invalid_since = rospy.Time(0)
        manager.maybe_refresh_goal = lambda: False
        manager.waypoint_error = lambda: (0.10, 0.02, "map")
        manager.pass_through_switch_status = lambda: (
            False, True, 0.01, 0.09, 0.09)
        manager.transition = lambda state: setattr(manager, "state", state)
        manager.force_hold_pub = FakePublisher()

        manager.step()

        self.assertEqual(manager.waypoint_index, 1)
        self.assertEqual(manager.state, manager.LOAD_WAYPOINT)
        self.assertTrue(manager.hot_switch_pending)
        self.assertEqual(manager.force_hold_pub.messages, [])

    def test_pause_recovers_to_same_waypoint_without_advancing(self):
        manager = self.bare_manager()
        manager.state = manager.PAUSE_HOLD
        manager.last_log_state = manager.PAUSE_HOLD
        manager.waypoint_index = 2
        manager.global_recovered_since = rospy.Time(0)
        manager.global_recovery_settle = 0.0
        manager.pause_timeout = 30.0
        manager.state_enter_time = rospy.Time.now()
        manager.force_hold_pub = FakePublisher()
        manager.adapter_enabled_param = "/test/adapter"
        manager.global_ready = lambda _allow_stale: True
        manager.monitor_navigation_inputs_or_hold = lambda _context: True
        manager.transition = lambda state: setattr(manager, "state", state)
        with mock.patch.object(MODULE.rospy, "set_param"):
            manager.step()
        self.assertEqual(manager.state, manager.LOAD_WAYPOINT)
        self.assertEqual(manager.waypoint_index, 2)

    def test_pass_through_load_does_not_request_force_hold(self):
        manager = self.bare_manager()
        manager.state = manager.LOAD_WAYPOINT
        manager.last_log_state = manager.LOAD_WAYPOINT
        manager.hot_switch_pending = True
        manager.adapter_enabled_param = "/test/adapter"
        manager.force_hold_pub = FakePublisher()
        manager.waypoints = [{"name": "AFTER"}]
        manager.waypoint_index = 0
        manager.monitor_navigation_inputs_or_hold = lambda _context: True
        manager.load_waypoint = lambda: True
        manager.transition = lambda state: setattr(manager, "state", state)

        with mock.patch.object(MODULE.rospy, "set_param"):
            manager.step()

        self.assertFalse(manager.force_hold_pub.messages[-1].data)
        self.assertEqual(manager.state, manager.SEND_GOAL)

    def test_recognition_waits_for_new_result_then_times_out(self):
        manager = self.bare_manager()
        manager.current_waypoint = {
            "name": "B_VIEW",
            "yaw_tolerance_deg": 5.0,
            "yaw_settle_time": 0.1,
            "yaw_timeout": 5.0,
            "action": "recognize",
            "action_timeout": 0.1,
        }
        manager.mavros_odom = Odometry()
        manager.mavros_odom.pose.pose.orientation.w = 1.0
        manager.action_hold_pose = (0.0, 0.0, 1.3, 0.0)
        manager.action_yaw_ready_since = rospy.Time.now() - rospy.Duration(1.0)
        manager.recognition_trigger_time = rospy.Time.now() - rospy.Duration(1.0)
        manager.last_recognition_time = manager.recognition_trigger_time - rospy.Duration(1.0)
        manager.last_recognition_result = "old_result"
        manager.force_hold_pub = FakePublisher()
        manager.recognition_trigger_pub = FakePublisher()
        manager.adapter_enabled_param = "/test/adapter"
        manager.publish_position = lambda _pose: None
        failures = []
        manager.fail = failures.append
        with mock.patch.object(MODULE.rospy, "set_param"):
            manager.run_action()
        self.assertEqual(failures, ["recognition timeout at B_VIEW"])

    def test_waypoint_advance_and_final_land_are_distinct(self):
        manager = self.bare_manager()
        manager.waypoint_index = 1
        manager.current_waypoint = {
            "name": "PASS",
            "action": "none",
            "align_yaw": False,
            "behavior": "pass_through",
            "switch_radius": 0.35,
        }
        self.assertTrue(manager.waypoint_position_reached(0.30, 0.10))
        self.assertFalse(manager.waypoint_position_reached(0.35, 0.10))
        transitions = []
        manager.transition = transitions.append
        manager.complete_waypoint()
        self.assertEqual(manager.waypoint_index, 2)
        self.assertEqual(transitions[-1], manager.LOAD_WAYPOINT)
        self.assertTrue(manager.hot_switch_pending)

        manager.current_waypoint = {
            "name": "LAND_TOP",
            "action": "land",
            "align_yaw": False,
        }
        manager.capture_hold_pose = lambda: True
        manager.complete_waypoint()
        self.assertEqual(transitions[-1], manager.LAND)


if __name__ == "__main__":
    unittest.main()
