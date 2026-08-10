#!/usr/bin/env python3

import importlib.util
import math
import os
import unittest

from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from std_msgs.msg import Float64MultiArray, UInt64MultiArray


SCRIPT_PATH = os.path.join(
    os.path.dirname(os.path.dirname(__file__)),
    "scripts",
    "position_cmd_to_mavros_local.py",
)
SPEC = importlib.util.spec_from_file_location("position_cmd_adapter", SCRIPT_PATH)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)
PositionCmdToMavrosLocal = MODULE.PositionCmdToMavrosLocal


class PositionCmdAdapterTest(unittest.TestCase):
    def bare_adapter(self):
        adapter = PositionCmdToMavrosLocal.__new__(PositionCmdToMavrosLocal)
        adapter.min_z = 0.4
        adapter.max_z = 1.75
        adapter.max_vel = 0.2
        adapter.max_acc = 0.2
        adapter.command_limit_tolerance = 0.01
        adapter.use_accel_feedforward = False
        adapter.max_command_position_jump = 0.15
        adapter.max_replan_start_error = 0.15
        adapter.max_command_velocity_jump = 0.15
        adapter.height_corridor_ack_topic = ""
        adapter.goal_trajectory_ack_topic = ""
        adapter.height_corridor_tolerance = 0.01
        adapter.active_height_corridor = None
        adapter.active_height_corridor_generation = 0
        adapter.corridor_transition_pending = False
        adapter.goal_trajectory_ids = {}
        adapter.executing_goal_id = 0
        adapter.executing_trajectory_id = None
        adapter.executing_goal_pub = None
        adapter.timeout_hold_active = False
        adapter.last_cmd = None
        adapter.last_sp_pos = [1.0, 2.0, 1.30]
        adapter.last_sp_vel = [0.10, 0.0, 0.0]
        adapter.last_sp_trajectory_id = 7
        adapter.hold_pose = ([1.0, 2.0, 1.30], 0.0)
        adapter.odom = Odometry()
        adapter.odom.pose.pose.position.x = 1.0
        adapter.odom.pose.pose.position.y = 2.0
        adapter.odom.pose.pose.position.z = 1.30
        adapter.odom_is_fresh = lambda: True
        adapter.capture_hold_from_odom = lambda require_height_band=False: False
        return adapter

    @staticmethod
    def command():
        command = PositionCommand()
        command.position.x = 1.01
        command.position.y = 2.0
        command.position.z = 1.30
        command.velocity.x = 0.11
        command.acceleration.x = 0.05
        command.yaw = 0.2
        command.trajectory_flag = PositionCommand.TRAJECTORY_STATUS_READY
        command.trajectory_id = 7
        return command

    def test_valid_command_is_not_retimed_or_integrated(self):
        adapter = self.bare_adapter()
        command = self.command()
        desired = adapter.desired_from_cmd(command)
        self.assertIsNotNone(desired)
        position, velocity, acceleration, yaw = desired
        self.assertEqual(position, [1.01, 2.0, 1.30])
        self.assertEqual(velocity, [0.11, 0.0, 0.0])
        self.assertEqual(acceleration, [0.0, 0.0, 0.0])
        self.assertAlmostEqual(yaw, 0.2)

    def test_nonfinite_and_over_limit_commands_are_rejected(self):
        adapter = self.bare_adapter()
        command = self.command()
        command.velocity.x = 0.25
        self.assertIn("speed", adapter.command_validation_error(command))

        command = self.command()
        command.position.z = math.nan
        self.assertIn("non-finite", adapter.command_validation_error(command))

    def test_sudden_position_jump_is_rejected(self):
        adapter = self.bare_adapter()
        command = self.command()
        command.position.x = 1.30
        self.assertIn("position jump", adapter.command_validation_error(command))

    def test_new_replan_may_correct_old_setpoint_when_close_to_actual(self):
        adapter = self.bare_adapter()
        adapter.last_sp_pos = [1.20, 2.0, 1.30]
        command = self.command()
        command.trajectory_id = 8
        command.position.x = 1.02
        self.assertEqual(adapter.command_validation_error(command), "")

    def test_new_replan_far_from_actual_is_rejected(self):
        adapter = self.bare_adapter()
        adapter.last_sp_pos = [1.20, 2.0, 1.30]
        command = self.command()
        command.trajectory_id = 8
        command.position.x = 0.70
        self.assertIn("position jump", adapter.command_validation_error(command))

    def test_same_trajectory_cannot_use_replan_handover_exception(self):
        adapter = self.bare_adapter()
        adapter.last_sp_pos = [1.20, 2.0, 1.30]
        command = self.command()
        command.position.x = 1.02
        self.assertIn("position jump", adapter.command_validation_error(command))

    def test_same_trajectory_terminal_hold_may_set_velocity_to_zero(self):
        adapter = self.bare_adapter()
        adapter.last_sp_vel = [0.20, 0.0, 0.0]
        command = self.command()
        command.velocity.x = 0.0
        command.trajectory_flag = PositionCommand.TRAJECTORY_STATUS_COMPLETED
        self.assertEqual(adapter.command_validation_error(command), "")

    def test_terminal_hold_cannot_hide_another_trajectory_velocity_jump(self):
        adapter = self.bare_adapter()
        adapter.last_sp_vel = [0.20, 0.0, 0.0]
        command = self.command()
        command.velocity.x = 0.0
        command.trajectory_id = 8
        command.trajectory_flag = PositionCommand.TRAJECTORY_STATUS_COMPLETED
        self.assertIn("velocity jump", adapter.command_validation_error(command))

    def test_ready_command_velocity_jump_is_still_rejected(self):
        adapter = self.bare_adapter()
        adapter.last_sp_vel = [0.20, 0.0, 0.0]
        command = self.command()
        command.velocity.x = 0.0
        self.assertIn("velocity jump", adapter.command_validation_error(command))

    def test_unacknowledged_gap_resets_recovery_validation_to_actual_hold(self):
        adapter = self.bare_adapter()
        adapter.last_sp_pos = [1.38, 2.0, 1.30]
        adapter.last_sp_vel = [0.23, 0.0, 0.0]
        adapter.last_sp_trajectory_id = 10
        adapter.odom.pose.pose.position.x = 1.49

        def capture_hold(require_height_band=False):
            self.assertTrue(require_height_band)
            adapter.hold_pose = ([1.49, 2.0, 1.30], 0.0)
            return True

        adapter.capture_hold_from_odom = capture_hold
        adapter.begin_command_hold()

        self.assertEqual(adapter.last_sp_pos, [1.49, 2.0, 1.30])
        self.assertEqual(adapter.last_sp_vel, [0.0, 0.0, 0.0])
        self.assertIsNone(adapter.last_sp_trajectory_id)

        recovery = self.command()
        recovery.trajectory_id = 12
        recovery.position.x = 1.499
        recovery.velocity.x = 0.003
        recovery.velocity.y = 0.016
        recovery.velocity.z = 0.005
        self.assertEqual(adapter.command_validation_error(recovery), "")

    def test_acceleration_limit_only_applies_when_feedforward_is_enabled(self):
        adapter = self.bare_adapter()
        command = self.command()
        command.acceleration.z = 0.9
        self.assertEqual(adapter.command_validation_error(command), "")

        adapter.use_accel_feedforward = True
        self.assertIn("acceleration", adapter.command_validation_error(command))

    def test_applied_height_corridor_is_enforced(self):
        adapter = self.bare_adapter()
        adapter.height_corridor_ack_topic = "/corridor_applied"
        adapter.active_height_corridor = (1.20, 1.50)
        command = self.command()
        command.position.z = 1.15
        self.assertIn("active corridor", adapter.command_validation_error(command))

        command.position.z = 1.35
        self.assertEqual(adapter.command_validation_error(command), "")

    def test_corridor_transition_requires_ack_for_current_generation(self):
        adapter = self.bare_adapter()
        adapter.height_corridor_ack_topic = "/corridor_applied"
        adapter.goal_trajectory_ack_topic = "/goal_trajectory_ack"
        old_command = self.command()
        adapter.last_cmd = old_command

        adapter.height_corridor_ack_cb(
            Float64MultiArray(data=[1.0, 1.20, 1.50]))

        self.assertTrue(adapter.corridor_transition_pending)
        self.assertFalse(
            adapter.command_matches_current_goal_trajectory(old_command))

        old_goal_replan = self.command()
        old_goal_replan.trajectory_id = 8
        self.assertFalse(
            adapter.command_matches_current_goal_trajectory(old_goal_replan))

        adapter.goal_trajectory_ack_cb(
            UInt64MultiArray(data=[1, 3, 9]))
        self.assertFalse(
            adapter.command_matches_current_goal_trajectory(old_goal_replan))
        current_goal_command = self.command()
        current_goal_command.trajectory_id = 9
        self.assertTrue(
            adapter.command_matches_current_goal_trajectory(current_goal_command))

    def test_old_generation_replan_cannot_release_new_corridor(self):
        adapter = self.bare_adapter()
        adapter.active_height_corridor_generation = 2
        adapter.goal_trajectory_ack_cb(UInt64MultiArray(data=[1, 2, 8]))
        command = self.command()
        command.trajectory_id = 8
        self.assertFalse(adapter.command_matches_current_goal_trajectory(command))

    def test_old_goal_replan_cannot_replace_newer_goal_ack(self):
        adapter = self.bare_adapter()
        adapter.active_height_corridor_generation = 1
        adapter.goal_trajectory_ack_cb(UInt64MultiArray(data=[1, 5, 9]))
        adapter.goal_trajectory_ack_cb(UInt64MultiArray(data=[1, 4, 10]))
        self.assertEqual(adapter.goal_trajectory_ids[1], (5, 9))
        old_goal_command = self.command()
        old_goal_command.trajectory_id = 10
        self.assertFalse(
            adapter.command_matches_current_goal_trajectory(old_goal_command))

    def test_hot_switch_allows_old_until_new_arrives_then_blocks_old(self):
        adapter = self.bare_adapter()
        adapter.height_corridor_ack_topic = "/corridor_applied"
        adapter.goal_trajectory_ack_topic = "/goal_trajectory_ack"
        adapter.active_height_corridor_generation = 1
        adapter.goal_trajectory_ack_cb(UInt64MultiArray(data=[1, 3, 9]))
        old_command = self.command()
        old_command.trajectory_id = 9
        self.assertTrue(adapter.command_is_authorized_for_course_goal(old_command))
        self.assertEqual(adapter.executing_goal_id, 3)

        adapter.goal_trajectory_ack_cb(UInt64MultiArray(data=[1, 4, 10]))
        self.assertTrue(adapter.command_is_authorized_for_course_goal(old_command))

        new_command = self.command()
        new_command.trajectory_id = 10
        self.assertTrue(adapter.command_is_authorized_for_course_goal(new_command))
        self.assertEqual(adapter.executing_goal_id, 4)
        self.assertEqual(adapter.executing_trajectory_id, 10)
        self.assertFalse(adapter.command_is_authorized_for_course_goal(old_command))

    def test_older_replan_ack_for_same_goal_is_ignored(self):
        adapter = self.bare_adapter()
        adapter.active_height_corridor_generation = 1
        adapter.goal_trajectory_ack_cb(UInt64MultiArray(data=[1, 5, 11]))
        adapter.goal_trajectory_ack_cb(UInt64MultiArray(data=[1, 5, 10]))
        self.assertEqual(adapter.goal_trajectory_ids[1], (5, 11))

    def test_corridor_transition_requires_ready_trajectory(self):
        adapter = self.bare_adapter()
        adapter.active_height_corridor_generation = 2
        adapter.goal_trajectory_ids[2] = (3, 8)
        command = self.command()
        command.trajectory_id = 8
        command.trajectory_flag = 0
        self.assertFalse(adapter.command_matches_current_goal_trajectory(command))


if __name__ == "__main__":
    unittest.main()
