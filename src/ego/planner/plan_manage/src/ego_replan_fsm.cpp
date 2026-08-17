
#include <plan_manage/ego_replan_fsm.h>
#include <plan_manage/pass_through_constraint.h>
#include <plan_manage/tracking_recovery_policy.h>

namespace ego_planner
{

  void EGOReplanFSM::init(ros::NodeHandle &nh)
  {
    current_wp_ = 0;
    exec_state_ = FSM_EXEC_STATE::INIT;
    have_target_ = false;
    have_odom_ = false;
    have_valid_velocity_ = false;
    emergency_stop_ready_since_ = ros::Time(0);
    tracking_error_since_ = ros::Time(0);
    last_tracking_error_replan_ = ros::Time(0);
    tracking_recovery_good_since_ = ros::Time(0);
    tracking_recovery_active_ = false;
    active_goal_generation_ = 0;
    active_goal_id_ = 0;
    last_course_planning_failure_ = ros::Time(0);
    stop_at_goal_ = true;
    hold_course_yaw_ = false;
    has_pass_through_constraint_ = false;
    course_yaw_ = 0.0;
    pass_through_tolerance_ = 0.0;
    odom_vel_.setZero();
    have_recv_pre_agent_ = false;

    /*  fsm param  */
    nh.param("fsm/flight_type", target_type_, -1);
    nh.param("fsm/thresh_replan_time", replan_thresh_, -1.0);
    nh.param("fsm/thresh_no_replan_meter", no_replan_thresh_, -1.0);
    nh.param("fsm/planning_horizon", planning_horizen_, -1.0);
    nh.param("fsm/planning_horizen_time", planning_horizen_time_, -1.0);
    nh.param("fsm/emergency_time", emergency_time_, 1.0);
    nh.param("fsm/realworld_experiment", flag_realworld_experiment_, false);
    nh.param("fsm/fail_safe", enable_fail_safe_, true);
    nh.param("fsm/require_velocity_valid", require_velocity_valid_, false);
    nh.param("fsm/velocity_timeout", velocity_timeout_, 0.3);
    nh.param("fsm/emergency_stop_speed_threshold", emergency_stop_speed_threshold_, 0.1);
    nh.param("fsm/emergency_stop_settle_time", emergency_stop_settle_time_, 0.5);
    nh.param("fsm/enable_tracking_error_replan", enable_tracking_error_replan_, false);
    nh.param("fsm/tracking_error_replan_distance", tracking_error_replan_distance_, 0.15);
    nh.param("fsm/tracking_lateral_error_replan_distance",
             tracking_lateral_error_replan_distance_, 0.12);
    nh.param("fsm/tracking_error_replan_settle_time",
             tracking_error_replan_settle_time_, 0.4);
    nh.param("fsm/tracking_error_replan_cooldown", tracking_error_replan_cooldown_, 1.0);
    nh.param("fsm/tracking_recovery_time_scale", tracking_recovery_time_scale_, 1.4);
    nh.param("fsm/tracking_recovery_release_ratio", tracking_recovery_release_ratio_, 0.65);
    nh.param("fsm/tracking_recovery_release_settle_time",
             tracking_recovery_release_settle_time_, 1.0);
    nh.param<std::string>("fsm/course_goal_topic", course_goal_topic_, "");
    nh.param<std::string>("fsm/goal_trajectory_ack_topic", goal_trajectory_ack_topic_, "");
    nh.param("fsm/course_planning_failure_retry_interval",
             course_planning_failure_retry_interval_, 0.0);
    if (!std::isfinite(course_planning_failure_retry_interval_) ||
        course_planning_failure_retry_interval_ < 0.0)
    {
      ROS_FATAL("Invalid course planning failure retry interval: %.3f",
                course_planning_failure_retry_interval_);
      ros::shutdown();
      return;
    }
    if (enable_tracking_error_replan_ &&
        (!std::isfinite(tracking_error_replan_distance_) ||
         !std::isfinite(tracking_lateral_error_replan_distance_) ||
         !std::isfinite(tracking_error_replan_settle_time_) ||
         !std::isfinite(tracking_error_replan_cooldown_) ||
         !std::isfinite(tracking_recovery_time_scale_) ||
         !std::isfinite(tracking_recovery_release_ratio_) ||
         !std::isfinite(tracking_recovery_release_settle_time_) ||
         tracking_error_replan_distance_ <= 0.0 ||
         tracking_lateral_error_replan_distance_ <= 0.0 ||
         tracking_error_replan_settle_time_ <= 0.0 ||
         tracking_error_replan_cooldown_ < 0.0 ||
         tracking_recovery_time_scale_ < 1.0 ||
         tracking_recovery_release_ratio_ <= 0.0 ||
         tracking_recovery_release_ratio_ >= 1.0 ||
         tracking_recovery_release_settle_time_ <= 0.0))
    {
      ROS_FATAL("Invalid tracking-error replanning configuration.");
      ros::shutdown();
      return;
    }

    have_trigger_ = !flag_realworld_experiment_;

    nh.param("fsm/waypoint_num", waypoint_num_, -1);
    nh.param("fsm/manual_target_z", manual_target_z_, 0.5);
    nh.param("fsm/use_goal_z", use_goal_z_, false);
    for (int i = 0; i < waypoint_num_; i++)
    {
      nh.param("fsm/waypoint" + to_string(i) + "_x", waypoints_[i][0], -1.0);
      nh.param("fsm/waypoint" + to_string(i) + "_y", waypoints_[i][1], -1.0);
      nh.param("fsm/waypoint" + to_string(i) + "_z", waypoints_[i][2], -1.0);
    }

    /* initialize main modules */
    visualization_.reset(new PlanningVisualization(nh));
    planner_manager_.reset(new EGOPlannerManager);
    planner_manager_->initPlanModules(nh, visualization_);
    planner_manager_->deliverTrajToOptimizer(); // store trajectories
    planner_manager_->setDroneIdtoOpt();

    /* callback */
    exec_timer_ = nh.createTimer(ros::Duration(0.01), &EGOReplanFSM::execFSMCallback, this);
    safety_timer_ = nh.createTimer(ros::Duration(0.05), &EGOReplanFSM::checkCollisionCallback, this);

    odom_sub_ = nh.subscribe("odom_world", 1, &EGOReplanFSM::odometryCallback, this);
    stop_sub_ = nh.subscribe("planning/stop", 1, &EGOReplanFSM::stopCallback, this);

    if (planner_manager_->pp_.drone_id >= 1)
    {
      string sub_topic_name = string("/drone_") + std::to_string(planner_manager_->pp_.drone_id - 1) + string("_planning/swarm_trajs");
      swarm_trajs_sub_ = nh.subscribe(sub_topic_name.c_str(), 10, &EGOReplanFSM::swarmTrajsCallback, this, ros::TransportHints().tcpNoDelay());
    }
    string pub_topic_name = string("/drone_") + std::to_string(planner_manager_->pp_.drone_id) + string("_planning/swarm_trajs");
    swarm_trajs_pub_ = nh.advertise<traj_utils::MultiBsplines>(pub_topic_name.c_str(), 10);

    broadcast_bspline_pub_ = nh.advertise<traj_utils::Bspline>("planning/broadcast_bspline_from_planner", 10);
    broadcast_bspline_sub_ = nh.subscribe("planning/broadcast_bspline_to_planner", 100, &EGOReplanFSM::BroadcastBsplineCallback, this, ros::TransportHints().tcpNoDelay());

    bspline_pub_ = nh.advertise<traj_utils::Bspline>("planning/bspline", 10);
    data_disp_pub_ = nh.advertise<traj_utils::DataDisp>("planning/data_display", 100);
    if (!goal_trajectory_ack_topic_.empty())
      goal_trajectory_ack_pub_ = nh.advertise<std_msgs::UInt64MultiArray>(goal_trajectory_ack_topic_, 10);

    if (target_type_ == TARGET_TYPE::MANUAL_TARGET)
    {
      if (course_goal_topic_.empty())
      {
        waypoint_sub_ = nh.subscribe("/move_base_simple/goal", 1, &EGOReplanFSM::waypointCallback, this);
      }
      else
      {
        waypoint_sub_ = nh.subscribe(course_goal_topic_, 1, &EGOReplanFSM::courseGoalCallback, this);
        ROS_WARN("EGO using generation-safe course goal topic: %s", course_goal_topic_.c_str());
      }
    }
    else if (target_type_ == TARGET_TYPE::PRESET_TARGET)
    {
      trigger_sub_ = nh.subscribe("/traj_start_trigger", 1, &EGOReplanFSM::triggerCallback, this);

      ROS_INFO("Wait for 1 second.");
      int count = 0;
      while (ros::ok() && count++ < 1000)
      {
        ros::spinOnce();
        ros::Duration(0.001).sleep();
      }

      ROS_WARN("Waiting for trigger from [n3ctrl] from RC");

      while (ros::ok() && (!have_odom_ || !have_trigger_))
      {
        ros::spinOnce();
        ros::Duration(0.001).sleep();
      }

      readGivenWps();
    }
    else
      cout << "Wrong target_type_ value! target_type_=" << target_type_ << endl;
  }

  void EGOReplanFSM::readGivenWps()
  {
    if (waypoint_num_ <= 0)
    {
      ROS_ERROR("Wrong waypoint_num_ = %d", waypoint_num_);
      return;
    }

    wps_.resize(waypoint_num_);
    for (int i = 0; i < waypoint_num_; i++)
    {
      wps_[i](0) = waypoints_[i][0];
      wps_[i](1) = waypoints_[i][1];
      wps_[i](2) = waypoints_[i][2];

      // end_pt_ = wps_.back();
    }

    // bool success = planner_manager_->planGlobalTrajWaypoints(
    //   odom_pos_, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
    //   wps_, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

    for (size_t i = 0; i < (size_t)waypoint_num_; i++)
    {
      visualization_->displayGoalPoint(wps_[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
      ros::Duration(0.001).sleep();
    }

    // plan first global waypoint
    wp_id_ = 0;
    planNextWaypoint(wps_[wp_id_]);

    // if (success)
    // {

    //   /*** display ***/
    //   constexpr double step_size_t = 0.1;
    //   int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
    //   std::vector<Eigen::Vector3d> gloabl_traj(i_end);
    //   for (int i = 0; i < i_end; i++)
    //   {
    //     gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
    //   }

    //   end_vel_.setZero();
    //   have_target_ = true;
    //   have_new_target_ = true;

    //   /*** FSM ***/
    //   // if (exec_state_ == WAIT_TARGET)
    //   //changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
    //   // trigger_ = true;
    //   // else if (exec_state_ == EXEC_TRAJ)
    //   //   changeFSMExecState(REPLAN_TRAJ, "TRIG");

    //   // visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(1, 0, 0, 1), 0.3, 0);
    //   ros::Duration(0.001).sleep();
    //   visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    //   ros::Duration(0.001).sleep();
    // }
    // else
    // {
    //   ROS_ERROR("Unable to generate global trajectory!");
    // }
  }

  bool EGOReplanFSM::planNextWaypoint(const Eigen::Vector3d next_wp,
                                      const Eigen::Vector3d &terminal_velocity,
                                      bool stop_at_goal,
                                      const std::vector<Eigen::Vector3d> &required_waypoints)
  {
    tracking_error_since_ = ros::Time(0);
    if (!velocityStateValid(ros::Time::now()))
    {
      ROS_ERROR_THROTTLE(1.0, "Refusing a new EGO trajectory: odometry velocity is invalid or stale.");
      return false;
    }

    bool success = false;
    if (required_waypoints.empty())
    {
      success = planner_manager_->planGlobalTraj(
          odom_pos_, odom_vel_, Eigen::Vector3d::Zero(), next_wp,
          terminal_velocity, Eigen::Vector3d::Zero());
    }
    else
    {
      std::vector<Eigen::Vector3d> route = required_waypoints;
      route.push_back(next_wp);
      success = planner_manager_->planGlobalTrajWaypoints(
          odom_pos_, odom_vel_, Eigen::Vector3d::Zero(), route,
          terminal_velocity, Eigen::Vector3d::Zero());
    }

    // visualization_->displayGoalPoint(next_wp, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, 0);

    if (success)
    {
      end_pt_ = next_wp;

      /*** display ***/
      constexpr double step_size_t = 0.1;
      int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
      vector<Eigen::Vector3d> gloabl_traj(i_end);
      for (int i = 0; i < i_end; i++)
      {
        gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
      }

      end_vel_ = terminal_velocity;
      stop_at_goal_ = stop_at_goal;
      tracking_recovery_good_since_ = ros::Time(0);
      tracking_recovery_active_ = false;
      have_target_ = true;
      have_new_target_ = true;

      /*** FSM ***/
      if (exec_state_ == WAIT_TARGET)
        changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
      else
      {
        while (exec_state_ != EXEC_TRAJ)
        {
          ros::spinOnce();
          ros::Duration(0.001).sleep();
        }
        changeFSMExecState(REPLAN_TRAJ, "TRIG");
      }

      // visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(1, 0, 0, 1), 0.3, 0);
      visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
      return true;
    }
    else
    {
      ROS_ERROR("Unable to generate global trajectory!");
      return false;
    }
  }

  void EGOReplanFSM::triggerCallback(const geometry_msgs::PoseStampedPtr &msg)
  {
    have_trigger_ = true;
    cout << "Triggered!" << endl;
    init_pt_ = odom_pos_;
  }

  void EGOReplanFSM::waypointCallback(const geometry_msgs::PoseStampedPtr &msg)
  {
    if (!std::isfinite(msg->pose.position.x) || !std::isfinite(msg->pose.position.y) ||
        !std::isfinite(msg->pose.position.z) || msg->pose.position.z < -0.1)
      return;

    cout << "Triggered!" << endl;
    // trigger_ = true;
    init_pt_ = odom_pos_;

    const double target_z = use_goal_z_ ? msg->pose.position.z : manual_target_z_;
    Eigen::Vector3d end_wp(msg->pose.position.x, msg->pose.position.y, target_z);

    if (planNextWaypoint(end_wp))
    {
      active_goal_generation_ = 0;
      active_goal_id_ = 0;
      hold_course_yaw_ = false;
      has_pass_through_constraint_ = false;
    }
  }

  void EGOReplanFSM::courseGoalCallback(const traj_utils::CourseGoalConstPtr &msg)
  {
    if (msg->generation == 0)
    {
      ROS_ERROR_THROTTLE(1.0, "Rejecting course goal with generation=0.");
      return;
    }
    if (msg->goal_id == 0)
    {
      ROS_ERROR_THROTTLE(1.0, "Rejecting course goal with goal_id=0.");
      return;
    }
    if (msg->header.frame_id != "world")
    {
      ROS_ERROR_THROTTLE(1.0, "Rejecting course goal in frame '%s'; expected 'world'.",
                         msg->header.frame_id.c_str());
      return;
    }
    if (!std::isfinite(msg->x) || !std::isfinite(msg->y) ||
        !std::isfinite(msg->z) || !std::isfinite(msg->yaw) ||
        !std::isfinite(msg->terminal_velocity_x) ||
        !std::isfinite(msg->terminal_velocity_y) ||
        !std::isfinite(msg->terminal_velocity_z) || msg->z < -0.1)
    {
      ROS_ERROR_THROTTLE(1.0, "Rejecting non-finite or invalid course goal.");
      return;
    }
    if (msg->has_lookahead &&
        (!std::isfinite(msg->lookahead_x) ||
         !std::isfinite(msg->lookahead_y) ||
         !std::isfinite(msg->lookahead_z) ||
         !std::isfinite(msg->lookahead_terminal_velocity_x) ||
         !std::isfinite(msg->lookahead_terminal_velocity_y) ||
         !std::isfinite(msg->lookahead_terminal_velocity_z) ||
         !std::isfinite(msg->pass_through_tolerance) ||
         msg->pass_through_tolerance <= 0.0))
    {
      ROS_ERROR_THROTTLE(1.0, "Rejecting invalid pass-through lookahead.");
      return;
    }
    if (msg->has_lookahead && msg->stop_at_goal)
    {
      ROS_ERROR_THROTTLE(1.0, "Rejecting stop course goal with pass-through lookahead.");
      return;
    }

    const uint64_t corridor_generation =
        planner_manager_->grid_map_->getActiveFlightHeightCorridorGeneration();
    if (msg->generation != corridor_generation)
    {
      ROS_WARN_THROTTLE(1.0,
                        "Waiting for matching flight corridor before accepting course goal: "
                        "goal_generation=%lu corridor_generation=%lu",
                        static_cast<unsigned long>(msg->generation),
                        static_cast<unsigned long>(corridor_generation));
      return;
    }
    if (msg->generation < active_goal_generation_ ||
        (msg->generation == active_goal_generation_ &&
         msg->goal_id < active_goal_id_))
    {
      ROS_WARN_THROTTLE(
          1.0,
          "Rejecting stale course goal: generation=%lu goal_id=%lu; "
          "active_generation=%lu active_goal_id=%lu.",
          static_cast<unsigned long>(msg->generation),
          static_cast<unsigned long>(msg->goal_id),
          static_cast<unsigned long>(active_goal_generation_),
          static_cast<unsigned long>(active_goal_id_));
      return;
    }

    cout << "Triggered course goal generation " << msg->generation << "!" << endl;
    init_pt_ = odom_pos_;

    const double target_z = use_goal_z_ ? msg->z : manual_target_z_;
    const Eigen::Vector3d end_wp(msg->x, msg->y, target_z);
    const Eigen::Vector3d terminal_velocity(
        msg->terminal_velocity_x, msg->terminal_velocity_y,
        msg->terminal_velocity_z);
    if (terminal_velocity.norm() > planner_manager_->pp_.max_vel_ + 1e-6)
    {
      ROS_ERROR_THROTTLE(1.0,
                         "Rejecting course goal terminal speed %.3fm/s above %.3fm/s.",
                         terminal_velocity.norm(), planner_manager_->pp_.max_vel_);
      return;
    }
    if (msg->stop_at_goal && terminal_velocity.norm() > 1e-6)
    {
      ROS_ERROR_THROTTLE(1.0, "Rejecting stop course goal with nonzero terminal velocity.");
      return;
    }
    const Eigen::Vector3d planning_end = msg->has_lookahead
                                             ? Eigen::Vector3d(
                                                   msg->lookahead_x,
                                                   msg->lookahead_y,
                                                   msg->lookahead_z)
                                             : end_wp;
    const Eigen::Vector3d planning_terminal_velocity =
        msg->has_lookahead
            ? Eigen::Vector3d(msg->lookahead_terminal_velocity_x,
                              msg->lookahead_terminal_velocity_y,
                              msg->lookahead_terminal_velocity_z)
            : terminal_velocity;
    const bool planning_stop_at_goal =
        msg->has_lookahead ? msg->lookahead_stop_at_goal : msg->stop_at_goal;
    if (planning_terminal_velocity.norm() > planner_manager_->pp_.max_vel_ + 1e-6)
    {
      ROS_ERROR_THROTTLE(
          1.0, "Rejecting lookahead terminal speed %.3fm/s above %.3fm/s.",
          planning_terminal_velocity.norm(), planner_manager_->pp_.max_vel_);
      return;
    }
    if (planning_stop_at_goal && planning_terminal_velocity.norm() > 1e-6)
    {
      ROS_ERROR_THROTTLE(
          1.0, "Rejecting stop lookahead with nonzero terminal velocity.");
      return;
    }
    const Eigen::Vector3d pass_direction = planning_end - end_wp;
    if (msg->has_lookahead && pass_direction.norm() < 1e-3)
    {
      ROS_ERROR_THROTTLE(1.0, "Rejecting pass-through lookahead overlapping its center.");
      return;
    }
    if (active_goal_generation_ == msg->generation &&
        active_goal_id_ == msg->goal_id &&
        (end_pt_ - planning_end).norm() < 1e-6 &&
        (end_vel_ - planning_terminal_velocity).norm() < 1e-6 &&
        stop_at_goal_ == planning_stop_at_goal &&
        hold_course_yaw_ == msg->hold_yaw &&
        (!msg->hold_yaw || std::fabs(course_yaw_ - msg->yaw) < 1e-6) &&
        has_pass_through_constraint_ == msg->has_lookahead &&
        (!msg->has_lookahead ||
         ((pass_through_center_ - end_wp).norm() < 1e-6 &&
          std::fabs(pass_through_tolerance_ -
                    msg->pass_through_tolerance) < 1e-6)))
    {
      return;
    }
    std::vector<Eigen::Vector3d> required_waypoints;
    if (msg->has_lookahead)
      required_waypoints.push_back(end_wp);
    if (planNextWaypoint(planning_end, planning_terminal_velocity,
                         planning_stop_at_goal, required_waypoints))
    {
      active_goal_generation_ = msg->generation;
      active_goal_id_ = msg->goal_id;
      hold_course_yaw_ = msg->hold_yaw;
      course_yaw_ = msg->yaw;
      has_pass_through_constraint_ = msg->has_lookahead;
      if (msg->has_lookahead)
      {
        pass_through_center_ = end_wp;
        pass_through_direction_ = pass_direction.normalized();
        pass_through_tolerance_ = msg->pass_through_tolerance;
      }
      last_course_planning_failure_ = ros::Time(0);
      ROS_WARN("EGO accepted course goal: generation=%lu goal_id=%lu target=(%.3f, %.3f, %.3f) "
               "yaw=%.1fdeg hold_yaw=%s stop=%s terminal_speed=%.3fm/s lookahead=%s",
               static_cast<unsigned long>(active_goal_generation_),
               static_cast<unsigned long>(active_goal_id_), msg->x, msg->y,
               target_z, msg->yaw * 180.0 / M_PI,
               msg->hold_yaw ? "true" : "false",
               msg->stop_at_goal ? "true" : "false", terminal_velocity.norm(),
               msg->has_lookahead ? "true" : "false");
    }
  }

  void EGOReplanFSM::stopCallback(const std_msgs::EmptyConstPtr &)
  {
    const bool was_active = have_target_ || exec_state_ != WAIT_TARGET;
    have_target_ = false;
    have_new_target_ = false;
    have_trigger_ = false;
    flag_escape_emergency_ = false;
    emergency_stop_ready_since_ = ros::Time(0);
    tracking_error_since_ = ros::Time(0);
    tracking_recovery_good_since_ = ros::Time(0);
    tracking_recovery_active_ = false;
    active_goal_generation_ = 0;
    active_goal_id_ = 0;
    hold_course_yaw_ = false;
    has_pass_through_constraint_ = false;
    last_course_planning_failure_ = ros::Time(0);

    if (exec_state_ != WAIT_TARGET)
      changeFSMExecState(WAIT_TARGET, "STOP");

    if (was_active)
      ROS_WARN("EGO target cancelled; replanning stopped.");
    else
      ROS_WARN("EGO stop received with no active target.");
  }

  void EGOReplanFSM::publishGoalTrajectoryAck(int64_t trajectory_id)
  {
    if (goal_trajectory_ack_topic_.empty() || active_goal_generation_ == 0 ||
        active_goal_id_ == 0)
      return;
    if (trajectory_id <= 0)
    {
      ROS_ERROR("Refusing invalid goal trajectory acknowledgement: generation=%lu trajectory_id=%ld",
                static_cast<unsigned long>(active_goal_generation_), static_cast<long>(trajectory_id));
      return;
    }

    std_msgs::UInt64MultiArray ack;
    ack.data = {active_goal_generation_, active_goal_id_,
                static_cast<uint64_t>(trajectory_id)};
    goal_trajectory_ack_pub_.publish(ack);
    ROS_WARN("EGO goal trajectory ready: generation=%lu goal_id=%lu trajectory_id=%ld",
             static_cast<unsigned long>(active_goal_generation_),
             static_cast<unsigned long>(active_goal_id_), static_cast<long>(trajectory_id));
  }

  void EGOReplanFSM::odometryCallback(const nav_msgs::OdometryConstPtr &msg)
  {
    if (!std::isfinite(msg->pose.pose.position.x) ||
        !std::isfinite(msg->pose.pose.position.y) ||
        !std::isfinite(msg->pose.pose.position.z))
    {
      ROS_ERROR_THROTTLE(1.0, "Rejecting non-finite EGO odometry position.");
      return;
    }

    odom_pos_(0) = msg->pose.pose.position.x;
    odom_pos_(1) = msg->pose.pose.position.y;
    odom_pos_(2) = msg->pose.pose.position.z;

    if (std::isfinite(msg->twist.twist.linear.x) &&
        std::isfinite(msg->twist.twist.linear.y) &&
        std::isfinite(msg->twist.twist.linear.z))
    {
      odom_vel_(0) = msg->twist.twist.linear.x;
      odom_vel_(1) = msg->twist.twist.linear.y;
      odom_vel_(2) = msg->twist.twist.linear.z;
      odom_velocity_stamp_ = msg->header.stamp;
      have_valid_velocity_ = true;
    }
    else
    {
      have_valid_velocity_ = false;
      ROS_ERROR_THROTTLE(1.0, "EGO odometry contains invalid velocity; preserving pose but rejecting velocity.");
    }

    //odom_acc_ = estimateAcc( msg );

    odom_orient_.w() = msg->pose.pose.orientation.w;
    odom_orient_.x() = msg->pose.pose.orientation.x;
    odom_orient_.y() = msg->pose.pose.orientation.y;
    odom_orient_.z() = msg->pose.pose.orientation.z;

    have_odom_ = true;
  }

  bool EGOReplanFSM::velocityStateValid(const ros::Time &now) const
  {
    if (!require_velocity_valid_)
      return true;
    if (!have_valid_velocity_ || !odom_vel_.allFinite() || odom_velocity_stamp_.isZero())
      return false;
    const double age = (now - odom_velocity_stamp_).toSec();
    return age >= -0.05 && age <= velocity_timeout_;
  }

  void EGOReplanFSM::BroadcastBsplineCallback(const traj_utils::BsplinePtr &msg)
  {
    size_t id = msg->drone_id;
    if ((int)id == planner_manager_->pp_.drone_id)
      return;

    if (abs((ros::Time::now() - msg->start_time).toSec()) > 0.25)
    {
      ROS_ERROR("Time difference is too large! Local - Remote Agent %d = %fs",
                msg->drone_id, (ros::Time::now() - msg->start_time).toSec());
      return;
    }

    /* Fill up the buffer */
    if (planner_manager_->swarm_trajs_buf_.size() <= id)
    {
      for (size_t i = planner_manager_->swarm_trajs_buf_.size(); i <= id; i++)
      {
        OneTrajDataOfSwarm blank;
        blank.drone_id = -1;
        planner_manager_->swarm_trajs_buf_.push_back(blank);
      }
    }

    /* Test distance to the agent */
    Eigen::Vector3d cp0(msg->pos_pts[0].x, msg->pos_pts[0].y, msg->pos_pts[0].z);
    Eigen::Vector3d cp1(msg->pos_pts[1].x, msg->pos_pts[1].y, msg->pos_pts[1].z);
    Eigen::Vector3d cp2(msg->pos_pts[2].x, msg->pos_pts[2].y, msg->pos_pts[2].z);
    Eigen::Vector3d swarm_start_pt = (cp0 + 4 * cp1 + cp2) / 6;
    if ((swarm_start_pt - odom_pos_).norm() > planning_horizen_ * 4.0f / 3.0f)
    {
      planner_manager_->swarm_trajs_buf_[id].drone_id = -1;
      return; // if the current drone is too far to the received agent.
    }

    /* Store data */
    Eigen::MatrixXd pos_pts(3, msg->pos_pts.size());
    Eigen::VectorXd knots(msg->knots.size());
    for (size_t j = 0; j < msg->knots.size(); ++j)
    {
      knots(j) = msg->knots[j];
    }
    for (size_t j = 0; j < msg->pos_pts.size(); ++j)
    {
      pos_pts(0, j) = msg->pos_pts[j].x;
      pos_pts(1, j) = msg->pos_pts[j].y;
      pos_pts(2, j) = msg->pos_pts[j].z;
    }

    planner_manager_->swarm_trajs_buf_[id].drone_id = id;

    if (msg->order % 2)
    {
      double cutback = (double)msg->order / 2 + 1.5;
      planner_manager_->swarm_trajs_buf_[id].duration_ = msg->knots[msg->knots.size() - ceil(cutback)];
    }
    else
    {
      double cutback = (double)msg->order / 2 + 1.5;
      planner_manager_->swarm_trajs_buf_[id].duration_ = (msg->knots[msg->knots.size() - floor(cutback)] + msg->knots[msg->knots.size() - ceil(cutback)]) / 2;
    }

    UniformBspline pos_traj(pos_pts, msg->order, msg->knots[1] - msg->knots[0]);
    pos_traj.setKnot(knots);
    planner_manager_->swarm_trajs_buf_[id].position_traj_ = pos_traj;

    planner_manager_->swarm_trajs_buf_[id].start_pos_ = planner_manager_->swarm_trajs_buf_[id].position_traj_.evaluateDeBoorT(0);

    planner_manager_->swarm_trajs_buf_[id].start_time_ = msg->start_time;
    // planner_manager_->swarm_trajs_buf_[id].start_time_ = ros::Time::now(); // Un-reliable time sync

    /* Check Collision */
    if (planner_manager_->checkCollision(id))
    {
      changeFSMExecState(REPLAN_TRAJ, "TRAJ_CHECK");
    }
  }

  void EGOReplanFSM::swarmTrajsCallback(const traj_utils::MultiBsplinesPtr &msg)
  {

    multi_bspline_msgs_buf_.traj.clear();
    multi_bspline_msgs_buf_ = *msg;

    // cout << "\033[45;33mmulti_bspline_msgs_buf.drone_id_from=" << multi_bspline_msgs_buf_.drone_id_from << " multi_bspline_msgs_buf_.traj.size()=" << multi_bspline_msgs_buf_.traj.size() << "\033[0m" << endl;

    if (!have_odom_)
    {
      ROS_ERROR("swarmTrajsCallback(): no odom!, return.");
      return;
    }

    if ((int)msg->traj.size() != msg->drone_id_from + 1) // drone_id must start from 0
    {
      ROS_ERROR("Wrong trajectory size! msg->traj.size()=%d, msg->drone_id_from+1=%d", (int)msg->traj.size(), msg->drone_id_from + 1);
      return;
    }

    if (msg->traj[0].order != 3) // only support B-spline order equals 3.
    {
      ROS_ERROR("Only support B-spline order equals 3.");
      return;
    }

    // Step 1. receive the trajectories
    planner_manager_->swarm_trajs_buf_.clear();
    planner_manager_->swarm_trajs_buf_.resize(msg->traj.size());

    for (size_t i = 0; i < msg->traj.size(); i++)
    {

      Eigen::Vector3d cp0(msg->traj[i].pos_pts[0].x, msg->traj[i].pos_pts[0].y, msg->traj[i].pos_pts[0].z);
      Eigen::Vector3d cp1(msg->traj[i].pos_pts[1].x, msg->traj[i].pos_pts[1].y, msg->traj[i].pos_pts[1].z);
      Eigen::Vector3d cp2(msg->traj[i].pos_pts[2].x, msg->traj[i].pos_pts[2].y, msg->traj[i].pos_pts[2].z);
      Eigen::Vector3d swarm_start_pt = (cp0 + 4 * cp1 + cp2) / 6;
      if ((swarm_start_pt - odom_pos_).norm() > planning_horizen_ * 4.0f / 3.0f)
      {
        planner_manager_->swarm_trajs_buf_[i].drone_id = -1;
        continue;
      }

      Eigen::MatrixXd pos_pts(3, msg->traj[i].pos_pts.size());
      Eigen::VectorXd knots(msg->traj[i].knots.size());
      for (size_t j = 0; j < msg->traj[i].knots.size(); ++j)
      {
        knots(j) = msg->traj[i].knots[j];
      }
      for (size_t j = 0; j < msg->traj[i].pos_pts.size(); ++j)
      {
        pos_pts(0, j) = msg->traj[i].pos_pts[j].x;
        pos_pts(1, j) = msg->traj[i].pos_pts[j].y;
        pos_pts(2, j) = msg->traj[i].pos_pts[j].z;
      }

      planner_manager_->swarm_trajs_buf_[i].drone_id = i;

      if (msg->traj[i].order % 2)
      {
        double cutback = (double)msg->traj[i].order / 2 + 1.5;
        planner_manager_->swarm_trajs_buf_[i].duration_ = msg->traj[i].knots[msg->traj[i].knots.size() - ceil(cutback)];
      }
      else
      {
        double cutback = (double)msg->traj[i].order / 2 + 1.5;
        planner_manager_->swarm_trajs_buf_[i].duration_ = (msg->traj[i].knots[msg->traj[i].knots.size() - floor(cutback)] + msg->traj[i].knots[msg->traj[i].knots.size() - ceil(cutback)]) / 2;
      }

      // planner_manager_->swarm_trajs_buf_[i].position_traj_ =
      UniformBspline pos_traj(pos_pts, msg->traj[i].order, msg->traj[i].knots[1] - msg->traj[i].knots[0]);
      pos_traj.setKnot(knots);
      planner_manager_->swarm_trajs_buf_[i].position_traj_ = pos_traj;

      planner_manager_->swarm_trajs_buf_[i].start_pos_ = planner_manager_->swarm_trajs_buf_[i].position_traj_.evaluateDeBoorT(0);

      planner_manager_->swarm_trajs_buf_[i].start_time_ = msg->traj[i].start_time;
    }

    have_recv_pre_agent_ = true;
  }

  void EGOReplanFSM::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call)
  {

    if (new_state == exec_state_)
      continously_called_times_++;
    else
      continously_called_times_ = 1;

    static string state_str[8] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"};
    int pre_s = int(exec_state_);
    exec_state_ = new_state;
    if (new_state != EMERGENCY_STOP)
      emergency_stop_ready_since_ = ros::Time(0);
    cout << "[" + pos_call + "]: from " + state_str[pre_s] + " to " + state_str[int(new_state)] << endl;
  }

  std::pair<int, EGOReplanFSM::FSM_EXEC_STATE> EGOReplanFSM::timesOfConsecutiveStateCalls()
  {
    return std::pair<int, FSM_EXEC_STATE>(continously_called_times_, exec_state_);
  }

  void EGOReplanFSM::printFSMExecState()
  {
    static string state_str[8] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"};

    cout << "[FSM]: state: " + state_str[int(exec_state_)] << endl;
  }

  void EGOReplanFSM::execFSMCallback(const ros::TimerEvent &e)
  {
    exec_timer_.stop(); // To avoid blockage

    static int fsm_num = 0;
    fsm_num++;
    if (fsm_num == 100)
    {
      printFSMExecState();
      if (!have_odom_)
        cout << "no odom." << endl;
      if (!have_target_)
        cout << "wait for goal or trigger." << endl;
      fsm_num = 0;
    }

    switch (exec_state_)
    {
    case INIT:
    {
      if (!have_odom_)
      {
        goto force_return;
        // return;
      }
      changeFSMExecState(WAIT_TARGET, "FSM");
      break;
    }

    case WAIT_TARGET:
    {
      if (!have_target_ || !have_trigger_)
        goto force_return;
      // return;
      else
      {
        // if ( planner_manager_->pp_.drone_id <= 0 )
        // {
        //   changeFSMExecState(GEN_NEW_TRAJ, "FSM");
        // }
        // else
        // {
        changeFSMExecState(SEQUENTIAL_START, "FSM");
        // }
      }
      break;
    }

    case SEQUENTIAL_START: // for swarm
    {
      // cout << "id=" << planner_manager_->pp_.drone_id << " have_recv_pre_agent_=" << have_recv_pre_agent_ << endl;
      if (planner_manager_->pp_.drone_id <= 0 || (planner_manager_->pp_.drone_id >= 1 && have_recv_pre_agent_))
      {
        if (have_odom_ && have_target_ && have_trigger_ && velocityStateValid(ros::Time::now()))
        {
          const ros::Time planning_now = ros::Time::now();
          if (active_goal_id_ > 0 && course_planning_failure_retry_interval_ > 0.0 &&
              !last_course_planning_failure_.isZero())
          {
            const double elapsed = (planning_now - last_course_planning_failure_).toSec();
            if (elapsed >= 0.0 && elapsed < course_planning_failure_retry_interval_)
              break;
            if (elapsed < 0.0)
              last_course_planning_failure_ = ros::Time(0);
          }
          bool success = planFromGlobalTraj(10, currentPlanningTimeScale()); // zx-todo
          if (success)
          {
            last_course_planning_failure_ = ros::Time(0);
            changeFSMExecState(EXEC_TRAJ, "FSM");

            publishSwarmTrajs(true);
          }
          else
          {
            if (active_goal_id_ > 0)
              last_course_planning_failure_ = planning_now;
            ROS_ERROR("Failed to generate the first trajectory!!!");
            changeFSMExecState(SEQUENTIAL_START, "FSM");
          }
        }
        else
        {
          ROS_ERROR("No odom or no target! have_odom_=%d, have_target_=%d", have_odom_, have_target_);
        }
      }

      break;
    }

    case GEN_NEW_TRAJ:
    {

      if (!velocityStateValid(ros::Time::now()))
      {
        ROS_ERROR_THROTTLE(1.0, "Waiting for fresh valid velocity before generating a new trajectory.");
        break;
      }

      // Eigen::Vector3d rot_x = odom_orient_.toRotationMatrix().block(0, 0, 3, 1);
      // start_yaw_(0)         = atan2(rot_x(1), rot_x(0));
      // start_yaw_(1) = start_yaw_(2) = 0.0;

      const ros::Time planning_now = ros::Time::now();
      if (active_goal_id_ > 0 && course_planning_failure_retry_interval_ > 0.0 &&
          !last_course_planning_failure_.isZero())
      {
        const double elapsed = (planning_now - last_course_planning_failure_).toSec();
        if (elapsed >= 0.0 && elapsed < course_planning_failure_retry_interval_)
          break;
        if (elapsed < 0.0)
          last_course_planning_failure_ = ros::Time(0);
      }

      bool success = planFromGlobalTraj(10, currentPlanningTimeScale()); // zx-todo
      if (success)
      {
        last_course_planning_failure_ = ros::Time(0);
        changeFSMExecState(EXEC_TRAJ, "FSM");
        flag_escape_emergency_ = true;
        publishSwarmTrajs(false);
      }
      else
      {
        if (active_goal_id_ > 0)
          last_course_planning_failure_ = planning_now;
        changeFSMExecState(GEN_NEW_TRAJ, "FSM");
      }
      break;
    }

    case REPLAN_TRAJ:
    {
      const ros::Time planning_now = ros::Time::now();
      if (active_goal_id_ > 0 && course_planning_failure_retry_interval_ > 0.0 &&
          !last_course_planning_failure_.isZero())
      {
        const double elapsed = (planning_now - last_course_planning_failure_).toSec();
        if (elapsed >= 0.0 && elapsed < course_planning_failure_retry_interval_)
          break;
        if (elapsed < 0.0)
          last_course_planning_failure_ = ros::Time(0);
      }

      if (planFromCurrentTraj(1))
      {
        last_course_planning_failure_ = ros::Time(0);
        changeFSMExecState(EXEC_TRAJ, "FSM");
        publishSwarmTrajs(false);
      }
      else
      {
        if (active_goal_id_ > 0)
          last_course_planning_failure_ = planning_now;
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }

      break;
    }

    case EXEC_TRAJ:
    {
      /* determine if need to replan */
      LocalTrajData *info = &planner_manager_->local_data_;
      ros::Time time_now = ros::Time::now();
      double t_cur = (time_now - info->start_time_).toSec();
      t_cur = min(info->duration_, t_cur);

      Eigen::Vector3d pos = info->position_traj_.evaluateDeBoorT(t_cur);

      if (enable_tracking_error_replan_ && velocityStateValid(time_now))
      {
        const Eigen::Vector3d tracking_delta = odom_pos_ - pos;
        const double tracking_error = tracking_delta.norm();
        const Eigen::Vector3d planned_velocity =
            info->velocity_traj_.evaluateDeBoorT(t_cur);
        double lateral_error = tracking_error;
        if (planned_velocity.norm() > 1e-3)
        {
          const Eigen::Vector3d tangent = planned_velocity.normalized();
          lateral_error =
              (tracking_delta - tracking_delta.dot(tangent) * tangent).norm();
        }
        const bool error_exceeded =
            tracking_error > tracking_error_replan_distance_ ||
            lateral_error > tracking_lateral_error_replan_distance_;

        if (tracking_recovery_active_)
        {
          if (trackingRecoveryErrorSettled(
                  tracking_error, lateral_error,
                  tracking_error_replan_distance_,
                  tracking_lateral_error_replan_distance_,
                  tracking_recovery_release_ratio_))
          {
            if (tracking_recovery_good_since_.isZero())
              tracking_recovery_good_since_ = time_now;
            else if ((time_now - tracking_recovery_good_since_).toSec() >=
                     tracking_recovery_release_settle_time_)
            {
              tracking_recovery_active_ = false;
              tracking_recovery_good_since_ = ros::Time(0);
              ROS_WARN("Tracking recovery complete: total=%.3fm lateral=%.3fm; returning to normal trajectory timing.",
                       tracking_error, lateral_error);
            }
          }
          else
          {
            tracking_recovery_good_since_ = ros::Time(0);
          }
        }

        if (!error_exceeded)
        {
          tracking_error_since_ = ros::Time(0);
        }
        else if (tracking_error_since_.isZero())
        {
          tracking_error_since_ = time_now;
        }
        else if ((time_now - tracking_error_since_).toSec() >=
                     tracking_error_replan_settle_time_ &&
                 (last_tracking_error_replan_.isZero() ||
                  (time_now - last_tracking_error_replan_).toSec() >=
                      tracking_error_replan_cooldown_))
        {
          ROS_WARN("Actual state departed from planned trajectory: total=%.3fm lateral=%.3fm; replanning from odometry.",
                   tracking_error, lateral_error);
          if (!tracking_recovery_active_)
          {
            ROS_WARN("Tracking recovery enabled: new trajectories use %.2fx more time until tracking stabilizes.",
                     tracking_recovery_time_scale_);
          }
          tracking_recovery_active_ = true;
          tracking_recovery_good_since_ = ros::Time(0);
          last_tracking_error_replan_ = time_now;
          tracking_error_since_ = ros::Time(0);
          if (planFromGlobalTraj(3, currentPlanningTimeScale()))
          {
            changeFSMExecState(EXEC_TRAJ, "TRACKING");
            publishSwarmTrajs(false);
          }
          else
          {
            ROS_ERROR("Tracking-error correction failed; retrying from actual odometry.");
            changeFSMExecState(GEN_NEW_TRAJ, "TRACKING");
          }
          break;
        }
      }
      else
      {
        tracking_error_since_ = ros::Time(0);
      }

      /* && (end_pt_ - pos).norm() < 0.5 */
      if ((target_type_ == TARGET_TYPE::PRESET_TARGET) &&
          (wp_id_ < waypoint_num_ - 1) &&
          (end_pt_ - pos).norm() < no_replan_thresh_)
      {
        wp_id_++;
        planNextWaypoint(wps_[wp_id_]);
      }
      else if ((local_target_pt_ - end_pt_).norm() < 1e-3) // close to the global target
      {
        if (t_cur > info->duration_ - 1e-2)
        {
          have_target_ = false;
          have_trigger_ = false;
          tracking_recovery_active_ = false;
          tracking_recovery_good_since_ = ros::Time(0);

          if (target_type_ == TARGET_TYPE::PRESET_TARGET)
          {
            wp_id_ = 0;
            planNextWaypoint(wps_[wp_id_]);
          }

          changeFSMExecState(WAIT_TARGET, "FSM");
          goto force_return;
          // return;
        }
        else if ((end_pt_ - pos).norm() > no_replan_thresh_ && t_cur > replan_thresh_)
        {
          changeFSMExecState(REPLAN_TRAJ, "FSM");
        }
      }
      else if (t_cur > replan_thresh_)
      {
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }

      break;
    }

    case EMERGENCY_STOP:
    {

      if (flag_escape_emergency_) // Avoiding repeated calls
      {
        callEmergencyStop(odom_pos_);
      }
      else
      {
        const ros::Time now = ros::Time::now();
        if (enable_fail_safe_ && velocityStateValid(now) &&
            odom_vel_.norm() < emergency_stop_speed_threshold_)
        {
          if (emergency_stop_ready_since_.isZero())
            emergency_stop_ready_since_ = now;
          else if ((now - emergency_stop_ready_since_).toSec() >= emergency_stop_settle_time_)
            changeFSMExecState(GEN_NEW_TRAJ, "FSM");
        }
        else
        {
          emergency_stop_ready_since_ = ros::Time(0);
          if (!velocityStateValid(now))
            ROS_ERROR_THROTTLE(1.0, "EMERGENCY_STOP cannot recover: velocity is invalid or stale.");
        }
      }

      flag_escape_emergency_ = false;
      break;
    }
    }

    data_disp_.header.stamp = ros::Time::now();
    data_disp_pub_.publish(data_disp_);

  force_return:;
    exec_timer_.start();
  }

  bool EGOReplanFSM::planFromGlobalTraj(const int trial_times /*=1*/,
                                        double initial_time_scale) //zx-todo
  {
    if (!velocityStateValid(ros::Time::now()))
      return false;
    start_pt_ = odom_pos_;
    start_vel_ = odom_vel_;
    start_acc_.setZero();

    bool flag_random_poly_init;
    if (timesOfConsecutiveStateCalls().first == 1)
      flag_random_poly_init = false;
    else
      flag_random_poly_init = true;

    for (int i = 0; i < trial_times; i++)
    {
      if (callReboundReplan(true, flag_random_poly_init, initial_time_scale))
      {
        return true;
      }
    }
    return false;
  }

  bool EGOReplanFSM::planFromCurrentTraj(const int trial_times /*=1*/)
  {

    LocalTrajData *info = &planner_manager_->local_data_;
    ros::Time time_now = ros::Time::now();
    double t_cur = (time_now - info->start_time_).toSec();

    //cout << "info->velocity_traj_=" << info->velocity_traj_.get_control_points() << endl;

    const bool plan_from_actual = have_new_target_ || tracking_recovery_active_;
    if (plan_from_actual)
    {
      if (!velocityStateValid(time_now))
        return false;
      start_pt_ = odom_pos_;
      start_vel_ = odom_vel_;
      start_acc_.setZero();
    }
    else
    {
      start_pt_ = info->position_traj_.evaluateDeBoorT(t_cur);
      start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
      start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);
    }

    const double initial_time_scale = currentPlanningTimeScale();
    bool success = callReboundReplan(plan_from_actual, false,
                                     initial_time_scale);

    if (!success)
    {
      success = callReboundReplan(true, false, initial_time_scale);
      //changeFSMExecState(EXEC_TRAJ, "FSM");
      if (!success)
      {
        for (int i = 0; i < trial_times; i++)
        {
          success = callReboundReplan(true, true, initial_time_scale);
          if (success)
            break;
        }
        if (!success)
        {
          return false;
        }
      }
    }

    return true;
  }

  void EGOReplanFSM::checkCollisionCallback(const ros::TimerEvent &e)
  {

    LocalTrajData *info = &planner_manager_->local_data_;
    auto map = planner_manager_->grid_map_;

    if (exec_state_ == WAIT_TARGET || info->start_time_.toSec() < 1e-5)
      return;

    /* ---------- check lost of depth ---------- */
    if (map->getOdomDepthTimeout())
    {
      ROS_ERROR("Depth Lost! EMERGENCY_STOP");
      enable_fail_safe_ = false;
      changeFSMExecState(EMERGENCY_STOP, "SAFETY");
    }

    /* ---------- check trajectory ---------- */
    constexpr double time_step = 0.01;
    double t_cur = (ros::Time::now() - info->start_time_).toSec();
    Eigen::Vector3d p_cur = info->position_traj_.evaluateDeBoorT(t_cur);
    const double CLEARANCE = 1.0 * planner_manager_->getSwarmClearance();
    double t_cur_global = ros::Time::now().toSec();
    double t_2_3 = info->duration_ * 2 / 3;
    for (double t = t_cur; t < info->duration_; t += time_step)
    {
      if (t_cur < t_2_3 && t >= t_2_3) // If t_cur < t_2_3, only the first 2/3 partition of the trajectory is considered valid and will get checked.
        break;

      bool occ = false;
      occ |= map->getInflateOccupancy(info->position_traj_.evaluateDeBoorT(t));

      for (size_t id = 0; id < planner_manager_->swarm_trajs_buf_.size(); id++)
      {
        if ((planner_manager_->swarm_trajs_buf_.at(id).drone_id != (int)id) || (planner_manager_->swarm_trajs_buf_.at(id).drone_id == planner_manager_->pp_.drone_id))
        {
          continue;
        }

        double t_X = t_cur_global - planner_manager_->swarm_trajs_buf_.at(id).start_time_.toSec();
        Eigen::Vector3d swarm_pridicted = planner_manager_->swarm_trajs_buf_.at(id).position_traj_.evaluateDeBoorT(t_X);
        double dist = (p_cur - swarm_pridicted).norm();

        if (dist < CLEARANCE)
        {
          occ = true;
          break;
        }
      }

      if (occ)
      {

        if (planFromCurrentTraj()) // Make a chance
        {
          changeFSMExecState(EXEC_TRAJ, "SAFETY");
          publishSwarmTrajs(false);
          return;
        }
        else
        {
          if (t - t_cur < emergency_time_) // 0.8s of emergency time
          {
            ROS_WARN("Suddenly discovered obstacles. emergency stop! time=%f", t - t_cur);
            changeFSMExecState(EMERGENCY_STOP, "SAFETY");
          }
          else
          {
            //ROS_WARN("current traj in collision, replan.");
            changeFSMExecState(REPLAN_TRAJ, "SAFETY");
          }
          return;
        }
        break;
      }
    }
  }

  double EGOReplanFSM::currentPlanningTimeScale() const
  {
    return trackingRecoveryTimeScale(
        tracking_recovery_active_, tracking_recovery_time_scale_);
  }

  bool EGOReplanFSM::callReboundReplan(bool flag_use_poly_init,
                                       bool flag_randomPolyTraj,
                                       double initial_time_scale)
  {

    getLocalTarget();

    const bool final_goal_target = (local_target_pt_ - end_pt_).norm() < 1e-3;
    const bool fix_course_terminal_state =
        final_goal_target && active_goal_generation_ > 0 && active_goal_id_ > 0;
    const LocalTrajData previous_local_trajectory = planner_manager_->local_data_;
    bool plan_and_refine_success = planner_manager_->reboundReplan(
        start_pt_, start_vel_, start_acc_, local_target_pt_, local_target_vel_,
        (have_new_target_ || flag_use_poly_init), flag_randomPolyTraj,
        fix_course_terminal_state, initial_time_scale);
    have_new_target_ = false;

    if (plan_and_refine_success && has_pass_through_constraint_)
    {
      UniformBspline &trajectory = planner_manager_->local_data_.position_traj_;
      const Eigen::Vector3d trajectory_start =
          trajectory.evaluateDeBoorT(0.0);
      const Eigen::Vector3d trajectory_end =
          trajectory.evaluateDeBoorT(trajectory.getTimeSum());
      const double start_signed =
          (trajectory_start - pass_through_center_).dot(
              pass_through_direction_);
      const double end_signed =
          (trajectory_end - pass_through_center_).dot(
              pass_through_direction_);
      if (start_signed < 0.0 && end_signed >= 0.0)
      {
        const PassThroughCheck check = evaluatePassThroughConstraint(
            trajectory, pass_through_center_, pass_through_direction_);
        if (!check.crosses_plane ||
            check.lateral_distance > pass_through_tolerance_)
        {
          ROS_ERROR("Rejecting pass-through B-spline: center-plane lateral error "
                    "%.3fm exceeds %.3fm.",
                    check.lateral_distance, pass_through_tolerance_);
          planner_manager_->local_data_ = previous_local_trajectory;
          plan_and_refine_success = false;
        }
      }
    }

    cout << "refine_success=" << plan_and_refine_success << endl;

    if (plan_and_refine_success)
    {

      auto info = &planner_manager_->local_data_;

      traj_utils::Bspline bspline;
      bspline.order = 3;
      bspline.start_time = info->start_time_;
      bspline.traj_id = info->traj_id_;
      bspline.use_fixed_yaw = hold_course_yaw_;
      bspline.fixed_yaw = course_yaw_;

      Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
      bspline.pos_pts.reserve(pos_pts.cols());
      for (int i = 0; i < pos_pts.cols(); ++i)
      {
        geometry_msgs::Point pt;
        pt.x = pos_pts(0, i);
        pt.y = pos_pts(1, i);
        pt.z = pos_pts(2, i);
        bspline.pos_pts.push_back(pt);
      }

      Eigen::VectorXd knots = info->position_traj_.getKnot();
      // cout << knots.transpose() << endl;
      bspline.knots.reserve(knots.rows());
      for (int i = 0; i < knots.rows(); ++i)
      {
        bspline.knots.push_back(knots(i));
      }

      /* 1. publish traj to traj_server */
      bspline_pub_.publish(bspline);
      publishGoalTrajectoryAck(info->traj_id_);

      /* 2. publish traj to the next drone of swarm */

      /* 3. publish traj for visualization */
      visualization_->displayOptimalList(info->position_traj_.get_control_points(), 0);
    }

    return plan_and_refine_success;
  }

  void EGOReplanFSM::publishSwarmTrajs(bool startup_pub)
  {
    auto info = &planner_manager_->local_data_;

    traj_utils::Bspline bspline;
    bspline.order = 3;
    bspline.start_time = info->start_time_;
    bspline.drone_id = planner_manager_->pp_.drone_id;
    bspline.traj_id = info->traj_id_;
    bspline.use_fixed_yaw = false;
    bspline.fixed_yaw = 0.0;

    Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
    bspline.pos_pts.reserve(pos_pts.cols());
    for (int i = 0; i < pos_pts.cols(); ++i)
    {
      geometry_msgs::Point pt;
      pt.x = pos_pts(0, i);
      pt.y = pos_pts(1, i);
      pt.z = pos_pts(2, i);
      bspline.pos_pts.push_back(pt);
    }

    Eigen::VectorXd knots = info->position_traj_.getKnot();
    // cout << knots.transpose() << endl;
    bspline.knots.reserve(knots.rows());
    for (int i = 0; i < knots.rows(); ++i)
    {
      bspline.knots.push_back(knots(i));
    }

    if (startup_pub)
    {
      multi_bspline_msgs_buf_.drone_id_from = planner_manager_->pp_.drone_id; // zx-todo
      if ((int)multi_bspline_msgs_buf_.traj.size() == planner_manager_->pp_.drone_id + 1)
      {
        multi_bspline_msgs_buf_.traj.back() = bspline;
      }
      else if ((int)multi_bspline_msgs_buf_.traj.size() == planner_manager_->pp_.drone_id)
      {
        multi_bspline_msgs_buf_.traj.push_back(bspline);
      }
      else
      {
        ROS_ERROR("Wrong traj nums and drone_id pair!!! traj.size()=%d, drone_id=%d", (int)multi_bspline_msgs_buf_.traj.size(), planner_manager_->pp_.drone_id);
        // return plan_and_refine_success;
      }
      swarm_trajs_pub_.publish(multi_bspline_msgs_buf_);
    }

    broadcast_bspline_pub_.publish(bspline);
  }

  bool EGOReplanFSM::callEmergencyStop(Eigen::Vector3d stop_pos)
  {

    planner_manager_->EmergencyStop(stop_pos);

    auto info = &planner_manager_->local_data_;

    /* publish traj */
    traj_utils::Bspline bspline;
    bspline.order = 3;
    bspline.start_time = info->start_time_;
    bspline.traj_id = info->traj_id_;

    Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
    bspline.pos_pts.reserve(pos_pts.cols());
    for (int i = 0; i < pos_pts.cols(); ++i)
    {
      geometry_msgs::Point pt;
      pt.x = pos_pts(0, i);
      pt.y = pos_pts(1, i);
      pt.z = pos_pts(2, i);
      bspline.pos_pts.push_back(pt);
    }

    Eigen::VectorXd knots = info->position_traj_.getKnot();
    bspline.knots.reserve(knots.rows());
    for (int i = 0; i < knots.rows(); ++i)
    {
      bspline.knots.push_back(knots(i));
    }

    bspline_pub_.publish(bspline);

    return true;
  }

  void EGOReplanFSM::getLocalTarget()
  {
    double t;

    double t_step = planning_horizen_ / 20 / planner_manager_->pp_.max_vel_;
    double dist_min = 9999, dist_min_t = 0.0;
    for (t = planner_manager_->global_data_.last_progress_time_; t < planner_manager_->global_data_.global_duration_; t += t_step)
    {
      Eigen::Vector3d pos_t = planner_manager_->global_data_.getPosition(t);
      double dist = (pos_t - start_pt_).norm();

      if (t < planner_manager_->global_data_.last_progress_time_ + 1e-5 && dist > planning_horizen_)
      {
        // Important conor case!
        for (; t < planner_manager_->global_data_.global_duration_; t += t_step)
        {
          Eigen::Vector3d pos_t_temp = planner_manager_->global_data_.getPosition(t);
          double dist_temp = (pos_t_temp - start_pt_).norm();
          if (dist_temp < planning_horizen_)
          {
            pos_t = pos_t_temp;
            dist = (pos_t - start_pt_).norm();
            cout << "Escape conor case \"getLocalTarget\"" << endl;
            break;
          }
        }
      }

      if (dist < dist_min)
      {
        dist_min = dist;
        dist_min_t = t;
      }

      if (dist >= planning_horizen_)
      {
        local_target_pt_ = pos_t;
        planner_manager_->global_data_.last_progress_time_ = dist_min_t;
        break;
      }
    }
    if (t > planner_manager_->global_data_.global_duration_) // Last global point
    {
      local_target_pt_ = end_pt_;
      planner_manager_->global_data_.last_progress_time_ = planner_manager_->global_data_.global_duration_;
    }

    if ((end_pt_ - local_target_pt_).norm() <
        (planner_manager_->pp_.max_vel_ * planner_manager_->pp_.max_vel_) /
            (2 * planner_manager_->pp_.max_acc_))
    {
      local_target_vel_ = end_vel_;
    }
    else
    {
      local_target_vel_ = planner_manager_->global_data_.getVelocity(t);
    }
  }

} // namespace ego_planner
