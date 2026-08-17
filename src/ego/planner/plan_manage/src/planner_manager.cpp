// #include <fstream>
#include <plan_manage/planner_manager.h>
#include <plan_manage/close_goal_stop_trajectory.h>
#include <plan_manage/course_trajectory_timing.h>
#include <plan_manage/feasibility_refinement.h>
#include <plan_manage/terminal_state_control_points.h>
#include <plan_manage/trajectory_timing.h>
#include <thread>
#include "visualization_msgs/Marker.h" // zx-todo

namespace ego_planner
{

  // SECTION interfaces for setup and query

  EGOPlannerManager::EGOPlannerManager() {}

  EGOPlannerManager::~EGOPlannerManager() {}

  void EGOPlannerManager::initPlanModules(ros::NodeHandle &nh, PlanningVisualization::Ptr vis)
  {
    /* read algorithm parameters */

    nh.param("manager/max_vel", pp_.max_vel_, -1.0);
    nh.param("manager/max_acc", pp_.max_acc_, -1.0);
    nh.param("manager/max_jerk", pp_.max_jerk_, -1.0);
    nh.param("manager/feasibility_tolerance", pp_.feasibility_tolerance_, 0.0);
    nh.param("manager/control_points_distance", pp_.ctrl_pt_dist, -1.0);
    nh.param("manager/planning_horizon", pp_.planning_horizen_, 5.0);
    nh.param("manager/terminal_retime_distance", pp_.terminal_retime_distance_, 1.0);
    nh.param("manager/terminal_time_scale", pp_.terminal_time_scale_, 1.5);
    nh.param("manager/pass_through_retime_distance", pp_.pass_through_retime_distance_, 1.0);
    nh.param("manager/pass_through_time_scale", pp_.pass_through_time_scale_, 1.2);
    nh.param("manager/enable_close_goal_stop_trajectory", pp_.enable_close_goal_stop_trajectory_, false);
    nh.param("manager/close_goal_stop_max_distance", pp_.close_goal_stop_max_distance_, 0.25);
    nh.param("manager/close_goal_stop_max_start_speed", pp_.close_goal_stop_max_start_speed_, 0.12);
    nh.param("manager/close_goal_stop_time_scale", pp_.close_goal_stop_time_scale_, 1.25);
    nh.param("manager/terminal_position_tolerance", pp_.terminal_position_tolerance_, 0.03);
    nh.param("manager/terminal_velocity_tolerance", pp_.terminal_velocity_tolerance_, 0.03);
    nh.param("manager/terminal_acceleration_tolerance", pp_.terminal_acceleration_tolerance_, 0.05);
    nh.param("manager/course_final_stretch_attempts", pp_.course_final_stretch_attempts_, 5);
    nh.param("manager/course_final_stretch_max_step", pp_.course_final_stretch_max_step_, 1.50);
    nh.param("manager/course_final_stretch_max_total", pp_.course_final_stretch_max_total_, 2.00);
    nh.param("manager/use_distinctive_trajs", pp_.use_distinctive_trajs, false);
    nh.param("manager/drone_id", pp_.drone_id, -1);

    if (!std::isfinite(pp_.terminal_retime_distance_) ||
        !std::isfinite(pp_.terminal_time_scale_) ||
        !std::isfinite(pp_.pass_through_retime_distance_) ||
        !std::isfinite(pp_.pass_through_time_scale_) ||
        !std::isfinite(pp_.close_goal_stop_max_distance_) ||
        !std::isfinite(pp_.close_goal_stop_max_start_speed_) ||
        !std::isfinite(pp_.close_goal_stop_time_scale_) ||
        !std::isfinite(pp_.terminal_position_tolerance_) ||
        !std::isfinite(pp_.terminal_velocity_tolerance_) ||
        !std::isfinite(pp_.terminal_acceleration_tolerance_) ||
        !std::isfinite(pp_.course_final_stretch_max_step_) ||
        !std::isfinite(pp_.course_final_stretch_max_total_) ||
        pp_.terminal_retime_distance_ <= 0.0 ||
        pp_.terminal_time_scale_ < 1.0 ||
        pp_.pass_through_retime_distance_ <= 0.0 ||
        pp_.pass_through_time_scale_ < 1.0 ||
        (pp_.enable_close_goal_stop_trajectory_ &&
         (pp_.close_goal_stop_max_distance_ <= 0.0 ||
          pp_.close_goal_stop_max_distance_ > 0.50 ||
          pp_.close_goal_stop_max_start_speed_ <= 0.0 ||
          pp_.close_goal_stop_max_start_speed_ > pp_.max_vel_ ||
          pp_.close_goal_stop_time_scale_ < 1.0)) ||
        pp_.terminal_position_tolerance_ <= 0.0 ||
        pp_.terminal_velocity_tolerance_ <= 0.0 ||
        pp_.terminal_acceleration_tolerance_ <= 0.0 ||
        pp_.course_final_stretch_attempts_ < 1 ||
        pp_.course_final_stretch_max_step_ <= 1.0 ||
        pp_.course_final_stretch_max_total_ <= 1.0)
    {
      ROS_FATAL("Invalid terminal/pass-through B-spline timing or tolerances.");
      ros::shutdown();
      return;
    }

    local_data_.traj_id_ = 0;
    grid_map_.reset(new GridMap);
    grid_map_->initMap(nh);

    // obj_predictor_.reset(new fast_planner::ObjPredictor(nh));
    // obj_predictor_->init();
    // obj_pub_ = nh.advertise<visualization_msgs::Marker>("/dynamic/obj_prdi", 10); // zx-todo

    bspline_optimizer_.reset(new BsplineOptimizer);
    bspline_optimizer_->setParam(nh);
    bspline_optimizer_->setEnvironment(grid_map_, obj_predictor_);
    bspline_optimizer_->a_star_.reset(new AStar);
    bspline_optimizer_->a_star_->initGridMap(grid_map_, Eigen::Vector3i(100, 100, 100));

    visualization_ = vis;
  }

  // !SECTION

  // SECTION rebond replanning

  bool EGOPlannerManager::reboundReplan(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel,
                                        Eigen::Vector3d start_acc, Eigen::Vector3d local_target_pt,
                                        Eigen::Vector3d local_target_vel, bool flag_polyInit,
                                        bool flag_randomPolyTraj, bool fix_terminal_state,
                                        double initial_time_scale)
  {
    if (!std::isfinite(initial_time_scale) || initial_time_scale < 1.0)
    {
      ROS_ERROR("Invalid initial trajectory time scale: %.3f", initial_time_scale);
      return false;
    }
    static int count = 0;
    bool terminal_retime_applied = false;
    double terminal_retime_nominal_duration = 0.0;
    double terminal_retime_nominal_ts = 0.0;
    printf("\033[47;30m\n[drone %d replan %d]==============================================\033[0m\n", pp_.drone_id, count++);
 cout.precision(3);
 cout << "start: " << start_pt.transpose() << ", " << start_vel.transpose() << "\ngoal:" << local_target_pt.transpose() << ", " << local_target_vel.transpose()
 << endl;

    if (isCloseGoalStopSegment(
            pp_.enable_close_goal_stop_trajectory_, fix_terminal_state,
            start_pt, local_target_pt, start_vel, local_target_vel,
            pp_.close_goal_stop_max_distance_,
            pp_.close_goal_stop_max_start_speed_))
    {
      return tryCloseGoalStopTrajectory(
          start_pt, start_vel, start_acc, local_target_pt,
          initial_time_scale);
    }

    if ((start_pt - local_target_pt).norm() < 0.2)
    {
      cout << "Close to goal" << endl;
      continous_failures_count_++;
      return false;
    }

    bspline_optimizer_->setLocalTargetPt(local_target_pt);

    ros::Time t_start = ros::Time::now();
    ros::Duration t_init, t_opt, t_refine;

    /*** STEP 1: INIT ***/
    double ts = ((start_pt - local_target_pt).norm() > 0.1
                     ? pp_.ctrl_pt_dist / pp_.max_vel_ * 1.5
                     : pp_.ctrl_pt_dist / pp_.max_vel_ * 5) *
                initial_time_scale; // A recovery trajectory deliberately uses more time.
    vector<Eigen::Vector3d> point_set, start_end_derivatives;
    static bool flag_first_call = true, flag_force_polynomial = false;
    bool flag_regenerate = false;
    do
    {
      point_set.clear();
      start_end_derivatives.clear();
      flag_regenerate = false;

      if (flag_first_call || flag_polyInit || flag_force_polynomial /*|| ( start_pt - local_target_pt ).norm() < 1.0*/) // Initial path generated from a min-snap traj by order.
      {
        flag_first_call = false;
        flag_force_polynomial = false;

        PolynomialTraj gl_traj;

        double dist = (start_pt - local_target_pt).norm();
        double time = (pow(pp_.max_vel_, 2) / pp_.max_acc_ > dist
                           ? sqrt(dist / pp_.max_acc_)
                           : (dist - pow(pp_.max_vel_, 2) / pp_.max_acc_) /
                                     pp_.max_vel_ +
                                 2 * pp_.max_vel_ / pp_.max_acc_) *
                      initial_time_scale;

        if (!flag_randomPolyTraj)
        {
          gl_traj = PolynomialTraj::one_segment_traj_gen(start_pt, start_vel, start_acc, local_target_pt, local_target_vel, Eigen::Vector3d::Zero(), time);
        }
        else
        {
          Eigen::Vector3d horizen_dir = ((start_pt - local_target_pt).cross(Eigen::Vector3d(0, 0, 1))).normalized();
          Eigen::Vector3d vertical_dir = ((start_pt - local_target_pt).cross(horizen_dir)).normalized();
          Eigen::Vector3d random_inserted_pt = (start_pt + local_target_pt) / 2 +
                                               (((double)rand()) / RAND_MAX - 0.5) * (start_pt - local_target_pt).norm() * horizen_dir * 0.8 * (-0.978 / (continous_failures_count_ + 0.989) + 0.989) +
                                               (((double)rand()) / RAND_MAX - 0.5) * (start_pt - local_target_pt).norm() * vertical_dir * 0.4 * (-0.978 / (continous_failures_count_ + 0.989) + 0.989);
          Eigen::MatrixXd pos(3, 3);
          pos.col(0) = start_pt;
          pos.col(1) = random_inserted_pt;
          pos.col(2) = local_target_pt;
          Eigen::VectorXd t(2);
          t(0) = t(1) = time / 2;
          gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, local_target_vel, start_acc, Eigen::Vector3d::Zero(), t);
        }

        double t;
        bool flag_too_far;
        ts *= 1.5; // ts will be divided by 1.5 in the next
        do
        {
          ts /= 1.5;
          point_set.clear();
          flag_too_far = false;
          Eigen::Vector3d last_pt = gl_traj.evaluate(0);
          for (t = 0; t < time; t += ts)
          {
            Eigen::Vector3d pt = gl_traj.evaluate(t);
            if ((last_pt - pt).norm() > pp_.ctrl_pt_dist * 1.5)
            {
              flag_too_far = true;
              break;
            }
            last_pt = pt;
            point_set.push_back(pt);
          }
        } while (flag_too_far || point_set.size() < 7); // To make sure the initial path has enough points.
        t -= ts;
        start_end_derivatives.push_back(gl_traj.evaluateVel(0));
        start_end_derivatives.push_back(local_target_vel);
        start_end_derivatives.push_back(gl_traj.evaluateAcc(0));
        start_end_derivatives.push_back(gl_traj.evaluateAcc(t));
      }
      else // Initial path generated from previous trajectory.
      {

        double t;
        double t_cur = (ros::Time::now() - local_data_.start_time_).toSec();

        vector<double> pseudo_arc_length;
        vector<Eigen::Vector3d> segment_point;
        pseudo_arc_length.push_back(0.0);
        for (t = t_cur; t < local_data_.duration_ + 1e-3; t += ts)
        {
          segment_point.push_back(local_data_.position_traj_.evaluateDeBoorT(t));
          if (t > t_cur)
          {
            pseudo_arc_length.push_back((segment_point.back() - segment_point[segment_point.size() - 2]).norm() + pseudo_arc_length.back());
          }
        }
        t -= ts;

        double poly_time = (local_data_.position_traj_.evaluateDeBoorT(t) - local_target_pt).norm() / pp_.max_vel_ * 2;
        if (poly_time > ts)
        {
          PolynomialTraj gl_traj = PolynomialTraj::one_segment_traj_gen(local_data_.position_traj_.evaluateDeBoorT(t),
                                                                        local_data_.velocity_traj_.evaluateDeBoorT(t),
                                                                        local_data_.acceleration_traj_.evaluateDeBoorT(t),
                                                                        local_target_pt, local_target_vel, Eigen::Vector3d::Zero(), poly_time);

          for (t = ts; t < poly_time; t += ts)
          {
            if (!pseudo_arc_length.empty())
            {
              segment_point.push_back(gl_traj.evaluate(t));
              pseudo_arc_length.push_back((segment_point.back() - segment_point[segment_point.size() - 2]).norm() + pseudo_arc_length.back());
            }
            else
            {
              ROS_ERROR("pseudo_arc_length is empty, return!");
              continous_failures_count_++;
              return false;
            }
          }
        }

        double sample_length = 0;
        double cps_dist = pp_.ctrl_pt_dist * 1.5; // cps_dist will be divided by 1.5 in the next
        size_t id = 0;
        do
        {
          cps_dist /= 1.5;
          point_set.clear();
          sample_length = 0;
          id = 0;
          while ((id <= pseudo_arc_length.size() - 2) && sample_length <= pseudo_arc_length.back())
          {
            if (sample_length >= pseudo_arc_length[id] && sample_length < pseudo_arc_length[id + 1])
            {
              point_set.push_back((sample_length - pseudo_arc_length[id]) / (pseudo_arc_length[id + 1] - pseudo_arc_length[id]) * segment_point[id + 1] +
                                  (pseudo_arc_length[id + 1] - sample_length) / (pseudo_arc_length[id + 1] - pseudo_arc_length[id]) * segment_point[id]);
              sample_length += cps_dist;
            }
            else
              id++;
          }
          point_set.push_back(local_target_pt);
        } while (point_set.size() < 7); // If the start point is very close to end point, this will help

        const double short_path_length = max((start_pt - local_target_pt).norm(), pseudo_arc_length.back());
        if (local_target_vel.norm() < 1e-3 &&
            short_path_length <= pp_.terminal_retime_distance_ &&
            pp_.max_vel_ > 0.0 && pp_.max_acc_ > 0.0 &&
            pp_.terminal_time_scale_ >= 1.0 && point_set.size() > 1)
        {
          const double accel_distance = pp_.max_vel_ * pp_.max_vel_ / pp_.max_acc_;
          const double minimum_time = short_path_length <= accel_distance
                                          ? 2.0 * sqrt(short_path_length / pp_.max_acc_)
                                          : 2.0 * pp_.max_vel_ / pp_.max_acc_ +
                                                (short_path_length - accel_distance) / pp_.max_vel_;
          const double target_duration = minimum_time * pp_.terminal_time_scale_;
          const double retimed_ts = target_duration / static_cast<double>(point_set.size() - 1);

          if (retimed_ts < ts)
          {
            ROS_WARN_STREAM("Terminal B-spline retime: path=" << short_path_length
                            << "m samples=" << point_set.size()
                            << " ts=" << ts << "s -> " << retimed_ts
                            << "s nominal_duration=" << target_duration << "s");
            ts = retimed_ts;
            terminal_retime_applied = true;
            terminal_retime_nominal_duration = target_duration;
            terminal_retime_nominal_ts = retimed_ts;
          }
        }
        else if (local_target_vel.norm() >= 1e-3 &&
                 short_path_length <= pp_.pass_through_retime_distance_ &&
                 pp_.max_vel_ > 0.0 && pp_.max_acc_ > 0.0 &&
                 pp_.pass_through_time_scale_ >= 1.0 && point_set.size() > 1)
        {
          const double start_speed =
              local_data_.velocity_traj_.evaluateDeBoorT(t_cur).norm();
          const double minimum_time = accelerationLimitedTraversalTime(
              short_path_length, start_speed, local_target_vel.norm(),
              pp_.max_vel_, pp_.max_acc_);
          const double target_duration =
              minimum_time * pp_.pass_through_time_scale_;
          const double retimed_ts =
              target_duration / static_cast<double>(point_set.size() - 1);

          if (std::isfinite(retimed_ts) && retimed_ts < ts)
          {
            ROS_WARN_STREAM("Pass-through B-spline retime: path="
                            << short_path_length << "m samples="
                            << point_set.size() << " start_speed="
                            << start_speed << "m/s terminal_speed="
                            << local_target_vel.norm() << "m/s ts=" << ts
                            << "s -> " << retimed_ts
                            << "s nominal_duration=" << target_duration << "s");
            ts = retimed_ts;
          }
        }

        start_end_derivatives.push_back(local_data_.velocity_traj_.evaluateDeBoorT(t_cur));
        start_end_derivatives.push_back(local_target_vel);
        start_end_derivatives.push_back(local_data_.acceleration_traj_.evaluateDeBoorT(t_cur));
        start_end_derivatives.push_back(Eigen::Vector3d::Zero());

        if (point_set.size() > pp_.planning_horizen_ / pp_.ctrl_pt_dist * 3) // The initial path is unnormally too long!
        {
          flag_force_polynomial = true;
          flag_regenerate = true;
        }
      }
    } while (flag_regenerate);

    Eigen::MatrixXd ctrl_pts, ctrl_pts_temp;
    UniformBspline::parameterizeToBspline(ts, point_set, start_end_derivatives, ctrl_pts);
    if (fix_terminal_state &&
        !enforceCubicTerminalStateControlPoints(
            ctrl_pts, ts, local_target_pt, local_target_vel, Eigen::Vector3d::Zero()))
    {
      ROS_ERROR("Unable to enforce the requested B-spline terminal state.");
      continous_failures_count_++;
      return false;
    }

    vector<std::pair<int, int>> segments;
    segments = bspline_optimizer_->initControlPoints(ctrl_pts, true);

    t_init = ros::Time::now() - t_start;
    t_start = ros::Time::now();

    /*** STEP 2: OPTIMIZE ***/
    bool flag_step_1_success = false;
    vector<vector<Eigen::Vector3d>> vis_trajs;

    if (pp_.use_distinctive_trajs)
    {
      // cout << "enter" << endl;
      std::vector<ControlPoints> trajs = bspline_optimizer_->distinctiveTrajs(segments);
      cout << "\033[1;33m"
           << "multi-trajs=" << trajs.size() << "\033[1;0m" << endl;

      double final_cost, min_cost = 999999.0;
      for (int i = trajs.size() - 1; i >= 0; i--)
      {
        if (bspline_optimizer_->BsplineOptimizeTrajRebound(
                ctrl_pts_temp, final_cost, trajs[i], ts, fix_terminal_state))
        {

          cout << "traj " << trajs.size() - i << " success." << endl;

          flag_step_1_success = true;
          if (final_cost < min_cost)
          {
            min_cost = final_cost;
            ctrl_pts = ctrl_pts_temp;
          }

          // visualization
          point_set.clear();
          for (int j = 0; j < ctrl_pts_temp.cols(); j++)
          {
            point_set.push_back(ctrl_pts_temp.col(j));
          }
          vis_trajs.push_back(point_set);
        }
        else
        {
          cout << "traj " << trajs.size() - i << " failed." << endl;
        }
      }

      t_opt = ros::Time::now() - t_start;

      visualization_->displayMultiInitPathList(vis_trajs, 0.2); // This visuallization will take up several milliseconds.
    }
    else
    {
      flag_step_1_success = bspline_optimizer_->BsplineOptimizeTrajRebound(
          ctrl_pts, ts, fix_terminal_state);
      t_opt = ros::Time::now() - t_start;
      //static int vis_id = 0;
      visualization_->displayInitPathList(point_set, 0.2, 0);
    }

    cout << "plan_success=" << flag_step_1_success << endl;
    if (!flag_step_1_success)
    {
      visualization_->displayOptimalList(ctrl_pts, 0);
      continous_failures_count_++;
      return false;
    }

    t_start = ros::Time::now();

    UniformBspline pos = UniformBspline(ctrl_pts, 3, ts);
    pos.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);

    /*** STEP 3: REFINE(RE-ALLOCATE TIME) IF NECESSARY ***/
    // Note: Only adjust time in single drone mode. But we still allow drone_0 to adjust its time profile.
    bool feasibility_time_reallocated = false;
    if (pp_.drone_id <= 0)
    {

      constexpr int kMaxFeasibilityRefineAttempts = 3;
      int feasibility_refine_attempts = 0;
      bool refine_optimizer_failed = false;
      bool final_feasible = runBoundedFeasibilityRefinement(
          kMaxFeasibilityRefineAttempts,
          [&](double &ratio) { return pos.checkFeasibility(ratio, false); },
          [&](const double ratio, const int attempt) {
            feasibility_time_reallocated = true;
            cout << "Need to reallocate time (attempt " << attempt << "/"
                 << kMaxFeasibilityRefineAttempts << ")." << endl;

            Eigen::MatrixXd optimal_control_points;
            if (!refineTrajAlgo(pos, start_end_derivatives, local_target_pt,
                                fix_terminal_state, ratio, ts, optimal_control_points))
            {
              refine_optimizer_failed = true;
              return false;
            }

            pos = UniformBspline(optimal_control_points, 3, ts);
            pos.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);
            return true;
          },
          feasibility_refine_attempts);

      if (refine_optimizer_failed)
      {
        printf("\033[34mThis refined trajectory hits obstacles. It doesn't matter if appeares occasionally. But if continously appearing, Increase parameter \"lambda_fitness\".\n\033[0m");
        continous_failures_count_++;
        return false;
      }

      if (!final_feasible)
      {
        double final_ratio = 1.0;
        pos.checkFeasibility(final_ratio, false);
        if (fix_terminal_state &&
            std::isfinite(final_ratio) && final_ratio > 1.0)
        {
          double cumulative_stretch = 1.0;
          for (int attempt = 1;
               attempt <= pp_.course_final_stretch_attempts_ &&
               !final_feasible;
               ++attempt)
          {
            pos.checkFeasibility(final_ratio, false);
            const double stretch = boundedCourseTimeStretchStep(
                final_ratio, cumulative_stretch,
                pp_.course_final_stretch_max_step_,
                pp_.course_final_stretch_max_total_, 1.01);
            if (stretch <= 1.0 + 1e-6)
              break;

            if (!lengthenAndRestoreCubicTerminalState(
                    pos, stretch, local_target_pt, local_target_vel,
                    Eigen::Vector3d::Zero()))
              break;

            cumulative_stretch *= stretch;
            ts *= stretch;
            pos.setPhysicalLimits(
                pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);
            double stretched_ratio = 1.0;
            final_feasible = pos.checkFeasibility(stretched_ratio, false);
            feasibility_time_reallocated = true;
            ROS_WARN_STREAM(
                "Final course B-spline time stretch attempt " << attempt << "/"
                << pp_.course_final_stretch_attempts_ << ": step="
                << stretch << "x cumulative=" << cumulative_stretch
                << "x terminal_speed=" << local_target_vel.norm()
                << "m/s required_before=" << final_ratio
                << " feasible=" << (final_feasible ? "true" : "false"));
          }
        }

        if (!final_feasible)
        {
          pos.checkFeasibility(final_ratio, true);
          ROS_ERROR_STREAM("Rejecting final B-spline after refinement: 3D velocity/acceleration "
                           "still exceeds configured limits after "
                           << feasibility_refine_attempts
                           << " attempts; required time ratio=" << final_ratio);
          continous_failures_count_++;
          return false;
        }
      }
    }
    else
    {
      static bool print_once = true;
      if (print_once)
      {
        print_once = false;
        ROS_ERROR("IN SWARM MODE, REFINE DISABLED!");
      }
    }


    // Refinement may move the final control points. Restore the requested
    // terminal state on the actual spline that will be published, then run
    // every safety check against that restored trajectory.
    if (fix_terminal_state &&
        !enforceCubicTerminalStateTrajectory(
            pos, local_target_pt, local_target_vel, Eigen::Vector3d::Zero()))
    {
      ROS_ERROR("Unable to restore the final B-spline terminal state.");
      continous_failures_count_++;
      return false;
    }
    pos.setPhysicalLimits(
        pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);

    double final_ratio = 1.0;
    if (!pos.checkFeasibility(final_ratio, true))
    {
      ROS_ERROR_STREAM("Rejecting final B-spline before publication: required time ratio="
                       << final_ratio);
      continous_failures_count_++;
      return false;
    }

    const double duration = pos.getTimeSum();
    if (fix_terminal_state)
    {
      UniformBspline velocity = pos.getDerivative();
      UniformBspline acceleration = velocity.getDerivative();
      const Eigen::Vector3d final_position = pos.evaluateDeBoorT(duration);
      const Eigen::Vector3d final_velocity = velocity.evaluateDeBoorT(duration);
      const Eigen::Vector3d final_acceleration = acceleration.evaluateDeBoorT(duration);
      const double position_error = (final_position - local_target_pt).norm();
      const double velocity_error = (final_velocity - local_target_vel).norm();
      const double acceleration_norm = final_acceleration.norm();
      if (position_error > pp_.terminal_position_tolerance_ ||
          velocity_error > pp_.terminal_velocity_tolerance_ ||
          acceleration_norm > pp_.terminal_acceleration_tolerance_)
      {
        ROS_ERROR_STREAM("Rejecting B-spline terminal state: position_error="
                         << position_error << "m velocity_error=" << velocity_error
                         << "m/s acceleration=" << acceleration_norm << "m/s^2");
        continous_failures_count_++;
        return false;
      }
    }

    for (double t = 0.0; t < duration; t += 0.01)
    {
      if (grid_map_->getInflateOccupancy(pos.evaluateDeBoorT(t)) != 0)
      {
        ROS_ERROR_STREAM("Rejecting final B-spline in occupied space at t=" << t << "s");
        continous_failures_count_++;
        return false;
      }
    }
    if (grid_map_->getInflateOccupancy(pos.evaluateDeBoorT(duration)) != 0)
    {
      ROS_ERROR("Rejecting final B-spline endpoint in occupied space.");
      continous_failures_count_++;
      return false;
    }

    t_refine = ros::Time::now() - t_start;

    // save planned results
    updateTrajInfo(pos, ros::Time::now());
    if (terminal_retime_applied)
    {
      ROS_WARN_STREAM("Terminal B-spline final: nominal_duration=" << terminal_retime_nominal_duration
                      << "s nominal_ts=" << terminal_retime_nominal_ts
                      << "s final_duration=" << local_data_.duration_
                      << "s final_ts=" << pos.getInterval()
                      << "s feasibility_reallocated=" << (feasibility_time_reallocated ? "true" : "false"));
    }

    static double sum_time = 0;
    static int count_success = 0;
    sum_time += (t_init + t_opt + t_refine).toSec();
    count_success++;
    cout << "total time:\033[42m" << (t_init + t_opt + t_refine).toSec() << "\033[0m,optimize:" << (t_init + t_opt).toSec() << ",refine:" << t_refine.toSec() << ",avg_time=" << sum_time / count_success << endl;

    // success. YoY
    continous_failures_count_ = 0;
    return true;
  }

  bool EGOPlannerManager::tryCloseGoalStopTrajectory(
      const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel,
      const Eigen::Vector3d &start_acc, const Eigen::Vector3d &target_pt,
      double initial_time_scale)
  {
    const double distance = (target_pt - start_pt).norm();
    double duration = closeGoalStopDuration(
        distance, start_vel.norm(), pp_.max_vel_, pp_.max_acc_,
        pp_.close_goal_stop_time_scale_) * initial_time_scale;
    if (!std::isfinite(duration) || duration <= 0.0)
      return false;

    constexpr int kMaxTimingAttempts = 8;
    constexpr double kTimingMargin = 1.03;
    for (int attempt = 1; attempt <= kMaxTimingAttempts; ++attempt)
    {
      UniformBspline trajectory;
      Eigen::MatrixXd control_points;
      if (!buildCloseGoalStopBspline(
              start_pt, start_vel, start_acc, target_pt, duration,
              trajectory, control_points))
        return false;

      trajectory.setPhysicalLimits(
          pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);
      double required_ratio = 1.0;
      if (!trajectory.checkFeasibility(required_ratio, false))
      {
        if (!std::isfinite(required_ratio) || required_ratio <= 1.0)
          return false;
        duration *= required_ratio * kTimingMargin;
        continue;
      }

      const double actual_duration = trajectory.getTimeSum();
      UniformBspline velocity = trajectory.getDerivative();
      UniformBspline acceleration = velocity.getDerivative();
      if ((trajectory.evaluateDeBoorT(0.0) - start_pt).norm() > 0.01 ||
          (velocity.evaluateDeBoorT(0.0) - start_vel).norm() > 0.02)
      {
        ROS_ERROR("Rejecting close-goal stop trajectory with a discontinuous start.");
        return false;
      }

      const Eigen::Vector3d final_position =
          trajectory.evaluateDeBoorT(actual_duration);
      const Eigen::Vector3d final_velocity =
          velocity.evaluateDeBoorT(actual_duration);
      const Eigen::Vector3d final_acceleration =
          acceleration.evaluateDeBoorT(actual_duration);
      if ((final_position - target_pt).norm() >
              pp_.terminal_position_tolerance_ ||
          final_velocity.norm() > pp_.terminal_velocity_tolerance_ ||
          final_acceleration.norm() >
              pp_.terminal_acceleration_tolerance_)
      {
        ROS_ERROR("Rejecting close-goal stop trajectory with an invalid terminal state.");
        return false;
      }

      for (double t = 0.0; t < actual_duration; t += 0.01)
      {
        const Eigen::Vector3d point = trajectory.evaluateDeBoorT(t);
        if (!grid_map_->isInFlightHeight(point) ||
            grid_map_->getInflateOccupancy(point) != 0)
        {
          ROS_WARN("Close-goal stop path is not clear; holding and retrying.");
          return false;
        }
      }
      if (!grid_map_->isInFlightHeight(final_position) ||
          grid_map_->getInflateOccupancy(final_position) != 0)
      {
        ROS_WARN("Close-goal stop endpoint is not clear; holding and retrying.");
        return false;
      }

      updateTrajInfo(trajectory, ros::Time::now());
      if (visualization_)
        visualization_->displayOptimalList(control_points, 0);
      continous_failures_count_ = 0;
      ROS_WARN_STREAM(
          "Dedicated close-goal stop B-spline ready: distance="
          << distance << "m start_speed=" << start_vel.norm()
          << "m/s duration=" << actual_duration << "s timing_attempt="
          << attempt << "/" << kMaxTimingAttempts);
      return true;
    }

    ROS_WARN("Close-goal stop timing remained infeasible; holding and retrying.");
    return false;
  }

  bool EGOPlannerManager::EmergencyStop(Eigen::Vector3d stop_pos)
  {
    Eigen::MatrixXd control_points(3, 6);
    for (int i = 0; i < 6; i++)
    {
      control_points.col(i) = stop_pos;
    }

    updateTrajInfo(UniformBspline(control_points, 3, 1.0), ros::Time::now());

    return true;
  }

  bool EGOPlannerManager::checkCollision(int drone_id)
  {
    if (local_data_.start_time_.toSec() < 1e9) // It means my first planning has not started
      return false;

    double my_traj_start_time = local_data_.start_time_.toSec();
    double other_traj_start_time = swarm_trajs_buf_[drone_id].start_time_.toSec();

    double t_start = max(my_traj_start_time, other_traj_start_time);
    double t_end = min(my_traj_start_time + local_data_.duration_ * 2 / 3, other_traj_start_time + swarm_trajs_buf_[drone_id].duration_);

    for (double t = t_start; t < t_end; t += 0.03)
    {
      if ((local_data_.position_traj_.evaluateDeBoorT(t - my_traj_start_time) - swarm_trajs_buf_[drone_id].position_traj_.evaluateDeBoorT(t - other_traj_start_time)).norm() < bspline_optimizer_->getSwarmClearance())
      {
        return true;
      }
    }

    return false;
  }

  bool EGOPlannerManager::planGlobalTrajWaypoints(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                                  const std::vector<Eigen::Vector3d> &waypoints, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc)
  {

    // generate global reference trajectory

    vector<Eigen::Vector3d> points;
    points.push_back(start_pos);

    for (size_t wp_i = 0; wp_i < waypoints.size(); wp_i++)
    {
      points.push_back(waypoints[wp_i]);
    }

    double total_len = 0;
    total_len += (start_pos - waypoints[0]).norm();
    for (size_t i = 0; i < waypoints.size() - 1; i++)
    {
      total_len += (waypoints[i + 1] - waypoints[i]).norm();
    }

    // insert intermediate points if too far
    vector<Eigen::Vector3d> inter_points;
    double dist_thresh = max(total_len / 8, 4.0);

    for (size_t i = 0; i < points.size() - 1; ++i)
    {
      inter_points.push_back(points.at(i));
      double dist = (points.at(i + 1) - points.at(i)).norm();

      if (dist > dist_thresh)
      {
        int id_num = floor(dist / dist_thresh) + 1;

        for (int j = 1; j < id_num; ++j)
        {
          Eigen::Vector3d inter_pt =
              points.at(i) * (1.0 - double(j) / id_num) + points.at(i + 1) * double(j) / id_num;
          inter_points.push_back(inter_pt);
        }
      }
    }

    inter_points.push_back(points.back());

    // for ( int i=0; i<inter_points.size(); i++ )
    // {
    //   cout << inter_points[i].transpose() << endl;
    // }

    // write position matrix
    int pt_num = inter_points.size();
    Eigen::MatrixXd pos(3, pt_num);
    for (int i = 0; i < pt_num; ++i)
      pos.col(i) = inter_points[i];

    Eigen::Vector3d zero(0, 0, 0);
    Eigen::VectorXd time(pt_num - 1);
    for (int i = 0; i < pt_num - 1; ++i)
    {
      time(i) = (pos.col(i + 1) - pos.col(i)).norm() / (pp_.max_vel_);
    }

    time(0) *= 2.0;
    time(time.rows() - 1) *= 2.0;

    PolynomialTraj gl_traj;
    if (pos.cols() >= 3)
      gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, end_vel, start_acc, end_acc, time);
    else if (pos.cols() == 2)
      gl_traj = PolynomialTraj::one_segment_traj_gen(start_pos, start_vel, start_acc, pos.col(1), end_vel, end_acc, time(0));
    else
      return false;

    auto time_now = ros::Time::now();
    global_data_.setGlobalTraj(gl_traj, time_now);

    return true;
  }

  bool EGOPlannerManager::planGlobalTraj(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                         const Eigen::Vector3d &end_pos, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc)
  {

    // generate global reference trajectory

    vector<Eigen::Vector3d> points;
    points.push_back(start_pos);
    points.push_back(end_pos);

    // insert intermediate points if too far
    vector<Eigen::Vector3d> inter_points;
    const double dist_thresh = 4.0;

    for (size_t i = 0; i < points.size() - 1; ++i)
    {
      inter_points.push_back(points.at(i));
      double dist = (points.at(i + 1) - points.at(i)).norm();

      if (dist > dist_thresh)
      {
        int id_num = floor(dist / dist_thresh) + 1;

        for (int j = 1; j < id_num; ++j)
        {
          Eigen::Vector3d inter_pt =
              points.at(i) * (1.0 - double(j) / id_num) + points.at(i + 1) * double(j) / id_num;
          inter_points.push_back(inter_pt);
        }
      }
    }

    inter_points.push_back(points.back());

    // write position matrix
    int pt_num = inter_points.size();
    Eigen::MatrixXd pos(3, pt_num);
    for (int i = 0; i < pt_num; ++i)
      pos.col(i) = inter_points[i];

    Eigen::Vector3d zero(0, 0, 0);
    Eigen::VectorXd time(pt_num - 1);
    for (int i = 0; i < pt_num - 1; ++i)
    {
      time(i) = (pos.col(i + 1) - pos.col(i)).norm() / (pp_.max_vel_);
    }

    time(0) *= 2.0;
    time(time.rows() - 1) *= 2.0;

    PolynomialTraj gl_traj;
    if (pos.cols() >= 3)
      gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, end_vel, start_acc, end_acc, time);
    else if (pos.cols() == 2)
      gl_traj = PolynomialTraj::one_segment_traj_gen(start_pos, start_vel, start_acc, end_pos, end_vel, end_acc, time(0));
    else
      return false;

    auto time_now = ros::Time::now();
    global_data_.setGlobalTraj(gl_traj, time_now);

    return true;
  }

  bool EGOPlannerManager::refineTrajAlgo(
      UniformBspline &traj, vector<Eigen::Vector3d> &start_end_derivative,
      const Eigen::Vector3d &terminal_position, bool fix_terminal_state,
      double ratio, double &ts, Eigen::MatrixXd &optimal_control_points)
  {
    double t_inc;

    Eigen::MatrixXd ctrl_pts; // = traj.getControlPoint()

    // std::cout << "ratio: " << ratio << std::endl;
    reparamBspline(traj, start_end_derivative, ratio, ctrl_pts, ts, t_inc);

    if (fix_terminal_state &&
        !enforceCubicTerminalStateControlPoints(
            ctrl_pts, ts, terminal_position, start_end_derivative[1],
            start_end_derivative[3]))
    {
      return false;
    }

    traj = UniformBspline(ctrl_pts, 3, ts);

    double t_step = traj.getTimeSum() / (ctrl_pts.cols() - 3);
    bspline_optimizer_->ref_pts_.clear();
    for (double t = 0; t < traj.getTimeSum() + 1e-4; t += t_step)
      bspline_optimizer_->ref_pts_.push_back(traj.evaluateDeBoorT(t));

    bool success = bspline_optimizer_->BsplineOptimizeTrajRefine(ctrl_pts, ts, optimal_control_points);

    return success;
  }

  void EGOPlannerManager::updateTrajInfo(const UniformBspline &position_traj, const ros::Time time_now)
  {
    local_data_.start_time_ = time_now;
    local_data_.position_traj_ = position_traj;
    local_data_.velocity_traj_ = local_data_.position_traj_.getDerivative();
    local_data_.acceleration_traj_ = local_data_.velocity_traj_.getDerivative();
    local_data_.start_pos_ = local_data_.position_traj_.evaluateDeBoorT(0.0);
    local_data_.duration_ = local_data_.position_traj_.getTimeSum();
    local_data_.traj_id_ += 1;
  }

  void EGOPlannerManager::reparamBspline(UniformBspline &bspline, vector<Eigen::Vector3d> &start_end_derivative, double ratio,
                                         Eigen::MatrixXd &ctrl_pts, double &dt, double &time_inc)
  {
    double time_origin = bspline.getTimeSum();
    int seg_num = bspline.getControlPoint().cols() - 3;
    // double length = bspline.getLength(0.1);
    // int seg_num = ceil(length / pp_.ctrl_pt_dist);

    bspline.lengthenTime(ratio);
    double duration = bspline.getTimeSum();
    dt = duration / double(seg_num);
    time_inc = duration - time_origin;

    vector<Eigen::Vector3d> point_set;
    for (double time = 0.0; time <= duration + 1e-4; time += dt)
    {
      point_set.push_back(bspline.evaluateDeBoorT(time));
    }
    UniformBspline::parameterizeToBspline(dt, point_set, start_end_derivative, ctrl_pts);
  }

} // namespace ego_planner
