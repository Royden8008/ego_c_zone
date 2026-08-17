cmake_minimum_required(VERSION 2.8.3)
project(ego_planner)

set(CMAKE_BUILD_TYPE "Release")
ADD_COMPILE_OPTIONS(-std=c++11 )
ADD_COMPILE_OPTIONS(-std=c++14 )
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")

find_package(Eigen3 REQUIRED)
find_package(PCL 1.7 REQUIRED)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  quadrotor_msgs
  plan_env
  path_searching
  bspline_opt
  traj_utils
  message_generation
  cv_bridge
)

# catkin_package(CATKIN_DEPENDS message_runtime)
catkin_package(
 INCLUDE_DIRS include
 LIBRARIES ego_planner
 CATKIN_DEPENDS plan_env path_searching bspline_opt traj_utils 
#  DEPENDS system_lib
)

include_directories(
  include
  SYSTEM
  ${catkin_INCLUDE_DIRS} ${PROJECT_SOURCE_DIR}/include
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
)


add_executable(ego_planner_node
  src/ego_planner_node.cpp 
  src/ego_replan_fsm.cpp
  src/planner_manager.cpp
  )
target_link_libraries(ego_planner_node 
  ${catkin_LIBRARIES}
  )
add_dependencies(ego_planner_node ${catkin_EXPORTED_TARGETS})

add_executable(traj_server src/traj_server.cpp)
target_link_libraries(traj_server ${catkin_LIBRARIES})
#add_dependencies(traj_server ${${PROJECT_NAME}_EXPORTED_TARGETS})

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_feasibility_refinement
    test/test_feasibility_refinement.cpp)
  if(TARGET test_feasibility_refinement)
    target_link_libraries(test_feasibility_refinement ${catkin_LIBRARIES})
  endif()

  catkin_add_gtest(test_terminal_state_control_points
    test/test_terminal_state_control_points.cpp)
  if(TARGET test_terminal_state_control_points)
    target_link_libraries(test_terminal_state_control_points ${catkin_LIBRARIES})
  endif()

  catkin_add_gtest(test_trajectory_timing
    test/test_trajectory_timing.cpp)
  if(TARGET test_trajectory_timing)
    target_link_libraries(test_trajectory_timing ${catkin_LIBRARIES})
  endif()

  catkin_add_gtest(test_pass_through_constraint
    test/test_pass_through_constraint.cpp)
  if(TARGET test_pass_through_constraint)
    target_link_libraries(test_pass_through_constraint ${catkin_LIBRARIES})
  endif()

  catkin_add_gtest(test_close_goal_stop_trajectory
    test/test_close_goal_stop_trajectory.cpp)
  if(TARGET test_close_goal_stop_trajectory)
    target_link_libraries(test_close_goal_stop_trajectory ${catkin_LIBRARIES})
  endif()

  catkin_add_gtest(test_tracking_recovery_policy
    test/test_tracking_recovery_policy.cpp)
  if(TARGET test_tracking_recovery_policy)
    target_link_libraries(test_tracking_recovery_policy ${catkin_LIBRARIES})
  endif()
endif()
