cmake_minimum_required(VERSION 3.0.2)
project(fast_lio_global_localization)

add_compile_options(-std=c++14 -Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  diagnostic_msgs
  geometry_msgs
  nav_msgs
  pcl_conversions
  pcl_ros
  roscpp
  sensor_msgs
  tf2_ros
)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters io kdtree)
find_package(OpenSSL REQUIRED)
find_package(yaml-cpp REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES fast_lio_global_localization_core
  CATKIN_DEPENDS diagnostic_msgs geometry_msgs nav_msgs pcl_conversions pcl_ros roscpp sensor_msgs tf2_ros
  DEPENDS EIGEN3 PCL
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)
add_definitions(${PCL_DEFINITIONS})

add_library(fast_lio_global_localization_core
  src/map_calibration.cpp
  src/odom_buffer.cpp
  src/static_map.cpp
  src/four_dof_registration.cpp
  src/quality_gate.cpp
)
target_link_libraries(fast_lio_global_localization_core
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
  OpenSSL::Crypto
  yaml-cpp
)

add_executable(global_localizer_node src/global_localizer_node.cpp)
target_link_libraries(global_localizer_node fast_lio_global_localization_core ${catkin_LIBRARIES} ${PCL_LIBRARIES})

install(TARGETS fast_lio_global_localization_core global_localizer_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)
install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
catkin_install_python(PROGRAMS scripts/calibrate_field_from_bag.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_global_localization_core test/test_global_localization_core.cpp)
  if(TARGET test_global_localization_core)
    target_link_libraries(test_global_localization_core fast_lio_global_localization_core ${catkin_LIBRARIES} ${PCL_LIBRARIES})
  endif()
endif()
