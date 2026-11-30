cmake_minimum_required(VERSION 3.8)
project(syncai_behavior_tree)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
# battery_state, for WaitForCharging (2026-11-18)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
# The M20's own /CHARGE, for StartCharge only (src/third-party/sdk_deploy)
find_package(drdds REQUIRED)
# For CLIENT types only: SetMotionKey (the gait nodes, 2026-10) and
# ComputePathToPose / ComputePathThroughPoses (2026-11). The numeric error codes belong to the action being served, so no
# BT node reads NavigateToGoal's constants -- the node -> code table stays in
# syncai_task_runner. Consequence: a change to syncai_common rebuilds this
# package too.
find_package(syncai_common REQUIRED)
find_package(syncai_util REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

set(dependencies
  behaviortree_cpp_v3
  geometry_msgs
  nav2_msgs
  nav_msgs
  rclcpp
  rclcpp_action
  rclcpp_lifecycle
  sensor_msgs
  std_msgs
  std_srvs
  syncai_common
  syncai_util
  tf2
  tf2_ros
  tf2_geometry_msgs
)

set(library_name ${PROJECT_NAME})

add_library(${library_name} SHARED
  src/behavior_tree_engine.cpp
)

target_include_directories(${library_name} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${library_name} ${dependencies})

# Behavior Tree action node plugins
add_library(syncai_compute_path_to_pose_action_bt_node SHARED
  plugins/action/compute_path_to_pose_action.cpp)
list(APPEND plugin_libs syncai_compute_path_to_pose_action_bt_node)

# The patrol route (patrol.xml, 2026-11)
add_library(syncai_compute_path_through_poses_action_bt_node SHARED
  plugins/action/compute_path_through_poses_action.cpp)
list(APPEND plugin_libs syncai_compute_path_through_poses_action_bt_node)

add_library(syncai_follow_path_action_bt_node SHARED
  plugins/action/follow_path_action.cpp)
list(APPEND plugin_libs syncai_follow_path_action_bt_node)

add_library(syncai_clear_costmap_service_bt_node SHARED
  plugins/action/clear_costmap_service.cpp)
list(APPEND plugin_libs syncai_clear_costmap_service_bt_node)

# Gait switching (2026-10, written for dock.xml / undock.xml, which went on
# 2026-11-12 with DockToPose and ComputeBackOutPose; charge.xml uses these
# three and ComputeStagingPose)
add_library(syncai_set_motion_key_service_bt_node SHARED
  plugins/action/set_motion_key_service.cpp)
list(APPEND plugin_libs syncai_set_motion_key_service_bt_node)

add_library(syncai_wait_action_bt_node SHARED
  plugins/action/wait_action.cpp)
list(APPEND plugin_libs syncai_wait_action_bt_node)

add_library(syncai_wait_for_motion_state_action_bt_node SHARED
  plugins/action/wait_for_motion_state.cpp)
list(APPEND plugin_libs syncai_wait_for_motion_state_action_bt_node)

# Charging (2026-11): the nodes charge.xml uses. detect_landmark registers
# two tags, DetectLandmark and PublishLandmark. ComputeStagingPose was
# dock.xml's (2026-10) and stayed for charge.xml's staging leg when the dock
# trees went on 2026-11-12.
add_library(syncai_compute_staging_pose_action_bt_node SHARED
  plugins/action/compute_staging_pose.cpp)
list(APPEND plugin_libs syncai_compute_staging_pose_action_bt_node)

add_library(syncai_detect_landmark_action_bt_node SHARED
  plugins/action/detect_landmark.cpp)
list(APPEND plugin_libs syncai_detect_landmark_action_bt_node)

add_library(syncai_track_pose_action_bt_node SHARED
  plugins/action/track_pose_action.cpp)
list(APPEND plugin_libs syncai_track_pose_action_bt_node)

# charge.xml's last step (2026-11-18): the battery reads charging
add_library(syncai_wait_for_charging_action_bt_node SHARED
  plugins/action/wait_for_charging.cpp)
list(APPEND plugin_libs syncai_wait_for_charging_action_bt_node)

# The M20's charge (2026-11-30): its own docking (/CHARGE), started and followed
add_library(syncai_start_charge_service_bt_node SHARED
  plugins/action/start_charge_service.cpp)
list(APPEND plugin_libs syncai_start_charge_service_bt_node)

add_library(syncai_wait_for_docking_action_bt_node SHARED
  plugins/action/wait_for_docking.cpp)
list(APPEND plugin_libs syncai_wait_for_docking_action_bt_node)

# Behavior Tree control node plugins
add_library(syncai_pipeline_sequence_bt_node SHARED
  plugins/control/pipeline_sequence.cpp)
list(APPEND plugin_libs syncai_pipeline_sequence_bt_node)

add_library(syncai_recovery_node_bt_node SHARED
  plugins/control/recovery_node.cpp)
list(APPEND plugin_libs syncai_recovery_node_bt_node)

# Behavior Tree condition node plugins
add_library(syncai_is_path_valid_condition_bt_node SHARED
  plugins/condition/is_path_valid_condition.cpp)
list(APPEND plugin_libs syncai_is_path_valid_condition_bt_node)

add_library(syncai_globally_updated_goal_condition_bt_node SHARED
  plugins/condition/globally_updated_goal_condition.cpp)
list(APPEND plugin_libs syncai_globally_updated_goal_condition_bt_node)

# The M20's auto undock (2026-11-30): on the dock by charge_status
add_library(syncai_is_docked_condition_bt_node SHARED
  plugins/condition/is_docked_condition.cpp)
list(APPEND plugin_libs syncai_is_docked_condition_bt_node)

# Behavior Tree decorator node plugins
add_library(syncai_rate_controller_bt_node SHARED
  plugins/decorator/rate_controller.cpp)
list(APPEND plugin_libs syncai_rate_controller_bt_node)

foreach(bt_plugin ${plugin_libs})
  target_include_directories(${bt_plugin} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )
  ament_target_dependencies(${bt_plugin} ${dependencies})
  target_compile_definitions(${bt_plugin} PRIVATE BT_PLUGIN_EXPORT)
endforeach()
ament_target_dependencies(syncai_start_charge_service_bt_node drdds)

install(
  TARGETS ${library_name}
  EXPORT export_${library_name}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  TARGETS ${plugin_libs}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  # ROS-free: the pose an ambiguous sighting is published as.
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_landmark_facing test/test_landmark_facing.cpp)
  target_include_directories(test_landmark_facing PRIVATE include)
  ament_target_dependencies(test_landmark_facing geometry_msgs tf2)

  # ROS-free: WaitForCharging's judgement of the battery samples.
  ament_add_gtest(test_charging_check test/test_charging_check.cpp)
  target_include_directories(test_charging_check PRIVATE include)

  # ROS-free: WaitForDocking / WaitForUndocking / IsDocked's judgement of charge_status.
  ament_add_gtest(test_docking_check test/test_docking_check.cpp)
  target_include_directories(test_docking_check PRIVATE include)
endif()

ament_export_include_directories(include)
ament_export_libraries(${library_name})
ament_export_targets(export_${library_name})
ament_export_dependencies(${dependencies})

ament_package()
