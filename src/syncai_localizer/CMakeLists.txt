cmake_minimum_required(VERSION 3.8)
project(syncai_localizer)

# A rough + refine GICP round is 30-50 ms at -O3 and has to fit inside the
# 200 ms period of update_hz 5.0 while sharing the CPU with pointlio; an
# unoptimised build does not. The upstream CMakeLists forced CMAKE_BUILD_TYPE
# to Release unconditionally, which also silently defeated an explicit
# `--cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo`; the guard keeps the default
# and lets a deliberate choice through (same as syncai_pointlio / syncai_mapping).
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-O3)
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
# Relocalize / IsValid / AutoLocalize, the services served here (AutoLocalize
# is new in 2026-10; the other two are the ported ones). They were already in
# syncai_common (SyncAI-Robot-Interface) before this port -- they moved there
# from the fork's `interface` package with the hba port, because the backend,
# their only caller, builds against syncai_common.
find_package(syncai_common REQUIRED)

# PCL / Eigen come in through pcl_conversions' exported include dirs as well;
# the explicit finds are for ${PCL_LIBRARIES} and the unqualified Eigen
# includes in localizers/. small_gicp is ICPLocalizer's registration backend:
# src/third-party/small_gicp is a package with build_type cmake, so colcon
# builds it first (ordered by <depend>small_gicp</depend> in package.xml) and
# puts its lib/cmake/small_gicp on CMAKE_PREFIX_PATH.
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
find_package(small_gicp REQUIRED)
# The last pose file (localizers/last_pose_store.*) is JSON like the
# workspace's other machine-written sidecars; same package and version floor
# as syncai_mapping's clean_map, so the image already has it.
find_package(nlohmann_json 3.2.0 REQUIRED)

# The part of localizers/ with no ROS in it: the rules the node applies and the
# small types they are written in. A static library so that the node and every
# gtest link the same objects (syncai_pointlio's map_builder is the same
# shape); pose3.h, round_gates.h and str_format.h are header-only and need no
# entry. commons.h pulls PCL's headers in for the point types, hence
# PCL_INCLUDE_DIRS; nothing here links PCL.
add_library(syncai_localizer_core STATIC
  src/localizers/estimate_state.cpp
  src/localizers/health_judge.cpp
  src/localizers/last_pose_store.cpp
  src/localizers/localizability.cpp
)
target_include_directories(syncai_localizer_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS})
target_link_libraries(syncai_localizer_core PUBLIC nlohmann_json::nlohmann_json)

add_executable(localizer_node
  src/main.cpp
  src/localizer_node.cpp
  src/localizers/icp_localizer.cpp
  src/localizers/global_localizer.cpp
)
target_include_directories(localizer_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS})
ament_target_dependencies(localizer_node
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  message_filters
  tf2_ros
  pcl_conversions
  syncai_common
)
# RegistrationPCL itself is header-only (pcl_registration.hpp includes its own
# impl at the end); linking small_gicp::small_gicp is for the include path and
# for the Eigen3::Eigen and OpenMP::OpenMP_CXX usage requirements it carries as
# PUBLIC -- without -fopenmp, small_gicp's omp pragmas are silently ignored and
# KD-tree construction and the reductions all fall back to a single thread
# (same result, just slower, and num_threads becomes a no-op). The same flag
# parallelises global_localizer.cpp's own coarse-stage loop.
target_link_libraries(localizer_node
  syncai_localizer_core
  ${PCL_LIBRARIES}
  small_gicp::small_gicp
)

install(TARGETS localizer_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch params
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # localizers/ is ported upstream-lineage code with no per-file licence header
  # (the package LICENSE covers it), so the copyright linter would fail on every
  # one of those files; cpplint is off for the same files as it was upstream.
  # The rest of ament_lint_common still runs.
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  # One gtest per piece of syncai_localizer_core, none of which needs a node, a
  # map or a bag: `colcon test --packages-select syncai_localizer` runs them in
  # seconds. The node itself is only exercised by the replay
  # (docs/localizer-offline-replay.md) and CI's smoke test.
  #   localizability   synthetic Hessians: the corridor, the yaw / lateral
  #                    coupling, the disabled path
  #   last_pose_store  the round trip, the atomic write, a truncated file
  #                    refused. What the launch does with the file (map match,
  #                    fallback to the INI) is Python and is checked by hand.
  #   estimate_state   the guess the services queue and the timer accepts or
  #                    withdraws
  #   pose3            offset x odometry, the heading rule of a planar guess,
  #                    the parked blend staying on SO(3)
  #   round_gates      the motion gate, the jump gate, the lost back-off, the
  #                    guess timeout
  #   health_judge     the health log's state and its hysteresis
  find_package(ament_cmake_gtest REQUIRED)
  foreach(name
      localizability last_pose_store estimate_state pose3 round_gates health_judge)
    ament_add_gtest(test_${name} test/test_${name}.cpp)
    target_link_libraries(test_${name} syncai_localizer_core)
  endforeach()
endif()

ament_package()
