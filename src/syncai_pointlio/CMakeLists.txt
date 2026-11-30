cmake_minimum_required(VERSION 3.8)
project(syncai_pointlio)

# Point-LIO is the one package in this workspace where an unoptimised build is
# not merely slow but unusable: the map search and the per-point EKF update cannot
# hold the lidar rate on the Jetson without -O3. The upstream CMakeLists forced
# CMAKE_BUILD_TYPE to Release unconditionally, which also silently defeated any
# `--cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo` passed for profiling; the
# guard below keeps the default and lets an explicit choice through.
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

# -pthread / -fexceptions carried over from upstream; they predate the CMake
# thread-target idiom and are kept rather than retested.
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fexceptions")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -pthread -fexceptions")

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-O3)
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Sophus is built into /usr/local by the Dockerfile's deps-builder stage with
# SOPHUS_USE_BASIC_LOGGING=ON (no fmt dependency); the define has to match on
# the consumer side or its headers pull fmt back in.
add_compile_definitions(SOPHUS_USE_BASIC_LOGGING)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
# The `reset` service type. It moved from SyncAI-Fast-LIO2's `interface`
# package to syncai_common (SyncAI-Robot-Interface) with this port, because the
# server is here and the only client (pgo_node) stayed in that repo.
find_package(syncai_common REQUIRED)

# PCL / Eigen come in through pcl_conversions' exported include dirs as well;
# the explicit finds are for ${PCL_LIBRARIES}. Sophus is header-only and has no
# rosdep key that matches the source build -- see package.xml.
find_package(OpenMP QUIET)
find_package(PCL REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Sophus REQUIRED)

# The LIO core (map_builder/): the EKF, the IMU initialisation, the local map
# and the point-to-plane update, with no ROS in it. A library of its own so
# the node links it and a gtest links it without a ROS graph -- the map's
# insertion rule and the gravity state are what the long-run divergences on
# robot01 came down to, and they are only testable in isolation here. STATIC,
# so the installed node stays the one binary it always was.
add_library(pointlio_map_builder STATIC
  src/map_builder/commons.cpp
  src/map_builder/point_ekf.cpp
  src/map_builder/imu_initializer.cpp
  src/map_builder/ivox_map.cpp
  src/map_builder/lidar_processor.cpp
  src/map_builder/map_builder.cpp
)
target_include_directories(pointlio_map_builder PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS})
target_link_libraries(pointlio_map_builder PUBLIC
  ${PCL_LIBRARIES}
)

# Multi-processing switches (upstream names), for the point-to-plane residual
# loop in lidar_processor.cpp, the only OpenMP in the package. MP_PROC_NUM=2
# is its thread count, sized for the Jetson's core budget alongside the
# localizer and the costmaps. Only a chunk of kMinParallelChunk points or more
# runs in parallel: a scan with per-point time (a Livox's, the M20's) is
# chunks of ~1 point, so on the robots this loop runs on one thread, and the
# parallel one is a PointCloud2 taken whole (a simulated scan).
#
# Defined only when OpenMP is there, and through its target, so that a
# toolchain without it builds the single-threaded loop: MP_EN used to be
# defined whatever find_package(OpenMP QUIET) had found, and the first thing
# to say so was `#include <omp.h>` failing in lidar_processor.cpp. PUBLIC,
# because the library is static: whatever links it needs the OpenMP runtime.
if(OpenMP_CXX_FOUND)
  target_compile_definitions(pointlio_map_builder PRIVATE MP_EN MP_PROC_NUM=2)
  target_link_libraries(pointlio_map_builder PUBLIC OpenMP::OpenMP_CXX)
else()
  message(WARNING
    "syncai_pointlio: OpenMP not found; the residual loop is built single-threaded")
endif()

add_executable(pointlio_node
  src/main.cpp
  src/pointlio_node.cpp
  src/utils.cpp
)
target_include_directories(pointlio_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(pointlio_node
  rclcpp
  std_msgs
  tf2
  tf2_ros
  nav_msgs
  sensor_msgs
  geometry_msgs
  pcl_conversions
  livox_ros_driver2
  syncai_common
)
target_link_libraries(pointlio_node
  pointlio_map_builder
  ${PCL_LIBRARIES}
)

install(TARGETS pointlio_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch params
  DESTINATION share/${PROJECT_NAME}
)

# No headers are installed: the package is one executable. Its static library
# is not exported, nothing in the workspace includes these headers, and
# map_builder/'s names (Config, State) are in the global namespace -- fine
# inside one binary, not as something another package could include.

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # map_builder/ is ported Point-LIO code with no per-file licence
  # header (the package LICENSE covers it) and not clang-format clean; the two
  # linters below would fail on every one of those files, so they stay off as
  # they were upstream. The rest of ament_lint_common still runs.
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  # ROS-free: the local map (IVoxMap) against a brute-force oracle -- the
  # nearest search inside one grid and across its face neighbours, the
  # neighbours it deliberately does not look in, and the LRU's eviction order.
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_ivox_map test/test_ivox_map.cpp)
  target_link_libraries(test_ivox_map pointlio_map_builder)

  # ROS-free: the gravity state stays fixed through IMU and lidar updates at
  # gravity_init_cov 0, and satu_acc keeps a gait impact but drops a clipped
  # sample.
  ament_add_gtest(test_fixed_gravity test/test_fixed_gravity.cpp)
  target_link_libraries(test_fixed_gravity pointlio_map_builder)

  # ROS-free: the scan merger (header-only) against the shapes the Lynx M20's
  # merged cloud takes -- both lidars in one window, the rear one a sweep
  # behind, absent, two sweeps at once -- late points, a restarted stream.
  # Linked to the core only for its PCL / Eigen include paths.
  ament_add_gtest(test_scan_merger test/test_scan_merger.cpp)
  target_link_libraries(test_scan_merger pointlio_map_builder)

  # No ROS graph, only the message types: the two converters of a lidar
  # message (utils.cpp, compiled into the test) -- which raw points the
  # filter's cloud and the dense one keep, what is dropped, and the per-point
  # time and source field of a cloud in the M20's shape.
  ament_add_gtest(test_cloud_convert test/test_cloud_convert.cpp src/utils.cpp)
  ament_target_dependencies(test_cloud_convert
    sensor_msgs
    std_msgs
    livox_ros_driver2
  )
  target_link_libraries(test_cloud_convert pointlio_map_builder)
endif()

ament_package()
