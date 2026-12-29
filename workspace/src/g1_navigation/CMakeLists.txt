cmake_minimum_required(VERSION 3.16)
project(g1_navigation)

include(${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/g1_common.cmake)

find_package(ament_cmake REQUIRED)
find_package(canopy REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# --- route graphs ----------------------------------------------------------

# Lanes for Nav2's route server over each committed map, for a robot as wide as the costmaps take it.
set(_params ${CMAKE_CURRENT_SOURCE_DIR}/config/nav2_params.yaml)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${_params})
file(STRINGS ${_params} _radius REGEX "robot_radius: [0-9.]+" LIMIT_COUNT 1)
string(REGEX MATCH "[0-9.]+" _radius "${_radius}")
file(GLOB _maps CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/maps/*.yaml)
foreach(_map IN LISTS _maps)
  cmake_path(GET _map STEM _name)
  cmake_path(REPLACE_EXTENSION _map pgm OUTPUT_VARIABLE _image)
  set(_graph ${CMAKE_CURRENT_BINARY_DIR}/route_graphs/${_name}.geojson)
  add_custom_command(
    OUTPUT ${_graph}
    COMMAND canopy::make_route_graph ${_map} ${_graph} ${_radius}
    DEPENDS ${_map} ${_image} canopy::make_route_graph
    VERBATIM)
  list(APPEND _graphs ${_graph})
endforeach()
file(MAKE_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/route_graphs)
add_custom_target(route_graphs ALL DEPENDS ${_graphs})

# --- start pose ------------------------------------------------------------

add_executable(g1_start_pose src/start_pose_node.cpp)
g1_target_defaults(g1_start_pose)
target_link_libraries(g1_start_pose PRIVATE
  rclcpp::rclcpp
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
  ${geometry_msgs_TARGETS}
  ${lifecycle_msgs_TARGETS}
  ${nav2_msgs_TARGETS}
  ${std_srvs_TARGETS}
)

# --- install ---------------------------------------------------------------

install(TARGETS g1_start_pose DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config maps DESTINATION share/${PROJECT_NAME})
install(FILES ${_graphs} DESTINATION share/${PROJECT_NAME}/maps)
# Run in-container via `ros2 run g1_navigation nav_soak`, not from the host.
install(
  PROGRAMS scripts/nav_soak scripts/nav_diag.py
  DESTINATION lib/${PROJECT_NAME}
)

# --- tests -----------------------------------------------------------------

if(BUILD_TESTING)
  # No pep257: its D213 wants docstring summaries on the second line and cannot be ignored.
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)

  # One env block for every pytest test: pytest 8+ imports the whole directory while collecting
  # any one file, so a sibling's missing variable breaks collection.
  set(_pytest_env
    "G1_NAVIGATION_CONFIG_DIR=${CMAKE_CURRENT_SOURCE_DIR}/config"
    "G1_NAVIGATION_LAUNCH_DIR=${CMAKE_CURRENT_SOURCE_DIR}/launch"
    "G1_BRINGUP_LAUNCH_DIR=${CMAKE_CURRENT_SOURCE_DIR}/../g1_bringup/launch"
    "G1_ROUTE_GRAPHS_DIR=${CMAKE_CURRENT_BINARY_DIR}/route_graphs"
  )

  # No /clock on this track, and every upstream config adapted here ships use_sim_time: True.
  ament_add_pytest_test(test_no_sim_time test/test_no_sim_time.py ENV ${_pytest_env})

  # The lanes laid over each committed map.
  ament_add_pytest_test(test_route_graphs test/test_route_graphs.py ENV ${_pytest_env})

  # Arguments crossing bringup.launch.py and nav_sim.launch.py into their includes. Lives here
  # because it reads both packages' launch files, and g1_bringup cannot depend on this one.
  ament_add_pytest_test(test_launch_threading test/test_launch_threading.py ENV ${_pytest_env})

  # AMCL given its start pose with a spread, against a stand-in: no simulator.
  add_launch_test(test/test_start_pose.launch.py TARGET test_start_pose TIMEOUT 60
    ENV "G1_NAVIGATION_CONFIG_DIR=${CMAKE_CURRENT_SOURCE_DIR}/config" "ROS_DOMAIN_ID=86")

  # Simulator suites share g1_bringup's RESOURCE_LOCK, since two sharing a DDS graph and a
  # simulator flake. Higher COST runs first.
  add_launch_test(test/test_scan_pipeline.launch.py TARGET test_scan_pipeline TIMEOUT 200)
  set_tests_properties(test_scan_pipeline PROPERTIES
    RESOURCE_LOCK mujoco_sim LABELS simulator
    # The Dex3: these suites' thresholds were set with it.
    ENVIRONMENT "G1_HAND_MODEL=dex3" COST 50)

  add_launch_test(test/test_slam_map.launch.py TARGET test_slam_map TIMEOUT 240)
  set_tests_properties(test_slam_map PROPERTIES
    RESOURCE_LOCK mujoco_sim LABELS simulator
    # The Dex3: these suites' thresholds were set with it.
    ENVIRONMENT "G1_HAND_MODEL=dex3" COST 60)

  # The acceptance gate and the only suite that drives the robot; first, on the quietest machine.
  add_launch_test(test/test_navigate_to_pose.launch.py TARGET test_navigate_to_pose TIMEOUT 500)
  set_tests_properties(test_navigate_to_pose PROPERTIES
    RESOURCE_LOCK mujoco_sim LABELS simulator
    # The Dex3: these suites' thresholds were set with it.
    ENVIRONMENT "G1_HAND_MODEL=dex3" COST 100)

  g1_add_lint_tests()
endif()

ament_package()
