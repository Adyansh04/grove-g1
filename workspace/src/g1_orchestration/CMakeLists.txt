cmake_minimum_required(VERSION 3.16)
project(g1_orchestration)

include(${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/g1_common.cmake)

# --- dependencies ----------------------------------------------------------

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
# v4, the same libbehaviortree_cpp Nav2's navigator links, so leaves here and Nav2's share it.
find_package(behaviortree_cpp REQUIRED)
find_package(canopy_behaviors REQUIRED)
find_package(canopy_msgs REQUIRED)
find_package(canopy_perception REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(g1_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nervros_interfaces REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(TinyXML2 REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)

# --- libraries -------------------------------------------------------------

# What a planner may ask for and whether a mission is allowed to run. No ROS and no leaves, so its
# tests run in milliseconds and a service thread can share it with the mission thread.
add_library(g1_mission_validation
  src/catalog.cpp
  src/learned_skills.cpp
  src/macro_library.cpp
  src/mission_validator.cpp
  src/repertoire.cpp
  src/sha256.cpp
  src/xml_canonical.cpp
)
g1_target_defaults(g1_mission_validation)
target_link_libraries(g1_mission_validation PUBLIC
  behaviortree_cpp::behaviortree_cpp
  OpenSSL::Crypto
  tinyxml2::tinyxml2
  yaml-cpp
)

add_library(g1_bt_nodes
  src/arm_authority.cpp
  src/authority_port.cpp
  src/checkpoint.cpp
  src/port_types.cpp
  src/registration.cpp
  src/service_leaf.cpp
  src/skills/approach_object.cpp
  src/skills/arm_authority_leaves.cpp
  src/skills/clear_costmaps.cpp
  src/skills/clear_octomap.cpp
  src/skills/grasp.cpp
  src/skills/look_for.cpp
  src/skills/navigate_to_pose.cpp
  src/skills/pick.cpp
  src/skills/place.cpp
  src/skills/retreat.cpp
  src/skills/step_clear.cpp
  src/skills/set_arm_posture.cpp
  src/skills/world_model_leaves.cpp
  src/skills/motion_leaves.cpp
  src/skills/move_hand.cpp
  src/skills/wait.cpp
)
g1_target_defaults(g1_bt_nodes)
target_link_libraries(g1_bt_nodes PUBLIC
  behaviortree_cpp::behaviortree_cpp
  canopy_behaviors::canopy_behaviors
  canopy_perception::canopy_perception_core
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
  tf2_ros::tf2_ros
  ${controller_manager_msgs_TARGETS}
  ${canopy_msgs_TARGETS}
  ${g1_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${lifecycle_msgs_TARGETS}
  ${nav2_msgs_TARGETS}
  ${rcl_interfaces_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${vision_msgs_TARGETS}
)

# The mission executor: the node's logic without its main, so tests can run it in-process.
add_library(g1_mission_executor
  src/mission_observer.cpp
  src/mission_preview.cpp
  src/nervros_executor.cpp
  src/robot_health.cpp
  src/server_fleet.cpp
  src/teleop_driver.cpp
)
g1_target_defaults(g1_mission_executor)
target_link_libraries(g1_mission_executor PUBLIC
  ament_index_cpp::ament_index_cpp
  g1_bt_nodes
  g1_mission_validation
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${action_msgs_TARGETS}
  ${nervros_interfaces_TARGETS}
  ${sensor_msgs_TARGETS}
)

# --- executables -----------------------------------------------------------

add_executable(g1_bt_executor src/g1_bt_executor_main.cpp)
g1_target_defaults(g1_bt_executor)
target_link_libraries(g1_bt_executor PUBLIC g1_bt_nodes)

add_executable(nervros_executor src/nervros_executor_main.cpp)
g1_target_defaults(nervros_executor)
target_link_libraries(nervros_executor PUBLIC g1_mission_executor)

# Regenerates the checked-in Groot2 palette. Not run by the build; test_node_model catches drift.
add_executable(g1_bt_node_model src/g1_bt_node_model_main.cpp)
g1_target_defaults(g1_bt_node_model)
target_link_libraries(g1_bt_node_model PUBLIC g1_bt_nodes)

# --- install ---------------------------------------------------------------

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch trees DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/send_mission.sh DESTINATION lib/${PROJECT_NAME})
install(TARGETS g1_bt_nodes g1_mission_validation g1_mission_executor EXPORT export_${PROJECT_NAME} DESTINATION lib)
install(TARGETS g1_bt_executor g1_bt_node_model nervros_executor DESTINATION lib/${PROJECT_NAME})

# --- tests -----------------------------------------------------------------

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_gmock REQUIRED)
  find_package(control_msgs REQUIRED)

  # Every shipped tree parses against the registered leaves.
  ament_add_gmock(test_tree_loads test/test_tree_loads.cpp)
  target_link_libraries(test_tree_loads g1_bt_nodes)
  target_compile_definitions(test_tree_loads PRIVATE
    G1_TREES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/trees")

  # The action leaf base against a real server.
  ament_add_gmock(test_action_leaf test/test_action_leaf.cpp TIMEOUT 120)
  target_link_libraries(test_action_leaf g1_bt_nodes)

  # The words for why Nav2 did not reach a goal. No ROS graph.
  ament_add_gmock(test_navigate_to_pose test/test_navigate_to_pose.cpp)
  target_link_libraries(test_navigate_to_pose g1_bt_nodes)

  # The checked-in Groot2 palette matches the registered leaves.
  ament_add_gmock(test_node_model test/test_node_model.cpp)
  target_link_libraries(test_node_model g1_bt_nodes)
  target_compile_definitions(test_node_model PRIVATE
    G1_TREES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/trees")

  # What a mission may say: the allowlist, the bounds, the worst case and the hash. No ROS.
  ament_add_gmock(test_mission_validator test/test_mission_validator.cpp)
  target_link_libraries(test_mission_validator g1_mission_validation)
  target_compile_definitions(test_mission_validator PRIVATE
    G1_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config"
    G1_TREES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/trees")

  # What a taught skill may be built from, and where kept ones live. No ROS.
  ament_add_gmock(test_learned_skills test/test_learned_skills.cpp)
  target_link_libraries(test_learned_skills g1_mission_validation)
  target_compile_definitions(test_learned_skills PRIVATE
    G1_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config"
    G1_TREES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/trees")

  # The catalog, the macro library and the registered leaves describe one robot.
  ament_add_gmock(test_catalog_drift test/test_catalog_drift.cpp)
  target_link_libraries(test_catalog_drift g1_bt_nodes g1_mission_validation g1_mission_executor)
  target_compile_definitions(test_catalog_drift PRIVATE
    G1_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config"
    G1_TREES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/trees")

  # What the executor learns from a tree as it ticks. No ROS graph.
  ament_add_gmock(test_mission_observer test/test_mission_observer.cpp)
  target_link_libraries(test_mission_observer g1_mission_executor)

  # The executor node against stand-in skill servers: one mission at a time, halts, stops,
  # authority and what the hands hold. No simulator, but several seconds of DDS discovery.
  ament_add_gmock(test_executor_parts test/test_executor_parts.cpp)
  target_link_libraries(test_executor_parts g1_mission_executor)

  ament_add_gmock(test_nervros_executor test/test_nervros_executor.cpp TIMEOUT 300)
  target_link_libraries(test_nervros_executor g1_mission_executor ${control_msgs_TARGETS})
  target_compile_definitions(test_nervros_executor PRIVATE
    G1_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config"
    G1_TREES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/trees")

  # controlledParts() and the acquire timeouts against g1_bringup's activate_arm script and its
  # hand_parts module, the other implementation. Read by path: g1_bringup test-depends on this
  # package, so it cannot be declared.
  ament_add_gmock(test_authority_drift test/test_authority_drift.cpp)
  target_link_libraries(test_authority_drift g1_bt_nodes)
  target_compile_definitions(test_authority_drift PRIVATE
    G1_ACTIVATE_ARM_SCRIPT="${CMAKE_CURRENT_SOURCE_DIR}/../g1_bringup/scripts/activate_arm"
    G1_HAND_PARTS_SCRIPT="${CMAKE_CURRENT_SOURCE_DIR}/../g1_bringup/scripts/hand_parts.py")

  # These stand up a ROS graph on one DDS domain, and two of them serve the same action names:
  # run in parallel, a goal from one could reach the other's server.
  set_tests_properties(
    test_tree_loads test_action_leaf test_node_model test_catalog_drift test_nervros_executor
    PROPERTIES RUN_SERIAL TRUE)

  # ament_cmake_xmllint only globs *.xml, so the Groot2 project file needs its own check.
  find_program(XMLLINT_EXECUTABLE xmllint)
  if(XMLLINT_EXECUTABLE)
    add_test(
      NAME xmllint_btproj_${PROJECT_NAME}
      COMMAND ${XMLLINT_EXECUTABLE} --noout
        "${CMAKE_CURRENT_SOURCE_DIR}/trees/g1_orchestration.btproj"
    )
  else()
    message(WARNING "xmllint not found; skipping xmllint_btproj_${PROJECT_NAME}")
  endif()

  # Against the simulator: a stop, a pause and a lend on the real controllers, Nav2 and the arm
  # stack, under the lock every suite that starts a simulator shares.
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_nervros_executor_sim.launch.py TARGET test_nervros_executor_sim
    TIMEOUT 900)
  set_tests_properties(test_nervros_executor_sim PROPERTIES
    LABELS simulator
    # The Dex3: these suites' thresholds were set with it.
    ENVIRONMENT "G1_HAND_MODEL=dex3" RESOURCE_LOCK mujoco_sim COST 95)
  # A mug carried from one room to another with the world model following it.
  add_launch_test(test/test_carried_object_sim.launch.py TARGET test_carried_object_sim
    TIMEOUT 1200)
  set_tests_properties(test_carried_object_sim PROPERTIES
    LABELS simulator
    ENVIRONMENT "G1_HAND_MODEL=dex3" RESOURCE_LOCK mujoco_sim COST 400)

  g1_add_lint_tests()
endif()

# --- export ----------------------------------------------------------------

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)

ament_package()
