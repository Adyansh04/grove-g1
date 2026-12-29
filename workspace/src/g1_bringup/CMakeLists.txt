cmake_minimum_required(VERSION 3.16)
project(g1_bringup)

include(${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/g1_common.cmake)

find_package(ament_cmake REQUIRED)

# --- install ---------------------------------------------------------------

install(DIRECTORY config launch mjcf worlds DESTINATION share/${PROJECT_NAME})
install(
  PROGRAMS
    scripts/activate_arm
    scripts/ask_world.py
    scripts/deactivate_arm
    scripts/compare_truth.py
    scripts/run_summary.py
  DESTINATION lib/${PROJECT_NAME}
)
# Imported by activate_arm and deactivate_arm from beside them.
install(FILES scripts/hand_parts.py DESTINATION lib/${PROJECT_NAME})

# --- tests -----------------------------------------------------------------

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  find_package(launch_testing_ament_cmake REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  # No simulator: the hardware interlocks of control.launch.py, read from the source tree.
  ament_add_pytest_test(test_control_launch_hardware test/test_control_launch_hardware.py
    ENV "G1_CONTROL_LAUNCH=${CMAKE_CURRENT_SOURCE_DIR}/launch/control.launch.py")
  ament_add_pytest_test(test_hand_parts test/test_hand_parts.py)
  ament_add_pytest_test(test_ask_world test/test_ask_world.py)
  ament_add_pytest_test(test_actors test/test_actors.py)

  # MuJoCo syncs to CPU time and the policy runs on wall timers, so the simulator suites are load
  # sensitive: RESOURCE_LOCK serialises them within this ctest run and COST starts the heavy ones
  # first. CI skips the `simulator` label, since on shared cores they measure the runner.
  add_launch_test(test/test_lidar_geometry.launch.py TARGET test_lidar_geometry TIMEOUT 300)
  set_tests_properties(test_lidar_geometry PROPERTIES RESOURCE_LOCK mujoco_sim LABELS simulator
    # The Dex3: these suites' thresholds were set with it.
    ENVIRONMENT "G1_HAND_MODEL=dex3")

  # Here rather than in g1_state_estimation, which this package depends on: launching
  # sim.launch.py from there would be a cycle.
  add_launch_test(test/test_fastlio_odometry.launch.py TARGET test_fastlio_odometry TIMEOUT 300)
  set_tests_properties(test_fastlio_odometry PROPERTIES
    RESOURCE_LOCK mujoco_sim LABELS simulator
    # The Dex3: these suites' thresholds were set with it.
    ENVIRONMENT "G1_HAND_MODEL=dex3" COST 90)

  # The rt/lowcmd stack under the AGILE policy: standing on its own balance, then walking.
  add_launch_test(test/test_agile_walk.launch.py TARGET test_agile_walk TIMEOUT 360)
  set_tests_properties(test_agile_walk PROPERTIES
    RESOURCE_LOCK mujoco_sim LABELS simulator
    # The Dex3: these suites' thresholds were set with it.
    ENVIRONMENT "G1_HAND_MODEL=dex3" COST 100)

  # The safety controller's emergency handover through the real chain, its detector tightened
  # so it fires as the policy blends in.
  add_launch_test(test/test_emergency_freeze.launch.py TARGET test_emergency_freeze TIMEOUT 240)
  set_tests_properties(test_emergency_freeze PROPERTIES
    RESOURCE_LOCK mujoco_sim LABELS simulator
    # The Dex3: these suites' thresholds were set with it.
    ENVIRONMENT "G1_HAND_MODEL=dex3" COST 60)

  # canopy's acceptance run: explores the apartment and scores rooms, coverage and objects against
  # its ground truth. Tens of minutes; the timeouts sit above the test's own worst case (about
  # 3830 s, and 5330 s from no map) so it can fail with a message rather than be killed.
  add_launch_test(test/test_explore_apartment.launch.py
    TARGET test_explore_apartment TIMEOUT 4200)
  set_tests_properties(test_explore_apartment PROPERTIES
    LABELS simulator
    # The Dex3: these suites' thresholds were set with it.
    ENVIRONMENT "G1_HAND_MODEL=dex3" RESOURCE_LOCK mujoco_sim COST 3000)
  # The same run from no map at all: slam_toolbox builds it while the robot explores.
  add_launch_test(test/test_explore_apartment.launch.py
    TARGET test_explore_apartment_mapping TIMEOUT 6000)
  set_tests_properties(test_explore_apartment_mapping PROPERTIES
    LABELS simulator RESOURCE_LOCK mujoco_sim COST 5000
    # The Dex3: these suites' thresholds were set with it.
    ENVIRONMENT "G1_EXPLORE_TEST_MAPPING=1;G1_HAND_MODEL=dex3")

  # A table moved between two runs keeps the id the first run saved; two runs of about ten
  # minutes each.
  add_launch_test(test/test_world_changes.launch.py TARGET test_world_changes TIMEOUT 2400)
  set_tests_properties(test_world_changes PROPERTIES
    LABELS simulator RESOURCE_LOCK mujoco_sim COST 1200
    # The Dex3, as the other simulator suites run it.
    ENVIRONMENT "G1_HAND_MODEL=dex3")

  # DDS drain gap between simulator suites.
  add_test(NAME sim_settle_gap COMMAND ${CMAKE_COMMAND} -E sleep 5)
  set_tests_properties(sim_settle_gap PROPERTIES
    RESOURCE_LOCK mujoco_sim LABELS simulator
    # The Dex3: these suites' thresholds were set with it.
    ENVIRONMENT "G1_HAND_MODEL=dex3" COST 50)

  # The world generator runs on the host, but is linted with the rest.
  list(APPEND G1_PYTHON_DIRS tools)
  g1_add_lint_tests()
endif()

ament_package()
