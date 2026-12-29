cmake_minimum_required(VERSION 3.22)
project(graspgenx_inference LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(graspgenx_inference_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tensorrt_engine REQUIRED)
find_package(tf2_eigen REQUIRED)
# NVIDIA's C++ runtime for the model, built from GraspGenX's cpp_runtime in the image. Without it,
# or without CUDA and TensorRT, the package installs its parameters and no node.
find_path(GRASPGENX_RUNTIME_INCLUDE_DIR graspgenx/runtime.h)
find_library(GRASPGENX_RUNTIME_LIBRARY graspgenx_runtime)

if(tensorrt_engine_WITH_CUDA AND GRASPGENX_RUNTIME_INCLUDE_DIR AND GRASPGENX_RUNTIME_LIBRARY)
  add_library(graspgenx_inference_core SHARED src/grasp_planner.cpp)
  target_include_directories(graspgenx_inference_core
    PUBLIC
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
      $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
    PRIVATE ${GRASPGENX_RUNTIME_INCLUDE_DIR}
  )
  target_link_libraries(graspgenx_inference_core
    PUBLIC Eigen3::Eigen
    PRIVATE ${GRASPGENX_RUNTIME_LIBRARY} tensorrt_engine::tensorrt_engine
  )

  # A plugin loaded by the component container or the generated executable: nothing links it.
  add_library(graspgenx_component SHARED src/graspgenx_node.cpp)
  target_link_libraries(graspgenx_component PRIVATE
    graspgenx_inference_core
    rclcpp::rclcpp
    rclcpp_components::component
    tensorrt_engine::tensorrt_engine_plain
    tf2_eigen::tf2_eigen
    ${graspgenx_inference_msgs_TARGETS}
    ${rcl_interfaces_TARGETS}
    ${sensor_msgs_TARGETS}
  )
  rclcpp_components_register_node(graspgenx_component
    PLUGIN "graspgenx_inference::GraspGenXNode"
    EXECUTABLE graspgenx_node
  )
  foreach(target graspgenx_inference_core graspgenx_component)
    target_compile_features(${target} PUBLIC cxx_std_20)
    target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
  endforeach()
  install(TARGETS graspgenx_inference_core graspgenx_component
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
  )
  install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

  if(BUILD_TESTING)
    # Needs a GPU and the exported model: built for manual runs, never registered with ctest.
    add_executable(check_grasp_planner test/check_grasp_planner.cpp)
    target_link_libraries(check_grasp_planner PRIVATE graspgenx_inference_core)
    target_compile_options(check_grasp_planner PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
  endif()
else()
  message(WARNING "graspgenx_inference: no GraspGenX runtime, CUDA or TensorRT, building no node")
endif()

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
# The export runs in a venv with torch beside a GraspGenX checkout, not in this image.
install(FILES scripts/export_graspgenx.py DESTINATION share/${PROJECT_NAME}/scripts)

ament_package()
