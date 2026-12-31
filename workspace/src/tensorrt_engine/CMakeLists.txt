cmake_minimum_required(VERSION 3.22)
project(tensorrt_engine LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
# Without CUDA and TensorRT only the headers that need neither are usable, and packages that find
# this one see tensorrt_engine_WITH_CUDA off. TensorRT ships no CMake package: its libraries
# come from NVIDIA's apt repository.
find_package(CUDAToolkit QUIET)
find_library(NVINFER_LIBRARY nvinfer)
find_library(NVONNXPARSER_LIBRARY nvonnxparser)
if(CUDAToolkit_FOUND AND NVINFER_LIBRARY AND NVONNXPARSER_LIBRARY)
  set(TENSORRT_ENGINE_WITH_CUDA ON)
else()
  set(TENSORRT_ENGINE_WITH_CUDA OFF)
  message(WARNING "tensorrt_engine: CUDA or TensorRT not found, installing the plain headers only")
endif()

add_library(tensorrt_engine_plain INTERFACE)
target_compile_features(tensorrt_engine_plain INTERFACE cxx_std_20)
target_include_directories(tensorrt_engine_plain INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
# served_model.hpp, for the nodes.
add_library(tensorrt_engine_node INTERFACE)
target_link_libraries(tensorrt_engine_node INTERFACE
  tensorrt_engine_plain
  ${rcl_interfaces_TARGETS}
  rclcpp::rclcpp
)
set(targets tensorrt_engine_plain tensorrt_engine_node)

if(TENSORRT_ENGINE_WITH_CUDA)
  add_library(tensorrt_engine SHARED src/cuda.cpp src/engine.cpp)
  target_link_libraries(tensorrt_engine
    PUBLIC tensorrt_engine_plain CUDA::cudart ${NVINFER_LIBRARY}
    PRIVATE ${NVONNXPARSER_LIBRARY}
  )
  target_compile_options(tensorrt_engine PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
  list(APPEND targets tensorrt_engine)
endif()

install(TARGETS ${targets}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_lazy_model test/test_lazy_model.cpp)
  target_link_libraries(test_lazy_model tensorrt_engine_plain)
  ament_add_gtest(test_served_model test/test_served_model.cpp)
  target_link_libraries(test_served_model tensorrt_engine_node)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rcl_interfaces rclcpp)
ament_package(CONFIG_EXTRAS cmake/tensorrt_engine-extras.cmake.in)
