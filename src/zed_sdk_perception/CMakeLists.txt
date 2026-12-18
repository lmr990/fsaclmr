cmake_minimum_required(VERSION 3.8)
project(zed_sdk_perception)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ---- find ROS 2 packages ----
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(driverless_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

# ---- ZED SDK ----
# ZED SDK installs to /usr/local/zed with a CMake package config.
find_package(ZED QUIET)
if(NOT ZED_FOUND)
  # Fallback: locate manually if the CMake config is not on the path.
  set(ZED_ROOT "/usr/local/zed")
  set(ZED_LIBS "${ZED_ROOT}/lib/libsl_zed.so;${ZED_ROOT}/lib/libsl_ai.so")
  set(ZED_INCLUDE_DIRS "${ZED_ROOT}/include")
  message(STATUS "ZED: manual fallback, root=${ZED_ROOT}")
else()
  message(STATUS "ZED: found via CMake package")
endif()

# ---- CUDA / TensorRT ----
# Required for YOLO TensorRT inference. TensorRT ships NvInfer.h under
# /usr/include or /usr/lib/<arch-linux-gnu>. CUDA provides cuda_runtime.
find_package(CUDAToolkit QUIET)
find_path(TENSORRT_INCLUDE_DIR NvInfer.h)
find_library(TENSORRT_LIBRARY nvinfer)

if(NOT TENSORRT_INCLUDE_DIR OR NOT TENSORRT_LIBRARY)
  message(WARNING
    "TensorRT not found. The zed_sdk_perception node will be built WITHOUT "
    "YOLO inference (ZED camera + 3D fusion only). Install TensorRT and "
    "rebuild to enable the neural-network stage.")
endif()

# ---- build node ----
add_executable(zed_sdk_perception_node
  src/zed_sdk_perception_node.cpp
  src/yolo_tensorrt.cpp
)

target_include_directories(zed_sdk_perception_node PRIVATE
  ${ZED_INCLUDE_DIRS}
  ${TENSORRT_INCLUDE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(zed_sdk_perception_node
  ${ZED_LIBS}
  ${TENSORRT_LIBRARY}
  ${OpenCV_LIBS}
)

ament_target_dependencies(zed_sdk_perception_node
  rclcpp
  sensor_msgs
  geometry_msgs
  std_msgs
  nav_msgs
  driverless_msgs
  cv_bridge
)

install(TARGETS zed_sdk_perception_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
