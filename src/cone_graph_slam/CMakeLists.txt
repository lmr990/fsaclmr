cmake_minimum_required(VERSION 3.8)
project(cone_graph_slam)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(driverless_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

# g2o (stage 2): installed from offline source tarball to /home/lmr/extern/g2o_install
find_package(g2o REQUIRED PATHS /home/lmr/extern/g2o_install/lib/cmake/g2o NO_DEFAULT_PATH)

include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
)

add_executable(${PROJECT_NAME}_node
  src/node_cone_graph_slam.cpp
)

ament_target_dependencies(${PROJECT_NAME}_node
  rclcpp
  driverless_msgs
  nav_msgs
  geometry_msgs
  std_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

# g2o libraries: core optimizer + SE2/slam2d types + eigen solver + stuff utilities
target_link_libraries(${PROJECT_NAME}_node
  g2o::core
  g2o::stuff
  g2o::types_slam2d
  g2o::solver_eigen
)

# Ensure runtime can find g2o shared libs installed outside the ROS workspace
set_target_properties(${PROJECT_NAME}_node PROPERTIES
  BUILD_RPATH "/home/lmr/extern/g2o_install/lib"
  INSTALL_RPATH "/home/lmr/extern/g2o_install/lib"
)

install(TARGETS ${PROJECT_NAME}_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
