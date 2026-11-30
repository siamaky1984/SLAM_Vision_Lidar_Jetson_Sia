# MIT License – see LICENSE in repo root
cmake_minimum_required(VERSION 3.8)
project(gtsam_fusion)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(GTSAM REQUIRED)

include_directories(include)

add_executable(gtsam_fusion_node
  src/gtsam_fusion_node.cpp
  src/pose_graph_backend.cpp
  src/occupancy_mapper.cpp
  src/scan_matcher.cpp
)

ament_target_dependencies(gtsam_fusion_node
  rclcpp
  nav_msgs
  sensor_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

target_include_directories(gtsam_fusion_node PRIVATE ${EIGEN3_INCLUDE_DIR})
target_link_libraries(gtsam_fusion_node gtsam)

install(TARGETS gtsam_fusion_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
