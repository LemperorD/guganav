cmake_minimum_required(VERSION 3.5)
project(groundgrid)

if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(guga_common REQUIRED)

add_library(groundgrid_lib SHARED
  src/rolling_grid_map.cpp
  src/ground_segmentation.cpp
  src/obstacle_grid_filter.cpp
  src/groundgrid_node.cpp
)

target_include_directories(groundgrid_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(groundgrid_lib Eigen3::Eigen)

ament_target_dependencies(
  groundgrid_lib
  rclcpp
  rclcpp_components
  sensor_msgs
  std_msgs
  nav_msgs
  geometry_msgs
  visualization_msgs
  tf2
  tf2_ros
  pcl_ros
  pcl_conversions
  guga_common
)

rclcpp_components_register_node(groundgrid_lib
  PLUGIN "groundgrid::GroundGridNode"
  EXECUTABLE groundgrid_exe
)

install(TARGETS groundgrid_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_rolling_grid_map test/test_rolling_grid_map.cpp)
  target_link_libraries(test_rolling_grid_map groundgrid_lib)

  ament_add_gtest(test_ground_segmentation test/test_ground_segmentation.cpp)
  target_link_libraries(test_ground_segmentation groundgrid_lib)

  ament_add_gtest(test_obstacle_grid_filter test/test_obstacle_grid_filter.cpp)
  target_link_libraries(test_obstacle_grid_filter groundgrid_lib)

  ament_add_gtest(test_groundgrid_node test/test_groundgrid_node.cpp)
  target_link_libraries(test_groundgrid_node groundgrid_lib)
endif()

ament_export_include_directories(include)
ament_export_dependencies(rclcpp_components Eigen3 guga_common)
ament_export_libraries(groundgrid_lib)

ament_package()
