cmake_minimum_required(VERSION 3.8)
project(robo-vasco)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(gazebo_ros REQUIRED)

find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(control_toolbox REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nlohmann_json REQUIRED)

add_executable(planner_node src/planner_node.cpp)
ament_target_dependencies(planner_node rclcpp std_msgs std_srvs)
target_link_libraries(planner_node nlohmann_json::nlohmann_json)

add_executable(navegation_bridge src/navegation_bridge.cpp)
ament_target_dependencies(navegation_bridge rclcpp rclcpp_action geometry_msgs nav2_msgs std_msgs)
target_link_libraries(navegation_bridge nlohmann_json::nlohmann_json)

add_executable(obstacle_handler src/obstacle_handler.cpp)
ament_target_dependencies(obstacle_handler rclcpp geometry_msgs sensor_msgs std_msgs)

install(
  TARGETS planner_node navegation_bridge obstacle_handler
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch urdf config meshes
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()