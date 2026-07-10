cmake_minimum_required(VERSION 3.8)
project(team_solution)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# Install Python package (the team_solution/ directory with __init__.py)
ament_python_install_package(${PROJECT_NAME})

# Install all Python node scripts as executable programs
install(PROGRAMS
  team_solution/robot_controller.py
  team_solution/coordination_node.py
  team_solution/map_merger_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
