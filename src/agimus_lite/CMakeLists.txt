cmake_minimum_required(VERSION 3.16)
project(agimus_lite LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(generate_parameter_library REQUIRED)

generate_parameter_module(goal_publisher_parameters agimus_lite/tasks/goal_publisher_parameters.yaml)
generate_parameter_module(disable_franka_collisions_parameters agimus_lite/bringup/disable_franka_collisions_parameters.yaml)
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS
  scripts/agimus_controller_node scripts/simple_trajectory_publisher
  scripts/visual_target scripts/trajectory_display scripts/pd_plus_controller scripts/robot_models scripts/disable_franka_collisions scripts/pick_and_place
  scripts/goal_publisher scripts/obstacle_pose_publisher
  scripts/happypose_to_tf scripts/happypose_simulation scripts/apriltag_pose
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config models visualization DESTINATION share/${PROJECT_NAME})
ament_package()
