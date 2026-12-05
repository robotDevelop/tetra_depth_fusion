################################################################################
# Set minimum required version of cmake, project name and compile options
################################################################################
cmake_minimum_required(VERSION 3.5)
project(tetra_navigation2)

################################################################################
# Find ament packages and libraries for ament and system dependencies
################################################################################
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(depth_obstacle_filter src/depth_obstacle_filter.cpp)
target_compile_features(depth_obstacle_filter PUBLIC cxx_std_17)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(depth_obstacle_filter PRIVATE -O2 -Wall -Wextra)
endif()
target_include_directories(depth_obstacle_filter PRIVATE include)
target_link_libraries(depth_obstacle_filter Eigen3::Eigen)
ament_target_dependencies(depth_obstacle_filter rclcpp sensor_msgs geometry_msgs tf2_ros)
install(TARGETS depth_obstacle_filter DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/experiment_logger scripts/experiment_report
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_ground_plane test/test_ground_plane.cpp)
  target_include_directories(test_ground_plane PRIVATE include)
  target_link_libraries(test_ground_plane Eigen3::Eigen)
  ament_add_pytest_test(test_controller_profiles test/test_controller_profiles.py)
  ament_add_pytest_test(test_experiment_metrics test/test_experiment_metrics.py)
endif()

################################################################################
# Install
################################################################################
install(
  DIRECTORY launch maps params rviz behavior_trees report
  DESTINATION share/${PROJECT_NAME}
)
install(FILES README.md EXPERIMENTS.md DESTINATION share/${PROJECT_NAME})

################################################################################
# Macro for ament package
################################################################################
ament_package()
