cmake_minimum_required(VERSION 3.8)
project(mani_gz_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(trajectory_msgs REQUIRED)

add_executable(move_joint src/move_joint.cpp)
add_executable(move_platform src/move_platform.cpp)

ament_target_dependencies(move_joint
  rclcpp
  trajectory_msgs
)

ament_target_dependencies(move_platform
  rclcpp
  trajectory_msgs
)


install(
  TARGETS move_joint move_platform
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch config world description
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
