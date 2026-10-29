cmake_minimum_required(VERSION 3.8)
project(episode_driver)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(state_publisher src/state_publisher.cpp)
target_compile_features(state_publisher PRIVATE cxx_std_17)
target_compile_options(state_publisher PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(state_publisher PRIVATE include third_party)
ament_target_dependencies(state_publisher rclcpp rcl_interfaces sensor_msgs)

add_executable(joint_state_mapper src/joint_state_mapper.cpp)
target_compile_features(joint_state_mapper PRIVATE cxx_std_17)
target_compile_options(joint_state_mapper PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(joint_state_mapper PRIVATE include)
ament_target_dependencies(joint_state_mapper rclcpp rcl_interfaces sensor_msgs)

install(TARGETS state_publisher joint_state_mapper DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_state_conversion test/test_state_conversion.cpp)
  target_compile_features(test_state_conversion PRIVATE cxx_std_17)
  target_include_directories(test_state_conversion PRIVATE include third_party)
  ament_add_gtest(test_joint_mapping test/test_joint_mapping.cpp)
  target_compile_features(test_joint_mapping PRIVATE cxx_std_17)
  target_include_directories(test_joint_mapping PRIVATE include)
endif()

ament_package()
