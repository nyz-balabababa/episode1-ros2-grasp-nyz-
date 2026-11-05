cmake_minimum_required(VERSION 3.8)
project(episode_vision)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs videoio)

add_executable(offline_image_publisher src/offline_image_publisher.cpp)
target_compile_features(offline_image_publisher PRIVATE cxx_std_17)
target_compile_options(offline_image_publisher PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(offline_image_publisher PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(offline_image_publisher ${OpenCV_LIBS})
ament_target_dependencies(offline_image_publisher rclcpp rcl_interfaces sensor_msgs std_msgs cv_bridge)

install(TARGETS offline_image_publisher DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/make_offline_samples.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(offline_input test/test_offline_input.py TIMEOUT 90)
endif()

ament_package()
