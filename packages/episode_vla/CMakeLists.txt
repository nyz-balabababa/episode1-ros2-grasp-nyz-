cmake_minimum_required(VERSION 3.16)
project(episode_vla)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(episode_interfaces REQUIRED)
find_package(Boost REQUIRED)
find_package(PNG REQUIRED)
find_package(OpenGL REQUIRED COMPONENTS EGL)
find_package(Threads REQUIRED)

set(MUJOCO_ROOT "" CACHE PATH "MuJoCo 3.3.7 installation or Python wheel directory")
file(GLOB wheel_roots LIST_DIRECTORIES true
  "$ENV{VIRTUAL_ENV}/lib/python*/site-packages/mujoco"
  "${CMAKE_CURRENT_SOURCE_DIR}/../../../../.venv-vla/lib/python*/site-packages/mujoco")
find_path(MUJOCO_INCLUDE_DIR mujoco/mujoco.h HINTS "${MUJOCO_ROOT}" ${wheel_roots}
  PATH_SUFFIXES include)
find_library(MUJOCO_LIBRARY NAMES mujoco libmujoco.so.3.3.7
  HINTS "${MUJOCO_ROOT}" ${wheel_roots} PATH_SUFFIXES lib)
if(NOT MUJOCO_INCLUDE_DIR OR NOT MUJOCO_LIBRARY)
  message(FATAL_ERROR "Set -DMUJOCO_ROOT to MuJoCo 3.3.7 or to the installed mujoco wheel directory")
endif()
get_filename_component(mujoco_library_dir "${MUJOCO_LIBRARY}" DIRECTORY)

#把这三个 C++ 文件编译并链接成一个可执行程序，名字叫 vla_simulation
add_executable(vla_simulation src/ros_node.cpp src/simulation.cpp src/policy_controller.cpp)

target_compile_features(vla_simulation PRIVATE cxx_std_17)
target_include_directories(vla_simulation PRIVATE "${MUJOCO_INCLUDE_DIR}"
  "${CMAKE_CURRENT_SOURCE_DIR}/../episode_driver/third_party" ${Boost_INCLUDE_DIRS})
target_link_libraries(vla_simulation "${MUJOCO_LIBRARY}" OpenGL::EGL PNG::PNG Threads::Threads)
ament_target_dependencies(vla_simulation rclcpp sensor_msgs std_msgs std_srvs episode_interfaces)
set_target_properties(vla_simulation PROPERTIES INSTALL_RPATH "${mujoco_library_dir}")


# Explicit experiment binary; never launched by the regular policy node.
add_executable(vla_failure_rollout src/failure_rollout.cpp src/simulation.cpp src/policy_controller.cpp)
target_compile_features(vla_failure_rollout PRIVATE cxx_std_17)
target_include_directories(vla_failure_rollout PRIVATE "${MUJOCO_INCLUDE_DIR}"
  "${CMAKE_CURRENT_SOURCE_DIR}/../episode_driver/third_party" ${Boost_INCLUDE_DIRS})
target_link_libraries(vla_failure_rollout "${MUJOCO_LIBRARY}" OpenGL::EGL PNG::PNG Threads::Threads)
set_target_properties(vla_failure_rollout PROPERTIES INSTALL_RPATH "${mujoco_library_dir}")

install(TARGETS vla_simulation vla_failure_rollout DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
ament_package()
