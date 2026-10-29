cmake_minimum_required(VERSION 3.8)
project(episode_description)

find_package(ament_cmake REQUIRED)
install(DIRECTORY urdf rviz launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(model_contract test/test_model_contract.py TIMEOUT 30)
endif()

ament_package()
