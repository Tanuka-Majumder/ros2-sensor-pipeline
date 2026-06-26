cmake_minimum_required(VERSION 3.8)
project(multi_sensor_pipeline)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(multi_sensor_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)

include_directories(include)

add_library(pipeline_processing src/processing_utils.cpp)
ament_target_dependencies(pipeline_processing sensor_msgs)

add_executable(sensor_preprocessor_node src/sensor_preprocessor_node.cpp)
target_link_libraries(sensor_preprocessor_node pipeline_processing)
ament_target_dependencies(sensor_preprocessor_node
  multi_sensor_interfaces
  rclcpp
  sensor_msgs
)

add_executable(sensor_lifecycle_monitor_node src/sensor_lifecycle_monitor_node.cpp)
ament_target_dependencies(sensor_lifecycle_monitor_node
  lifecycle_msgs
  multi_sensor_interfaces
  rclcpp
  rclcpp_lifecycle
)

install(TARGETS
  pipeline_processing
  sensor_preprocessor_node
  sensor_lifecycle_monitor_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  multi_sensor_pipeline/sensor_synchronizer_node.py
  multi_sensor_pipeline/synthetic_sensor_publisher.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_processing_utils test/test_processing_utils.cpp)
  target_link_libraries(test_processing_utils pipeline_processing)
  ament_target_dependencies(test_processing_utils sensor_msgs)

  ament_add_pytest_test(test_synchronizer test/test_synchronizer.py)
endif()

ament_package()
