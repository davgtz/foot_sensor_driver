cmake_minimum_required(VERSION 3.8)
project(foot_sensor_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/FootSensorData.msg"
  DEPENDENCIES std_msgs
)

add_executable(foot_sensor_driver_node src/foot_sensor_driver.cpp)
ament_target_dependencies(foot_sensor_driver_node diagnostic_msgs rclcpp std_msgs)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(foot_sensor_driver_node "${cpp_typesupport_target}")
target_compile_features(foot_sensor_driver_node PUBLIC cxx_std_17)

set_target_properties(foot_sensor_driver_node PROPERTIES OUTPUT_NAME foot_sensor_driver)

install(TARGETS foot_sensor_driver_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_export_dependencies(rosidl_default_runtime)
ament_package()
