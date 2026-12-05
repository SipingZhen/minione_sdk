cmake_minimum_required(VERSION 3.8)
project(hightorque_imu_ros2)

find_package(ament_cmake REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)

# Link the serial library bundled with the SDK into the IMU executable.
set(BUILD_SHARED_LIBS OFF)
add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../../../../lib/serial" serial EXCLUDE_FROM_ALL)

add_executable(yesense_imu_node src/yesense_imu_node.cpp src/yesense_protocol.cpp)
target_compile_features(yesense_imu_node PRIVATE cxx_std_17)
ament_target_dependencies(yesense_imu_node rcl_interfaces rclcpp sensor_msgs tf2)
target_link_libraries(yesense_imu_node serial)

install(TARGETS yesense_imu_node DESTINATION lib/${PROJECT_NAME})
ament_package()
