cmake_minimum_required(VERSION 3.16)
project(minione_sdk VERSION 0.1.0 LANGUAGES CXX)

set(HIGHTORQUE_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/.." CACHE PATH "HighTorque SDK source directory")
if(NOT TARGET hightorque_robot)
    set(HIGHTORQUE_BUILD_DEMO OFF CACHE BOOL "Build the upstream examples")
    add_subdirectory("${HIGHTORQUE_SOURCE_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/hightorque" EXCLUDE_FROM_ALL)
endif()

add_library(minione_control STATIC src/parallel_ankle.cpp src/config.cpp src/control.cpp src/policy.cpp src/stages.cpp src/recorder.cpp)
set_target_properties(minione_control PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(minione_control PUBLIC cxx_std_17)
target_include_directories(minione_control
    PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include"
    PRIVATE "${HIGHTORQUE_SOURCE_DIR}/include")
find_package(Threads REQUIRED)
target_link_libraries(minione_control PRIVATE yaml-cpp Threads::Threads)

add_library(minione_robot STATIC src/robot.cpp)
target_link_libraries(minione_robot PUBLIC minione_control PRIVATE hightorque_robot)

option(MINIONE_BUILD_GAZEBO "Build the Minione Gazebo Harmonic system" OFF)
option(MINIONE_BUILD_MUJOCO "Build the standalone Minione MuJoCo simulator" OFF)
option(MINIONE_BUILD_ONNX "Build the ONNX Runtime inference adapter" OFF)
find_package(ament_cmake QUIET)
option(MINIONE_BUILD_ROS2 "Build the ROS 2 node and install the RViz launch" ${ament_cmake_FOUND})
if(MINIONE_BUILD_GAZEBO OR (MINIONE_BUILD_ROS2 AND MINIONE_BUILD_ONNX))
    add_library(minione_joystick STATIC deploy/joystick.cpp)
    set_target_properties(minione_joystick PROPERTIES POSITION_INDEPENDENT_CODE ON)
    target_compile_features(minione_joystick PUBLIC cxx_std_17)
    target_include_directories(minione_joystick PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/deploy" "${CMAKE_CURRENT_SOURCE_DIR}/include")
endif()
if(MINIONE_BUILD_ONNX)
    # Some upstream binary archives ship CMake targets for lib64/ and
    # include/onnxruntime/ but put their files in lib/ and include/.
    set(MINIONE_ONNXRUNTIME_ROOT "$ENV{MINIONE_ONNXRUNTIME_ROOT}" CACHE PATH
        "Optional extracted ONNX Runtime C++ archive for the target architecture")
    if(MINIONE_ONNXRUNTIME_ROOT)
        unset(MINIONE_ORT_INCLUDE CACHE)
        unset(MINIONE_ORT_LIBRARY CACHE)
        find_path(MINIONE_ORT_INCLUDE onnxruntime_cxx_api.h PATHS "${MINIONE_ONNXRUNTIME_ROOT}"
            PATH_SUFFIXES include include/onnxruntime NO_DEFAULT_PATH)
        find_library(MINIONE_ORT_LIBRARY onnxruntime PATHS "${MINIONE_ONNXRUNTIME_ROOT}"
            PATH_SUFFIXES lib lib64 NO_DEFAULT_PATH)
        if(NOT MINIONE_ORT_INCLUDE OR NOT MINIONE_ORT_LIBRARY)
            message(FATAL_ERROR "Missing ONNX Runtime headers or library in ${MINIONE_ONNXRUNTIME_ROOT}")
        endif()
        add_library(onnxruntime::onnxruntime UNKNOWN IMPORTED)
        set_target_properties(onnxruntime::onnxruntime PROPERTIES
            IMPORTED_LOCATION "${MINIONE_ORT_LIBRARY}"
            INTERFACE_INCLUDE_DIRECTORIES "${MINIONE_ORT_INCLUDE}")
    else()
        find_package(onnxruntime CONFIG REQUIRED)
    endif()
    add_library(minione_onnx STATIC src/onnx_policy.cpp)
    set_target_properties(minione_onnx PROPERTIES POSITION_INDEPENDENT_CODE ON)
    target_link_libraries(minione_onnx PUBLIC minione_control PRIVATE onnxruntime::onnxruntime)
    add_executable(minione_replay src/replay.cpp)
    target_link_libraries(minione_replay PRIVATE minione_onnx)
    target_include_directories(minione_replay PRIVATE "${HIGHTORQUE_SOURCE_DIR}/include")
    set_target_properties(minione_replay PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)
    if(MINIONE_BUILD_ROS2)
        install(TARGETS minione_replay DESTINATION lib/${PROJECT_NAME})
    endif()
endif()

if(MINIONE_BUILD_GAZEBO OR MINIONE_BUILD_MUJOCO OR (MINIONE_BUILD_ROS2 AND MINIONE_BUILD_ONNX))
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    set(MINIONE_MODEL_ASSETS "${HIGHTORQUE_SOURCE_DIR}/assets/robot/Minione")
    set(MINIONE_SIMULATION_LIMITS "${CMAKE_CURRENT_BINARY_DIR}/simulation_limits.json")
    add_custom_command(OUTPUT "${MINIONE_SIMULATION_LIMITS}"
        COMMAND "${Python3_EXECUTABLE}" "${MINIONE_MODEL_ASSETS}/minione.py" --joint-limits
            --output "${MINIONE_SIMULATION_LIMITS}"
        DEPENDS "${MINIONE_MODEL_ASSETS}/minione.py" "${MINIONE_MODEL_ASSETS}/urdf/Minione_21dof.urdf"
        VERBATIM)
    add_custom_target(minione_sim_limits_data DEPENDS "${MINIONE_SIMULATION_LIMITS}")

    add_library(minione_sim_limits STATIC src/simulation_limits.cpp)
    set_target_properties(minione_sim_limits PROPERTIES POSITION_INDEPENDENT_CODE ON)
    target_link_libraries(minione_sim_limits PUBLIC minione_control PRIVATE yaml-cpp)
    target_compile_definitions(minione_sim_limits PRIVATE MINIONE_SIMULATION_LIMITS="${MINIONE_SIMULATION_LIMITS}")
    add_dependencies(minione_sim_limits minione_sim_limits_data)
endif()

if(MINIONE_BUILD_GAZEBO)
    add_subdirectory(sim)
endif()
if(MINIONE_BUILD_MUJOCO)
    add_subdirectory(mujoco)
endif()

add_executable(minione_ankle_test EXCLUDE_FROM_ALL tests/parallel_ankle.cpp)
target_link_libraries(minione_ankle_test PRIVATE minione_control)
add_executable(minione_canport_recv_test EXCLUDE_FROM_ALL tests/test_canport_recv.cpp)
target_link_libraries(minione_canport_recv_test PRIVATE hightorque_robot)

add_executable(minione_zero src/zero.cpp)
target_link_libraries(minione_zero PRIVATE minione_robot hightorque_robot)
add_executable(minione_state src/state.cpp)
target_link_libraries(minione_state PRIVATE minione_robot)
if(HIGHTORQUE_BUILD_DEMO)
    add_executable(example_policy ../example/cpp/example_policy.cpp)
    target_link_libraries(example_policy PRIVATE minione_robot)
endif()

if(MINIONE_BUILD_ROS2)
    find_package(ament_cmake REQUIRED)
    find_package(control_msgs REQUIRED)
    find_package(rclcpp REQUIRED)
    find_package(rcl_interfaces REQUIRED)
    find_package(sensor_msgs REQUIRED)
    find_package(std_srvs REQUIRED)
    find_package(std_msgs REQUIRED)
    find_package(tf2 REQUIRED)
    find_package(tf2_ros REQUIRED)
    find_package(geometry_msgs REQUIRED)

    add_executable(minione_node src/ros_node.cpp)
    target_link_libraries(minione_node minione_robot)
    ament_target_dependencies(minione_node control_msgs rclcpp sensor_msgs std_srvs)
    if(TARGET minione_onnx)
        target_sources(minione_node PRIVATE deploy/ros_policy.cpp)
        target_include_directories(minione_node PRIVATE deploy)
        target_compile_definitions(minione_node PRIVATE MINIONE_ROS_POLICY)
        target_link_libraries(minione_node minione_onnx minione_joystick minione_sim_limits)
        find_package(ament_index_cpp REQUIRED)
        ament_target_dependencies(minione_node geometry_msgs std_msgs ament_index_cpp)
        install(FILES "${MINIONE_SIMULATION_LIMITS}" DESTINATION share/${PROJECT_NAME}/config)
        # Keep the configured ONNX Runtime discoverable from the installed ROS node.
        set_target_properties(minione_node PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)
    endif()
    add_executable(yesense_imu_node deploy/imu/yesense_imu_node.cpp deploy/imu/yesense_protocol.cpp)
    target_compile_features(yesense_imu_node PRIVATE cxx_std_17)
    target_link_libraries(yesense_imu_node serial)
    ament_target_dependencies(yesense_imu_node rclcpp rcl_interfaces sensor_msgs geometry_msgs tf2)
    add_executable(imu_orientation_tf deploy/imu/imu_orientation_tf.cpp)
    target_compile_features(imu_orientation_tf PRIVATE cxx_std_17)
    ament_target_dependencies(imu_orientation_tf rclcpp sensor_msgs geometry_msgs tf2 tf2_ros)
    install(TARGETS minione_node minione_state minione_zero yesense_imu_node imu_orientation_tf
        DESTINATION lib/${PROJECT_NAME})
    install(PROGRAMS scripts/recalibrate_zero.sh DESTINATION lib/${PROJECT_NAME})

    set(MINIONE_MODEL_DIR "${HIGHTORQUE_SOURCE_DIR}/assets/robot/Minione")
    install(FILES "${MINIONE_MODEL_DIR}/urdf/Minione_21dof.urdf"
        DESTINATION share/${PROJECT_NAME}/urdf)
    install(DIRECTORY "${MINIONE_MODEL_DIR}/meshes" launch rviz config policy
        DESTINATION share/${PROJECT_NAME})
    ament_package()
endif()
