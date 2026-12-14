find_package(gz-sim8 CONFIG REQUIRED)
find_package(gz-plugin2 CONFIG REQUIRED COMPONENTS register)
find_package(gz-transport13 CONFIG REQUIRED)
find_package(gz-msgs10 CONFIG REQUIRED)
find_package(gz-gui8 CONFIG REQUIRED)

add_library(minione_gazebo SHARED gazebo_system.cpp)
target_link_libraries(minione_gazebo PRIVATE minione_sim_limits minione_joystick
    gz-sim8::gz-sim8 gz-plugin2::gz-plugin2-register
    gz-transport13::gz-transport13 gz-msgs10::gz-msgs10)
if(TARGET minione_onnx)
    target_link_libraries(minione_gazebo PRIVATE minione_onnx)
    target_compile_definitions(minione_gazebo PRIVATE MINIONE_GAZEBO_ONNX)
endif()

add_library(MinioneShortcuts SHARED minione_shortcuts.cpp minione_shortcuts.qrc)
set_target_properties(MinioneShortcuts PROPERTIES AUTOMOC ON AUTORCC ON)
target_compile_features(MinioneShortcuts PRIVATE cxx_std_17)
target_link_libraries(MinioneShortcuts PRIVATE gz-gui8::gz-gui8 gz-plugin2::gz-plugin2-register
    gz-transport13::gz-transport13 gz-msgs10::gz-msgs10)

add_executable(minione_sim_cmd sim_command.cpp)
target_compile_features(minione_sim_cmd PRIVATE cxx_std_17)
target_link_libraries(minione_sim_cmd PRIVATE gz-transport13::gz-transport13 gz-msgs10::gz-msgs10)
