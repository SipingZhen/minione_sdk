if(NOT TARGET minione_onnx)
    message(FATAL_ERROR "MuJoCo requires MINIONE_BUILD_ONNX=ON")
endif()

find_package(mujoco 3.4 CONFIG REQUIRED)
find_package(glfw3 3.3 CONFIG REQUIRED)

add_executable(minione_mujoco main.cpp simulation.cpp viewer.cpp)
target_link_libraries(minione_mujoco PRIVATE minione_onnx minione_sim_limits mujoco::mujoco glfw)
get_filename_component(MINIONE_ASSET_ROOT "${HIGHTORQUE_SOURCE_DIR}" ABSOLUTE)
target_compile_definitions(minione_mujoco PRIVATE
    MINIONE_ASSET_ROOT="${MINIONE_ASSET_ROOT}" MINIONE_SDK_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/..")
