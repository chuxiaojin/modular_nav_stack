cmake_minimum_required(VERSION 3.16)

project(HybridAStar LANGUAGES CXX)

add_library(hybrid_astar
    src/collision_checker.cpp
    src/cost_function.cpp
    src/grid_map.cpp
    src/heuristic.cpp
    src/motion_model.cpp
    src/path_reconstruction.cpp
    src/planner.cpp
    src/planner_config.cpp
    src/state_discretizer.cpp
    src/vehicle_model.cpp
)
target_include_directories(hybrid_astar PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(hybrid_astar PUBLIC cxx_std_17)

add_executable(basic_demo examples/basic_demo.cpp)
target_link_libraries(basic_demo PRIVATE hybrid_astar)

include(CTest)
if(BUILD_TESTING)
    function(add_hybrid_astar_test name source)
        add_executable(test_${name} ${source})
        target_link_libraries(test_${name} PRIVATE hybrid_astar)
        add_test(NAME ${name} COMMAND test_${name})
    endfunction()

    add_hybrid_astar_test(types_config tests/test_types_config.cpp)
    add_hybrid_astar_test(grid_map tests/test_grid_map.cpp)
    add_hybrid_astar_test(motion_model tests/test_motion_model.cpp)
    add_hybrid_astar_test(collision_checker tests/test_collision_checker.cpp)
    add_hybrid_astar_test(state_cost tests/test_state_cost.cpp)
    add_hybrid_astar_test(heuristic tests/test_heuristic.cpp)
    add_hybrid_astar_test(planner tests/test_planner.cpp)
    add_hybrid_astar_test(scenarios tests/test_scenarios.cpp)
    target_include_directories(test_planner PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)

    set(readme "${CMAKE_CURRENT_SOURCE_DIR}/README.md")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${readme}")
    file(READ "${readme}" readme_contents)
    string(REPLACE "\r\n" "\n" readme_contents "${readme_contents}")
    if(NOT readme_contents MATCHES "```cpp\n([^`]+)\n```")
        message(FATAL_ERROR "README.md must contain the public API example in a cpp code block")
    endif()
    set(readme_example "${CMAKE_CURRENT_BINARY_DIR}/readme_example.cpp")
    file(GENERATE OUTPUT "${readme_example}" CONTENT "${CMAKE_MATCH_1}\n")
    set_source_files_properties("${readme_example}" PROPERTIES GENERATED TRUE)
    add_hybrid_astar_test(readme_example "${readme_example}")

    add_test(NAME basic_demo_runs COMMAND basic_demo
        --output-dir "${CMAKE_CURRENT_BINARY_DIR}/basic-demo-output")
    add_test(NAME demo_output COMMAND ${CMAKE_COMMAND}
        "-DDEMO_EXECUTABLE=$<TARGET_FILE:basic_demo>"
        "-DDEMO_OUTPUT_DIR:PATH=${CMAKE_CURRENT_BINARY_DIR}/demo output contract"
        -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_demo_output.cmake")
    find_package(Python3 COMPONENTS Interpreter REQUIRED)
    add_test(NAME visualize_parser
        COMMAND "${Python3_EXECUTABLE}" -m unittest tools/test_visualize.py -v
        WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
endif()
