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
target_compile_features(basic_demo PRIVATE cxx_std_17)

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
    add_test(NAME basic_demo_runs COMMAND basic_demo)
endif()
