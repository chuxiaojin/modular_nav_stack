cmake_minimum_required(VERSION 3.16)

project(HybridAStar LANGUAGES CXX)

add_executable(basic_demo examples/basic_demo.cpp)
target_compile_features(basic_demo PRIVATE cxx_std_17)

include(CTest)
if(BUILD_TESTING)
    add_test(NAME basic_demo_runs COMMAND basic_demo)
endif()
