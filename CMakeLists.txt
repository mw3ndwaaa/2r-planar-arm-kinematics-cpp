cmake_minimum_required(VERSION 3.16)
project(robotics_algorithms_cpp VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(ROBOTICS_BUILD_TESTS "Build unit tests" ON)
option(ROBOTICS_BUILD_EXAMPLES "Build examples" ON)

add_library(robotics_algorithms
    src/kinematics/TwoLinkArm.cpp
)

add_library(robotics::algorithms ALIAS robotics_algorithms)

target_include_directories(robotics_algorithms
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(robotics_algorithms PUBLIC cxx_std_17)

if(MSVC)
    target_compile_options(robotics_algorithms PRIVATE /W4)
else()
    target_compile_options(robotics_algorithms PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(ROBOTICS_BUILD_EXAMPLES)
    add_executable(two_link_arm_demo examples/two_link_arm.cpp)
    target_link_libraries(two_link_arm_demo PRIVATE robotics::algorithms)

    add_executable(workspace_svg examples/workspace_svg.cpp)
    target_link_libraries(workspace_svg PRIVATE robotics::algorithms)
endif()

if(ROBOTICS_BUILD_TESTS)
    enable_testing()
    add_executable(robotics_tests tests/test_main.cpp)
    target_link_libraries(robotics_tests PRIVATE robotics::algorithms)
    add_test(NAME robotics_tests COMMAND robotics_tests)
endif()
