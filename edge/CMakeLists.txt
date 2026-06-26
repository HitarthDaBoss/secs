cmake_minimum_required(VERSION 3.10)
project(secs_edge CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Find threading libraries (required for rx/tx loop threads)
find_package(Threads REQUIRED)

# Setup include directories
include_directories(
    include
)

# Source files
set(SOURCE_FILES
    src/main.cpp
    src/mavlink_bridge.cpp
    src/policy_evaluator.cpp
    src/behavior_tree.cpp
    src/thermal_scheduler.cpp
    src/fail_safes.cpp
)

# Executable target
add_executable(secs_edge ${SOURCE_FILES})

# Link libraries
target_link_libraries(secs_edge PRIVATE Threads::Threads)

# If compiling on Windows, link Winsock library (ws2_32)
if(WIN32)
    target_link_libraries(secs_edge PRIVATE ws2_32)
    if(MSVC)
        add_definitions(-D_CRT_SECURE_NO_WARNINGS)
    endif()
endif()