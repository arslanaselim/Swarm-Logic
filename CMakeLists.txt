cmake_minimum_required(VERSION 3.10)
project(swarm_logic)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Find MAVSDK
find_package(MAVSDK REQUIRED)

add_executable(swarm_logic logic.cpp)

target_link_libraries(swarm_logic
        MAVSDK::mavsdk
)

# pthread for Linux
target_link_libraries(swarm_logic pthread)