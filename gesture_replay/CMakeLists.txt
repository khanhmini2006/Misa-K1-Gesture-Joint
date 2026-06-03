cmake_minimum_required(VERSION 3.15)
project(gesture_replay VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Paths on robot — assumes booster_robotics_sdk is at this location
set(SDK_HOME "/home/booster/booster_robotics_sdk")

include_directories(${SDK_HOME}/include)
include_directories(${SDK_HOME}/third_party)
link_directories(${SDK_HOME}/lib/aarch64)
link_directories(${SDK_HOME}/third_party/lib/aarch64)

add_executable(gesture_replay gesture_replay.cpp)
target_link_libraries(gesture_replay
    booster_robotics_sdk
    fastrtps fastcdr
    foonathan_memory-0.7.3
)
