cmake_minimum_required(VERSION 3.15)
project(gesture_replay VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Paths on robot — assumes booster_robotics_sdk is at this location
set(SDK_HOME "/home/booster/booster_robotics_sdk")

include_directories(${SDK_HOME}/include)
include_directories(${SDK_HOME}/third_party/include)
link_directories(${SDK_HOME}/lib/aarch64)
link_directories(${SDK_HOME}/third_party/lib/aarch64)

add_executable(gesture_replay gesture_replay.cpp)
# Must match original SDK link order: static libs then dynamic
target_link_libraries(gesture_replay
    -Wl,-Bstatic -lbooster_robotics_sdk -Wl,-Bdynamic
    fastrtps fastcdr
    -Wl,-Bstatic -lfoonathan_memory-0.7.3 -Wl,-Bdynamic
)
