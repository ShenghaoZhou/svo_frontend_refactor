cmake_minimum_required(VERSION 3.10)
project(svo_frontend_refactor)

# C++ Standard
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# SVO Specific Flags
if(NOT MSVC)
    add_definitions(-D_LINUX -D_REENTRANT)
    # Enable SIMD for FAST
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -march=native -mmmx -msse -msse2 -msse3 -mssse3")
endif()

# Find dependencies
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(glog REQUIRED)
find_package(gflags REQUIRED)
find_package(yaml-cpp REQUIRED)

# Source files
file(GLOB SVO_SOURCES "src/*.cpp")
file(GLOB VIKIT_SOURCES "src/vikit/*.cpp")
file(GLOB TRACKER_SOURCES "src/tracker/*.cpp")

# FAST sources (architecture dependent)
file(GLOB FAST_SOURCES_COMMON "src/fast/fast_*.cpp" "src/fast/nonmax_*.cpp")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "arm" OR CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
    file(GLOB FAST_SOURCES_SIMD "src/fast/*_neon.cpp")
else()
    file(GLOB FAST_SOURCES_SIMD "src/fast/*_sse.cpp")
endif()
set(FAST_SOURCES ${FAST_SOURCES_COMMON} ${FAST_SOURCES_SIMD})

# Library
add_library(${PROJECT_NAME} STATIC ${SVO_SOURCES} ${VIKIT_SOURCES} ${TRACKER_SOURCES} ${FAST_SOURCES})

# Include directories
target_include_directories(${PROJECT_NAME} PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

# Link libraries
target_link_libraries(${PROJECT_NAME} PUBLIC
    ${OpenCV_LIBS}
    glog::glog
    gflags
    yaml-cpp
    Eigen3::Eigen
)

# Examples
add_executable(run_from_images examples/run_from_images.cpp)
target_link_libraries(run_from_images PRIVATE ${PROJECT_NAME})
