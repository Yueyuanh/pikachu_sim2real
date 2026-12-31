cmake_minimum_required(VERSION 3.16)
project(pikachu_rt_deploy LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Locate libdmcan.so & headers from 01-motors/dm-motor-sdk
get_filename_component(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(DMCAN_INCLUDE_DIR "${REPO_ROOT}/01-motors/dm-motor-sdk/third_party/dmcan/include")

if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
    set(DMCAN_LIB_DIR "${REPO_ROOT}/01-motors/dm-motor-sdk/third_party/dmcan/lib/linux/arm64")
else()
    set(DMCAN_LIB_DIR "${REPO_ROOT}/01-motors/dm-motor-sdk/third_party/dmcan/lib/linux")
endif()

find_library(DMCAN_LIBRARY NAMES dmcan PATHS "${DMCAN_LIB_DIR}" REQUIRED NO_DEFAULT_PATH)
find_package(Threads REQUIRED)

add_library(pikachu_rt_deploy SHARED
    src/mlp_engine.cpp
    src/policy_stack.cpp
    src/state_machine.cpp
    src/safety_arbiter.cpp
    src/watchdog.cpp
    src/dmcan_transport.cpp
    src/imu_driver.cpp
    src/servo_driver.cpp
    src/gamepad_driver.cpp
    src/rt_engine.cpp
    src/c_api.cpp
)

target_include_directories(pikachu_rt_deploy
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
    PRIVATE
        "${DMCAN_INCLUDE_DIR}"
)

# IMPORTANT: Never enable -ffast-math / -ffinite-math-only!
# IEEE-754 std::isfinite() NaN/Inf safety checks MUST remain 100% active.
target_compile_options(pikachu_rt_deploy PRIVATE
    -O3
    -fno-math-errno
    -Wall
    -Wextra
    -Wno-unused-parameter
)

if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
    target_compile_options(pikachu_rt_deploy PRIVATE -mavx2 -mfma)
endif()

target_link_libraries(pikachu_rt_deploy PRIVATE
    "${DMCAN_LIBRARY}"
    Threads::Threads
)

set_target_properties(pikachu_rt_deploy PROPERTIES
    BUILD_RPATH "${DMCAN_LIB_DIR}"
    INSTALL_RPATH "${DMCAN_LIB_DIR}"
    LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/build"
)
