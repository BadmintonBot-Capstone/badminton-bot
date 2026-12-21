cmake_minimum_required(VERSION 3.16)
project(baddy_vision CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# windows.h (pulled in by spinnaker) defines min/max macros that break std::max
if(WIN32)
    add_compile_definitions(NOMINMAX)
endif()

option(WITH_SPINNAKER "Build with Spinnaker SDK for camera support" OFF)

find_package(OpenCV 4 REQUIRED COMPONENTS
    core
    imgproc
    calib3d
    highgui
    objdetect
)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
if(TARGET yaml-cpp::yaml-cpp)
    set(YAML_CPP_TARGET yaml-cpp::yaml-cpp)
else()
    set(YAML_CPP_TARGET yaml-cpp)
endif()

set(CORE_SOURCES
    src/core/config.cpp
    src/core/birdie_dynamics.cpp
    src/core/ekf.cpp
    src/core/landing_predictor.cpp
    src/core/detector.cpp
    src/core/stereo.cpp
    src/core/tracker.cpp
    src/core/timing.cpp
)

add_library(baddy_core STATIC ${CORE_SOURCES})
target_include_directories(baddy_core PUBLIC src)
target_link_libraries(baddy_core PUBLIC
    ${OpenCV_LIBS}
    Eigen3::Eigen
    ${YAML_CPP_TARGET}
)

# replay_trajectory — works without cameras
add_executable(replay_trajectory src/replay_trajectory.cpp)
target_link_libraries(replay_trajectory PRIVATE baddy_core)

# playback — plays recordings made by preview, works without cameras
add_executable(playback src/playback.cpp)
target_link_libraries(playback PRIVATE ${OpenCV_LIBS})

if(WITH_SPINNAKER)
    # Spinnaker SDK does not ship a CMake find module.
    # Set SPINNAKER_DIR to the SDK install prefix if it is not in a standard location.
    # windows installs spinnaker 4.x under program files and names the library after the msvc toolset.
    if(WIN32)
        set(SPINNAKER_DIR "C:/Program Files/Teledyne/Spinnaker" CACHE PATH "Spinnaker SDK install prefix")
    else()
        set(SPINNAKER_DIR "/opt/spinnaker" CACHE PATH "Spinnaker SDK install prefix")
    endif()

    find_library(SPINNAKER_LIB NAMES Spinnaker Spinnaker_v140
        HINTS ${SPINNAKER_DIR}/lib ${SPINNAKER_DIR}/lib64/vs2015)
    find_path(SPINNAKER_INCLUDE Spinnaker.h HINTS ${SPINNAKER_DIR}/include/spinnaker ${SPINNAKER_DIR}/include)

    if(NOT SPINNAKER_LIB OR NOT SPINNAKER_INCLUDE)
        message(FATAL_ERROR "Spinnaker SDK not found. Set SPINNAKER_DIR or disable WITH_SPINNAKER.")
    endif()

    add_library(baddy_camera STATIC src/core/camera.cpp)
    target_include_directories(baddy_camera PUBLIC src ${SPINNAKER_INCLUDE})
    target_link_libraries(baddy_camera PUBLIC baddy_core ${SPINNAKER_LIB})

    add_executable(capture_trajectories src/capture_trajectories.cpp)
    target_link_libraries(capture_trajectories PRIVATE baddy_camera)

    add_executable(realtime src/realtime.cpp)
    target_link_libraries(realtime PRIVATE baddy_camera)

    add_executable(capture_calibration src/capture_calibration.cpp)
    target_link_libraries(capture_calibration PRIVATE baddy_camera)

    add_executable(capture_calibration_lens src/capture_calibration_lens.cpp)
    target_link_libraries(capture_calibration_lens PRIVATE baddy_camera)

    add_executable(record_stereo src/record_stereo.cpp)
    target_link_libraries(record_stereo PRIVATE baddy_camera)

    add_executable(depth_verify src/depth_verify.cpp)
    target_link_libraries(depth_verify PRIVATE baddy_camera)

    add_executable(preview src/preview.cpp)
    target_include_directories(preview PRIVATE ${SPINNAKER_INCLUDE})
    target_link_libraries(preview PRIVATE baddy_core ${SPINNAKER_LIB})

    add_executable(diff_detect src/diff_detect.cpp)
    target_link_libraries(diff_detect PRIVATE baddy_camera)

    add_executable(diff_detect_single src/diff_detect_single.cpp)
    target_include_directories(diff_detect_single PRIVATE ${SPINNAKER_INCLUDE})
    target_link_libraries(diff_detect_single PRIVATE baddy_core ${SPINNAKER_LIB})

    add_executable(record_single src/record_single.cpp)
    target_include_directories(record_single PRIVATE ${SPINNAKER_INCLUDE})
    target_link_libraries(record_single PRIVATE baddy_core ${SPINNAKER_LIB})

    add_executable(track_single src/track_single.cpp)
    target_include_directories(track_single PRIVATE ${SPINNAKER_INCLUDE})
    target_link_libraries(track_single PRIVATE baddy_core ${SPINNAKER_LIB})

    add_executable(focus src/focus.cpp)
    target_include_directories(focus PRIVATE ${SPINNAKER_INCLUDE})
    target_link_libraries(focus PRIVATE baddy_core ${SPINNAKER_LIB})

    add_executable(dump_nodes src/dump_nodes.cpp)
    target_include_directories(dump_nodes PRIVATE ${SPINNAKER_INCLUDE})
    target_link_libraries(dump_nodes PRIVATE ${SPINNAKER_LIB})
endif()