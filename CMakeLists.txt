cmake_minimum_required(VERSION 2.8)
set(CMAKE_CXX_COMPILER g++)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

project(discocal)

# Optimized build by default: with an empty build type no -O flag is used at all.
# For debugging: cmake -DCMAKE_BUILD_TYPE=Debug ..
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# only the modules in use: highgui would pull in GTK, which breaks the packaged runfiles on other systems
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs calib3d features2d flann)
find_package(yaml-cpp REQUIRED)
add_subdirectory(src/lib_calib)
add_subdirectory(src/lib_detect)
# add_subdirectory(src/lib_utils)

add_executable(mono.out src/main_mono.cpp)
target_link_libraries(mono.out
    ${OpenCV_LIBRARIES}
    targetDetector
    calibrator
    yaml-cpp
)
set_property(TARGET mono.out PROPERTY CXX_STANDARD 20)

add_executable(stereo.out src/main_stereo.cpp)
target_link_libraries(stereo.out
    ${OpenCV_LIBRARIES}
    targetDetector
    calibrator
    stereoCalibrator
    yaml-cpp
)
set_property(TARGET stereo.out PROPERTY CXX_STANDARD 20)

add_subdirectory(pybind11)
pybind11_add_module(pydiscocal src/main_bind.cpp)
target_link_libraries(pydiscocal PRIVATE
    ${OpenCV_LIBRARIES}
    targetDetector
    calibrator
    stereoCalibrator
    yaml-cpp
)
