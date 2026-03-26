cmake_minimum_required(VERSION 3.10)
project(AprilTagLocalizer)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Find OpenCV
find_package(OpenCV REQUIRED)

# Find AprilTag - On Windows, this is usually found via CONFIG
find_package(apriltag CONFIG REQUIRED)

find_package(nlohmann_json CONFIG REQUIRED)

add_executable(updated_camera_localization updated_camera_localization.cpp)

target_link_libraries(updated_camera_localization 
    ${OpenCV_LIBS} 
    apriltag::apriltag
    nlohmann_json::nlohmann_json
)