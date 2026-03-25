cmake_minimum_required(VERSION 3.10)
project(AprilTagLocalizer)

# 1. Set C++ Standard (Required for std::map and vectors)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 2. Find OpenCV
find_package(OpenCV REQUIRED)

# 3. Find AprilTag (Assumes it is installed on your system)
# If you manually compiled it, you might need to specify the path
find_path(APRILTAG_INCLUDE_DIR apriltag.h PATH_SUFFIXES apriltag)
find_library(APRILTAG_LIBRARY apriltag)

# 4. Include Directories
include_directories(
    ${OpenCV_INCLUDE_DIRS}
    ${APRILTAG_INCLUDE_DIR}
    .
)

# 5. Define the Executable
add_executable(updated_camera_localization updated_camera_localization.cpp)

# 6. Link Libraries
target_link_libraries(updated_camera_localization 
    ${OpenCV_LIBS} 
    ${APRILTAG_LIBRARY}
    m # Math library
)