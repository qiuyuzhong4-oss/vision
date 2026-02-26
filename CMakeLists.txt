cmake_minimum_required(VERSION 3.16.3)

project(mr_vision)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_BUILD_TYPE Release)
message(STATUS "--------------------CMAKE_BUILD_TYPE: ${CMAKE_BUILD_TYPE}--------------------")

find_package(OpenCV REQUIRED)
find_package(fmt REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json REQUIRED)
set(OpenVINO_DIR "/opt/intel/openvino_2024.6.0/runtime/cmake/")
find_package(OpenVINO REQUIRED)

include_directories(${EIGEN3_INCLUDE_DIR})
include_directories(${OpenCV_INCLUDE_DIRS})
include_directories(${PROJECT_SOURCE_DIR})


add_subdirectory(src/component)
add_subdirectory(src/device)
add_subdirectory(src/module/auto_aim)
add_subdirectory(src/module/auto_buff)
add_subdirectory(src/module/omniperception)



##################calibration################
add_executable(capture calibration/capture.cpp)
add_executable(calibrate_camera calibration/calibrate_camera.cpp)
add_executable(calibrate_handeye calibration/calibrate_handeye.cpp)
add_executable(calibrate_robotworld_handeye calibration/calibrate_robotworld_handeye.cpp)
add_executable(split_video calibration/split_video.cpp)

target_link_libraries(capture ${OpenCV_LIBS} fmt::fmt component device)
target_link_libraries(calibrate_camera ${OpenCV_LIBS} fmt::fmt yaml-cpp component)
target_link_libraries(calibrate_handeye ${OpenCV_LIBS} fmt::fmt yaml-cpp component)
target_link_libraries(calibrate_robotworld_handeye ${OpenCV_LIBS} fmt::fmt yaml-cpp component)
target_link_libraries(split_video ${OpenCV_LIBS} fmt::fmt component)

##################tests##################
add_executable(auto_aim_test src/task/auto_aim_test.cpp)
add_executable(auto_buff_test src/task/auto_buff_test.cpp)
add_executable(camera_detect_test src/task/camera_detect_test.cpp)
add_executable(camera_test src/task/camera_test.cpp)
add_executable(camera_thread_test src/task/camera_thread_test.cpp)
add_executable(cboard_test src/task/cboard_test.cpp)
add_executable(fire_test src/task/fire_test.cpp)
add_executable(detector_video_test src/task/detector_video_test.cpp)
add_executable(gimbal_response_test src/task/gimbal_response_test.cpp)
add_executable(multi_usbcamera_test src/task/multi_usbcamera_test.cpp)
add_executable(usbcamera_detect_test src/task/usbcamera_detect_test.cpp)
add_executable(usbcamera_test src/task/usbcamera_test.cpp)
add_executable(handeye_test src/task/handeye_test.cpp)
add_executable(dm_test src/task/dm_test.cpp)
add_executable(minimum_vision_system src/task/minimum_vision_system.cpp)

target_link_libraries(auto_aim_test ${OpenCV_LIBS} fmt::fmt yaml-cpp component device auto_aim)
target_link_libraries(auto_buff_test ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_buff component device)
target_link_libraries(camera_detect_test ${OpenCV_LIBS} fmt::fmt yaml-cpp component auto_aim device)
target_link_libraries(camera_test ${OpenCV_LIBS} fmt::fmt component device)
target_link_libraries(camera_thread_test ${OpenCV_LIBS} fmt::fmt auto_aim component device)
target_link_libraries(cboard_test ${OpenCV_LIBS} fmt::fmt component device)
target_link_libraries(fire_test ${OpenCV_LIBS} fmt::fmt component device)
target_link_libraries(detector_video_test ${OpenCV_LIBS} fmt::fmt yaml-cpp component auto_aim)
target_link_libraries(gimbal_response_test ${OpenCV_LIBS} fmt::fmt yaml-cpp component device)
target_link_libraries(multi_usbcamera_test ${OpenCV_LIBS} fmt::fmt component device)
target_link_libraries(usbcamera_detect_test ${OpenCV_LIBS} fmt::fmt yaml-cpp component device auto_aim)
target_link_libraries(usbcamera_test ${OpenCV_LIBS} fmt::fmt yaml-cpp component device)
target_link_libraries(handeye_test ${OpenCV_LIBS} fmt::fmt yaml-cpp component device auto_aim)
target_link_libraries(dm_test ${OpenCV_LIBS} fmt::fmt yaml-cpp component device)
target_link_libraries(minimum_vision_system ${OpenCV_LIBS} fmt::fmt yaml-cpp component device auto_aim)

add_executable(gimbal_test src/task/gimbal_test.cpp)
target_link_libraries(gimbal_test ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim component device)

add_executable(planner_test src/task/planner_test.cpp)
target_link_libraries(planner_test ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim component device)

add_executable(planner_test_offline src/task/planner_test_offline.cpp)
target_link_libraries(planner_test_offline ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim component device)