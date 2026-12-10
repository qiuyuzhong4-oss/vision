cmake_minimum_required(VERSION 3.8)
project(move_msg)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
        "msg/DataMCU.msg"
        "msg/DataRef.msg"
        "msg/DataAI.msg"
        "msg/DataAim.msg"
        "msg/NavGoal.msg"
        "msg/NavStatus.msg"
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()

