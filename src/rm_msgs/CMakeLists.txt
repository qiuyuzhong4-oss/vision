cmake_minimum_required(VERSION 3.8)
project(rm_msgs)

find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
        "msg/DataMCU.msg"
        "msg/DataRef.msg"
        "msg/DataAI.msg"
        "msg/DataAim.msg"
        "msg/NavGoal.msg"
        "msg/NavStatus.msg"
)

ament_package()

