cmake_minimum_required(VERSION 3.8)
project(rm_decision)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rm_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# 包含头文件目录
include_directories(include)

# 创建决策节点库
add_library(decision_node SHARED
  src/decision_node.cpp
)

ament_target_dependencies(decision_node
  rclcpp
  rclcpp_components
  rm_msgs
  geometry_msgs
)

# 注册为组件
rclcpp_components_register_node(decision_node
  PLUGIN "rm_decision::DecisionNode"
  EXECUTABLE decision_node_exe
)

# 安装
install(TARGETS decision_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch test
  DESTINATION share/${PROJECT_NAME}
)

# 安装 Python 测试脚本
install(PROGRAMS
  test/simple_nav_test.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
