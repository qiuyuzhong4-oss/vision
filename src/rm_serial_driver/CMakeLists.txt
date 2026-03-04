cmake_minimum_required(VERSION 3.5)
project(rm_serial_driver)

# 编译选项
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 查找依赖
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(serial REQUIRED)
find_package(rm_msgs REQUIRED)

# 构建共享库（用于组件）
add_library(rm_serial_driver_component SHARED
  src/rm_serial_driver.cpp
  src/crc.cpp
)

target_include_directories(rm_serial_driver_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(rm_serial_driver_component
  rclcpp
  rclcpp_components
  std_msgs
  serial
  rm_msgs
)

# 注册为组件并生成可执行文件
rclcpp_components_register_node(rm_serial_driver_component
  PLUGIN "rm_serial_driver::RMSerialDriver"
  EXECUTABLE rm_serial_driver
)

# 安装
install(TARGETS rm_serial_driver_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY launch config docs
  DESTINATION share/${PROJECT_NAME}/
)

install(DIRECTORY include/
  DESTINATION include
)

ament_package()
