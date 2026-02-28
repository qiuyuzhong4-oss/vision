#include <rclcpp/rclcpp.hpp>
#include <thread>

#include "src/device/ros2/ros2.hpp"
#include "src/module/auto_aim/armor.hpp"
#include "src/component/exiter.hpp"
#include "src/component/logger.hpp"

int main(int argc, char ** argv)
{
  component::Exiter exiter;
  device::ROS2 ros2;

  double i = 0;
  while (!exiter.exit()) {
    Eigen::Vector4d data{i, i + 1, 1, auto_aim::ArmorName::sentry + 1};
    ros2.publish(data);
    i++;

    std::this_thread::sleep_for(std::chrono::seconds(1));
    if (i > 1000) break;
  }
  return 0;
}
