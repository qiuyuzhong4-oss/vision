#include <rclcpp/rclcpp.hpp>
#include <thread>

#include "src/device/ros2/ros2.hpp"
#include "src/component/exiter.hpp"
#include "src/component/logger.hpp"

int main(int argc, char ** argv)
{
  component::Exiter exiter;
  device::ROS2 ros2;

  int i = 0;
  while (!exiter.exit()) {
    auto x = ros2.subscribe_enemy_status();
    // component::logger()->info("invincible enemy ids size is{}", x.size());
    for (const auto & id : x) {
      component::logger()->info("id:{}", id);
    }
    // i++;

    std::this_thread::sleep_for(std::chrono::microseconds(500));
    // if (i > 1000) break;
  }
  return 0;
}
