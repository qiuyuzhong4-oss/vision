#include <chrono>
#include <opencv2/opencv.hpp>
#include <thread>

#include "src/device/camera.hpp"
#include "src/device/dm_imu/dm_imu.hpp"
#include "src/module/auto_aim/aimer.hpp"
#include "src/module/auto_aim/multithread/commandgener.hpp"
#include "src/module/auto_aim/multithread/mt_detector.hpp"
#include "src/module/auto_aim/shooter.hpp"
#include "src/module/auto_aim/solver.hpp"
#include "src/module/auto_aim/tracker.hpp"
#include "src/module/auto_buff/buff_aimer.hpp"
#include "src/module/auto_buff/buff_detector.hpp"
#include "src/module/auto_buff/buff_solver.hpp"
#include "src/module/auto_buff/buff_target.hpp"
#include "src/module/auto_buff/buff_type.hpp"
#include "src/component/exiter.hpp"
#include "src/component/img_tools.hpp"
#include "src/component/logger.hpp"
#include "src/component/math_tools.hpp"
#include "src/component/plotter.hpp"
#include "src/component/recorder.hpp"

const std::string keys =
  "{help h usage ? | | 输出命令行参数说明}"
  "{@config-path   | | yaml配置文件路径 }";

using namespace std::chrono_literals;

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>("@config-path");
  if (cli.has("help") || !cli.has("@config-path")) {
    cli.printMessage();
    return 0;
  }

  component::Exiter exiter;
  component::Plotter plotter;
  component::Recorder recorder;

  device::Camera camera(config_path);
  device::CBoard cboard(config_path);

  auto_aim::multithread::MultiThreadDetector detector(config_path);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Aimer aimer(config_path);
  auto_aim::Shooter shooter(config_path);

  auto_buff::Buff_Detector buff_detector(config_path);
  auto_buff::Solver buff_solver(config_path);
  auto_buff::SmallTarget buff_small_target;
  auto_buff::BigTarget buff_big_target;
  auto_buff::Aimer buff_aimer(config_path);

  auto_aim::multithread::CommandGener commandgener(shooter, aimer, cboard, plotter);

  std::atomic<device::Mode> mode{device::Mode::idle};
  auto last_mode{device::Mode::idle};

  auto detect_thread = std::thread([&]() {
    cv::Mat img;
    std::chrono::steady_clock::time_point t;

    while (!exiter.exit()) {
      if (mode.load() == device::Mode::auto_aim) {
        camera.read(img, t);
        detector.push(img, t);
      } else
        continue;
    }
  });

  while (!exiter.exit()) {
    mode = cboard.mode;

    if (last_mode != mode) {
      component::logger()->info("Switch to {}", device::MODES[mode]);
      last_mode = mode.load();
    }

    /// 自瞄
    if (mode.load() == device::Mode::auto_aim) {
      auto [img, armors, t] = detector.debug_pop();
      Eigen::Quaterniond q = cboard.imu_at(t - 1ms);

      // recorder.record(img, q, t);

      solver.set_R_gimbal2world(q);

      Eigen::Vector3d ypr = component::eulers(solver.R_gimbal2world(), 2, 1, 0);

      auto targets = tracker.track(armors, t);

      commandgener.push(targets, t, cboard.bullet_speed, ypr);  // 发送给决策线程

    }

    /// 打符
    else if (mode.load() == device::Mode::small_buff || mode.load() == device::Mode::big_buff) {
      cv::Mat img;
      Eigen::Quaterniond q;
      std::chrono::steady_clock::time_point t;

      camera.read(img, t);
      q = cboard.imu_at(t - 1ms);

      // recorder.record(img, q, t);

      buff_solver.set_R_gimbal2world(q);

      auto power_runes = buff_detector.detect(img);

      buff_solver.solve(power_runes);

      device::Command buff_command;
      if (mode.load() == device::Mode::small_buff) {
        buff_small_target.get_target(power_runes, t);
        auto target_copy = buff_small_target;
        buff_command = buff_aimer.aim(target_copy, t, cboard.bullet_speed, true);
      } else if (mode.load() == device::Mode::big_buff) {
        buff_big_target.get_target(power_runes, t);
        auto target_copy = buff_big_target;
        buff_command = buff_aimer.aim(target_copy, t, cboard.bullet_speed, true);
      }
      cboard.send(buff_command);

    } else
      continue;
  }

  detect_thread.join();

  return 0;
}