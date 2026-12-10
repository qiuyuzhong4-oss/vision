#pragma once

#include <serial/serial.h>

#include <atomic>
#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <string>
#include <thread>

#include "move_msg/msg/data_mcu.hpp"
#include "move_msg/msg/data_ref.hpp"
#include "move_msg/msg/data_ai.hpp"
#include "serial_driver/crc.hpp"
#include "serial_driver/protocol.hpp"

namespace msg_types = ::move_msg::msg;

namespace serial_driver
{

  class SerialDriver : public rclcpp::Node
  {
  public:
    explicit SerialDriver(const rclcpp::NodeOptions &options);
    ~SerialDriver() override;

  private:
    // 协议处理
    size_t get_expected_length(uint8_t id);
    void process_packet(uint8_t id, const char *data, size_t packet_size);

    // 串口操作
    bool open_port();
    void close_port();
    void receive_data();
    void reopen_port();

    // ROS 回调
    void data_ai_callback(const msg_types::DataAI::SharedPtr msg);

    // 统计定时器
    void statistics_timer_callback();

    // 串口参数
    std::string device_name_;
    int baud_rate_;
    int reconnect_interval_ms_;
    bool enable_statistics_;

    // 串口对象
    std::unique_ptr<serial::Serial> serial_port_;

    // ROS 发布订阅
    rclcpp::Publisher<msg_types::DataMCU>::SharedPtr data_mcu_pub_;
    rclcpp::Publisher<msg_types::DataRef>::SharedPtr data_ref_pub_;
    rclcpp::Subscription<msg_types::DataAI>::SharedPtr data_ai_sub_;

    // 定时器
    rclcpp::TimerBase::SharedPtr statistics_timer_;

    // 接收线程
    std::thread read_thread_;
    std::atomic<bool> running_;
    std::atomic<bool> is_connected_;

    // 数据缓冲区
    std::string serial_buffer_;

    // 统计信息
    std::atomic<uint64_t> rx_count_{0};
    std::atomic<uint64_t> tx_count_{0};
    std::atomic<uint64_t> crc_error_count_{0};
    std::chrono::steady_clock::time_point last_receive_time_;
  };

} // namespace serial_driver
