#include "rm_serial_driver/rm_serial_driver.hpp"

#include <chrono>
#include <cstring>
#include <iomanip>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sstream>
#include <std_msgs/msg/string.hpp>
#include <thread>

namespace rm_serial_driver
{

  /**
   * @brief 构造函数：初始化节点，配置参数，打开串口，创建发布者和订阅者，启动接收线程
   */
  RMSerialDriver::RMSerialDriver(const rclcpp::NodeOptions &options)
      : Node("rm_serial_driver", options),
        running_(true),
        is_connected_(false),
        last_receive_time_(std::chrono::steady_clock::now())
  {
    // 声明并获取参数
    device_name_ = this->declare_parameter("device_name", std::string("/dev/ttyACM0"));
    baud_rate_ = this->declare_parameter("baud_rate", 115200);
    reconnect_interval_ms_ = this->declare_parameter("reconnect_interval_ms", 1000);
    enable_statistics_ = this->declare_parameter("enable_statistics", true);
    std::string topic_prefix = this->declare_parameter("topic_prefix", std::string("serial"));

    RCLCPP_INFO(get_logger(), "========================================");
    RCLCPP_INFO(get_logger(), "RM Serial Driver 启动中...");
    RCLCPP_INFO(get_logger(), "  设备: %s", device_name_.c_str());
    RCLCPP_INFO(get_logger(), "  波特率: %d", baud_rate_);
    RCLCPP_INFO(get_logger(), "  话题前缀: %s", topic_prefix.c_str());
    RCLCPP_INFO(get_logger(), "========================================");

    // 创建发布者和订阅者
    data_mcu_pub_ = this->create_publisher<rm_msgs::msg::DataMCU>(
        topic_prefix + "/data_mcu", 10);
    data_ref_pub_ = this->create_publisher<rm_msgs::msg::DataRef>(
        topic_prefix + "/data_ref", 10);
    data_ai_sub_ = this->create_subscription<rm_msgs::msg::DataAI>(
        topic_prefix + "/data_ai", 10,
        std::bind(&RMSerialDriver::data_ai_callback, this, std::placeholders::_1));

    // 打开串口
    if (open_port())
    {
      RCLCPP_INFO(get_logger(), "✓ 串口打开成功");
      is_connected_ = true;
    }
    else
    {
      RCLCPP_WARN(get_logger(), "✗ 串口打开失败，将在后台尝试重连...");
    }

    // 启动接收线程
    read_thread_ = std::thread(&RMSerialDriver::receive_data, this);

    // 启动统计定时器
    if (enable_statistics_)
    {
      statistics_timer_ = this->create_wall_timer(
          std::chrono::seconds(5),
          std::bind(&RMSerialDriver::statistics_timer_callback, this));
    }

    RCLCPP_INFO(get_logger(), "RM Serial Driver 启动完成！");
  }

  /**
   * @brief 析构函数：关闭串口，停止接收线程
   */
  RMSerialDriver::~RMSerialDriver()
  {
    RCLCPP_INFO(get_logger(), "RM Serial Driver 正在关闭...");

    running_.store(false);

    if (read_thread_.joinable())
    {
      read_thread_.join();
    }

    close_port();

    RCLCPP_INFO(get_logger(), "RM Serial Driver 已关闭");
  }

  /**
   * @brief 打开串口
   */
  bool RMSerialDriver::open_port()
  {
    try
    {
      serial_port_ = std::make_unique<serial::Serial>(
          device_name_,
          baud_rate_,
          serial::Timeout::simpleTimeout(100));

      if (serial_port_->isOpen())
      {
        return true;
      }
    }
    catch (const serial::IOException &e)
    {
      RCLCPP_ERROR(get_logger(), "串口打开异常: %s", e.what());
    }
    catch (const std::exception &e)
    {
      RCLCPP_ERROR(get_logger(), "未知异常: %s", e.what());
    }

    return false;
  }

  /**
   * @brief 关闭串口
   */
  void RMSerialDriver::close_port()
  {
    if (serial_port_ && serial_port_->isOpen())
    {
      try
      {
        serial_port_->close();
        RCLCPP_INFO(get_logger(), "串口已关闭");
      }
      catch (const std::exception &e)
      {
        RCLCPP_ERROR(get_logger(), "关闭串口异常: %s", e.what());
      }
    }
  }s

  /**
   * @brief AI 数据回调函数：接收 AI 控制命令并发送给单片机
   */
  void RMSerialDriver::data_ai_callback(const rm_msgs::msg::DataAI::SharedPtr msg)
  {
    if (!is_connected_ || !serial_port_ || !serial_port_->isOpen())
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                           "串口未连接，无法发送数据");
      return;
    }

    try
    {
      PackageAI_t package;

      // 设置帧头
      package.data.head[0] = FRAME_HEADER_0;  // 'M'
      package.data.head[1] = FRAME_HEADER_1;  // 'R'

      // 填充数据
      package.data.mode = msg->mode;
      package.data.yaw = msg->yaw;
      package.data.yaw_vel = msg->yaw_vel;
      package.data.yaw_acc = msg->yaw_acc;
      package.data.pitch = msg->pitch;
      package.data.pitch_vel = msg->pitch_vel;
      package.data.pitch_acc = msg->pitch_acc;
      package.data.vx = msg->vx;
      package.data.vy = msg->vy;
      package.data.wz = msg->wz;
      package.data.reserved = msg->reserved;

      // 计算 CRC（从帧头开始）
      package.crc16 = crc16::CRC16_Calc(
          reinterpret_cast<const uint8_t *>(&package.data),
          sizeof(DataAI_t),
          CRC16_INIT);

      size_t bytes_written = serial_port_->write(
          reinterpret_cast<const uint8_t *>(&package),
          sizeof(PackageAI_t));

      if (bytes_written == sizeof(PackageAI_t))
      {
        tx_count_++;
        RCLCPP_DEBUG(get_logger(), "发送 AI 数据包: mode=%d, yaw=%.2f, pitch=%.2f",
                     msg->mode, msg->yaw, msg->pitch);
      }
      else
      {
        RCLCPP_WARN(get_logger(), "发送数据不完整: %zu/%zu",
                    bytes_written, sizeof(PackageAI_t));
      }
    }
    catch (const serial::IOException &e)
    {
      RCLCPP_ERROR(get_logger(), "发送数据异常: %s", e.what());
      is_connected_ = false;
    }
    catch (const std::exception &e)
    {
      RCLCPP_ERROR(get_logger(), "发送数据未知异常: %s", e.what());
    }
  }

  /**
   * @brief 获取期望的数据包长度
   * @param id 数据包标识（帧头第一个字节）
   */
  size_t RMSerialDriver::get_expected_length(uint8_t id)
  {
    switch (id)
    {
      case FRAME_HEADER_0:  // 'M' - MCU 数据包
        return sizeof(PackageMCU_t);
      case ID_REF:          // 0xA8 - 裁判系统数据包（保持兼容）
        return sizeof(PackageReferee_t);
      default:
        return 0;
    }
  }

  /**
   * @brief 处理接收到的数据包
   */
  void RMSerialDriver::process_packet(uint8_t id, const char *data, size_t packet_size)
  {
    if (id == FRAME_HEADER_0)  // 'M' - MCU 数据包
    {
      PackageMCU_t mcu;
      std::memcpy(&mcu, data, packet_size);

      // 验证帧头
      if (mcu.data.head[0] != FRAME_HEADER_0 || mcu.data.head[1] != FRAME_HEADER_1)
      {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                             "MCU 数据帧头错误: 0x%02X%02X (期望: MR)",
                             mcu.data.head[0], mcu.data.head[1]);
        return;
      }

      // CRC 校验（从帧头开始，不包括 CRC 本身）
      // if (crc16::CRC16_Verify(reinterpret_cast<uint8_t *>(&mcu.data),
      //                         sizeof(DataMCU_t) + sizeof(uint16_t)))
      // {
        rm_msgs::msg::DataMCU msg;
        // 逐字段赋值
        msg.mode = mcu.data.mode;
        msg.q0 = mcu.data.q[0];
        msg.q1 = mcu.data.q[1];
        msg.q2 = mcu.data.q[2];
        msg.q3 = mcu.data.q[3];
        msg.yaw = mcu.data.yaw;
        msg.yaw_vel = mcu.data.yaw_vel;
        msg.pitch = mcu.data.pitch;
        msg.pitch_vel = mcu.data.pitch_vel;
        msg.bullet_speed = mcu.data.bullet_speed;
        msg.bullet_count = mcu.data.bullet_count;
        data_mcu_pub_->publish(msg);

        rx_count_++;
        last_receive_time_ = std::chrono::steady_clock::now();

        RCLCPP_DEBUG(get_logger(),
                     "接收 MCU 数据: mode=%d, yaw=%.2f, pitch=%.2f, bullet_count=%d",
                     mcu.data.mode, mcu.data.yaw, mcu.data.pitch, mcu.data.bullet_count);
      // }
      // else
      // {
      //   crc_error_count_++;
      //   RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
      //                        "MCU 数据 CRC 校验失败 (总计: %lu)",
      //                        crc_error_count_.load());
      // }
    }
    else if (id == ID_REF)  // 0xA8 - 裁判系统数据包
    {
      PackageReferee_t ref;
      std::memcpy(&ref, data, packet_size);

      // CRC 校验
      if (crc16::CRC16_Verify(reinterpret_cast<uint8_t *>(&ref) + 1, packet_size - 1))
      {
        rm_msgs::msg::DataRef msg;
        msg.remain_hp = ref.data.remain_hp;
        msg.game_progress = ref.data.game_progress;
        msg.stage_remain_time = ref.data.stage_remain_time;
        data_ref_pub_->publish(msg);

        rx_count_++;
        last_receive_time_ = std::chrono::steady_clock::now();

        RCLCPP_DEBUG(get_logger(), "接收裁判系统数据: HP=%d, 进度=%d, 时间=%d",
                     ref.data.remain_hp, ref.data.game_progress, ref.data.stage_remain_time);
      }
      else
      {
        crc_error_count_++;
        RCLCPP_DEBUG(get_logger(), "裁判系统数据 CRC 校验失败");
      }
    }
  }

  /**
   * @brief 串口数据接收线程
   */
  void RMSerialDriver::receive_data()
  {
    RCLCPP_INFO(get_logger(), "接收线程已启动");

    while (rclcpp::ok() && running_.load())
    {
      // 如果未连接，尝试重连
      if (!is_connected_)
      {
        reopen_port();
        std::this_thread::sleep_for(std::chrono::milliseconds(reconnect_interval_ms_));
        continue;
      }

      try
      {
        // 检查串口是否打开
        if (!serial_port_ || !serial_port_->isOpen())
        {
          RCLCPP_WARN(get_logger(), "串口意外关闭");
          is_connected_ = false;
          continue;
        }

        // 检查是否有数据可读
        size_t available = serial_port_->available();
        if (available > 0)
        {
          std::string buffer = serial_port_->read(available);
          serial_buffer_ += buffer;

          // 解析数据包
          while (true)
          {
            // 查找帧头（'M' 或 0xA8）
            size_t header_pos = serial_buffer_.find_first_of(
                std::string() + static_cast<char>(FRAME_HEADER_0) + static_cast<char>(ID_REF));

            if (header_pos == std::string::npos)
            {
              // 没有找到帧头，清空缓冲区
              serial_buffer_.clear();
              break;
            }

            // 删除帧头之前的无效数据
            if (header_pos > 0)
            {
              RCLCPP_DEBUG(get_logger(), "丢弃 %zu 字节无效数据", header_pos);
              serial_buffer_.erase(0, header_pos);
            }

            if (serial_buffer_.empty())
              break;

            // 获取帧头第一个字节
            uint8_t id = static_cast<uint8_t>(serial_buffer_[0]);

            // 如果是 'M'，需要验证第二个字节是否为 'R'
            if (id == FRAME_HEADER_0)
            {
              if (serial_buffer_.size() < 2)
                break;  // 数据不够，等待更多数据

              if (static_cast<uint8_t>(serial_buffer_[1]) != FRAME_HEADER_1)
              {
                // 第二个字节不是 'R'，删除第一个字节继续查找
                RCLCPP_DEBUG(get_logger(), "帧头不完整，丢弃 'M'");
                serial_buffer_.erase(0, 1);
                continue;
              }
            }

            size_t expected_length = get_expected_length(id);

            if (expected_length == 0)
            {
              // 未知 ID，删除该字节
              RCLCPP_DEBUG(get_logger(), "未知帧头: 0x%02X", id);
              serial_buffer_.erase(0, 1);
              continue;
            }

            // 检查是否接收到完整数据包
            if (serial_buffer_.size() < expected_length)
              break;

            // 处理数据包
            process_packet(id, serial_buffer_.data(), expected_length);

            // 删除已处理的数据包
            serial_buffer_.erase(0, expected_length);
          }

          // 防止缓冲区无限增长
          if (serial_buffer_.size() > 4096)
          {
            RCLCPP_WARN(get_logger(), "缓冲区过大，清空");
            serial_buffer_.clear();
          }
        }
        else
        {
          // 没有数据，短暂休眠
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
      }
      catch (const serial::IOException &e)
      {
        RCLCPP_ERROR(get_logger(), "串口读取异常: %s", e.what());
        is_connected_ = false;
      }
      catch (const std::exception &e)
      {
        RCLCPP_ERROR(get_logger(), "接收数据未知异常: %s", e.what());
        is_connected_ = false;
      }
    }

    RCLCPP_INFO(get_logger(), "接收线程已退出");
  }

  /**
   * @brief 重新打开串口
   */
  void RMSerialDriver::reopen_port()
  {
    // 关闭旧串口
    close_port();

    RCLCPP_INFO(get_logger(), "正在尝试重新打开串口: %s", device_name_.c_str());

    // 尝试打开串口
    if (open_port())
    {
      RCLCPP_INFO(get_logger(), "✓ 串口重连成功");
      is_connected_ = true;
      serial_buffer_.clear();
    }
    else
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "✗ 串口重连失败，%d ms 后重试...",
                           reconnect_interval_ms_);
    }
  }

  /**
   * @brief 统计信息定时器回调
   */
  void RMSerialDriver::statistics_timer_callback()
  {
    if (!is_connected_)
    {
      RCLCPP_WARN(get_logger(), "状态: 未连接");
      return;
    }

    auto now = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::seconds>(
        now - last_receive_time_).count();

    RCLCPP_INFO(get_logger(),
                "统计 | 接收: %lu | 发送: %lu | CRC错误: %lu | 最后接收: %ld秒前",
                rx_count_.load(), tx_count_.load(), crc_error_count_.load(), duration);
  }

} // namespace rm_serial_driver

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rm_serial_driver::RMSerialDriver)
