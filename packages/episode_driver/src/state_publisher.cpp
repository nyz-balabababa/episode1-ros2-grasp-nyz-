#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <functional>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "episode_driver/state_conversion.hpp"

//JointStatePublisher类：创建机械臂6个joint的相关内容
class JointStatePublisher : public rclcpp::Node
{
private:
  std::string data_source_;
  std::string angle_unit_;
  std::vector<std::string> joint_names_;
  std::unique_ptr<episode::EpisodeStateClient> sdk_client_;
  std::chrono::steady_clock::time_point fake_start_ = std::chrono::steady_clock::now();
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  // command 模式接收运动后端的状态；fake 和独立 sdk 只读模式保持独立。
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr command_subscription_;
  sensor_msgs::msg::JointState::ConstSharedPtr command_sample_;
  std::chrono::steady_clock::time_point command_received_;


public:
  JointStatePublisher() : Node("episode_state_publisher") //节点episode_state_publisher
  {
    // 这些参数在启动时读取；修改后重启节点，避免界面值与实际行为不一致。
    //declare_parameter函数：可以理解为给参数一些默认值，如果用户有输入，就覆盖
    rcl_interfaces::msg::ParameterDescriptor startup_only;
    startup_only.read_only = true;
    data_source_ = declare_parameter<std::string>("data_source", "fake", startup_only);
    angle_unit_ = declare_parameter<std::string>("angle_unit", "degrees", startup_only); //角度单位
    const double rate = declare_parameter<double>("publish_rate_hz", 10.0, startup_only);
    joint_names_ = declare_parameter<std::vector<std::string>>(
      "joint_names", {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"},
      startup_only);
    const auto ip = declare_parameter<std::string>("sdk_ip", "127.0.0.1", startup_only);
    const auto port_value = declare_parameter<std::int64_t>("sdk_port", 12345, startup_only);
    const auto timeout_value = declare_parameter<std::int64_t>("timeout_ms", 1000, startup_only);

    // ROS 整数参数为 int64，先检查范围再转成 SDK 使用的 int。
    //std::invalid_argument函数：专门用来表示，传给函数的参数值不合法/无效
    if (port_value < 1 || port_value > 65535 || timeout_value < 1 || timeout_value > 600000) {
      throw std::invalid_argument("sdk_port must be 1..65535; timeout_ms must be 1..600000");
    } 
    const int port = static_cast<int>(port_value);
    const int timeout = static_cast<int>(timeout_value);

    if (data_source_ != "fake" && data_source_ != "sdk" && data_source_ != "command") {
      throw std::invalid_argument("data_source must be fake, sdk or command");
    }
    if (!std::isfinite(rate) || rate <= 0.0 || rate > 100.0) {
      throw std::invalid_argument("publish_rate_hz must be finite and in (0, 100]");
    }

    //初步确认关节名和angle_unit_输入的合法性
    episode_driver::validate_joint_names(joint_names_); 
    episode_driver::validate_angle_unit(angle_unit_);

    if (data_source_ == "command") {
      if (angle_unit_ != "radians") {
        throw std::invalid_argument("command source requires angle_unit=radians");
      }
      const auto topic = declare_parameter<std::string>("command_state_topic", "sim_joint_states", startup_only);
      // 收到运动后端的新状态触发：模拟用 sim_joint_states，SDK 用 sdk_joint_states。
      command_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
        topic, 10,
        std::bind(&JointStatePublisher::on_command_state, this, std::placeholders::_1));
    }

    // fake 模式根本不创建 SDK 客户端，因此不连接上位机。
    if (data_source_ == "sdk") {

      //EpisodeStateClient的构造函数会判断输入的参数在不在合法范围，在就创建，否则报错
      sdk_client_ = std::make_unique<episode::EpisodeStateClient>(ip, port, timeout); 
    }

    //创建JointState类型的publisher向joint_states(话题名)发布消息
    publisher_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / rate));
    //定时触发时执行回调函数，这里的回调函数是JointStatePublisher::timer_callback
    timer_ = create_wall_timer(period, std::bind(&JointStatePublisher::timer_callback, this));

    RCLCPP_INFO(
      get_logger(), "source=%s; input_unit=%s; output_unit=radians; requested_rate=%.1f Hz",
      data_source_.c_str(), angle_unit_.c_str(), rate);
    if (data_source_ == "sdk") {
      RCLCPP_INFO(
        get_logger(), "read-only SDK target=%s:%d; timeout=%d ms; verify joint mapping separately",
        ip.c_str(), port, timeout);
    }
  }

private:

  //检查运动后端的关节消息并缓存；保持原始读回时间戳，供定时器转发。
  void on_command_state(sensor_msgs::msg::JointState::ConstSharedPtr sample)
  {
    try {
      if (sample->name != joint_names_) {
        throw std::invalid_argument("backend joint names/order do not match configured names");
      }
      episode_driver::positions_from_raw(episode::json(sample->position), "radians");
      command_sample_ = sample;
      command_received_ = std::chrono::steady_clock::now();
    } catch (const std::exception & error) {
      command_sample_.reset();
      RCLCPP_WARN(get_logger(), "invalid backend state: %s", error.what());
    }
  }

  //独立读取模式：从 SDK 只读接口获取，或生成模拟数据；command 模式不调用本函数。
  episode::json read_angles()
  {
    if (sdk_client_) {
      // 唯一的设备请求：get_motor_angles。没有运动、夹爪或急停调用。
      return sdk_client_->get_motor_angles();
    }

    // 模拟上位机原始数据。六个关节缓慢变化，输出幅度均为 0.2 rad。
    const double seconds = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - fake_start_).count();
    std::vector<double> values;
    for (std::size_t i = 0; i < 6; ++i) {
      double value = 0.2 * std::sin(seconds + static_cast<double>(i) * 0.3);
      if (angle_unit_ == "degrees") {
        value *= 180.0 / episode_driver::kPi;
      }
      values.push_back(value);
    }
    return values;
  }

  //该回调函数的作用：读取 -> 校验/转弧度 -> 填消息 -> 发布
  void timer_callback()
  {
    try {
      if (data_source_ == "command") {
        if (!command_sample_ || std::chrono::steady_clock::now() - command_received_ >
          std::chrono::milliseconds(500))
        {
          throw std::runtime_error("missing or stale backend state");
        }
        // 保留后端样本的时间戳，重复转发不能把旧读数标成新读数。
        publisher_->publish(*command_sample_);
        return;
      }
      //读取角度
      const auto raw = read_angles(); 
      //校验原始数组，并转为 ROS 使用的弧度
      const auto positions = episode_driver::positions_from_raw(raw, angle_unit_); 
      sensor_msgs::msg::JointState message;
      // SDK 没有提供设备采样时间；此处标记成功读取后的节点接收时间。
      message.header.stamp = now();
      message.name = joint_names_;
      message.position = positions;
      // SDK 仅返回位置；没有依据时不伪造速度、力矩，保留为空。
      publisher_->publish(message);
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "source=%s; published 6 joints; joint1=%.3f rad",
        data_source_.c_str(), message.position.front());
    } catch (const std::exception & error) {
      // 失败时跳过本轮，不发布零值、不重复发布上一轮，不自动切换 fake。
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "source=%s; skipped sample: %s", data_source_.c_str(), error.what());
    }
  }

};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    rclcpp::spin(std::make_shared<JointStatePublisher>());
  } catch (const std::exception & error) {
    std::cerr << "state publisher setup failed: " << error.what() << std::endl;
    exit_code = 2;
  }
  rclcpp::shutdown();
  return exit_code;
}
