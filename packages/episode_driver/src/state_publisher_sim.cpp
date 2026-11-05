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

//SimJointStatePublisher类：创建机械臂6个joint的相关内容
class SimJointStatePublisher : public rclcpp::Node
{
private:
  std::string data_source_;
  std::string angle_unit_;
  std::vector<std::string> joint_names_;
  std::chrono::steady_clock::time_point fake_start_ = std::chrono::steady_clock::now();
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  //独立模拟入口：fake 生成摆动数据，command 接收模拟运动后端状态。
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr command_subscription_;
  sensor_msgs::msg::JointState::ConstSharedPtr command_sample_;
  std::chrono::steady_clock::time_point command_received_;


public:
  SimJointStatePublisher() : Node("episode_state_publisher") //节点episode_state_publisher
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
    if (data_source_ != "fake" && data_source_ != "command") {
      throw std::invalid_argument("data_source must be fake or command");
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
      //收到 sim_joint_states 时触发，不连接真实 SDK。
      command_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
        topic, 10,
        std::bind(&SimJointStatePublisher::on_command_state, this, std::placeholders::_1));
    }

    //创建JointState类型的publisher向joint_states(话题名)发布消息
    publisher_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / rate));
    //定时触发时执行回调函数，这里的回调函数是SimJointStatePublisher::timer_callback
    timer_ = create_wall_timer(period, std::bind(&SimJointStatePublisher::timer_callback, this));

    RCLCPP_INFO(
      get_logger(), "source=%s; input_unit=%s; output_unit=radians; requested_rate=%.1f Hz",
      data_source_.c_str(), angle_unit_.c_str(), rate);

  }

private:

  //检查模拟运动后端的关节消息并缓存；保持模拟来源时间戳，供定时器转发。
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

  //生成模拟角度；command 模式转发模拟运动后端的状态，不调用本函数。
  episode::json read_angles()
  {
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

  //定时回调：fake 生成模拟样本并转弧度；command 则保留时间戳转发模拟后端缓存。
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
      //此处记录模拟样本生成时刻，不代表设备采样时间。
      message.header.stamp = now();
      message.name = joint_names_;
      message.position = positions;
      //这里只模拟位置，不额外伪造速度或力矩。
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
    rclcpp::spin(std::make_shared<SimJointStatePublisher>());
  } catch (const std::exception & error) {
    std::cerr << "state publisher setup failed: " << error.what() << std::endl;
    exit_code = 2;
  }
  rclcpp::shutdown();
  return exit_code;
}
