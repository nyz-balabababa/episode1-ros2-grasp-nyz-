#include <exception>
#include <functional>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "episode_driver/joint_mapping.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

class JointStateMapper : public rclcpp::Node
{
public:
  JointStateMapper() : Node("joint_state_mapper")
  {
    rcl_interfaces::msg::ParameterDescriptor startup_only;
    startup_only.read_only = true;
    const auto sources = declare_parameter<std::vector<std::string>>(
      "source_joint_names", {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"},
      startup_only);
    const auto targets = declare_parameter<std::vector<std::string>>(
      "target_joint_names",
      {"demo_joint1", "demo_joint2", "demo_joint3", "demo_joint4", "demo_joint5", "demo_joint6"},
      startup_only);
    const auto directions = declare_parameter<std::vector<double>>(
      "directions", {1.0, 1.0, 1.0, 1.0, 1.0, 1.0}, startup_only);
    const auto offsets = declare_parameter<std::vector<double>>(
      "zero_offsets_rad", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}, startup_only);
    mapping_ = std::make_unique<episode_driver::JointMapping>(
      sources, targets, directions, offsets);

    publisher_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    subscription_ = create_subscription<sensor_msgs::msg::JointState>(
      "raw_joint_states", 10, std::bind(&JointStateMapper::on_state, this, std::placeholders::_1));
    RCLCPP_INFO(
      get_logger(), "mapping raw_joint_states -> joint_states; input/output radians; "
      "q_target = direction * q_source + zero_offset");
  }

private:
  void on_state(const sensor_msgs::msg::JointState::ConstSharedPtr source)
  {
    try {
      sensor_msgs::msg::JointState target;
      // 保留原始接收时间，不在映射时伪造一次新的采样时间。
      target.header = source->header;
      target.name = mapping_->target_names();
      target.position = mapping_->apply(source->name, source->position);
      // D03 来源只提供位置；本阶段不映射未知的速度、力矩。
      publisher_->publish(target);
    } catch (const std::exception & error) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "skipped unmappable sample: %s", error.what());
    }
  }

  std::unique_ptr<episode_driver::JointMapping> mapping_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscription_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<JointStateMapper>());
  } catch (const std::exception & error) {
    std::cerr << "joint mapping setup failed: " << error.what() << std::endl;
    result = 2;
  }
  rclcpp::shutdown();
  return result;
}
