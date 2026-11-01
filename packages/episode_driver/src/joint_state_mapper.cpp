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
    //declare_parameter：设置默认参数。原节点，目标节点，方向，偏移量
    rcl_interfaces::msg::ParameterDescriptor startup_only; //创建参数描述对象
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
    
    //如果参数都合法，就创建JointMapping类型的指针mapping_
    mapping_ = std::make_unique<episode_driver::JointMapping>(sources, targets, directions, offsets);

    //创建发布者和订阅者，订阅者会调用回调函数on_state，发布者往joint_states频道发东西，订阅者往raw_joint_states频道收东西
    publisher_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    subscription_ = create_subscription<sensor_msgs::msg::JointState>(
      "raw_joint_states", 10, std::bind(&JointStateMapper::on_state, this, std::placeholders::_1));
    RCLCPP_INFO(
      get_logger(), "mapping raw_joint_states -> joint_states; input/output radians; "
      "q_target = direction * q_source + zero_offset");
  }

private:
  //收到数据 → 映射 → 发布
  void on_state(const sensor_msgs::msg::JointState::ConstSharedPtr source) //source是个指针
  {
    try {
      sensor_msgs::msg::JointState target;
      // 保留原始接收时间，不在映射时伪造一次新的采样时间。
      target.header = source->header;
      //用mapping调用JointMapping类里的函数target_names，返回target_
      target.name = mapping_->target_names(); 
      //用mapping调用JointMapping类里的函数apply,检验合法性并将position的值存到一个数组里；非法就throw
      target.position = mapping_->apply(source->name, source->position); 

      //创建publish，发布映射后的消息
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
