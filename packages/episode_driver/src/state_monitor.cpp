#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <iostream>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

// D06: observe state freshness. READY means fresh valid data, not hardware safety.
class StateMonitor : public rclcpp::Node
{
  using Clock = std::chrono::steady_clock;
  using State = sensor_msgs::msg::JointState;
  using Status = diagnostic_msgs::msg::DiagnosticStatus;

public:
  StateMonitor() : Node("episode_state_monitor")
  {
    rcl_interfaces::msg::ParameterDescriptor startup;
    startup.read_only = true;
    hardware_id_ = declare_parameter<std::string>("hardware_id", "software_simulation", startup);
    timeout_s_ = declare_parameter<double>("state_timeout_s", 0.75, startup);

    //判断时间是不是有限值且在不在合法范围内
    if (!std::isfinite(timeout_s_) || timeout_s_ < 0.2 || timeout_s_ > 60.0) {
      throw std::invalid_argument("state_timeout_s must be finite and in [0.2, 60]");
    }

    // Keep the latest health report for subscribers that join after a transition.
    /*
    创建发布者；100ms 定时器触发 publish_health，往话题 state_health 发布信息
    rclcpp::QoS(1)：采用“保留最近消息”的方式，最多保留最近 1 条消息
    .transient_local()：为后加入的订阅者保留历史消息
    */
    publisher_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "state_health", rclcpp::QoS(1).transient_local());

    subscription_ = create_subscription<State>("raw_joint_states", 10,
      std::bind(&StateMonitor::on_state, this, std::placeholders::_1));

    timer_ = create_wall_timer(std::chrono::milliseconds(100),
      std::bind(&StateMonitor::publish_health, this));
  }

private:
  /*
  接收 raw_joint_states 消息，检查六关节名称和位置数据是否合法。
  新的合法样本：记录样本时间戳和本机接收时刻，清除错误标记。
  重复时间戳：直接忽略，不刷新接收时刻，避免旧数据被当成新数据。
  非法数据或时间戳倒退：记录错误标记和原因。
  本函数只更新监控记录，健康状态由定时回调 publish_health() 判断并发布。
  */
  void on_state(State::ConstSharedPtr message)
  {
    try {
      if (message->name.size() != 6 || message->position.size() != 6) {
        throw std::invalid_argument("expected six joint names and positions");
      }
      //set是个类，存放不重复的字符串，这里用来检查关节名是否重复
      std::set<std::string> unique;
      for (std::size_t i = 0; i < 6; ++i) {
        //判断名称是否为空||名称是否重复||角度是否为有效的有限数值
        /*
        insert：向set容器插入一个元素,返回包含新成员的结果
        unique.insert(message->name[i]).second:查看是否插入了新元素
        */
        if (message->name[i].empty() || !unique.insert(message->name[i]).second ||
          !std::isfinite(message->position[i]))
        {
          throw std::invalid_argument("invalid names or non-finite positions");
        }
      }
      //取得消息的时间戳并转成对应的纳秒数
      const auto stamp = rclcpp::Time(message->header.stamp).nanoseconds();
      // D03 can relay the same cached sample more than once. A duplicate is not new data.
      if (seen_ && stamp == last_stamp_) {return;}
      if (seen_ && stamp < last_stamp_) {
        throw std::invalid_argument("sample timestamp moved backwards");
      }
      last_stamp_ = stamp;
      last_received_ = Clock::now();
      seen_ = true;
      invalid_ = false;
      reason_.clear();
    } catch (const std::exception & error) {
      invalid_ = true;
      reason_ = error.what();
    }
  }

  //查看记录，生成并发布一份健康报告
  void publish_health()
  {
    Status status;
    //获取节点的完整限定名
    status.name = get_fully_qualified_name();

    status.hardware_id = hardware_id_;

    //计算数据多久没更新
    const double age = seen_ ? std::chrono::duration<double>(
      Clock::now() - last_received_).count() : -1.0;

    //按优先级判断健康状态
    if (invalid_) {
      status.level = Status::ERROR;
      status.message = "INVALID";
    } else if (!seen_) {
      status.level = Status::WARN;
      status.message = "WAITING";
    } else if (age > timeout_s_) {
      status.level = Status::ERROR;
      status.message = "STALE";
    } else {
      status.level = Status::OK;
      status.message = "READY";
    }

    //给报告补充详细信息
    diagnostic_msgs::msg::KeyValue age_value;
    age_value.key = "last_unique_sample_age_s";
    age_value.value = seen_ ? std::to_string(age) : "no valid sample";
    status.values.push_back(age_value);

    //追加错误原因
    diagnostic_msgs::msg::KeyValue reason;
    reason.key = "detail";
    reason.value = reason_;
    status.values.push_back(reason);
    //只有状态变化时才打印日志
    if (status.message != previous_status_) {
      RCLCPP_INFO(get_logger(), "state health: %s", status.message.c_str());
      previous_status_ = status.message;
    }

    //把报告装进消息并发布
    diagnostic_msgs::msg::DiagnosticArray message;
    message.header.stamp = now();
    message.status.push_back(status);
    publisher_->publish(message);
  }

  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr publisher_;
  rclcpp::Subscription<State>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
  double timeout_s_ = 0.75;
  bool seen_ = false;
  bool invalid_ = false;
  std::int64_t last_stamp_ = 0;
  Clock::time_point last_received_;
  std::string hardware_id_;
  std::string reason_;
  std::string previous_status_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {rclcpp::spin(std::make_shared<StateMonitor>());}
  catch (const std::exception & e) {
    std::cerr << "state monitor setup failed: " << e.what() << std::endl;
    result = 2;
  }
  rclcpp::shutdown();
  return result;
}
