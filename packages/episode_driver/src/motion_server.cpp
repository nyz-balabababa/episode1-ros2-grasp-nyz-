#include <algorithm>
#include <chrono>
#include <functional>
#include <iostream>
#include <memory>
#include <stdexcept>

#include "episode_driver/fake_motion_backend.hpp"
#include "episode_interfaces/action/move_joints.hpp"
#include "episode_interfaces/srv/set_gripper.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

class MotionServer : public rclcpp::Node
{
  using Move = episode_interfaces::action::MoveJoints;
  using Handle = rclcpp_action::ServerGoalHandle<Move>;
  using Gripper = episode_interfaces::srv::SetGripper;
  using Clock = std::chrono::steady_clock;

public:
  MotionServer() : Node("episode_motion_server") //节点名称：episode_motion_server
  {
    //startup：ParameterDescriptor 类型的局部对象，一份“ROS 参数的描述和约束配置”
    rcl_interfaces::msg::ParameterDescriptor startup;
    //接下来声明的参数可以在启动时指定，但声明后不能通过 ROS 参数接口修改。
    startup.read_only = true;

    //fail_after_ticks：ROS 参数名，外部通过这个名字设置
    //在当前节点声明一个整数参数 fail_after_ticks，默认值为 -1，使用 startup 中的约束，并把最终采用的值返回给成员变量 fail_after_ticks_
    fail_after_ticks_ = declare_parameter<int>("fail_after_ticks", -1, startup);
    if (fail_after_ticks_ < -1) {throw std::invalid_argument("fail_after_ticks must be >= -1");}

    using namespace std::placeholders;

    //Service 适合“一次请求、一次响应”；Action 适合“提交一个任务，持续了解进度，并可请求取消”
    //创建action服务端并注册回调(客户端请求触发)，服务端名称：move_joints
    action_server_ = rclcpp_action::create_server<Move>(
      this, "move_joints", std::bind(&MotionServer::handle_goal, this, _1, _2),
      std::bind(&MotionServer::handle_cancel, this, _1),
      std::bind(&MotionServer::handle_accepted, this, _1));

    //创建service服务端并注册回调(客户端请求触发)，服务端名称：set_gripper
    gripper_service_ = create_service<Gripper>(
      "set_gripper", std::bind(&MotionServer::set_gripper, this, _1, _2));

    //创建发布者，话题名称：sim_joint_states
    state_publisher_ = create_publisher<sensor_msgs::msg::JointState>("sim_joint_states", 10);

    //创建定时器触发回调，发布状态
    timer_ = create_wall_timer(std::chrono::milliseconds(50),
      std::bind(&MotionServer::execute_step, this));
    RCLCPP_INFO(get_logger(), "SIMULATION ONLY: move_joints Action, set_gripper Service");
  }

private:
  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const Move::Goal> goal)
  {
    try {
      episode_driver::FakeMotionBackend::validate_goal(goal->positions, goal->speed_rad_s);
      if (busy_) {throw std::invalid_argument("another motion goal is active");}
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "REJECTED: %s", e.what());
      return rclcpp_action::GoalResponse::REJECT;
    }
    // Reserve here so a second goal cannot enter between acceptance callbacks.
    busy_ = true;
    RCLCPP_INFO(get_logger(), "ACCEPTED: six simulated joint targets");
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  void handle_accepted(const std::shared_ptr<Handle> goal)
  {
    active_ = goal;
    backend_.start(goal->get_goal()->positions, goal->get_goal()->speed_rad_s);
    ticks_ = 0;
    previous_tick_ = Clock::now();
    RCLCPP_INFO(get_logger(), "EXECUTING: simulator started");
    // Unlike the example, work runs in short timer steps, not a detached thread.
  }

  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<Handle> goal)
  {
    if (goal != active_) {return rclcpp_action::CancelResponse::REJECT;}
    RCLCPP_INFO(get_logger(), "CANCEL ACCEPTED: next timer step will stop simulator");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  std::shared_ptr<Move::Result> make_result(const std::string & message)
  {
    auto result = std::make_shared<Move::Result>();
    result->message = message;
    result->final_positions = backend_.positions();
    return result;
  }

  void release_goal()
  {
    backend_.stop();
    active_.reset();
    busy_ = false;
  }

  void execute_step()
  {
    const auto current = Clock::now();
    if (active_) {
      try {
        //任务正在被取消
        if (active_->is_canceling()) {
          backend_.stop();
          active_->canceled(make_result("simulated motion canceled; position held"));
          RCLCPP_INFO(get_logger(), "CANCELED");
          release_goal();
        } else {
          //按配置注入模拟执行故障
          if (fail_after_ticks_ >= 0 && ticks_ >= fail_after_ticks_) {
            throw std::runtime_error("injected simulated backend failure");
          }

          const double dt = std::chrono::duration<double>(current - previous_tick_).count();
          //step():根据速度和经过的时间，把六个模拟关节各自向目标推进一小步。
          backend_.step(std::min(dt, 0.1));
          ++ticks_;

          //创建反馈消息，填入六关节当前位置及最大的绝对角度误差（rad）
          auto feedback = std::make_shared<Move::Feedback>();
          feedback->current_positions = backend_.positions();
          feedback->max_error_rad = backend_.max_error();

          //把反馈发送给客户端观察进度；模拟位置由服务端后端更新
          active_->publish_feedback(feedback);

          //任务完成，打印日志，释放goal
          if (feedback->max_error_rad <= 0.001) {
            active_->succeed(make_result("simulated target reached within 0.001 rad"));
            RCLCPP_INFO(get_logger(), "SUCCEEDED: target reached");
            release_goal();
          }
        }
      } catch (const std::exception & e) {
        backend_.stop();
        active_->abort(make_result(e.what()));
        RCLCPP_ERROR(get_logger(), "ABORTED: %s", e.what());
        release_goal();
      }
    }
    previous_tick_ = current;
    //发布当前状态
    publish_state();
  }

  //发布状态
  void publish_state()
  {
    sensor_msgs::msg::JointState state;
    state.header.stamp = now();
    state.name = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
    state.position = backend_.positions();
    state_publisher_->publish(state);
  }

  //读取用户要求的开度，交给模拟后端处理，再填写响应
  void set_gripper(const Gripper::Request::SharedPtr request,
    const Gripper::Response::SharedPtr response)
  {
    try {
      backend_.set_gripper(request->opening);
      response->success = true;
      response->message = "simulated opening set; not evidence of grasping an object";
    } catch (const std::exception & e) {
      response->success = false;
      response->message = e.what();
    }
    response->current_opening = backend_.gripper();
  }

  episode_driver::FakeMotionBackend backend_;
  rclcpp_action::Server<Move>::SharedPtr action_server_;
  rclcpp::Service<Gripper>::SharedPtr gripper_service_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr state_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::shared_ptr<Handle> active_;
  Clock::time_point previous_tick_ = Clock::now();
  bool busy_ = false;
  int ticks_ = 0;
  int fail_after_ticks_ = -1;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    // Default single-threaded executor serializes goal, cancel, service and timer callbacks.
    rclcpp::spin(std::make_shared<MotionServer>());
  } catch (const std::exception & e) {
    std::cerr << "motion server failed: " << e.what() << std::endl;
    code = 2;
  }
  rclcpp::shutdown();
  return code;
}
