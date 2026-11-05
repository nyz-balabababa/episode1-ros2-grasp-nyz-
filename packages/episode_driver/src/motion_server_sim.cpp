#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <iostream>
#include <memory>
#include <limits>
#include <vector>
#include <stdexcept>

#include "episode_driver/fake_motion_backend.hpp"
#include "episode_interfaces/action/move_joints.hpp"
#include "episode_interfaces/srv/set_gripper.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_srvs/srv/set_bool.hpp"

class SimMotionServer : public rclcpp::Node
{
  using Move = episode_interfaces::action::MoveJoints;
  using Handle = rclcpp_action::ServerGoalHandle<Move>;
  using Gripper = episode_interfaces::srv::SetGripper;
  using Clock = std::chrono::steady_clock;
  using Toggle = std_srvs::srv::SetBool;

public:
  SimMotionServer() : Node("episode_motion_server") //节点名称：episode_motion_server
  {
    //startup：ParameterDescriptor 类型的局部对象，一份“ROS 参数的描述和约束配置”
    rcl_interfaces::msg::ParameterDescriptor startup;
    //接下来声明的参数可以在启动时指定，但声明后不能通过 ROS 参数接口修改。
    startup.read_only = true;

    //fail_after_ticks：ROS 参数名，外部通过这个名字设置
    //在当前节点声明一个整数参数 fail_after_ticks，默认值为 -1，使用 startup 中的约束，并把最终采用的值返回给成员变量 fail_after_ticks_
    fail_after_ticks_ = declare_parameter<int>("fail_after_ticks", -1, startup);
    if (fail_after_ticks_ < -1) {throw std::invalid_argument("fail_after_ticks must be >= -1");}

    goal_timeout_s_ = declare_parameter<double>("goal_timeout_s", 30.0, startup);
    if (!std::isfinite(goal_timeout_s_) || goal_timeout_s_ <= 0.0 || goal_timeout_s_ > 600.0) {
      throw std::invalid_argument("goal_timeout_s must be finite and in (0, 600]");
    }
    using namespace std::placeholders;

    //Service 适合“一次请求、一次响应”；Action 适合“提交一个任务，持续了解进度，并可请求取消”
    //创建action服务端并注册回调(客户端请求触发)，服务端名称：move_joints
    action_server_ = rclcpp_action::create_server<Move>(
      this, "move_joints", std::bind(&SimMotionServer::handle_goal, this, _1, _2),
      std::bind(&SimMotionServer::handle_cancel, this, _1),
      std::bind(&SimMotionServer::handle_accepted, this, _1));


    //独立模拟入口：这里的夹爪响应和故障注入不操作真实设备。
    gripper_service_ = create_service<Gripper>(
      "set_gripper", std::bind(&SimMotionServer::set_gripper, this, _1, _2));
    connection_service_ = create_service<Toggle>("set_simulated_connection",
      std::bind(&SimMotionServer::set_simulated_connection, this, _1, _2));
    stall_service_ = create_service<Toggle>("set_simulated_stall",
      std::bind(&SimMotionServer::set_simulated_stall, this, _1, _2));
    state_publisher_ = create_publisher<sensor_msgs::msg::JointState>("sim_joint_states", 10);
    //50ms 定时器只推进内存模拟位置并发布模拟状态。
    timer_ = create_wall_timer(std::chrono::milliseconds(50),
      std::bind(&SimMotionServer::execute_step, this));
    RCLCPP_INFO(get_logger(), "backend=sim; standalone simulation only; no SDK or hardware writes");
  }

private:
  //收到模拟运动目标请求，决定接受或拒绝；不允许传入 SDK 速度比例。
  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const Move::Goal> goal)
  {
    try {
      if (goal->speed_ratio != 0.0) {throw std::invalid_argument("simulation uses speed_rad_s, not speed_ratio");}
      episode_driver::FakeMotionBackend::validate_goal(goal->positions, goal->speed_rad_s);
      if (!simulated_connected_) {throw std::invalid_argument("simulator disconnected");}
      if (busy_) {throw std::invalid_argument("another motion goal is active");}
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "REJECTED: %s", e.what());
      return rclcpp_action::GoalResponse::REJECT;
    }
    busy_ = true;
    RCLCPP_INFO(get_logger(), "ACCEPTED: six simulated joint targets");
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  //模拟目标接受后，保存任务并设置内存目标；后续定时器逐步推进位置。
  void handle_accepted(const std::shared_ptr<Handle> goal)
  {
    active_ = goal;
    backend_.start(goal->get_goal()->positions, goal->get_goal()->speed_rad_s);
    ticks_ = 0;
    previous_tick_ = Clock::now();
    goal_started_ = previous_tick_;
    connection_lost_during_goal_ = false;
    RCLCPP_INFO(get_logger(), "EXECUTING: simulated task started");
  }

  //收到客户端的取消请求，决定是否允许取消
  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<Handle> goal)
  {
    if (goal != active_) {return rclcpp_action::CancelResponse::REJECT;}
    RCLCPP_INFO(get_logger(), "CANCEL ACCEPTED: next timer step will process stop");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  //构造模拟结果：说明与模拟位置；不表示设备实际读回。
  std::shared_ptr<Move::Result> make_result(const std::string & message)
  {
    auto result = std::make_shared<Move::Result>();
    result->message = message;
    result->final_positions = backend_.positions();
    return result;
  }

  //停止内存模拟运动，释放本地 goal，允许下一任务。
  void release_goal()
  {
    backend_.stop();
    active_.reset();
    busy_ = false;
  }

  //50ms 定时回调：检查模拟取消/故障，推进内存位置，发布反馈与状态。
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
          //当前断连，或本任务执行期间曾经发生过断连。
          if (!simulated_connected_ || connection_lost_during_goal_) {
            throw std::runtime_error("simulator disconnected");
          }
          //运动任务超时：不是连接建立超时。
          if (std::chrono::duration<double>(current - goal_started_).count() >= goal_timeout_s_) {
            throw std::runtime_error("motion task timeout");
          }
          //按配置注入模拟执行故障
          if (fail_after_ticks_ >= 0 && ticks_ >= fail_after_ticks_) {
            throw std::runtime_error("injected simulated backend failure");
          }

          const double dt = std::chrono::duration<double>(current - previous_tick_).count();
          //step():根据速度和经过的时间，把六个模拟关节各自向目标推进一小步。
          if (!simulated_stalled_) {backend_.step(std::min(dt, 0.1));}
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
        active_->abort(make_result(e.what())); //what()：返回解释的message
        RCLCPP_ERROR(get_logger(), "ABORTED: %s", e.what());
        release_goal();
      }
    }
    previous_tick_ = current;
    //发布当前状态
    publish_state();
  }

  //发布模拟状态：连接有效时每周期生成新样本，卡住时位置不变但样本仍更新。
  void publish_state()
  {
    // A simulated link loss suppresses samples; it does not fabricate zero joints.
    if (!simulated_connected_) {return;}
    sensor_msgs::msg::JointState state;
    state.header.stamp = now();
    state.name = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
    state.position = backend_.positions();
    state_publisher_->publish(state);
  }

  //模拟连接
  void set_simulated_connection(const Toggle::Request::SharedPtr request,
    const Toggle::Response::SharedPtr response)
  {
    simulated_connected_ = request->data;//request->data是个bool量，是客户端的输入
    if (!simulated_connected_) {
      backend_.stop();
      //如果断连发生时还有活动任务，就记录“这个任务执行期间发生过断连”
      if (active_) {connection_lost_during_goal_ = true;}
    }
    response->success = true;  //客户端请求设置成功，和任务是否完成没关系
    response->message = simulated_connected_ ? "simulated connection restored" :
      "simulated connection disabled; active goal will terminate on next step";
  }

  //模拟停滞
  void set_simulated_stall(const Toggle::Request::SharedPtr request,
    const Toggle::Response::SharedPtr response)
  {
    simulated_stalled_ = request->data;
    response->success = true;
    response->message = simulated_stalled_ ? "simulated motion stalled; samples remain fresh" :
      "simulated stall cleared; ended goals are not restarted";
  }

  //读取用户要求的开度，交给模拟后端处理，再填写响应
  void set_gripper(const Gripper::Request::SharedPtr request,
    const Gripper::Response::SharedPtr response)
  {
    try {
      if (!simulated_connected_) {throw std::runtime_error("simulator disconnected");}
      backend_.set_gripper(request->opening);
      response->success = true;
      response->message = "simulated opening set; not evidence of grasping an object";
    } catch (const std::exception & e) {
      response->success = false;
      response->message = e.what();
    }
    response->current_opening = backend_.gripper();
    response->current_opening_valid = true;
    response->commanded_opening = response->success ? request->opening : backend_.gripper();
  }


  //active_：模拟任务句柄；backend_：内存中的模拟位置、目标、速度和夹爪开度。
  episode_driver::FakeMotionBackend backend_;
  rclcpp_action::Server<Move>::SharedPtr action_server_;
  rclcpp::Service<Gripper>::SharedPtr gripper_service_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr state_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::shared_ptr<Handle> active_;
  bool busy_ = false;
  double goal_timeout_s_ = 30.0;
  Clock::time_point goal_started_;
  Clock::time_point previous_tick_ = Clock::now();
  int ticks_ = 0;
  int fail_after_ticks_ = -1;
  bool simulated_connected_ = true; //模拟连接
  bool simulated_stalled_ = false; //模拟停滞
  bool connection_lost_during_goal_ = false; //目标执行期间连接丢失
  rclcpp::Service<Toggle>::SharedPtr connection_service_;
  rclcpp::Service<Toggle>::SharedPtr stall_service_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    //默认单线程执行器串行处理模拟目标、取消、服务和定时回调。
    rclcpp::spin(std::make_shared<SimMotionServer>());
  } catch (const std::exception & e) {
    std::cerr << "motion server failed: " << e.what() << std::endl;
    code = 2;
  }
  rclcpp::shutdown();
  return code;
}
