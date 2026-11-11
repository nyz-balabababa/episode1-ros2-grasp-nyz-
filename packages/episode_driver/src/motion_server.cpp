#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <iostream>
#include <memory>
#include <limits>
#include <vector>
#include <stdexcept>

#include "episode_driver/sdk_motion_backend.hpp"
#include "episode_interfaces/action/move_joints.hpp"
#include "episode_interfaces/srv/set_gripper.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_srvs/srv/set_bool.hpp"

class MotionServer : public rclcpp::Node
{
  using Move = episode_interfaces::action::MoveJoints;
  using Handle = rclcpp_action::ServerGoalHandle<Move>;
  using Gripper = episode_interfaces::srv::SetGripper;
  using Clock = std::chrono::steady_clock;
  using Toggle = std_srvs::srv::SetBool;

public:
  MotionServer() : Node("episode_motion_server") //节点名称：episode_motion_server
  {
    //startup：ParameterDescriptor 类型的局部对象，一份“ROS 参数的描述和约束配置”
    rcl_interfaces::msg::ParameterDescriptor startup;
    //接下来声明的参数可以在启动时指定，但声明后不能通过 ROS 参数接口修改。
    startup.read_only = true;

    goal_timeout_s_ = declare_parameter<double>("goal_timeout_s", 30.0, startup);
    if (!std::isfinite(goal_timeout_s_) || goal_timeout_s_ <= 0.0 || goal_timeout_s_ > 600.0) {
      throw std::invalid_argument("goal_timeout_s must be finite and in (0, 600]");
    }
    // 主服务端只使用 SDK；模拟运动已移到 motion_server_sim.cpp。
    // backend 参数只用于拒绝旧的 sim 启动方式，不再选择运行分支。
    if (declare_parameter<std::string>("backend", "sdk", startup) != "sdk") {
      throw std::invalid_argument("motion_server is SDK-only; use motion_server_sim for simulation");
    }
    configure_sdk(startup);
    using namespace std::placeholders;

    //Service 适合“一次请求、一次响应”；Action 适合“提交一个任务，持续了解进度，并可请求取消”
    //创建action服务端并注册回调(客户端请求触发)，服务端名称：move_joints
    action_server_ = rclcpp_action::create_server<Move>(
      this, "move_joints", std::bind(&MotionServer::handle_goal, this, _1, _2),
      std::bind(&MotionServer::handle_cancel, this, _1),
      std::bind(&MotionServer::handle_accepted, this, _1));


    //夹爪使用延迟响应；恢复服务只确认清除本地故障锁。
    gripper_service_ = create_service<Gripper>("set_gripper",
      std::bind(&MotionServer::set_sdk_gripper, this, _1, _2, _3));
    recovery_service_ = create_service<Toggle>("acknowledge_sdk_recovery",
      std::bind(&MotionServer::acknowledge_sdk_recovery, this, _1, _2));

    //只在成功收取新的 SDK 关节样本时，向 sdk_joint_states 发布。
    state_publisher_ = create_publisher<sensor_msgs::msg::JointState>("sdk_joint_states", 10);
    //50ms 定时器触发 execute_step，再进入 execute_sdk_step 收取结果并管理任务。
    timer_ = create_wall_timer(std::chrono::milliseconds(50),
      std::bind(&MotionServer::execute_step, this));
    RCLCPP_INFO(get_logger(), "backend=sdk; move_joints Action, set_gripper Service");
    RCLCPP_WARN(get_logger(), "SDK normal writes=%s; no automatic retry, emergency-stop reset or old-goal replay",
      sdk_backend_->commands_enabled() ? "ENABLED" : "DISABLED");
  }

private:
  //收到运动目标请求：检查 SDK 目标和当前状态；通过后占位，交框架触发 handle_accepted。
  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const Move::Goal> goal)
  {
    try {
      //判断goal合法
      sdk_backend_->validate_goal(goal->positions, goal->speed_rad_s, goal->speed_ratio);
      //判断sdk后端是否准备好
      require_sdk_ready();
      //如果当前有夹爪请求
      if (sdk_gripper_request_) {throw std::invalid_argument("SDK gripper request is active");}
      //如果正在处理别的关节活动
      if (busy_) {throw std::invalid_argument("another motion goal is active");}
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "REJECTED: %s", e.what());
      return rclcpp_action::GoalResponse::REJECT; //当goal请求时action服务端返回的响应
    }
    //提前占位，避免接受回调执行前又接下第二个运动目标。
    busy_ = true;
    RCLCPP_INFO(get_logger(), "ACCEPTED: six SDK joint targets");
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  //框架在目标接受后调用：保存任务和目标、重置观察记录，只安排一次后台 SDK 写请求。
  void handle_accepted(const std::shared_ptr<Handle> goal)
  {
    active_ = goal;
    sdk_target_ = goal->get_goal()->positions;
    sdk_target_samples_ = 0;
    sdk_command_ack_seen_ = false;
    sdk_stopping_ = false;
    goal_started_ = Clock::now();
    try {
      //检查运行条件->转换角度->看后台线程发送给上位机
      sdk_backend_->start(sdk_target_, goal->get_goal()->speed_rad_s, goal->get_goal()->speed_ratio);
    } catch (const std::exception & error) {
      begin_sdk_stop(std::string("SDK command submission failed: ") + error.what(), false);
    }
    RCLCPP_INFO(get_logger(), "EXECUTING: SDK task started");
    //本次回调结束不等于任务完成；ROS 定时器管理任务，限时 TCP 请求在后台运行。
  }

  //收到客户端的取消请求，决定是否允许取消
  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<Handle> goal)
  {
    if (goal != active_) {return rclcpp_action::CancelResponse::REJECT;}
    RCLCPP_INFO(get_logger(), "CANCEL ACCEPTED: next timer step will process stop");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  //返回结果(ptr)，包含说明和最近读回的位置；从未成功读回时保持空数组，不能伪造零位。
  std::shared_ptr<Move::Result> make_result(const std::string & message)
  {
    auto result = std::make_shared<Move::Result>();
    result->message = message;
    result->final_positions = sdk_backend_->positions();
    return result;
  }

  //释放本地 goal，清空 active_ 并允许下一任务；实际停止由专门的 SDK 停止流程处理。
  void release_goal()
  {
    active_.reset();
    busy_ = false;
  }

  //50ms 定时回调的统一入口：现在始终进入 SDK 流程，保留此层以对应原阅读路线和流程图。
  void execute_step()
  {
    execute_sdk_step();
  }

  // 读取 SDK 启动配置。写入默认关闭；启用时必须提供厂家关节坐标下的实际限位。
  void configure_sdk(const rcl_interfaces::msg::ParameterDescriptor & startup)
  {
    //创建结构体对象，设置参数
    episode_driver::SdkConfig config;
    config.ip = declare_parameter<std::string>("sdk_ip", "127.0.0.1", startup);
    const auto port = declare_parameter<int>("sdk_port", 12345, startup);
    const auto timeout = declare_parameter<int>("sdk_timeout_ms", 500, startup);
    if (port < 1 || port > 65535 || timeout < 1 || timeout > 5000) {
      throw std::invalid_argument("sdk_port must be 1..65535; sdk_timeout_ms must be 1..5000");
    }
    config.port = port;
    config.timeout_ms = timeout;
    config.angle_unit = declare_parameter<std::string>("sdk_angle_unit", "degrees", startup);
    config.motion_ack_policy = declare_parameter<std::string>("sdk_motion_ack_policy", "duration_seconds", startup);
    //厂家文档：夹爪返回 1 秒，急停返回 0.05 秒；仅检查响应，不据此声明实际到位/停止。
    config.ack_policy = declare_parameter<std::string>("sdk_ack_policy", "vendor_fixed_duration", startup);
    config.enable_commands = declare_parameter<bool>("sdk_enable_commands", false, startup);
    //仅现场明确批准后设置单点测试角度；默认 -1，不修改实际夹爪开闭端点或放开关节写入。
    config.gripper_probe_angle_deg = declare_parameter<int>("sdk_gripper_probe_angle_deg", -1, startup);
    config.max_speed_ratio = declare_parameter<double>("sdk_max_speed_ratio", 0.1, startup);
    config.lower_limits = declare_parameter<std::vector<double>>("sdk_lower_limits_rad", std::vector<double>{}, startup);
    config.upper_limits = declare_parameter<std::vector<double>>("sdk_upper_limits_rad", std::vector<double>{}, startup);
    config.gripper_closed_deg = declare_parameter<int>("sdk_gripper_closed_deg", -1, startup);
    config.gripper_open_deg = declare_parameter<int>("sdk_gripper_open_deg", -1, startup);

    //声明 ROS 参数，并把启动时采用的值保存到成员变量中
    sdk_state_timeout_s_ = declare_parameter<double>("sdk_state_timeout_s", 0.75, startup);
    sdk_stop_timeout_s_ = declare_parameter<double>("sdk_stop_timeout_s", 3.0, startup);
    sdk_tolerance_rad_ = declare_parameter<double>("sdk_goal_tolerance_rad", 0.01, startup);
    sdk_stop_tolerance_rad_ = declare_parameter<double>("sdk_stop_tolerance_rad", 0.0001, startup);
    if (!std::isfinite(sdk_state_timeout_s_) || sdk_state_timeout_s_ < 0.2 || sdk_state_timeout_s_ > 60.0 ||
      !std::isfinite(sdk_stop_timeout_s_) || sdk_stop_timeout_s_ < 0.2 || sdk_stop_timeout_s_ > 60.0 ||
      !std::isfinite(sdk_tolerance_rad_) || sdk_tolerance_rad_ <= 0.0 || sdk_tolerance_rad_ > 0.1 ||
      !std::isfinite(sdk_stop_tolerance_rad_) || sdk_stop_tolerance_rad_ <= 0.0 || sdk_stop_tolerance_rad_ > 0.01)
    {
      throw std::invalid_argument("invalid SDK state/stop timeout or goal tolerance");
    }
    sdk_backend_ = std::make_unique<episode_driver::SdkMotionBackend>(config);
    if (config.gripper_probe_angle_deg >= 0) {
      RCLCPP_WARN(get_logger(), "GRIPPER PROBE armed: one attempt at %d degrees; opening=1 is a test trigger, NOT calibrated full-open; normal writes disabled",
        config.gripper_probe_angle_deg);
    }
    RCLCPP_INFO(get_logger(), "SDK target=%s:%d; input_unit=%s; state output=radians; timeout=%d ms",
      config.ip.c_str(), config.port, config.angle_unit.c_str(), config.timeout_ms);
  }

  // 新任务必须有新鲜读回、无挂起请求，而且先前的执行故障已经由现场人员处理。
  void require_sdk_ready() const
  {
    if (sdk_fault_locked_) {throw std::runtime_error("SDK fault locked; physical recovery and acknowledgement required");}
    //fresh：判断消息是不是新鲜读回
    if (!sdk_backend_->fresh(sdk_state_timeout_s_)) {throw std::runtime_error("SDK state missing, invalid or stale");}
    //pending():写入/停止请求仍在执行或等待收取结果；不包含正常的后台读取。
    if (sdk_backend_->pending()) {throw std::runtime_error("SDK request pending");}
  }

  // 仅在现场已停止、排障和完成厂家必要复位后确认恢复；这里只清本地锁，不解急停。
  void acknowledge_sdk_recovery(const Toggle::Request::SharedPtr request,
    const Toggle::Response::SharedPtr response)
  {
    response->success = false;
    if (!request->data || active_ || sdk_gripper_request_ || sdk_backend_->pending() ||
      !sdk_backend_->fresh(sdk_state_timeout_s_))
    {
      response->message = "requires data=true, no pending task/request and fresh state; confirm physical recovery externally";
      return;
    }
    sdk_backend_->finish();
    sdk_fault_locked_ = false;
    response->success = true;
    response->message = "local fault lock cleared only; no emergency_stop(0), homing or motion sent";
  }

  // SDK Service 采用延迟响应：记下请求头和后台任务，定时器稍后填写响应。
  void set_sdk_gripper(const std::shared_ptr<rclcpp::Service<Gripper>> service,
    const std::shared_ptr<rmw_request_id_t> header, const Gripper::Request::SharedPtr request)
  {
    try {
      //判断当前驱动是否满足继续提交 SDK 操作的基本条件
      require_sdk_ready();
      //当前是否已有运动任务或夹爪请求正在处理。如果有，就拒绝新的夹爪请求。
      if (active_ || sdk_gripper_request_) {throw std::runtime_error("SDK motion/gripper task is active");}

      //安排后台夹爪 TCP 请求；command_ 保存完成结果，后续由定时器收取。
      sdk_backend_->set_gripper(request->opening);
      sdk_gripper_service_ = service;
      sdk_gripper_header_ = header;
      sdk_gripper_request_ = request;
      sdk_gripper_started_ = Clock::now();
    } catch (const std::exception & error) {
      Gripper::Response response;
      response.success = false;
      response.message = error.what();
      response.current_opening = std::numeric_limits<double>::quiet_NaN();
      response.current_opening_valid = false;
      response.commanded_opening = request->opening;
      service->send_response(*header, response);
    }
  }

  //填写夹爪 Service 的响应、发回 ROS 客户端，并清理保存的请求
  void reply_sdk_gripper(bool success, const std::string & message)
  {
    Gripper::Response response;
    response.success = success;
    response.message = message;
    response.current_opening = std::numeric_limits<double>::quiet_NaN();
    response.current_opening_valid = false;
    response.commanded_opening = sdk_gripper_request_->opening;
    sdk_gripper_service_->send_response(*sdk_gripper_header_, response);
    sdk_gripper_request_.reset();
    sdk_gripper_header_.reset();
    sdk_gripper_service_.reset();
  }

  // 取消/超时/故障：锁住后续写任务并安排 emergency_stop(1)，不把软件终止等同物理停止。
  void begin_sdk_stop(const std::string & reason, bool cancel)
  {
    if (sdk_stopping_) {return;}
    sdk_fault_locked_ = true;
    sdk_stopping_ = true;
    sdk_stop_cancel_ = cancel;
    sdk_stop_reason_ = reason;
    sdk_stop_started_ = Clock::now();
    sdk_stop_ack_seen_ = false;
    sdk_stable_samples_ = 0;
    sdk_backend_->request_stop();
    RCLCPP_WARN(get_logger(), "SDK stopping: %s", reason.c_str());
  }

  // 停止请求得到确认后，观察至少三个新的关节样本是否稳定；这不是厂家安全认证。
  void process_sdk_stop()
  {
    bool observed_stop = false;
    std::string detail;
    if (sdk_backend_->stop_done()) {
      if (!sdk_backend_->stop_error().empty()) {
        detail = "; stop request failed: " + sdk_backend_->stop_error() + "; physical state UNKNOWN";
      } else {
        if (!sdk_stop_ack_seen_) {
          sdk_stop_ack_seen_ = true;
          sdk_observed_version_ = sdk_backend_->sample_version();
          sdk_stop_positions_ = sdk_backend_->positions();
        }
        if (sdk_backend_->fresh(sdk_state_timeout_s_) &&
          sdk_backend_->sample_version() != sdk_observed_version_)
        {
          sdk_observed_version_ = sdk_backend_->sample_version();
          double change = 0.0;
          if (sdk_stop_positions_.size() != 6) {change = std::numeric_limits<double>::infinity();}
          else {
            for (std::size_t i = 0; i < 6; ++i) {
              change = std::max(change, std::abs(sdk_backend_->positions()[i] - sdk_stop_positions_[i]));
            }
          }
          if (change <= sdk_stop_tolerance_rad_) {++sdk_stable_samples_;}
          else {
            sdk_stop_positions_ = sdk_backend_->positions();
            sdk_stable_samples_ = 0;
          }
          observed_stop = sdk_stable_samples_ >= 3;
        }
        if (observed_stop) {detail = "; stop acknowledged and three new readbacks stable; local fault lock retained";}
      }
    }
    if (detail.empty() && std::chrono::duration<double>(Clock::now() - sdk_stop_started_).count() >= sdk_stop_timeout_s_) {
      detail = "; stop observation timeout; physical state UNKNOWN; local fault lock retained";
    }
    if (detail.empty()) {return;}
    const auto message = sdk_stop_reason_ + detail;
    if (active_) {
      if (sdk_stop_cancel_ && observed_stop) {active_->canceled(make_result(message));}
      else {active_->abort(make_result(message));}
      release_goal();
    }
    if (sdk_gripper_request_) {reply_sdk_gripper(false, message);}
    if (observed_stop) {sdk_backend_->finish();}
    sdk_stopping_ = false;
    RCLCPP_WARN(get_logger(), "%s", message.c_str());
  }

  /*
  收取后台结果 → 发布新状态 → 通过故障检查
  → 等命令确认 → 等后续新样本
  → 计算误差并反馈
  → 连续三个样本达标 → 返回成功、释放任务
  */
  void execute_sdk_step()
  {
    //收取后台线程处理关节设置的通信结果
    sdk_backend_->poll();
    if (!sdk_backend_->read_error().empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "SDK skipped state sample: %s", sdk_backend_->read_error().c_str());
    }
    const auto version = sdk_backend_->sample_version(); //返回样本版本号
    //有关节样本，发布
    if (version != sdk_published_version_) {
      sensor_msgs::msg::JointState state;
      state.header.stamp = now();  // 厂家未提供采样时刻，标记成功读取并收取结果的时刻。
      state.name = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
      state.position = sdk_backend_->positions();
      state_publisher_->publish(state);
      sdk_published_version_ = version;
    }

    if (sdk_stopping_) {process_sdk_stop(); return;}
    if (!active_ && !sdk_gripper_request_) {return;}

    if (active_ && active_->is_canceling()) {
      begin_sdk_stop("SDK motion cancellation requested", true);
    } else if (!sdk_backend_->fresh(sdk_state_timeout_s_)) {
      begin_sdk_stop("SDK state missing, invalid or stale: " + sdk_backend_->read_error(), false);
    } else if (std::chrono::duration<double>(Clock::now() -
        (active_ ? goal_started_ : sdk_gripper_started_)).count() >= goal_timeout_s_)
    {
      begin_sdk_stop("SDK task timeout", false);
    } else if (sdk_backend_->command_done() && !sdk_backend_->command_error().empty()) {
      begin_sdk_stop("SDK command result uncertain or rejected: " + sdk_backend_->command_error(), false);
    }
    if (sdk_stopping_) {return;}

    //处理夹爪的请求
    if (sdk_gripper_request_ && sdk_backend_->command_done()) {
      reply_sdk_gripper(true, "SDK command acknowledged; actual gripper opening and grasp UNKNOWN");
      sdk_backend_->finish();
      return;
    }
    //等待运动命令响应
    if (!active_ || !sdk_backend_->command_done()) {return;}
    //运动命令已响应但还没处理
    if (!sdk_command_ack_seen_) {
      sdk_command_ack_seen_ = true;
      sdk_observed_version_ = version;
      return;
    }
    //相同信息跳过，等新样本
    if (version == sdk_observed_version_) {return;}
    sdk_observed_version_ = version;
    auto feedback = std::make_shared<Move::Feedback>();
    feedback->current_positions = sdk_backend_->positions();
    feedback->max_error_rad = 0.0;
    for (std::size_t i = 0; i < 6; ++i) {
      feedback->max_error_rad = std::max(feedback->max_error_rad,
        std::abs(sdk_target_[i] - feedback->current_positions[i]));
    }
    active_->publish_feedback(feedback);
    sdk_target_samples_ = feedback->max_error_rad <= sdk_tolerance_rad_ ? sdk_target_samples_ + 1 : 0;
    if (sdk_target_samples_ >= 3) {
      active_->succeed(make_result("SDK target within tolerance for three new readbacks"));
      sdk_backend_->finish();
      release_goal();
    }
  }

  //active_：当前运动任务的句柄、状态，以及反馈/结果的返回通路。
  //sdk_backend_：启动时必定创建的 SDK 后端；对象存在不代表硬件连接成功。
  rclcpp_action::Server<Move>::SharedPtr action_server_;
  rclcpp::Service<Gripper>::SharedPtr gripper_service_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr state_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::shared_ptr<Handle> active_;
  bool busy_ = false;
  double goal_timeout_s_ = 30.0;
  Clock::time_point goal_started_;
  std::unique_ptr<episode_driver::SdkMotionBackend> sdk_backend_;
  rclcpp::Service<Toggle>::SharedPtr recovery_service_;
  std::shared_ptr<rclcpp::Service<Gripper>> sdk_gripper_service_;
  std::shared_ptr<rmw_request_id_t> sdk_gripper_header_;
  Gripper::Request::SharedPtr sdk_gripper_request_;
  Clock::time_point sdk_gripper_started_, sdk_stop_started_;
  double sdk_state_timeout_s_ = 0.75, sdk_stop_timeout_s_ = 3.0, sdk_tolerance_rad_ = 0.01;
  double sdk_stop_tolerance_rad_ = 0.0001;
  bool sdk_fault_locked_ = false, sdk_stopping_ = false, sdk_stop_cancel_ = false;
  bool sdk_stop_ack_seen_ = false, sdk_command_ack_seen_ = false;
  std::uint64_t sdk_published_version_ = 0, sdk_observed_version_ = 0;
  int sdk_target_samples_ = 0, sdk_stable_samples_ = 0;
  std::vector<double> sdk_target_, sdk_stop_positions_;
  std::string sdk_stop_reason_;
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
