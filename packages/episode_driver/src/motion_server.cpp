#include <algorithm>
#include <chrono>
#include <functional>
#include <iostream>
#include <memory>
#include <limits>
#include <vector>
#include <stdexcept>

#include "episode_driver/fake_motion_backend.hpp"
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

    //fail_after_ticks：ROS 参数名，外部通过这个名字设置
    //在当前节点声明一个整数参数 fail_after_ticks，默认值为 -1，使用 startup 中的约束，并把最终采用的值返回给成员变量 fail_after_ticks_
    fail_after_ticks_ = declare_parameter<int>("fail_after_ticks", -1, startup);
    if (fail_after_ticks_ < -1) {throw std::invalid_argument("fail_after_ticks must be >= -1");}

    goal_timeout_s_ = declare_parameter<double>("goal_timeout_s", 30.0, startup);
    if (!std::isfinite(goal_timeout_s_) || goal_timeout_s_ <= 0.0 || goal_timeout_s_ > 600.0) {
      throw std::invalid_argument("goal_timeout_s must be finite and in (0, 600]");
    }
    backend_mode_ = declare_parameter<std::string>("backend", "sim", startup);
    if (backend_mode_ != "sim" && backend_mode_ != "sdk") {
      throw std::invalid_argument("backend must be sim or sdk");
    }
    if (backend_mode_ == "sdk") {configure_sdk(startup);}
    using namespace std::placeholders;

    //Service 适合“一次请求、一次响应”；Action 适合“提交一个任务，持续了解进度，并可请求取消”
    //创建action服务端并注册回调(客户端请求触发)，服务端名称：move_joints
    action_server_ = rclcpp_action::create_server<Move>(
      this, "move_joints", std::bind(&MotionServer::handle_goal, this, _1, _2),
      std::bind(&MotionServer::handle_cancel, this, _1),
      std::bind(&MotionServer::handle_accepted, this, _1));


    if (sdk_backend_) {
      // SDK 模式
      gripper_service_ = create_service<Gripper>("set_gripper",
        std::bind(&MotionServer::set_sdk_gripper, this, _1, _2, _3));
      recovery_service_ = create_service<Toggle>("acknowledge_sdk_recovery",
        std::bind(&MotionServer::acknowledge_sdk_recovery, this, _1, _2));
    }
      //sim模式
    else {
      gripper_service_ = create_service<Gripper>(
        "set_gripper", std::bind(&MotionServer::set_gripper, this, _1, _2));
    }

    // 这两个故障注入服务仅在模拟模式创建，不用于操作真实连接。
    if (!sdk_backend_) {
      //创建服务端并注册回调(客户端请求触发)，服务端名称：set_simulated_connection
      connection_service_ = create_service<Toggle>("set_simulated_connection",
        std::bind(&MotionServer::set_simulated_connection, this, _1, _2));

      //创建服务端并注册回调(客户端请求触发)，服务端名称：set_simulated_stall
      stall_service_ = create_service<Toggle>("set_simulated_stall",
        std::bind(&MotionServer::set_simulated_stall, this, _1, _2));
    }

    // 模拟模式发布 sim_joint_states；SDK 模式只在成功读回新样本时发布 sdk_joint_states。
    state_publisher_ = create_publisher<sensor_msgs::msg::JointState>(
      sdk_backend_ ? "sdk_joint_states" : "sim_joint_states", 10);

    //创建定时器：模拟模式推进运动并发布状态；SDK 模式收取后台读写结果。
    timer_ = create_wall_timer(std::chrono::milliseconds(50),
      std::bind(&MotionServer::execute_step, this));
    RCLCPP_INFO(get_logger(), "backend=%s; move_joints Action, set_gripper Service", backend_mode_.c_str());
    if (sdk_backend_) {
      RCLCPP_WARN(get_logger(), "SDK commands=%s; no automatic retry, emergency-stop reset or old-goal replay",
        sdk_backend_->commands_enabled() ? "ENABLED" : "DISABLED (read-only)");
    }
  }

private:
  //收到新目标请求，决定接受或拒绝
  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const Move::Goal> goal)
  {
    try {
      if (sdk_backend_) {
        sdk_backend_->validate_goal(goal->positions, goal->speed_rad_s, goal->speed_ratio);
        require_sdk_ready();
        if (sdk_gripper_request_) {throw std::invalid_argument("SDK gripper request is active");}
      } else {
        if (goal->speed_ratio != 0.0) {throw std::invalid_argument("simulation uses speed_rad_s, not speed_ratio");}
        episode_driver::FakeMotionBackend::validate_goal(goal->positions, goal->speed_rad_s);
        if (!simulated_connected_) {throw std::invalid_argument("simulator disconnected");}
      }
      if (busy_) {throw std::invalid_argument("another motion goal is active");}
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "REJECTED: %s", e.what());
      return rclcpp_action::GoalResponse::REJECT;
    }
    // Reserve here so a second goal cannot enter between acceptance callbacks.
    busy_ = true;
    RCLCPP_INFO(get_logger(), "ACCEPTED: six %s joint targets", backend_mode_.c_str());
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }
  //目标已经被接受，开始安排执行：模拟模式保存目标；SDK 模式只下发一次后台写请求。
  void handle_accepted(const std::shared_ptr<Handle> goal)
  {
    active_ = goal;
    if (sdk_backend_) {
      sdk_target_ = goal->get_goal()->positions;
      sdk_target_samples_ = 0;
      sdk_command_ack_seen_ = false;
      sdk_stopping_ = false;
      try {
        sdk_backend_->start(sdk_target_, goal->get_goal()->speed_rad_s, goal->get_goal()->speed_ratio);
      } catch (const std::exception & error) {
        begin_sdk_stop(std::string("SDK command submission failed: ") + error.what(), false);
      }
    } else {
      backend_.start(goal->get_goal()->positions, goal->get_goal()->speed_rad_s);
    }
    ticks_ = 0;
    previous_tick_ = Clock::now();
    goal_started_ = previous_tick_;
    connection_lost_during_goal_ = false;
    RCLCPP_INFO(get_logger(), "EXECUTING: %s task started", backend_mode_.c_str());
    // ROS 任务状态由定时器管理；SDK 的有期限网络请求在后台运行，不使用脱离线程。
  }

  //收到客户端的取消请求，决定是否允许取消
  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<Handle> goal)
  {
    if (goal != active_) {return rclcpp_action::CancelResponse::REJECT;}
    RCLCPP_INFO(get_logger(), "CANCEL ACCEPTED: next timer step will process stop");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  //返回结果(ptr)，包含说明和最近的位置；SDK 没有有效读回前使用空数组，不能伪造零位。
  std::shared_ptr<Move::Result> make_result(const std::string & message)
  {
    auto result = std::make_shared<Move::Result>();
    result->message = message;
    result->final_positions = sdk_backend_ ? sdk_backend_->positions() : backend_.positions();
    return result;
  }

  //释放本地 goal，清空 active_ 并允许下一任务；SDK 的实际停止在专门的停止流程处理。
  void release_goal()
  {
    backend_.stop();
    active_.reset();
    busy_ = false;
  }

  // 50ms 定时回调：模拟模式推进位置；SDK 模式收取实际读回、处理任务状态。
  void execute_step()
  {
    if (sdk_backend_) {execute_sdk_step(); return;}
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


  // 读取 SDK 启动配置。写入默认关闭；启用时必须提供厂家关节坐标下的实际限位。
  void configure_sdk(const rcl_interfaces::msg::ParameterDescriptor & startup)
  {
    if (fail_after_ticks_ != -1) {throw std::invalid_argument("fail_after_ticks is simulation-only");}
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
    config.ack_policy = declare_parameter<std::string>("sdk_ack_policy", "boolean_true", startup);
    config.enable_commands = declare_parameter<bool>("sdk_enable_commands", false, startup);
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
    RCLCPP_INFO(get_logger(), "SDK target=%s:%d; input_unit=%s; state output=radians; timeout=%d ms",
      config.ip.c_str(), config.port, config.angle_unit.c_str(), config.timeout_ms);
  }

  // 新任务必须有新鲜读回、无挂起请求，而且先前的执行故障已经由现场人员处理。
  void require_sdk_ready() const
  {
    if (sdk_fault_locked_) {throw std::runtime_error("SDK fault locked; physical recovery and acknowledgement required");}
    //fresh：判断消息是不是新鲜读回
    if (!sdk_backend_->fresh(sdk_state_timeout_s_)) {throw std::runtime_error("SDK state missing, invalid or stale");}
    //pending():消息已发送，当前正在排队(pending:挂起状态)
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

      //新开一个线程去发布夹爪命令，command_是查询入口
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

  // SDK 只读到了关节，没有夹爪实测开度；即使命令被确认，也必须标明开度未知。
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
    //收取后台通信结果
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

  //active_  → 当前是哪一个任务、请求内容、任务状态和反馈/结果通路
  //backend_ → 模拟关节当前位置、目标位置、速度、夹爪开度
  //sdk_backend_ → 后台 TCP 请求和真实读回缓存；只有 backend=sdk 时创建。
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
  double goal_timeout_s_ = 30.0;
  Clock::time_point goal_started_;
  bool simulated_connected_ = true; //模拟连接
  bool simulated_stalled_ = false; //模拟停滞
  bool connection_lost_during_goal_ = false; //目标执行期间连接丢失
  rclcpp::Service<Toggle>::SharedPtr connection_service_;
  rclcpp::Service<Toggle>::SharedPtr stall_service_;

  std::string backend_mode_;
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
