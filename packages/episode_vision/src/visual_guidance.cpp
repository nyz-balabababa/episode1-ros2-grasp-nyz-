#include <action_msgs/msg/goal_status.hpp>
#include <chrono>
#include <functional>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <iostream>
#include <memory>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <string>
#include <vector>

#include "episode_interfaces/action/move_joints.hpp"
#include "episode_interfaces/msg/detection2_d_array.hpp"
#include "episode_vision/visual_geometry.hpp"

using Clock = std::chrono::steady_clock;
class VisualGuidance : public rclcpp::Node
{
  using Move = episode_interfaces::action::MoveJoints;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Move>;
  using Trigger = std_srvs::srv::Trigger;

 public:
  // 接着现有 detections 话题；只新增几何/IK/Action 客户端，不复制 YOLO 或 motion_server 的实现。
  // 本版本运动执行仅开放本地 SDK 协议模拟对端，默认启动不会发送运动目标。
  VisualGuidance() : Node("visual_guidance")
  {
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only = true;
    auto param = [this, &fixed](const std::string& n, const auto& value)
    { return declare_parameter(n, value, fixed); };
    if (param("execution_target", std::string("sdk_mock")) != "sdk_mock")
    {
      throw std::invalid_argument(
          "only sdk_mock execution is implemented; hardware is not enabled");
    }
    geometry_ =
        std::make_unique<episode_vision::VisualGeometry>(param("geometry_file", std::string("")));
    model_ = std::make_unique<episode_vision::VisualKinematics>(
        param("robot_model_file", std::string("")), *geometry_);
    max_age_ = param("max_detection_age_s", 1.5);
    joint_age_ = param("max_joint_age_s", .75);
    stable_required_ = param("stable_samples", 3);
    stability_ = param("stability_distance_m", .01);
    confidence_ = param("min_confidence", .5);
    ratio_ = param("speed_ratio", .1);
    if (!std::isfinite(max_age_) || max_age_ <= 0 || max_age_ > 5 || !std::isfinite(joint_age_) ||
        joint_age_ <= 0 || joint_age_ > 5 || stable_required_ < 1 || stable_required_ > 30 ||
        !std::isfinite(stability_) || stability_ <= 0 || stability_ > .1 ||
        !std::isfinite(confidence_) || confidence_ < 0 || confidence_ > 1 ||
        !std::isfinite(ratio_) || ratio_ <= 0 || ratio_ > .2)
    {
      throw std::invalid_argument("invalid guidance timing/selection/speed");
    }
    status_ = create_publisher<std_msgs::msg::String>("guidance/status",
                                                      rclcpp::QoS(1).transient_local());
    target_ = create_publisher<geometry_msgs::msg::PoseStamped>("guidance/target_pose", 10);
    commanded_ = create_publisher<geometry_msgs::msg::PoseStamped>("guidance/commanded_pose", 10);
    // 模型关节输出供 robot_state_publisher 使用；来源仍是同一个 SDK 后端状态读回。
    model_states_ =
        create_publisher<sensor_msgs::msg::JointState>("guidance/model_joint_states", 10);
    tool_pose_ = create_publisher<geometry_msgs::msg::PoseStamped>("guidance/tool_pose", 10);
    client_ = rclcpp_action::create_client<Move>(
        this, param("motion_action", std::string("robot/move_joints")));
    joints_ = create_subscription<sensor_msgs::msg::JointState>(
        param("joint_state_topic", std::string("robot/sdk_joint_states")), 10,
        std::bind(&VisualGuidance::joint_callback, this, std::placeholders::_1));
    detections_ = create_subscription<episode_interfaces::msg::Detection2DArray>(
        "detections", 10,
        std::bind(&VisualGuidance::detection_callback, this, std::placeholders::_1));
    move_service_ = create_service<Trigger>(
        "guidance/move_to_target",
        std::bind(&VisualGuidance::move, this, std::placeholders::_1, std::placeholders::_2));
    cancel_service_ = create_service<Trigger>(
        "guidance/cancel",
        [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response)
        {
          response->success = busy_;
          response->message = busy_ ? "cancellation requested; wait for Action terminal status"
                                    : "no motion active";
          if (busy_)
          {
            cancel_requested_ = true;
            cancel_active();
          }
        });
    timer_ =
        create_wall_timer(std::chrono::milliseconds(50), std::bind(&VisualGuidance::tick, this));
    report("WAITING",
           "need fresh detections and SDK mock joint readback; explicit Trigger starts one move");
  }

 private:
  geometry_msgs::msg::PoseStamped pose(const KDL::Frame& f,
                                       const builtin_interfaces::msg::Time& stamp) const
  {
    geometry_msgs::msg::PoseStamped m;
    m.header.frame_id = geometry_->base_frame;
    m.header.stamp = stamp;
    m.pose.position.x = f.p.x();
    m.pose.position.y = f.p.y();
    m.pose.position.z = f.p.z();
    f.M.GetQuaternion(m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z,
                      m.pose.orientation.w);
    return m;
  }
  void report(const std::string& state, const std::string& detail)
  {
    state_ = state;
    std_msgs::msg::String m;
    m.data =
        state + "; execution=sdk_mock; calibration_origin=" + geometry_->origin + "; " + detail;
    status_->publish(m);
  }
  bool source_fresh(const builtin_interfaces::msg::Time& stamp, double limit) const
  {
    const double age = (now() - rclcpp::Time(stamp)).seconds();
    return age >= -.5 && age <= limit;
  }
  bool target_fresh() const
  {
    return valid_target_ && source_fresh(target_stamp_, max_age_) &&
           std::chrono::duration<double>(Clock::now() - target_received_).count() <= max_age_;
  }
  bool joints_fresh() const
  {
    return valid_joints_ && source_fresh(joint_stamp_, joint_age_) &&
           std::chrono::duration<double>(Clock::now() - joint_received_).count() <= joint_age_;
  }
  // SDK 源关节 -> 配置中的方向/零偏映射 -> URDF 关节；六维 FK 发布当前末端位姿。
  void joint_callback(const sensor_msgs::msg::JointState::SharedPtr m)
  {
    valid_joints_ = false;
    try
    {
      if (m->name.size() != 6 || m->position.size() != 6 ||
          !source_fresh(m->header.stamp, joint_age_))
      {
        throw std::runtime_error("invalid SDK state");
      }
      std::vector<double> q(6);
      for (int i = 0; i < 6; ++i)
      {
        if (m->name[i] != "joint" + std::to_string(i + 1) || !std::isfinite(m->position[i]))
        {
          throw std::runtime_error("unexpected source joint order");
        }
        q[i] = m->position[i] * geometry_->scale[i] + geometry_->offset[i];
      }
      const auto tool = model_->fk(q);
      model_q_ = q;
      joint_stamp_ = m->header.stamp;
      joint_received_ = Clock::now();
      valid_joints_ = true;
      sensor_msgs::msg::JointState state;
      state.header = m->header;
      state.name = model_->names;
      state.position = q;
      model_states_->publish(state);
      tool_pose_->publish(pose(tool, m->header.stamp));
    }
    catch (const std::exception& e)
    {
      if (!busy_)
      {
        report("STATE_INVALID", e.what());
      }
    }
  }
  // 检测消息触发：验证来源和框 -> 像素去畸变/平面求交 -> 基座接近位姿 -> 连续新帧稳定检查。
  // 空检测/失效结果清除候选；不在订阅回调里自动发送任何 Action。
  void detection_callback(const episode_interfaces::msg::Detection2DArray::SharedPtr m)
  {
    try
    {
      if (!m->valid || m->header.frame_id != geometry_->camera_frame ||
          int(m->image_width) != geometry_->width || int(m->image_height) != geometry_->height ||
          !source_fresh(m->header.stamp, max_age_))
      {
        throw std::runtime_error("invalid/stale detection source or geometry mismatch");
      }
      const auto stamp = rclcpp::Time(m->header.stamp).nanoseconds();
      if (stamp <= last_detection_stamp_)
      {
        throw std::runtime_error("duplicate/out-of-order source frame");
      }
      last_detection_stamp_ = stamp;
      const episode_interfaces::msg::Detection2D* best = nullptr;
      for (const auto& d : m->detections)
      {
        if (d.class_id != 67 || !std::isfinite(d.confidence) || d.confidence < confidence_ ||
            d.confidence > 1 || !std::isfinite(d.xmin) || !std::isfinite(d.ymin) ||
            !std::isfinite(d.xmax) || !std::isfinite(d.ymax) || !std::isfinite(d.center_u) ||
            !std::isfinite(d.center_v) || d.xmin < 0 || d.ymin < 0 || d.xmax > geometry_->width ||
            d.ymax > geometry_->height || d.xmin >= d.xmax || d.ymin >= d.ymax ||
            std::abs(d.center_u - (d.xmin + d.xmax) / 2) > 1 ||
            std::abs(d.center_v - (d.ymin + d.ymax) / 2) > 1)
        {
          continue;
        }
        if (!best || d.confidence > best->confidence)
        {
          best = &d;
        }
      }
      if (!best)
      {
        throw std::runtime_error("no valid cell phone target");
      }
      auto point = geometry_->pixel_to_base(best->center_u, best->center_v);
      if (valid_target_ && target_fresh() && cv::norm(point - anchor_) <= stability_)
      {
        stable_count_ = std::min(stable_count_ + 1, stable_required_);
      }
      else
      {
        stable_count_ = 1;
        anchor_ = point;
      }
      point_ = point;
      approach_ = geometry_->approach(point);
      target_stamp_ = m->header.stamp;
      target_received_ = Clock::now();
      valid_target_ = true;
      target_->publish(pose(approach_, target_stamp_));
      if (!busy_ && state_ != "SUCCEEDED" && state_ != "CANCELED" && state_ != "FAILED")
      {
        report(
            stable_count_ >= stable_required_ ? "TARGET_READY" : "STABILIZING",
            "pixel center -> configured object plane -> approach pose; not a grasp pose estimate");
      }
    }
    catch (const std::exception& e)
    {
      valid_target_ = false;
      stable_count_ = 0;
      if (!busy_)
      {
        report("TARGET_INVALID", e.what());
      }
    }
  }
  // 显式请求触发一次点到点运动；冻结目标后执行 IK，并通过既有 MoveJoints Action 进入 SDK 主服务端。
  // Service 成功只表示已提交，真正完成由 Action result + 最终关节 FK 检查决定。
  void move(Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response)
  {
    try
    {
      if (busy_)
      {
        throw std::runtime_error("motion already active");
      }
      if (!target_fresh() || stable_count_ < stable_required_)
      {
        throw std::runtime_error("no fresh stable target");
      }
      if (!joints_fresh())
      {
        throw std::runtime_error("no fresh model-compatible SDK joint state");
      }
      if (!client_->action_server_is_ready())
      {
        throw std::runtime_error("motion Action server unavailable");
      }
      frozen_ = approach_;
      const auto source_stamp = target_stamp_;
      auto q = model_->ik(frozen_, model_q_);
      if (!target_fresh() || !joints_fresh())
      {
        throw std::runtime_error("inputs expired during IK");
      }
      Move::Goal goal;
      goal.speed_rad_s = 0.;
      goal.speed_ratio = ratio_;
      for (int i = 0; i < 6; ++i)
      {
        goal.positions.push_back((q[i] - geometry_->offset[i]) / geometry_->scale[i]);
      }
      busy_ = true;
      cancel_requested_ = false;
      cancel_sent_ = false;
      started_ = Clock::now();
      goal_.reset();
      commanded_->publish(pose(frozen_, source_stamp));
      report("SUBMITTING", "verified IK -> existing SDK MoveJoints; frozen target");
      typename rclcpp_action::Client<Move>::SendGoalOptions options;
      options.goal_response_callback = [this](GoalHandle::SharedPtr h)
      {
        if (!h)
        {
          busy_ = false;
          report("REJECTED", "SDK server rejected goal; no retry");
          return;
        }
        goal_ = h;
        report("EXECUTING", "Action accepted; wait for SDK readback completion");
        cancel_active();
      };
      options.feedback_callback =
          [this](GoalHandle::SharedPtr, const std::shared_ptr<const Move::Feedback> f)
      {
        if (!std::isfinite(f->max_error_rad))
        {
          cancel_requested_ = true;
          cancel_active();
        }
      };
      options.result_callback = [this](const GoalHandle::WrappedResult& result)
      {
        busy_ = false;
        goal_.reset();
        if (result.code == rclcpp_action::ResultCode::CANCELED)
        {
          report("CANCELED", "SDK stop completed; recovery acknowledgement may be required");
          return;
        }
        if (result.code != rclcpp_action::ResultCode::SUCCEEDED || !result.result)
        {
          report("FAILED", "motion did not succeed; no automatic retry");
          return;
        }
        try
        {
          auto q = result.result->final_positions;
          if (q.size() != 6)
          {
            throw std::runtime_error("missing final positions");
          }
          for (int i = 0; i < 6; ++i)
          {
            q[i] = q[i] * geometry_->scale[i] + geometry_->offset[i];
          }
          const auto error = KDL::diff(model_->fk(q), frozen_);
          if (error.vel.Norm() > .003 || error.rot.Norm() > .03)
          {
            throw std::runtime_error("SDK terminal joint FK does not match target pose");
          }
          report("SUCCEEDED",
                 "SDK Action succeeded and final FK verified; simulated execution, no grasp "
                 "performed");
        }
        catch (const std::exception& e)
        {
          report("FAILED", e.what());
        }
      };
      client_->async_send_goal(goal, options);
      response->success = true;
      response->message =
          "one frozen target submitted; observe guidance/status for Action terminal result";
    }
    catch (const std::exception& e)
    {
      response->success = false;
      response->message = e.what();
      report(busy_ ? "UNKNOWN" : "REQUEST_REJECTED", e.what());
    }
  }
  void cancel_active()
  {
    if (cancel_requested_ && goal_ && !cancel_sent_)
    {
      cancel_sent_ = true;
      client_->async_cancel_goal(goal_);
      report("CANCELING", "cancel sent once; terminal status pending");
    }
  }
  // 定时器只管理新鲜度与运动等待；后台 TCP/停止仍由原 SDK motion_server 管理。
  void tick()
  {
    if (valid_target_ && !target_fresh())
    {
      valid_target_ = false;
      stable_count_ = 0;
      if (!busy_)
      {
        report("TARGET_STALE", "old target invalidated; no automatic replay");
      }
    }
    if (busy_ && (!joints_fresh() || Clock::now() - started_ > std::chrono::seconds(25)))
    {
      cancel_requested_ = true;
      cancel_active();
    }
  }
  std::unique_ptr<episode_vision::VisualGeometry> geometry_;
  std::unique_ptr<episode_vision::VisualKinematics> model_;
  rclcpp_action::Client<Move>::SharedPtr client_;
  rclcpp::Subscription<episode_interfaces::msg::Detection2DArray>::SharedPtr detections_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_, commanded_, tool_pose_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr model_states_;
  rclcpp::Service<Trigger>::SharedPtr move_service_, cancel_service_;
  rclcpp::TimerBase::SharedPtr timer_;
  GoalHandle::SharedPtr goal_;
  std::string state_;
  double max_age_, joint_age_, stability_, confidence_, ratio_;
  int stable_required_, stable_count_ = 0;
  bool busy_ = false, valid_target_ = false, valid_joints_ = false, cancel_requested_ = false,
       cancel_sent_ = false;
  std::int64_t last_detection_stamp_ = 0;
  std::vector<double> model_q_;
  cv::Vec3d point_, anchor_;
  KDL::Frame approach_, frozen_;
  builtin_interfaces::msg::Time target_stamp_, joint_stamp_;
  Clock::time_point target_received_, joint_received_, started_;
};
int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try
  {
    rclcpp::spin(std::make_shared<VisualGuidance>());
  }
  catch (const std::exception& e)
  {
    std::cerr << e.what() << std::endl;
    code = 2;
  }
  rclcpp::shutdown();
  return code;
}
