#include "execution.hpp"
#include "task_goal.hpp"

#include <episode_interfaces/msg/robot_tool_state.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace episode_vla {

class VlaSimulationNode : public rclcpp::Node {
public:
  VlaSimulationNode()
  : Node("vla_simulation", "/vla"),
    sim_(declare_parameter<std::string>("scene", "")),
    controller_(declare_parameter<std::string>("policy_url", "ws://127.0.0.1:8765"),
      sim_.lower(), sim_.upper(), declare_parameter<bool>("feedback_prefix_match", true),
      declare_parameter<bool>("serial_grip_join", true))
  {
    declare_parameter("instruction", "Pick up the red cube and hold it above the table.");
    declare_parameter("seed", 1000);
    declare_parameter("target_color", "auto");
    declare_parameter("object_xy", std::vector<double>{});
    declare_parameter("blue_object_xy", std::vector<double>{});
    reset_scene();

    front_ = create_publisher<sensor_msgs::msg::Image>(
      "camera/front/image_raw", rclcpp::SensorDataQoS());
    wrist_ = create_publisher<sensor_msgs::msg::Image>(
      "camera/wrist/image_raw", rclcpp::SensorDataQoS());
    joints_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 1);
    tool_ = create_publisher<episode_interfaces::msg::RobotToolState>("robot/tool_state", 1);
    status_ = create_publisher<std_msgs::msg::String>("status", 1);

    start_ = create_service<Trigger>("start", [this](Request, Response response) {
      respond(response, [this] {
        if (controller_.active()) {throw std::runtime_error("A task is already active; cancel first");}
        const auto instruction = get_parameter("instruction").as_string();
        const auto color = task_target_color(instruction, get_parameter("target_color").as_string());
        sim_.set_evaluation_target(color);
        evaluation_color_ = color;
        controller_.start(instruction);
        return "VLA task accepted; observe /vla/status";
      });
    });
    cancel_ = create_service<Trigger>("cancel", [this](Request, Response response) {
      respond(response, [this] {
        controller_.cancel();
        sim_.hold();
        return "Cancelled; simulator holds measured position";
      });
    });
    reset_ = create_service<Trigger>("reset", [this](Request, Response response) {
      respond(response, [this] {
        if (controller_.active()) {throw std::runtime_error("Cancel the active task before resetting");}
        reset_scene();
        controller_.reset();
        return "Simulation reset";
      });
    });

    // Allocate/compile graphics resources before starting the servo timer.
    sim_.image(0);
    sim_.image(1);
    last_tick_ = Clock::now();
    timer_ = create_wall_timer(std::chrono::nanoseconds(1000000000 / fps), [this] {tick();});
    RCLCPP_INFO(get_logger(), "C++ Episode1 simulator ready; start with /vla/start");
  }

private:
  using Trigger = std_srvs::srv::Trigger;
  using Request = Trigger::Request::SharedPtr;
  using Response = Trigger::Response::SharedPtr;

  template<class Command>
  void respond(const Response & response, Command command)
  {
    try {
      response->message = command();
      response->success = true;
    } catch (const std::exception & error) {
      response->success = false;
      response->message = error.what();
    }
  }

  void reset_scene()
  {
    const auto seed = get_parameter("seed").as_int();
    if (seed < 0) {throw std::invalid_argument("seed must be nonnegative");}
    sim_.reset(seed, get_parameter("object_xy").as_double_array(),
      get_parameter("blue_object_xy").as_double_array());
    evaluation_color_ = "red";
    snapshot_.reset();
  }

  void publish_image(
    const Image & rgb, const char * frame, const rclcpp::Time & stamp,
    const rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr & publisher)
  {
    sensor_msgs::msg::Image msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = frame;
    msg.width = msg.height = image_size;
    msg.encoding = "rgb8";
    msg.step = image_size * 3;
    msg.data = rgb;
    publisher->publish(std::move(msg));
  }

  void publish_robot(const Action & state, const rclcpp::Time & stamp)
  {
    sensor_msgs::msg::JointState joints;
    joints.header.stamp = stamp;
    joints.header.frame_id = "episode1_sim_base";
    joints.name = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
    joints.position.assign(state.begin(), state.begin() + 6);
    joints_->publish(joints);
    episode_interfaces::msg::RobotToolState tool;
    tool.header = joints.header;
    tool.tool_frame_id = "episode1_sim_tcp";
    tool.base_tool = sim_.tool_pose();
    std::copy_n(state.begin(), 6, tool.joint_positions.begin());
    tool.convention_verified = false;  // Deliberately cannot satisfy the real hardware gate.
    tool_->publish(tool);
  }

  //采观测 → 调控制器 → 发布推进前的状态 → 执行目标或保持 → 检查并发布结果。
  void tick()
  {
    using namespace std::chrono_literals;
    const auto now = Clock::now();
    if (now - last_tick_ > 250ms && controller_.active()) {
      controller_.fault("ROS servo timer missed its deadline");
    }
    last_tick_ = now;
    try {
      const auto stamp = get_clock()->now();
      const auto state = sim_.state();
      const bool refresh = !snapshot_ || now - snapshot_->captured >= 100ms;
      // Both cameras and joints refer to the same physics state before stepping.
      if (refresh) {
        snapshot_ = std::make_shared<const Snapshot>(Snapshot{
          sequence_, now, state, {sim_.image(0), sim_.image(1)}, sim_.commanded()});
      }
      const auto action = controller_.tick(snapshot_, state, sim_.commanded());
      publish_robot(state, stamp);
      if (refresh) {
        publish_image(snapshot_->images[0], "episode1_sim_front_optical", stamp, front_);
        publish_image(snapshot_->images[1], "episode1_sim_wrist_optical", stamp, wrist_);
      }
      if (action) {sim_.step(*action);}
      else {sim_.hold();}
      if (sim_.success() && controller_.active()) {controller_.finish();}
    } catch (const std::exception & error) {
      controller_.fault(std::string("Simulation tick failed: ") + error.what());
    }
    const auto & metrics = controller_.metrics();
    const nlohmann::json payload{
      {"backend", "mujoco"}, {"executor", "cpp"}, {"state", controller_.state()},
      {"detail", controller_.detail()}, {"success", sim_.success()},
      {"target_color", evaluation_color_},
      {"metrics", {{"accepted_chunks", metrics.accepted_chunks},
                   {"expired_chunks", metrics.expired_chunks},
                   {"inference_failures", metrics.inference_failures},
                   {"hold_ticks", metrics.hold_ticks},
                   {"rejected_chunks", metrics.rejected_chunks},
                   {"admission_rejections", metrics.admission_rejections},
                   {"serial_join_chunks", metrics.serial_join_chunks},
                   {"slow_ticks", metrics.slow_ticks}, {"replans", metrics.replans},
                   {"recoveries", metrics.recoveries}, {"action_gap_s", metrics.action_gap_s},
                   {"max_action_gap_s", metrics.max_action_gap_s}, {"last_inference_s", metrics.last_inference_s},
                   {"buffer_expirations", metrics.buffer_expirations}, {"playback_stalls", metrics.playback_stalls},
                   {"tracking_error_rad", metrics.tracking_error_rad},
                   {"limit_gap_rad", metrics.limit_gap_rad}, {"action_index", metrics.action_index}}}
    };
    std_msgs::msg::String status;
    status.data = payload.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
    status_->publish(status);
    ++sequence_;
  }

  Simulation sim_;
  Controller controller_;
  std::string evaluation_color_ = "red";
  std::shared_ptr<const Snapshot> snapshot_;
  Clock::time_point last_tick_;
  std::uint64_t sequence_ = 0;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr front_, wrist_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joints_;
  rclcpp::Publisher<episode_interfaces::msg::RobotToolState>::SharedPtr tool_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::Service<Trigger>::SharedPtr start_, cancel_, reset_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace episode_vla

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<episode_vla::VlaSimulationNode>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("vla_simulation"), "%s", error.what());
    result = 1;
  }
  if (rclcpp::ok()) {rclcpp::shutdown();}
  return result;
}
