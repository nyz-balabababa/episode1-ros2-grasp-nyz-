#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "episode_driver/episode_command_client.hpp"
#include "episode_driver/episode_state_client.hpp"

namespace episode_driver {
using SdkClock = std::chrono::steady_clock;

// 所有位置都以厂家 joint1..joint6 顺序的弧度表示；不在这里套用 URDF 映射。
struct SdkConfig
{
  std::string ip = "127.0.0.1";
  int port = 12345;
  int timeout_ms = 500;
  std::string angle_unit = "degrees";
  std::string motion_ack_policy = "duration_seconds";
  std::string ack_policy = "vendor_fixed_duration";
  bool enable_commands = false;
  //显式单次夹爪测试角度，-1 禁用；只能与普通写入关闭同时使用，不伪填开闭标定端点。
  int gripper_probe_angle_deg = -1;
  double max_speed_ratio = 0.1;
  std::vector<double> lower_limits;
  std::vector<double> upper_limits;
  int gripper_closed_deg = -1;
  int gripper_open_deg = -1;
};

// SDK 后端管理三个有截止时间的后台请求：读状态、写命令、请求停止。
// ROS 定时器只收取已完成结果，不在回调里等待 TCP。写命令最多一个，且不重试。
class SdkMotionBackend
{
public:
  explicit SdkMotionBackend(SdkConfig config) : config_(std::move(config))
  {
    if (config_.angle_unit != "degrees" && config_.angle_unit != "radians") {
      throw std::invalid_argument("sdk_angle_unit must be degrees or radians");
    }
    if (config_.ack_policy != "boolean_true" && config_.ack_policy != "success_bool" &&
      config_.ack_policy != "vendor_fixed_duration")
    {
      throw std::invalid_argument("sdk_ack_policy must be vendor_fixed_duration, boolean_true or success_bool");
    }
    if (config_.motion_ack_policy != "duration_seconds" &&
      config_.motion_ack_policy != "boolean_true" && config_.motion_ack_policy != "success_bool")
    {
      throw std::invalid_argument("invalid sdk_motion_ack_policy");
    }
    if (!std::isfinite(config_.max_speed_ratio) || config_.max_speed_ratio <= 0.0 ||
      config_.max_speed_ratio > 1.0)
    {
      throw std::invalid_argument("sdk_max_speed_ratio must be in (0, 1]");
    }
    if (config_.gripper_probe_angle_deg < -1 || config_.gripper_probe_angle_deg > 110 ||
      (config_.gripper_probe_angle_deg >= 0 && config_.enable_commands))
    {
      throw std::invalid_argument("gripper probe requires angle in [0,110] and sdk_enable_commands=false");
    }
    if (config_.enable_commands) {
      if (config_.lower_limits.size() != 6 || config_.upper_limits.size() != 6) {
        throw std::invalid_argument("SDK writes require six calibrated lower/upper limits in radians");
      }
      for (std::size_t i = 0; i < 6; ++i) {
        if (!std::isfinite(config_.lower_limits[i]) || !std::isfinite(config_.upper_limits[i]) ||
          config_.lower_limits[i] >= config_.upper_limits[i])
        {
          throw std::invalid_argument("invalid SDK joint limit interval");
        }
      }
    }
    // 构造时只验证地址参数；不发送任何设备命令。
    episode::EpisodeTransport check(config_.ip, config_.port, config_.timeout_ms);
  }

  // 后台调用捕获配置副本，不捕获本对象；析构时等待有期限的请求结束。
  ~SdkMotionBackend()
  {
    if (command_.valid()) {command_.wait();}
    if (stop_.valid()) {stop_.wait();}
    // 程序退出时若有尚未结束的写任务，补发停止请求；结果未知时不能保证物理停止。
    if (write_outstanding_) {
      try {
        episode::EpisodeCommandClient client(config_.ip, config_.port, config_.timeout_ms);
        client.emergency_stop();
      } catch (...) {}
    }
    if (read_.valid()) {read_.wait();}
  }

  // 每个 ROS 定时周期调用：收取已完成的读写结果，按 10Hz 安排下一次读取。
  // 只有成功解析六个有限数字才增加 sample_version；读取失败不伪造位置或新样本。
  void poll()
  {
    const auto now = SdkClock::now();
    if (ready(read_)) {
      try {
        positions_ = read_.get(); //更新实际关节
        received_ = now;
        valid_ = true;
        read_error_.clear();
        ++sample_version_; //样本版本号增加
      } catch (const std::exception & error) {
        valid_ = false;
        read_error_ = error.what();
      }
    }
    collect(command_, command_done_, command_error_);
    //收集这些future
    collect(stop_, stop_done_, stop_error_);
    // 等当前写请求有明确结果或达到网络截止时间，再发送停止，避免停止后才下发旧目标。
    if (stop_requested_ && !command_.valid() && !stop_.valid() && !stop_done_) {
      const auto config = config_;
      //开后台线程，发送急停请求给上位机，等待响应
      stop_ = std::async(std::launch::async, [config]() {
          episode::EpisodeCommandClient client(config.ip, config.port, config.timeout_ms);
          //厂家资料 5.4.1：返回固定的 0.05 秒，只作为请求确认，后续仍观察关节稳定。
          check_ack(client.emergency_stop(), config.ack_policy, 0.05);
        });
    }
    if (!read_.valid() && now >= next_read_) {
      next_read_ = now + std::chrono::milliseconds(100);
      const auto config = config_;

      //开后台线程，检查数据并做角度转换，返回转换后的角度
      read_ = std::async(std::launch::async, [config]() {
          episode::EpisodeStateClient client(config.ip, config.port, config.timeout_ms);
          auto positions = episode::EpisodeStateClient::six_numbers(client.get_motor_angles());
          if (config.angle_unit == "degrees") {
            for (double & value : positions) {value *= pi / 180.0;}
          }
          return positions;
        });
    }
  }

  // SDK 的速度用 speed_ratio 表示；不把 rad/s 偷换成比例。目标是厂家关节顺序的弧度。
  void validate_goal(const std::vector<double> & target, double speed_rad_s, double ratio) const
  {
    require_writes();
    if (target.size() != 6) {throw std::invalid_argument("expected six SDK joint positions");}
    if (speed_rad_s != 0.0 || !std::isfinite(ratio) || ratio <= 0.0 ||
      ratio > config_.max_speed_ratio)
    {
      throw std::invalid_argument("SDK requires speed_rad_s=0 and explicit speed_ratio within configured maximum");
    }
    for (std::size_t i = 0; i < 6; ++i) {
      if (!std::isfinite(target[i]) || target[i] < config_.lower_limits[i] ||
        target[i] > config_.upper_limits[i])
      {
        throw std::invalid_argument("SDK target outside configured joint limits");
      }
    }
  }

  // 只下发一次目标；后续位置由 get_motor_angles 读回，不用模拟 step() 推进。
  void start(const std::vector<double> & target, double speed_rad_s, double ratio)
  {
    validate_goal(target, speed_rad_s, ratio);
    //查看是否有sdk请求在排队
    require_idle();
    auto angles = target;
    //转换角度
    if (config_.angle_unit == "degrees") {
      for (double & value : angles) {value *= 180.0 / pi;}
    }
    //检查转换后的角度是否有限
    for (double value : angles) {
      if (!std::isfinite(value)) {throw std::invalid_argument("SDK angle conversion overflow");}
    }
    //设置执行命令时的参数
    begin_command();
    const auto config = config_;
    //单开后台线程：创建TCP客户端对象->发送命令 → 等上位机响应 → 检查响应 → 本次后台任务结束
    command_ = std::async(std::launch::async, [config, angles, ratio]() {
        episode::EpisodeCommandClient client(config.ip, config.port, config.timeout_ms);
        check_ack(client.angle_mode(angles, ratio), config.motion_ack_policy);
      });
  }

  //正常模式：按标定端点将开度换算为 0..110 度；端点未标定时拒绝。
  //显式 probe 模式：opening=1 只是单次测试触发，发固定获准角度，不表示实际全开。
  void set_gripper(double opening)
  {
    //普通请求必须开启写入；单次 probe 保持普通写入关闭，仍检查请求互斥。
    const bool probe = config_.gripper_probe_angle_deg >= 0;
    if (!probe) {require_writes();}
    require_idle();
    if (!std::isfinite(opening) || opening < 0.0 || opening > 1.0) {
      throw std::invalid_argument("opening must be finite and in [0, 1]");
    }
    int angle;
    if (probe) {
      if (opening != 1.0 || gripper_probe_used_) {
        throw std::invalid_argument("gripper probe requires opening=1 and has only one attempt per node");
      }
      //先消耗次数，再安排网络请求；结果丢失也不会自动重发。finish/recovery 不重置此标记。
      gripper_probe_used_ = true;
      angle = config_.gripper_probe_angle_deg;
    } else {
      if (config_.gripper_closed_deg < 0 || config_.gripper_closed_deg > 110 ||
        config_.gripper_open_deg < 0 || config_.gripper_open_deg > 110 ||
        config_.gripper_closed_deg == config_.gripper_open_deg)
      {
        throw std::invalid_argument("configure distinct gripper closed/open angles in [0, 110]");
      }
      //用户输入的归一化开度 opening，转换成厂家接口需要的整数舵机角度。
      angle = static_cast<int>(std::lround(config_.gripper_closed_deg + opening *
        (config_.gripper_open_deg - config_.gripper_closed_deg)));
    }

    begin_command();
    const auto config = config_;

    //把夹爪命令放到后台线程执行，并保存一个对象，供后面的定时器检查执行结果
    command_ = std::async(std::launch::async, [config, angle]() {
        episode::EpisodeCommandClient client(config.ip, config.port, config.timeout_ms);
        check_ack(client.servo_gripper(angle), config.ack_policy, 1.0);
      });
  }

  // 取消、超时和执行故障共用停止通路；本函数只安排请求，不声称机械臂已停止。
  void request_stop()
  {
    stop_requested_ = true;
    stop_done_ = false;
    stop_error_.clear();
  }

  // 任务正常完成或停止处理结束后清除本地任务标记；不会自动解急停或重放旧命令。
  void finish()
  {
    write_outstanding_ = false;
    stop_requested_ = false;
  }

  bool fresh(double timeout_s) const
  {
    return valid_ && std::chrono::duration<double>(SdkClock::now() - received_).count() <= timeout_s;
  }

  bool commands_enabled() const {return config_.enable_commands;}
  bool command_done() const {return command_done_;}
  bool stop_done() const {return stop_done_;}
  bool pending() const {return command_.valid() || stop_.valid() || (stop_requested_ && !stop_done_);}
  const std::string & command_error() const {return command_error_;}
  const std::string & stop_error() const {return stop_error_;}
  const std::string & read_error() const {return read_error_;}
  const std::vector<double> & positions() const {return positions_;}
  std::uint64_t sample_version() const {return sample_version_;}

private:
  //按配置检查响应：运动为有限预计时长；厂家夹爪/停止为指定固定时长；兼容显式布尔策略。
  //固定时长不接受 bool、字符串、负数或其他数值；文档对齐不等于设备写操作已经验收。
  static void check_ack(const episode::json & response, const std::string & policy,
    double expected_seconds = -1.0)
  {
    if (policy == "vendor_fixed_duration") {
      if (response.is_number()) {
        const double seconds = response.get<double>();
        if (std::isfinite(seconds) && expected_seconds > 0.0 &&
          std::abs(seconds - expected_seconds) <= 1e-6) {return;}
      }
      throw std::runtime_error("SDK expected vendor fixed duration " +
        std::to_string(expected_seconds) + " seconds: " + response.dump());
    }
    if (policy == "duration_seconds") {
      if (response.is_number()) {
        const double seconds = response.get<double>();
        if (std::isfinite(seconds) && seconds >= 0.0 && seconds <= 600.0) {return;}
      }
      throw std::runtime_error("SDK expected finite estimated duration in [0,600] seconds: " + response.dump());
    }
    const bool success = policy == "boolean_true" ?
      response.is_boolean() && response.get<bool>() :
      response.is_object() && response.contains("success") &&
      response["success"].is_boolean() && response["success"].get<bool>();
    if (!success) {throw std::runtime_error("SDK acknowledgement not accepted: " + response.dump());}
  }

  template<typename T>
  static bool ready(std::future<T> & future)
  {
    return future.valid() && future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready;
  }

  // 收取后台写请求结果；超时可能代表命令已执行但响应丢失，因此不能自动重试。
  static void collect(std::future<void> & future, bool & done, std::string & error)
  {
    if (!ready(future)) {return;}
    try {future.get();} catch (const std::exception & exception) {error = exception.what();}
    done = true;
  }

  void require_writes() const
  {
    if (!config_.enable_commands) {throw std::invalid_argument("SDK commands disabled; read-only mode");}
  }

  void require_idle() const
  {
    if (pending() || stop_requested_) {throw std::runtime_error("SDK request still pending");}
  }
  void begin_command()
  {
    command_done_ = false;
    command_error_.clear();
    stop_done_ = false;
    stop_error_.clear();
    write_outstanding_ = true;
  }

  static constexpr double pi = 3.14159265358979323846;
  SdkConfig config_;
  std::future<std::vector<double>> read_;
  std::future<void> command_, stop_;
  std::vector<double> positions_;
  SdkClock::time_point received_{}, next_read_{};
  std::uint64_t sample_version_ = 0;
  bool valid_ = false, command_done_ = false, stop_done_ = false;
  bool stop_requested_ = false, write_outstanding_ = false;
  bool gripper_probe_used_ = false;
  std::string read_error_, command_error_, stop_error_;
};
}  // namespace episode_driver
