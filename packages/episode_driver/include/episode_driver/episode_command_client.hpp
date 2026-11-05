#pragma once

#include "episode_driver/episode_transport.hpp"

namespace episode {
// 对照 vendor/episode_app.cpp 封装写命令，不包含厂家示例 main，也不自行重试。
class EpisodeCommandClient
{
public:
  EpisodeCommandClient(const std::string & ip, int port, int timeout_ms)
  : transport_(ip, port, timeout_ms) {}

  // 一次下发六关节目标和厂家速度比例；角度单位由 SDK 后端转换后传入。
  json angle_mode(const std::vector<double> & angles, double speed_ratio)
  {
    return transport_.send_command({{"action", "angle_mode"}, {"params", {angles, speed_ratio}}});
  }

  //厂家接口要求 0..110 的整数角度，返回 1 秒；范围由后端检查，不代表读到夹爪实际开度。
  json servo_gripper(int angle)
  {
    return transport_.send_command({{"action", "servo_gripper"}, {"params", angle}});
  }

  //仅发送急停使能 1，文档返回 0.05 秒；不自动发送 emergency_stop(0) 解锁或恢复运动。
  json emergency_stop()
  {
    return transport_.send_command({{"action", "emergency_stop"}, {"params", 1}});
  }

private:
  EpisodeTransport transport_;
};
}  // namespace episode
