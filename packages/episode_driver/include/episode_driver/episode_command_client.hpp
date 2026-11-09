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

  //厂家 5.4.3：笛卡尔位置与欧拉角，长度单位沿用 SDK，角度为度；不自行重试。
  json move_xyz_rotation(const std::vector<double> & position,
    const std::vector<double> & orientation, const std::string & order, double speed_ratio)
  {
    if (position.size() != 3 || orientation.size() != 3 || (order != "xyz" && order != "zyx") ||
      !std::isfinite(speed_ratio) || speed_ratio <= 0 || speed_ratio > 1) {
      throw std::invalid_argument("invalid Cartesian SDK command");
    }
    json params = json::array();
    for (const auto & values : {position, orientation}) {
      for (double value : values) {
        if (!std::isfinite(value)) {throw std::invalid_argument("non-finite Cartesian command");}
        params.push_back(value);
      }
    }
    params.push_back(order); params.push_back(speed_ratio);
    return transport_.send_command({{"action", "move_xyz_rotation"}, {"params", params}});
  }

  json gripper_on() {return transport_.send_command({{"action", "gripper_on"}});}
  json gripper_off() {return transport_.send_command({{"action", "gripper_off"}});}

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
