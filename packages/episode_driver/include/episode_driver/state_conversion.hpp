#pragma once

#include <cmath>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "episode_driver/episode_state_client.hpp"

namespace episode_driver {
constexpr double kPi = 3.14159265358979323846;

// 关节名暂时按 SDK 原始下标一一对应；真实名称、方向和零位留待模型验收。
inline void validate_joint_names(const std::vector<std::string> & names)
{
  if (names.size() != 6) {
    throw std::invalid_argument("joint_names must contain exactly 6 names");
  }
  std::set<std::string> seen;
  for (const auto & name : names) {
    if (name.empty() || !seen.insert(name).second) {
      throw std::invalid_argument("joint_names must be nonempty and unique");
    }
  }
}

inline void validate_angle_unit(const std::string & unit)
{
  if (unit != "degrees" && unit != "radians") {
    throw std::invalid_argument("angle_unit must be degrees or radians");
  }
}

// 与 read_state 相同：先校验原始 JSON，再做 ROS 需要的单位转换。
// 不调整符号和零位；输入顺序与 joint_names 下标一一对应。
inline std::vector<double> positions_from_raw(
  const episode::json & raw, const std::string & unit)
{
  validate_angle_unit(unit);
  auto values = episode::EpisodeStateClient::six_numbers(raw);
  if (unit == "degrees") {
    for (auto & value : values) {
      value *= kPi / 180.0;
    }
  }
  return values;
}
}  // namespace episode_driver
