#pragma once

#include <cmath>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace episode_driver {

// 每一行配置表示：一个 SDK 名称 -> 一个 URDF 名称。
// q_urdf_rad = direction * q_sdk_rad + zero_offset_rad。
class JointMapping
{
private:
    std::vector<std::string> sources_;
    std::vector<std::string> targets_;
    std::vector<double> directions_;
    std::vector<double> offsets_;

public:
  //判断是否参数都合法，不合法throw错误返回上层查找catch
  JointMapping(
    std::vector<std::string> sources, std::vector<std::string> targets,
    std::vector<double> directions, std::vector<double> offsets)
  : sources_(std::move(sources)), targets_(std::move(targets)),
    directions_(std::move(directions)), offsets_(std::move(offsets))
  {
    validate_names(sources_);
    validate_names(targets_);
    if (directions_.size() != 6 || offsets_.size() != 6) {
      throw std::invalid_argument("directions and zero_offsets_rad must contain 6 values");
    }
    for (std::size_t i = 0; i < 6; ++i) {
      if ((directions_[i] != 1.0 && directions_[i] != -1.0) ||
        !std::isfinite(offsets_[i]))
      {
        throw std::invalid_argument("directions must be +1/-1; offsets must be finite");
      }
    }
  }

  const std::vector<std::string> & target_names() const {return targets_;}

  std::vector<double> apply(
    const std::vector<std::string> & names, const std::vector<double> & positions) const
  {
    validate_names(names);
    if (positions.size() != names.size()) {
      throw std::invalid_argument("source names and positions must have equal length");
    }
    for (const auto value : positions) {
      if (!std::isfinite(value)) {
        throw std::invalid_argument("source positions must be finite radians");
      }
    }
    std::vector<double> result;
    for (std::size_t row = 0; row < 6; ++row) {
      std::size_t index = 0;
      while (index < names.size() && names[index] != sources_[row]) {
        ++index;
      }
      if (index == names.size()) {
        throw std::invalid_argument("source joint missing: " + sources_[row]);
      }
      const double value = directions_[row] * positions[index] + offsets_[row];
      if (!std::isfinite(value)) {
        throw std::invalid_argument("mapped joint position is not finite");
      }
      result.push_back(value);
    }
    return result;
  }

private:
  static void validate_names(const std::vector<std::string> & names)
  {
    if (names.size() != 6) {
      throw std::invalid_argument("joint mapping requires exactly 6 names");
    }
    std::set<std::string> unique;
    for (const auto & name : names) {
      if (name.empty() || !unique.insert(name).second) {
        throw std::invalid_argument("joint names must be nonempty and unique");
      }
    }
  }

 
};
}  // namespace episode_driver
