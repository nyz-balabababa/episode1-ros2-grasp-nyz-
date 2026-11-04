#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace episode_driver {
// D05 software simulator: no sockets, SDK writes, dynamics, or collision checking.
class FakeMotionBackend
{
public:
  //判断任务合法
  static void validate_goal(const std::vector<double> & target, double speed)
  {
    if (target.size() != 6) {throw std::invalid_argument("expected six joint positions");}
    for (double q : target) {
      if (!std::isfinite(q) || std::abs(q) > 3.141592653589793) {
        throw std::invalid_argument("simulated joint limit: finite radians in [-pi, pi]");
      }
    }
    if (!std::isfinite(speed) || speed <= 0.0 || speed > 1.0) {
      throw std::invalid_argument("simulated speed must be finite and in (0, 1] rad/s");
    }
  }

  //判断任务合法并赋值
  void start(const std::vector<double> & target, double speed)
  {
    validate_goal(target, speed);
    target_ = target;
    speed_ = speed;
    moving_ = true;
  }

  // Move by at most speed*dt on each joint, without overshooting the target.
  void step(double dt)
  {
    if (!std::isfinite(dt) || dt < 0.0) {throw std::invalid_argument("invalid dt");}
    if (!moving_) {return;}
    for (std::size_t i = 0; i < 6; ++i) {
      const double error = target_[i] - positions_[i];
      positions_[i] += std::clamp(error, -speed_ * dt, speed_ * dt);
    }
  }

  //返回目标和当前位置的差值
  double max_error() const
  {
    double error = 0.0;
    for (std::size_t i = 0; i < 6; ++i) {
      error = std::max(error, std::abs(target_[i] - positions_[i]));
    }
    return error;
  }

  //停止，设置moving_是false
  void stop() {moving_ = false;}
  const std::vector<double> & positions() const {return positions_;}

  void set_gripper(double opening)
  {
    if (!std::isfinite(opening) || opening < 0.0 || opening > 1.0) {
      throw std::invalid_argument("simulated gripper opening must be in [0, 1]");
    }
    gripper_ = opening;
  }
  double gripper() const {return gripper_;}

private:
  std::vector<double> positions_ = std::vector<double>(6, 0.0);
  std::vector<double> target_ = std::vector<double>(6, 0.0);
  double speed_ = 0.0;
  bool moving_ = false;
  double gripper_ = 1.0;
};
}  // namespace episode_driver
