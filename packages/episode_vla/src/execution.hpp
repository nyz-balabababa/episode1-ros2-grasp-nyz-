#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace episode_vla {

using Clock = std::chrono::steady_clock;
using Action = std::array<double, 7>;
using Image = std::vector<std::uint8_t>;
using Chunk = std::vector<Action>;
inline constexpr int fps = 30;
inline constexpr int image_size = 224;

struct Snapshot {
  std::uint64_t sequence;
  Clock::time_point captured;
  Action state;
  std::array<Image, 2> images;
  Action commanded;  // Captured with state/images, before this tick applies an action.
};

struct Metrics {
  std::uint64_t accepted_chunks = 0;
  std::uint64_t expired_chunks = 0;
  std::uint64_t inference_failures = 0;
  std::uint64_t hold_ticks = 0;
  std::uint64_t rejected_chunks = 0, slow_ticks = 0, replans = 0;
  std::uint64_t buffer_expirations = 0, playback_stalls = 0, recoveries = 0;
  double last_inference_s = 0., action_gap_s = 0., max_action_gap_s = 0.;
  std::uint64_t serial_join_chunks=0;
  std::map<std::string, std::uint64_t> admission_rejections;
  double tracking_error_rad = 0., limit_gap_rad = 0., action_index = 0.;
};

class Simulation {
public:
  explicit Simulation(const std::string & scene);
  ~Simulation();
  void reset(std::uint64_t seed, const std::vector<double> & object_xy,
    const std::vector<double> & blue_object_xy = {});
  // Success instrumentation only: target information never enters policy observations.
  void set_evaluation_target(const std::string & color);
  Action state() const;
  Action commanded() const;
  Image image(int camera);
  std::array<double, 16> tool_pose() const;
  void step(const Action & target);
  void hold();
  bool success() const;
  // Privileged instrumentation for opt-in simulation experiments, never policy observations.
  std::string diagnostics() const;
  std::string checkpoint() const;
  const Action & lower() const;
  const Action & upper() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

class Controller {
public:
  Controller(const std::string & url, Action lower, Action upper, bool feedback_prefix_match=false, bool serial_grip_join=false);
  ~Controller();
  void start(const std::string & prompt);
  void cancel();
  void reset();
  void finish();
  void fault(std::string reason);
  std::optional<Action> tick(std::shared_ptr<const Snapshot> snapshot,
    const Action & measured, const Action & commanded);
  bool active() const;
  const std::string & state() const;
  const std::string & detail() const;
  const Metrics & metrics() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace episode_vla
