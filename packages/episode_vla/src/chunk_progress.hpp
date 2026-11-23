#pragma once
#include "execution.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace episode_vla {
// Same simulation-only thresholds/semantics as episode_vla/progress.py.
class ChunkProgress {
public:
  enum class Admission {accepted, expired, rejected};
  explicit ChunkProgress(bool prefix_match=false, bool serial_join=false)
  : feedback_prefix_match(prefix_match), serial_grip_join(serial_join) {}
  void clear() {
    actions.clear(); join_grip_hold=false; phase = 0.; fresh = false; slowed = replan = stalled = false;
    tracking_error = limit_gap = 0.;
  }
  void reset() { const bool mode=feedback_prefix_match, serial=serial_grip_join;
    *this = ChunkProgress(mode,serial); }
  void observe(const Action & actual, const Action & applied) {
    for (int i = 0; i < 7; ++i) {
      if (!std::isfinite(actual[i]) || !std::isfinite(applied[i])) {
        throw std::invalid_argument("Nonfinite execution feedback");
      }
    }
    int next = applied[6] >= .65 ? 1 : applied[6] <= .35 ? 0 : grip_phase;
    if (grip_phase != -1 && next != grip_phase) {++revision;}
    grip_phase = next;
    for (int i = 0; i < 6; ++i) {motion[i] = observed ? actual[i]-measured[i] : 0.;}
    measured = actual; commanded = applied; observed = true;
  }
  Admission replace(Chunk candidate, double captured, double now,
    const Action & origin, const Action & request_command, std::uint64_t request_revision)
  {
    last_rejection.clear(); last_serial_join=false;
    if (candidate.empty() || now < captured || now-captured >= candidate.size()/double(fps)) {
      last_rejection="age"; return Admission::expired;
    }
    if (request_revision != revision) {last_rejection="phase_revision"; return Admission::rejected;}
    double travelled = 0.;
    for (int j = 0; j < 6; ++j) {travelled = std::max(travelled, std::abs(measured[j]-origin[j]));}
    int center = travelled < .02 ? 0 : std::min(12, int((now-captured)*fps));
    int hi = std::min(int(candidate.size())-1, center+3);
    for (int j = 0; j < hi; ++j) {
      if (std::abs(candidate[j][6]-request_command[6]) > .15) {hi = j; break;}
    }
    const int lo=feedback_prefix_match ? 0 : std::max(0,center-3);
    if (hi < lo) {last_rejection="empty_prefix_window"; return Admission::rejected;}
    int best = -1; bool bridge=false;
    int joint_reject=0, grip_reject=0, reverse_reject=0;
    double score = std::numeric_limits<double>::infinity();
    for (int i = lo; i <= hi; ++i) {
      double max_delta=0., max_command=0., delta2=0., command2=0., motion2=0., dot=0.;
      for (int j=0; j<6; ++j) {
        double d=candidate[i][j]-measured[j], c=candidate[i][j]-commanded[j];
        max_delta=std::max(max_delta,std::abs(d)); max_command=std::max(max_command,std::abs(c));
        delta2+=d*d; command2+=c*c; motion2+=motion[j]*motion[j]; dot+=motion[j]*d;
      }
      double grip=std::abs(candidate[i][6]-commanded[6]);
      if (max_delta > .20 || max_command > .16) {++joint_reject; continue;}
      const bool coupled=grip > .25 && max_delta > .04;
      const bool serial=serial_grip_join && coupled && candidate[i][6] < commanded[6] &&
        std::max(max_delta,max_command) <= .08;
      if (coupled && !serial) {++grip_reject; continue;}
      if (std::sqrt(motion2) > .002 && std::sqrt(delta2) > .01 &&
          dot < -.25*std::sqrt(motion2*delta2)) {++reverse_reject; continue;}
      double cost=delta2+.5*command2+.02*grip*grip+(feedback_prefix_match ? .00001 : .001)*std::abs(i-center);
      if (cost < score) {best=i; score=cost; bridge=serial;}
    }
    if (best < 0) {
      last_rejection=joint_reject ? "joint_join" : grip_reject ? "grip_join" :
        reverse_reject ? "reverse_motion" : "no_safe_join";
      return Admission::rejected;
    }
    actions=std::move(candidate); start=captured; phase=best;
    join_grip_hold=last_serial_join=bridge;
    last_tick=last_progress=now; fresh=true; replan=false;
    return Admission::accepted;
  }
  std::optional<Action> sample(double now) {
    slowed=replan=stalled=false;
    if (actions.empty()) {return std::nullopt;}
    if (now-start >= actions.size()/double(fps)+.5) {
      clear(); replan=true; return std::nullopt;
    }
    const auto index=std::min(std::size_t(phase),actions.size()-1);
    const auto & target=actions[index];
    if (join_grip_hold) {
      double arm_error=0.;
      for (int j=0;j<6;++j) {arm_error=std::max(arm_error,std::abs(target[j]-measured[j]));}
      if (arm_error > .04) {
        if (now-last_progress > .5) {clear(); stalled=replan=true; return std::nullopt;}
        Action held=target; held[6]=commanded[6]; last_tick=now; slowed=true; return held;
      }
      join_grip_hold=false;
    }
    tracking_error=limit_gap=0.;
    for (int j=0;j<6;++j) {
      tracking_error=std::max(tracking_error,std::abs(commanded[j]-measured[j]));
      limit_gap=std::max(limit_gap,std::abs(target[j]-commanded[j]));
    }
    double rate=std::min(std::clamp((.12-tracking_error)/.10,0.,1.),
                         std::clamp((.08-limit_gap)/.06,0.,1.));
    if (std::abs(target[6]-commanded[6]) > .10) {rate=0.;}
    if (index+1 < actions.size() && std::abs(actions[index+1][6]-target[6]) > .15 &&
        std::max(tracking_error,limit_gap) > .04) {rate=0.;}
    slowed=rate < .999;
    if (!fresh) {
      double advance=std::clamp((now-last_tick)*fps,0.,1.)*rate;
      phase+=advance;
      if (advance > 1e-6) {last_progress=now;}
    }
    fresh=false; last_tick=now;
    if (now-last_progress > .75) {clear(); stalled=replan=true; return std::nullopt;}
    if (phase >= actions.size()) {actions.clear(); return std::nullopt;}
    return actions[std::size_t(phase)];
  }
  double remaining(double now) const {
    return actions.empty() ? 0. : std::max(0., std::min((actions.size()-phase)/fps,
      actions.size()/double(fps)+.5-(now-start)));
  }
  bool feedback_prefix_match=false, serial_grip_join=false, last_serial_join=false;
  std::string last_rejection;
  std::uint64_t revision=0;
  double phase=0., tracking_error=0., limit_gap=0.;
  bool slowed=false, replan=false, stalled=false;
private:
  Chunk actions;
  Action measured{}, commanded{}, motion{};
  bool observed=false, fresh=false, join_grip_hold=false;
  int grip_phase=-1;
  double start=0.,last_tick=0.,last_progress=0.;
};
}  // namespace episode_vla
