// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace ramp {
// Conservative heuristic: cap active selections and suppress nearby repeats.
// This is an experiment policy, not a safety interlock or a time guarantee.
struct ViewAttempt {
  double x, y, yaw;
  std::array<double, 6> joints;
};
class ViewRetryGuard {
public:
  bool budgetAvailable() const { return attempts_.size() < 2; }
  std::size_t count() const { return attempts_.size(); }
  bool allows(const ViewAttempt &a, double visibility, double utility) const {
    if (!budgetAvailable() || !std::isfinite(a.x) || !std::isfinite(a.y) ||
        !std::isfinite(a.yaw) || !std::isfinite(visibility) ||
        !std::isfinite(utility) || visibility < 0.75 || visibility > 1 || utility <= 0) return false;
    for (double q : a.joints) if (!std::isfinite(q)) return false;
    for (const auto &old : attempts_) {
      if (std::hypot(a.x-old.x,a.y-old.y) > 0.08 ||
          std::abs(std::remainder(a.yaw-old.yaw, 6.283185307179586)) > 0.15) continue;
      bool similar = true;
      for (std::size_t i=0; i<a.joints.size(); ++i) {
        if (std::abs(a.joints[i]-old.joints[i]) > 0.12) { similar=false; break; }
      }
      if (similar) return false;
    }
    return true;
  }
  // Recheck the exact selected candidate before consuming budget.
  bool remember(const ViewAttempt &a, double visibility, double utility) {
    if (!allows(a, visibility, utility)) return false;
    attempts_.push_back(a);
    return true;
  }
private:
  std::vector<ViewAttempt> attempts_;
};
}  // namespace ramp
