// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <algorithm>
#include <cmath>
#include <deque>

namespace rmul_c072_planner
{
struct TimedPose {double t, x, y;};

// Candidate only for a certified stationary command and pose history.
// The per-pose uncertainty and physical acceleration bound must also
// be verified against measured chassis motion before field operation.
inline double stationaryBrakingBound(
  const std::deque<TimedPose> & history, double instant,
  double acceleration, bool fresh_zero_commands)
{
  if (!fresh_zero_commands || history.size()<4 || !std::isfinite(instant) ||
    !std::isfinite(acceleration) || acceleration<=0.) {return instant;}
  const auto & now=history.back();
  constexpr double pose_error_m=.025;
  constexpr double stationary_radius_m=.05;
  double bound=instant;
  bool covered=false;
  double preceding=now.t;
  for (auto it=history.rbegin();it!=history.rend();++it) {
    const double span=now.t-it->t;
    if (span>.85) {break;}
    if (preceding-it->t>.15 || !std::isfinite(span) || span<0.) {return instant;}
    preceding=it->t;
    const double displacement=std::hypot(now.x-it->x,now.y-it->y);
    if (!std::isfinite(displacement) || displacement>stationary_radius_m) {return instant;}
    covered=covered || span>=.70;
    if (span>=.35) {
      // With bounded acceleration, an end-point velocity differs from
      // its window mean by at most acceleration times span / 2.
      const double upper=(displacement+2.*pose_error_m)/span+acceleration*span/2.;
      bound=std::min(bound,upper);
    }
  }
  return covered?bound:instant;
}
}  // namespace rmul_c072_planner
