#include "tt02_core/mission.hpp"
#include <algorithm>
#include <sstream>

namespace tt02 {
std::string det_str(const std::vector<Detection>& ds, const std::vector<std::string>& cls) {
  const Detection* best = nullptr;
  for (auto& d : ds) if (has_cls(cls, d.cls) && (!best || d.conf > best->conf)) best = &d;
  if (!best) return {};
  char b[96]; std::snprintf(b, sizeof b, std::isfinite(best->x) ? "%s:%.2f@%.2f" : "%s:%.2f", best->cls.c_str(), best->conf, best->x); return b;
}

const char* to_string(PathRequest r) {
  switch (r) { case PathRequest::Lane: return "lane"; case PathRequest::Avoid: return "avoid"; case PathRequest::Cones: return "cones";
    case PathRequest::Branch: return "branch"; case PathRequest::Parking: return "parking"; default: return "none"; }
}

double stop_profile(double rem, double cap, double creep, double coast, double decel) {   // r78_stop
  if (!std::isfinite(rem) || !std::isfinite(cap) || cap < 0 || creep < 0 || coast < 0 || decel <= 0) return 0;
  if (rem <= coast) return 0;
  return std::min(cap, std::max(creep, std::sqrt(2 * decel * (rem - coast))));
}

double StopTracker::update(double x, double odo) {   // r78_stop_update
  if (!std::isfinite(odo)) return kNaN;
  if (std::isfinite(x)) {
    if (!locked()) { if (x >= min_first) { line_x = x; line_odo = odo; } }
    else {
      double p = line_x - (odo - line_odo);
      if (p - gate <= x && x <= p + fwd) {
        // Run80: 같은 선의 연속 관측은 odo 좌표에서 지수평균 (Run78A 는 최신값 대체 -> 관측 잡음이 그대로 정지 오차)
        double w = smooth > 0 ? (1 - smooth) * (line_odo + line_x) + smooth * (odo + x) : odo + x;
        line_x = w - odo; line_odo = odo; cand_w = kNaN; cand_n = 0;
      }
      else if (relock > 0 && p - relock <= x && x < p - gate) {
        double w = odo + x;
        if (std::isfinite(cand_w) && std::abs(w - cand_w) <= tol) { ++cand_n; cand_w = .5 * (cand_w + w); } else { cand_w = w; cand_n = 1; }
        if (cand_n >= confirm) { line_x = x; line_odo = odo; cand_w = kNaN; cand_n = 0; }
      }
    }
  }
  return locked() ? line_x - (odo - line_odo) - front - margin : kNaN;
}

}  // namespace tt02
