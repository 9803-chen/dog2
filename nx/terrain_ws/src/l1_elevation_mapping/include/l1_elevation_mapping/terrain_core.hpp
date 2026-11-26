#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <stdexcept>
#include <vector>

namespace l1_terrain {
constexpr double nan = std::numeric_limits<double>::quiet_NaN();
struct Point { double x, y, z; };
using Key = std::array<int, 2>;
struct Config {
  double length = 10.0, resolution = 0.05, stale_seconds = 2.0;
  double max_span = 0.12, max_temporal_jump = 0.08, variance_floor = 0.0004;
};
struct Cell {
  double surface = nan, variance = nan, last_observed = nan, height_span = nan;
  double slope = nan, roughness = nan, step = nan;
  uint32_t observations = 0;
  bool ambiguous = false;
};

// A candidate surface is a locally narrow height cluster, never a ground or
// traversability assertion. Spatial observations remain on a separate branch.
class Core {
 public:
  explicit Core(Config config = {}) : c_(config) {
    if (!std::isfinite(c_.resolution) || c_.resolution <= 0.0 ||
        !std::isfinite(c_.length) || c_.length < c_.resolution ||
        !std::isfinite(c_.stale_seconds) || c_.stale_seconds <= 0.0 ||
        !std::isfinite(c_.max_span) || c_.max_span <= 0.0 ||
        !std::isfinite(c_.max_temporal_jump) || c_.max_temporal_jump <= 0.0 ||
        !std::isfinite(c_.variance_floor) || c_.variance_floor <= 0.0)
      throw std::invalid_argument("Invalid terrain configuration");
    cells_per_side_ = static_cast<int>(std::lround(c_.length / c_.resolution));
    if (cells_per_side_ < 3 || cells_per_side_ > 1000)
      throw std::invalid_argument("Map must be between 3 and 1000 cells per side");
    c_.length = cells_per_side_ * c_.resolution;
    recenter(0.0, 0.0);
  }
  Key key(double x, double y) const {
    return {static_cast<int>(std::floor(x / c_.resolution)),
            static_cast<int>(std::floor(y / c_.resolution))};
  }
  bool inside(const Key& k) const {
    return k[0] >= minimum_[0] && k[1] >= minimum_[1] &&
           k[0] < minimum_[0] + cells_per_side_ &&
           k[1] < minimum_[1] + cells_per_side_;
  }
  void recenter(double x, double y) {
    const auto k = key(x, y);
    minimum_ = {k[0] - cells_per_side_ / 2, k[1] - cells_per_side_ / 2};
    for (auto it = cells_.begin(); it != cells_.end();)
      if (!inside(it->first)) it = cells_.erase(it); else ++it;
  }
  void clear() { cells_.clear(); last_stamp_ = -1.0; }
  void expire(double stamp) {
    for (auto it = cells_.begin(); it != cells_.end();)
      if (stamp - it->second.last_observed > c_.stale_seconds)
        it = cells_.erase(it);
      else ++it;
  }
  bool integrate(const std::vector<Point>& points, double stamp, double x, double y) {
    if (!std::isfinite(stamp) || !std::isfinite(x) || !std::isfinite(y) ||
        std::abs(x) > 1e5 || std::abs(y) > 1e5 ||
        stamp <= last_stamp_) return false;
    expire(stamp); recenter(x, y);
    std::map<Key, std::vector<double>> scan;
    for (const auto& p : points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
          std::abs(p.x) > 1e5 || std::abs(p.y) > 1e5 || std::abs(p.z) > 1e4) continue;
      const auto k = key(p.x, p.y);
      if (inside(k)) scan[k].push_back(p.z);
    }
    for (auto& entry : scan) {
      auto& zs = entry.second;
      std::sort(zs.begin(), zs.end());
      const double span = zs.back() - zs.front();
      const bool conflict = span > c_.max_span;
      // A median is used only within this XY cell; no scene-global low plane.
      const double candidate = zs[zs.size() / 2];
      double sq = 0.0;
      for (auto z : zs) sq += (z - candidate) * (z - candidate);
      const double observed_variance = c_.variance_floor + sq / zs.size();
      auto& cell = cells_[entry.first];
      const bool history = cell.observations > 0;
      const bool jump = history && std::abs(candidate - cell.surface) > c_.max_temporal_jump;
      cell.ambiguous = cell.ambiguous || conflict || jump;
      cell.height_span = history ? std::max(cell.height_span, span) : span;
      if (!history) {
        cell.surface = candidate; cell.variance = observed_variance;
      } else if (!cell.ambiguous) {
        const double k = cell.variance / (cell.variance + observed_variance);
        cell.surface += k * (candidate - cell.surface);
        cell.variance = std::max(c_.variance_floor, (1.0 - k) * cell.variance);
      }
      // Conflicts never replace the stored surface with a new box/table top.
      cell.last_observed = stamp;
      cell.observations = std::min<uint32_t>(1000000, cell.observations + 1);
      cell.slope = cell.roughness = cell.step = nan;
    }
    last_stamp_ = stamp;
    return true;
  }
  void analyze() {
    // Fit z = a*x + b*y + c in a 3x3 (15 cm) display stencil. This
    // stencil is not the as-yet unmeasured foot support/clearance model.
    for (auto& entry : cells_) {
      auto& center = entry.second;
      center.slope = center.roughness = center.step = nan;
      if (center.ambiguous) continue;
      std::vector<std::array<double, 3>> neighbors;
      double sx=0, sy=0, sz=0, sxx=0, syy=0, sxy=0, sxz=0, syz=0, step=0;
      for (int dx=-1; dx<=1; ++dx) for (int dy=-1; dy<=1; ++dy) {
        const Key k{entry.first[0]+dx,entry.first[1]+dy};
        auto it=cells_.find(k);
        if (it==cells_.end() || it->second.ambiguous) continue;
        const double x=dx*c_.resolution, y=dy*c_.resolution, z=it->second.surface;
        neighbors.push_back({x,y,z});
        sx+=x; sy+=y; sz+=z; sxx+=x*x; syy+=y*y; sxy+=x*y; sxz+=x*z; syz+=y*z;
        step=std::max(step,std::abs(z-center.surface));
      }
      if (neighbors.size()<6) continue;
      center.step = step;
      const double n=static_cast<double>(neighbors.size());
      const double xx=sxx-sx*sx/n, yy=syy-sy*sy/n, xy=sxy-sx*sy/n;
      const double xz=sxz-sx*sz/n, yz=syz-sy*sz/n, det=xx*yy-xy*xy;
      if (det<1e-12) continue;
      const double a=(xz*yy-yz*xy)/det, b=(yz*xx-xz*xy)/det;
      const double c=(sz-a*sx-b*sy)/n;
      double residual=0;
      for (const auto& p:neighbors) residual+=std::pow(p[2]-a*p[0]-b*p[1]-c,2);
      center.slope=std::atan(std::hypot(a,b));
      center.roughness=std::sqrt(residual/n);
    }
  }
  const std::map<Key, Cell>& cells() const { return cells_; }
  const Config& config() const { return c_; }
  int cellsPerSide() const { return cells_per_side_; }
  std::array<double,2> center() const {
    return {(minimum_[0]+cells_per_side_/2.0)*c_.resolution,
            (minimum_[1]+cells_per_side_/2.0)*c_.resolution};
  }
  std::array<double,2> position(const Key& k) const {
    return {(k[0]+0.5)*c_.resolution,(k[1]+0.5)*c_.resolution};
  }
 private:
  Config c_;
  int cells_per_side_;
  Key minimum_;
  std::map<Key,Cell> cells_;
  double last_stamp_ = -1.0;
};
}  // namespace l1_terrain
