#include "pcdnav/core.hpp"

#include <pcl/common/centroid.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <numeric>
#include <queue>
#include <random>
#include <stdexcept>
#include <unordered_map>

namespace pcdnav {

static CloudPtr makeCloud() { return CloudPtr(new CloudT()); }

CloudPtr loadPcd(const std::string& path) {
  auto cloud = makeCloud();
  if (pcl::io::loadPCDFile<PointT>(path, *cloud) < 0 || cloud->empty()) {
    throw std::runtime_error("无法读取 PCD: " + path);
  }
  return cloud;
}

CloudPtr voxelDownsample(const CloudPtr& in, double leaf) {
  if (!in || leaf <= 0.0) return in;
  auto out = makeCloud();
  pcl::VoxelGrid<PointT> vg;
  vg.setInputCloud(in);
  vg.setLeafSize(static_cast<float>(leaf), static_cast<float>(leaf),
                 static_cast<float>(leaf));
  vg.filter(*out);
  return out;
}

CloudPtr heightBandFilter(const CloudPtr& in, double z_min, double z_max) {
  auto out = makeCloud();
  out->reserve(in->size());
  for (const auto& p : in->points) {
    if (p.z >= z_min && p.z <= z_max) out->push_back(p);
  }
  return out;
}

// 体素切块取低分位地面候选
static CloudPtr extractVoxelGroundCandidates(const CloudPtr& in, double voxel_xy,
                                             double low_percentile,
                                             int min_pts) {
  if (!in || in->empty()) return makeCloud();
  double ox = std::numeric_limits<double>::max();
  double oy = std::numeric_limits<double>::max();
  for (const auto& p : in->points) {
    ox = std::min(ox, static_cast<double>(p.x));
    oy = std::min(oy, static_cast<double>(p.y));
  }
  std::unordered_map<long long, std::vector<int>> buckets;
  buckets.reserve(in->size() / 4 + 1);
  for (int i = 0; i < static_cast<int>(in->size()); ++i) {
    const auto& p = in->points[i];
    long long cx = static_cast<long long>(std::floor((p.x - ox) / voxel_xy));
    long long cy = static_cast<long long>(std::floor((p.y - oy) / voxel_xy));
    buckets[(cy << 32) ^ (cx & 0xffffffffLL)].push_back(i);
  }
  auto cand = makeCloud();
  for (auto& kv : buckets) {
    auto& ids = kv.second;
    if (static_cast<int>(ids.size()) < min_pts) continue;
    std::vector<float> zs;
    zs.reserve(ids.size());
    for (int id : ids) zs.push_back(in->points[id].z);
    std::sort(zs.begin(), zs.end());
    size_t k = static_cast<size_t>(zs.size() * low_percentile / 100.0);
    if (k >= zs.size()) k = zs.size() - 1;
    float zthr = zs[k] + 0.05f;
    for (int id : ids) {
      if (in->points[id].z <= zthr) cand->push_back(in->points[id]);
    }
  }
  return cand;
}

Plane estimateLocalGroundPlane(const CloudPtr& in, const GroundOptions& opt,
                               CloudPtr* candidates_out) {
  auto cand =
      extractVoxelGroundCandidates(in, opt.voxel_xy, opt.low_percentile, 5);
  if (candidates_out) *candidates_out = cand;
  if (cand->size() < 3) {
    Plane pl;
    pl.c = 0.0;
    return pl;
  }
  std::mt19937 rng(0);
  std::uniform_int_distribution<int> dist(0, static_cast<int>(cand->size()) - 1);
  int best_count = -1;
  Plane best;
  best.c = cand->points[cand->size() / 2].z;
  const int iters = 300;
  for (int it = 0; it < iters; ++it) {
    int i = dist(rng), j = dist(rng), k = dist(rng);
    if (i == j || j == k || i == k) continue;
    const auto& p0 = cand->points[i];
    const auto& p1 = cand->points[j];
    const auto& p2 = cand->points[k];
    double v1x = p1.x - p0.x, v1y = p1.y - p0.y, v1z = p1.z - p0.z;
    double v2x = p2.x - p0.x, v2y = p2.y - p0.y, v2z = p2.z - p0.z;
    double nx = v1y * v2z - v1z * v2y;
    double ny = v1z * v2x - v1x * v2z;
    double nz = v1x * v2y - v1y * v2x;
    double nn = std::sqrt(nx * nx + ny * ny + nz * nz);
    if (nn < 1e-12) continue;
    if (std::fabs(nz) / nn < opt.min_normal_z) continue;
    double a = -nx / nz, b = -ny / nz;
    double c = p0.z - a * p0.x - b * p0.y;
    int count = 0;
    for (const auto& p : cand->points) {
      if (std::fabs(a * p.x + b * p.y + c - p.z) < opt.inlier_threshold)
        ++count;
    }
    if (count > best_count) {
      best_count = count;
      best.a = a;
      best.b = b;
      best.c = c;
      best.inlier_ratio = static_cast<double>(count) / cand->size();
    }
  }
  return best;
}

CloudPtr normalizeGroundToZero(const CloudPtr& in, const Plane& plane,
                               bool local_min, double cell) {
  auto out = makeCloud();
  out->reserve(in->size());
  std::unordered_map<long long, float> cell_min;
  if (local_min && cell > 0) {
    double ox = 0, oy = 0;
    bool first = true;
    for (const auto& p : in->points) {
      if (first) {
        ox = p.x;
        oy = p.y;
        first = false;
      } else {
        ox = std::min(ox, static_cast<double>(p.x));
        oy = std::min(oy, static_cast<double>(p.y));
      }
    }
    for (const auto& p : in->points) {
      long long cx = static_cast<long long>(std::floor((p.x - ox) / cell));
      long long cy = static_cast<long long>(std::floor((p.y - oy) / cell));
      long long key = (cy << 32) ^ (cx & 0xffffffffLL);
      auto it = cell_min.find(key);
      if (it == cell_min.end() || p.z < it->second) cell_min[key] = p.z;
    }
    for (const auto& p : in->points) {
      long long cx = static_cast<long long>(std::floor((p.x - ox) / cell));
      long long cy = static_cast<long long>(std::floor((p.y - oy) / cell));
      long long key = (cy << 32) ^ (cx & 0xffffffffLL);
      double g = plane.a * p.x + plane.b * p.y + plane.c;
      float lm = cell_min[key];
      if (lm < g) g = lm;
      PointT q = p;
      q.z = static_cast<float>(p.z - g);
      out->push_back(q);
    }
    return out;
  }
  for (const auto& p : in->points) {
    double g = plane.a * p.x + plane.b * p.y + plane.c;
    PointT q = p;
    q.z = static_cast<float>(p.z - g);
    out->push_back(q);
  }
  return out;
}

Costmap buildRegionalCostmap(const CloudPtr& pts, const Vehicle& veh,
                             double resolution, int min_points) {
  Costmap cm;
  cm.resolution = resolution;
  if (!pts || pts->empty()) return cm;
  double minx = pts->points[0].x, maxx = minx;
  double miny = pts->points[0].y, maxy = miny;
  for (const auto& p : pts->points) {
    minx = std::min(minx, static_cast<double>(p.x));
    maxx = std::max(maxx, static_cast<double>(p.x));
    miny = std::min(miny, static_cast<double>(p.y));
    maxy = std::max(maxy, static_cast<double>(p.y));
  }
  cm.origin_x = minx - resolution;
  cm.origin_y = miny - resolution;
  cm.cols = std::max(1, static_cast<int>(std::ceil((maxx - cm.origin_x) / resolution)) + 1);
  cm.rows = std::max(1, static_cast<int>(std::ceil((maxy - cm.origin_y) / resolution)) + 1);
  cm.region.assign(static_cast<size_t>(cm.rows) * cm.cols, 0);
  cm.lethal.assign(cm.region.size(), 0);

  const double low_h = 0.30;
  const double lethal_h = veh.lethalHeight();
  std::vector<int> c_low(cm.region.size(), 0), c_mid(cm.region.size(), 0),
      c_high(cm.region.size(), 0);
  for (const auto& p : pts->points) {
    int r, c;
    cm.worldToCell(p.x, p.y, r, c);
    if (!cm.inBounds(r, c)) continue;
    int id = cm.index(r, c);
    if (p.z >= -0.05 && p.z < low_h) ++c_low[id];
    else if (p.z >= low_h && p.z <= lethal_h) ++c_mid[id];
    else if (p.z > lethal_h && p.z <= lethal_h + 1.5) ++c_high[id];
  }
  for (int i = 0; i < static_cast<int>(cm.region.size()); ++i) {
    bool has_near = (c_low[i] + c_mid[i]) >= min_points;
    bool mid = c_mid[i] >= min_points;
    bool low = c_low[i] >= min_points;
    bool high = c_high[i] >= min_points;
    if (mid || (low && high) || (low && has_near)) {
      cm.lethal[i] = 1;
      cm.region[i] = 2;
    } else if (low) {
      cm.lethal[i] = 1;
      cm.region[i] = 1;
    } else if (high && !has_near) {
      cm.region[i] = 3;  // 可穿越高空
    }
  }
  // 膨胀
  double infl = veh.inflationRadius();
  int rad = static_cast<int>(std::ceil(infl / resolution));
  if (rad > 0) {
    std::vector<uint8_t> infl_mask(cm.region.size(), 0);
    for (int r = 0; r < cm.rows; ++r) {
      for (int c = 0; c < cm.cols; ++c) {
        if (!cm.lethal[cm.index(r, c)]) continue;
        for (int dr = -rad; dr <= rad; ++dr) {
          for (int dc = -rad; dc <= rad; ++dc) {
            if (dr * dr + dc * dc > rad * rad) continue;
            int rr = r + dr, cc = c + dc;
            if (cm.inBounds(rr, cc)) infl_mask[cm.index(rr, cc)] = 1;
          }
        }
      }
    }
    for (int i = 0; i < static_cast<int>(cm.region.size()); ++i) {
      if (infl_mask[i] && cm.region[i] == 0) cm.region[i] = 4;
    }
  }
  return cm;
}

std::vector<PathPoint> planGridAStar(const Costmap& cm, double sx, double sy,
                                     double gx, double gy) {
  std::vector<PathPoint> path;
  if (cm.rows <= 0) return path;
  auto freeCell = [&](int r, int c) {
    if (!cm.inBounds(r, c)) return false;
    uint8_t v = cm.region[cm.index(r, c)];
    return v == 0 || v == 3;
  };
  int sr, sc, gr, gc;
  cm.worldToCell(sx, sy, sr, sc);
  cm.worldToCell(gx, gy, gr, gc);
  auto snap = [&](int r, int c) {
    if (freeCell(r, c)) return std::make_pair(r, c);
    for (int rad = 1; rad < 30; ++rad) {
      for (int dr = -rad; dr <= rad; ++dr)
        for (int dc = -rad; dc <= rad; ++dc) {
          int rr = r + dr, cc = c + dc;
          if (freeCell(rr, cc)) return std::make_pair(rr, cc);
        }
    }
    return std::make_pair(-1, -1);
  };
  auto s = snap(sr, sc);
  auto g = snap(gr, gc);
  if (s.first < 0 || g.first < 0) return path;
  const int N = cm.rows * cm.cols;
  std::vector<float> gcost(N, 1e30f);
  std::vector<int> parent(N, -1);
  std::vector<uint8_t> closed(N, 0);
  auto idx = [&](int r, int c) { return cm.index(r, c); };
  using Node = std::tuple<float, int, int>;
  std::priority_queue<Node, std::vector<Node>, std::greater<Node>> open;
  auto heur = [&](int r, int c) {
    return static_cast<float>(std::hypot(r - g.first, c - g.second));
  };
  gcost[idx(s.first, s.second)] = 0.f;
  open.emplace(heur(s.first, s.second), s.first, s.second);
  const int dr8[] = {-1, -1, -1, 0, 0, 1, 1, 1};
  const int dc8[] = {-1, 0, 1, -1, 1, -1, 0, 1};
  const float w8[] = {1.414f, 1.f, 1.414f, 1.f, 1.f, 1.414f, 1.f, 1.414f};
  while (!open.empty()) {
    auto [f, r, c] = open.top();
    open.pop();
    int id = idx(r, c);
    if (closed[id]) continue;
    closed[id] = 1;
    if (r == g.first && c == g.second) {
      std::vector<std::pair<int, int>> cells;
      int cur = id;
      while (cur >= 0) {
        cells.emplace_back(cur / cm.cols, cur % cm.cols);
        cur = parent[cur];
      }
      std::reverse(cells.begin(), cells.end());
      for (size_t i = 0; i < cells.size(); ++i) {
        double x, y;
        cm.cellToWorld(cells[i].first, cells[i].second, x, y);
        double yaw = 0.0;
        if (i + 1 < cells.size()) {
          double x2, y2;
          cm.cellToWorld(cells[i + 1].first, cells[i + 1].second, x2, y2);
          yaw = std::atan2(y2 - y, x2 - x);
        }
        path.push_back({x, y, yaw});
      }
      return path;
    }
    for (int k = 0; k < 8; ++k) {
      int nr = r + dr8[k], nc = c + dc8[k];
      if (!freeCell(nr, nc)) continue;
      if (dr8[k] && dc8[k]) {
        if (!freeCell(r + dr8[k], c) || !freeCell(r, c + dc8[k])) continue;
      }
      float ng = gcost[id] + w8[k];
      int nid = idx(nr, nc);
      if (ng < gcost[nid]) {
        gcost[nid] = ng;
        parent[nid] = id;
        open.emplace(ng + heur(nr, nc), nr, nc);
      }
    }
  }
  return path;
}

}  // namespace pcdnav

