#pragma once

#include "pcdnav/model/costmap.hpp"
#include "pcdnav/model/planning.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace pcdnav::algorithm_detail {

double normalizeYaw(double yaw);
double yawDifference(double to, double from);
bool hasMapStorage(const Costmap& cm);
bool worldToCellSafe(const Costmap& cm, double x, double y, int& row, int& col);
bool groundAtSafe(const Costmap& cm, double x, double y, double& ground);

class VehicleTraversal {
 public:
  VehicleTraversal(const Costmap& map, bool allow_low);
  bool lowOnlyCell(int id) const;
  bool rawCellFree(int row, int col, double vehicle_top, int* low_cells = nullptr) const;
  bool gridCellFree(int row, int col, const Vehicle* vehicle = nullptr) const;
  bool poseFree(const Vehicle& vehicle, const PathPoint& pose,
                std::vector<std::array<int, 2>>* blocked = nullptr,
                double* low_fraction = nullptr) const;
  bool allowLow() const;
 private:
  bool inflationFromLowOnly(int row, int col, const Vehicle& vehicle) const;
  const Costmap& map_;
  bool allow_low_ = false;
};

bool gridCellFree(const Costmap& cm, int row, int col);
PathPoint poseWithGround(const Costmap& cm, PathPoint pose);
PathPoint advanceCurve(const PathPoint& pose, double signed_length, double curvature);
bool sweepCurveFree(const Costmap& cm, const Vehicle& vehicle,
                    const PathPoint& start, double signed_length, double curvature,
                    const VehicleTraversal& traversal, double* low_exposure = nullptr,
                    bool* touched_low = nullptr);
bool sweepLineFree(const Costmap& cm, const Vehicle& vehicle,
                   const PathPoint& from, const PathPoint& to,
                   const VehicleTraversal& traversal, double* low_exposure = nullptr,
                   bool* touched_low = nullptr);
bool makeConstantCurve(const PathPoint& from, const PathPoint& to,
                       const Vehicle& vehicle, double& signed_length,
                       double& curvature);
double pathLowExposure(const Costmap& cm, const Vehicle& vehicle,
                       const std::vector<PathPoint>& path,
                       const VehicleTraversal& traversal, bool use_curves,
                       bool& touched_low, std::size_t begin = 0,
                       std::size_t end = std::numeric_limits<std::size_t>::max());
bool findNearestGridCell(const Costmap& cm, double x, double y, double max_distance,
                         int& row, int& col);
bool snapPose(const Costmap& cm, const Vehicle& vehicle, const PathPoint& requested,
              const PlannerOptions& options, bool explicit_yaw,
              const VehicleTraversal& traversal, PathPoint& accepted);
bool referencePathSafe(const Costmap& cm, const Vehicle& vehicle,
                       const std::vector<PathPoint>& path,
                       const VehicleTraversal& traversal);
std::vector<PathPoint> smoothCurvaturePath(const Costmap& cm, const Vehicle& vehicle,
                                           const std::vector<PathPoint>& path,
                                           const VehicleTraversal& traversal,
                                           bool original_is_curve);

enum class SearchCompletion { QueueExhausted, BudgetLimit, Invalid };
struct SearchDiagnostics {
  SearchCompletion completion = SearchCompletion::QueueExhausted;
  std::string stop = "搜索队列耗尽";
  int expansions = 0, blocked = 0;
  PathPoint first_blocked;
  void reject(const PathPoint& pose);
  std::string describe(const char* name) const;
};

std::vector<PathPoint> planHybrid(const Costmap& cm, const Vehicle& vehicle,
                                  PathPoint start, const PathPoint& goal,
                                  const PlannerOptions& options, bool require_goal_yaw,
                                  const VehicleTraversal& traversal,
                                  SearchDiagnostics* diagnostic = nullptr);
std::vector<PathPoint> planGridAStarWithSnap(
    const Costmap& cm, double sx, double sy, double gx, double gy,
    double max_snap_distance, const Vehicle* vehicle = nullptr,
    double time_limit_s = 0.0, const VehicleTraversal* traversal = nullptr,
    SearchDiagnostics* diagnostic = nullptr);
bool autoGoalsWithTraversal(const Costmap& cm, const Vehicle& vehicle,
                            PathPoint& start, PathPoint& goal,
                            const VehicleTraversal& traversal);

} // namespace pcdnav::algorithm_detail
