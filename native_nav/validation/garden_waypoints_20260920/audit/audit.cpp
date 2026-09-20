#include "../../../src/planner.cpp"
#include <iostream>
#include <iomanip>

int main(int argc, char** argv) {
  using namespace pcdnav;
  if (argc != 2) return 2;
  PipelineOptions options;
  auto raw = loadPcd(argv[1]);
  CloudPtr rejected;
  auto filtered = removeIsolatedPoints(raw, options.noise_radius,
                                      options.noise_min_neighbors, rejected);
  auto ground = fitLocalGround(filtered, options.ground);
  auto cm = buildLocalCostmap(filtered, ground, options);
  std::cout << std::unitbuf << std::setprecision(12);
  std::cout << "实际重建：原始 " << raw->size() << "，过滤 " << filtered->size()
            << "，地面 " << ground.ground->size() << "，地图 " << cm.rows << "x" << cm.cols << "\n";
  std::vector<PathPoint> points{
      {77.85074159221878,-5.446313140108089,missingHeight,0},
      {73.28703253543293,-0.41529691111753664,missingHeight,0},
      {67.14963070044503,-1.5158317112092163,missingHeight,0},
      {26.70572630065317,-32.488025370932206,missingHeight,0},
      {14.588291908497624,-24.46984325597853,missingHeight,0}};
  for (size_t i=0;i<points.size();++i) {
    const auto p=points[i];
    const double yaw=i+1<points.size()?std::atan2(points[i+1].y-p.y,points[i+1].x-p.x):
                                     std::atan2(p.y-points[i-1].y,p.x-points[i-1].x);
    PathPoint requested=p, accepted;
    requested.yaw=yaw;
    const bool fixed=snapPose(cm,options.vehicle,requested,2.0,accepted);
    std::cout << "路径点 " << i+1 << " 推断角度 " << yaw*180/kPi << " 固定航向吸附 " << fixed;
    if(fixed)std::cout << " 位置 " << accepted.x << "," << accepted.y << " 偏移 " << std::hypot(accepted.x-p.x,accepted.y-p.y);
    std::cout << "\n";
    int feasible=0, exact=0;
    double best=std::numeric_limits<double>::infinity();
    PathPoint closest;
    for(int degree=0;degree<360;++degree) {
      requested.yaw=degree*kPi/180;
      if(isPoseFree(cm,options.vehicle,requested))++exact;
      if(snapPose(cm,options.vehicle,requested,2.0,accepted)) {
        ++feasible;
        double distance=std::hypot(accepted.x-p.x,accepted.y-p.y);
        if(distance<best) {best=distance;closest=accepted;}
      }
    }
    std::cout << "路径点 " << i+1 << " 原位置可行角度数 " << exact << " / 360，2米内可行角度数 " << feasible << " / 360";
    if(feasible)std::cout << " 最近通过位置 " << closest.x << "," << closest.y << " 角度 " << closest.yaw*180/kPi << " 偏移 " << best;
    std::cout << "\n";
  }
  PlannerOptions planner;
  auto plan=planWaypoints(cm,options.vehicle,points,planner);
  std::cout << "原算法实际结果：" << plan.message << "，已接受点 " << plan.waypoints.size() << "，失败段 " << plan.failed_segment << "\n";
}
