#include "pcdnav/io/ui_export.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace {
std::string read(const std::filesystem::path& path) {
  std::ifstream input(path,std::ios::binary);
  if(!input)throw std::runtime_error("无法读取导出验证文件");
  return {std::istreambuf_iterator<char>(input),std::istreambuf_iterator<char>()};
}
void require(bool condition,const char* message) {
  if(!condition)throw std::runtime_error(message);
}
}
int main() {
  try {
    pcdnav::Costmap map;
    pcdnav::GroundResult ground;
    pcdnav::DebugStages stages;
    pcdnav::PipelineOptions options;
    pcdnav::PlanResult plan;
    // 跨越多次缓冲边界，并覆盖科学记数、极值、负零及非有限高程。
    const double edges[]={0.,-0.,1e-5,1e-4,1e9,1e10,1.2345678905,-9.9999999995,
        std::numeric_limits<double>::max(),std::numeric_limits<double>::denorm_min(),
        std::numeric_limits<double>::infinity(),pcdnav::missingHeight};
    constexpr int count=12000;
    map.rows=1;map.cols=count;
    map.region.assign(count,5);map.ground_model_cell.assign(count,-1);
    map.ground_evidence.assign(count,0);map.non_low_ceiling_z.assign(count,pcdnav::missingHeight);
    stages.raw.reset(new pcdnav::CloudT);
    std::ostringstream expected_numbers,expected_xyz;
    expected_numbers<<std::setprecision(10);expected_xyz<<std::setprecision(10);
    for(int i=0;i<count;++i) {
      const double value=i<120?edges[i%12]:std::sin(i*.173)*std::pow(10.,i%20-10);
      map.ground_z.push_back(value);
      if(i)expected_numbers<<',';
      if(std::isfinite(value))expected_numbers<<value;else expected_numbers<<"null";
      const pcdnav::PointT point(static_cast<float>(std::sin(i*.37)*1e5),
          static_cast<float>(i*1e-8),static_cast<float>(-i*.017));
      stages.raw->push_back(point);
      expected_xyz<<point.x<<' '<<point.y<<' '<<point.z<<'\n';
    }
    const auto dir=std::filesystem::current_path()/"ui_export_fixture";
    std::string error;
    if(!pcdnav::exportForUi(map,plan,ground,stages,options,dir.u8string(),error))
      throw std::runtime_error(error);
    const auto meta=read(dir/"meta.json");
    require(meta.find("\"ground_z\":["+expected_numbers.str()+"]")!=std::string::npos,
        "缓冲数值导出改变了原有10位有效数字格式");
    require(read(dir/"stage_raw.xyz")==expected_xyz.str(),"缓冲XYZ导出改变了原点序或坐标精度");
    std::ostringstream expected_indices,expected_evidence;
    for(int i=0;i<count;++i) {
      if(i){expected_indices<<',';expected_evidence<<',';}
      expected_indices<<-1;expected_evidence<<0;
    }
    require(meta.find("\"ground_model_cell\":["+expected_indices.str()+"]")!=std::string::npos,
        "整数来源索引导出发生变化");
    require(meta.find("\"ground_evidence\":["+expected_evidence.str()+"]")!=std::string::npos,
        "字节证据导出没有使用数值格式");
    require(!pcdnav::exportForUi(map,plan,ground,stages,options,(dir/"meta.json"/"invalid").u8string(),error)
        &&error.find("导出失败")!=std::string::npos,"文件导出失败没有上报错误");
    std::cout<<"数值导出兼容性验证通过\n";
    return 0;
  } catch(const std::exception& error) {
    std::cerr<<"数值导出验证失败："<<error.what()<<'\n';return 1;
  }
}
