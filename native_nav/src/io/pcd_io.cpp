#include "pcdnav/io/pcd_io.hpp"
#include <pcl/filters/filter.h>
#include <pcl/io/pcd_io.h>
#include <stdexcept>
#include <vector>
namespace pcdnav {
CloudPtr loadPcd(const std::string& path) {
  auto loaded = CloudPtr(new CloudT());
  if (pcl::io::loadPCDFile<PointT>(path, *loaded) < 0) {
    throw std::runtime_error("无法读取 PCD: " + path);
  }
  auto cloud = CloudPtr(new CloudT());
  std::vector<int> kept;
  pcl::removeNaNFromPointCloud(*loaded, *cloud, kept);
  if (cloud->empty()) throw std::runtime_error("PCD 不包含有效点: " + path);
  return cloud;
}
CloudPtr loadRawPcd(const std::string& path) {
  CloudPtr cloud(new CloudT);
  if (pcl::io::loadPCDFile<PointT>(path, *cloud) < 0 || cloud->empty()) {
    throw std::runtime_error("无法读取原始PCD或点云为空：" + path);
  }
  return cloud;
}
}
