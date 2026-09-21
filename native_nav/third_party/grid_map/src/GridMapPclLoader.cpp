/*
 * GridMapPclLoader.cpp
 *
 * Created on: Aug 26, 2019
 * Author: Edo Jelavic, ETH Zurich Robotic Systems Lab
 *
 * 原文件来自 ANYbotics/grid_map cdd0ea25724723302fa7c1a2e30e3fb8b0a578f4，
 * BSD-3-Clause，适配说明见 third_party/README.md。
 */

#ifdef GRID_MAP_PCL_OPENMP_FOUND
#include <omp.h>
#endif

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <pcl/common/common.h>
#include <pcl/common/io.h>
#include <pcl/io/pcd_io.h>

#include <grid_map_core/GridMapMath.hpp>

#include "grid_map_pcl/GridMapPclLoader.hpp"

namespace grid_map {

using Point = GridMapPclLoader::Point;
using Pointcloud = GridMapPclLoader::Pointcloud;

const grid_map::GridMap& GridMapPclLoader::getGridMap() const { return workingGridMap_; }

void GridMapPclLoader::loadCloudFromPcdFile(const std::string& filename) {
  Pointcloud::Ptr inputCloud(new Pointcloud());
  if (pcl::io::loadPCDFile(filename, *inputCloud) < 0) {
    throw std::runtime_error("无法读取 grid_map 输入点云");
  }
  setInputCloud(inputCloud);
}

void GridMapPclLoader::setInputCloud(Pointcloud::ConstPtr inputCloud) {
  if (!inputCloud) throw std::invalid_argument("grid_map 输入点云为空");
  setRawInputCloud(inputCloud);
  setWorkingCloud(inputCloud);
}

void GridMapPclLoader::setRawInputCloud(Pointcloud::ConstPtr rawInputCloud) {
  rawInputCloud_.reset(new Pointcloud());
  pcl::copyPointCloud(*rawInputCloud, *rawInputCloud_);
}

void GridMapPclLoader::setWorkingCloud(Pointcloud::ConstPtr workingCloud) {
  workingCloud_.reset(new Pointcloud());
  pcl::copyPointCloud(*workingCloud, *workingCloud_);
}

void GridMapPclLoader::preProcessInputCloud() {
  if (!workingCloud_) throw std::runtime_error("grid_map 尚未设置输入点云");
  // 保留上游 PCL 预处理顺序；本项目预处理已完成，默认全部关闭。
  if (params_.remove_outliers) setWorkingCloud(pointcloudProcessor_.removeOutliersFromInputCloud(workingCloud_));
  if (params_.downsample) setWorkingCloud(pointcloudProcessor_.downsampleInputCloud(workingCloud_));
  setWorkingCloud(pointcloudProcessor_.applyRigidBodyTransformation(workingCloud_));
}

void GridMapPclLoader::initializeGridMapGeometryFromInputCloud() {
  if (!workingCloud_ || workingCloud_->empty()) throw std::runtime_error("grid_map 输入点云为空");
  if (!std::isfinite(params_.resolution) || params_.resolution < 1e-4) {
    throw std::runtime_error("grid_map 栅格分辨率无效");
  }
  workingGridMap_.clearAll();
  pcl::PointXYZ minBound, maxBound;
  pcl::getMinMax3D(*workingCloud_, minBound, maxBound);
  const grid_map::Length length(maxBound.x - minBound.x, maxBound.y - minBound.y);
  const grid_map::Position position((maxBound.x + minBound.x) / 2.0, (maxBound.y + minBound.y) / 2.0);
  workingGridMap_.setGeometry(length, params_.resolution, position);
}

void GridMapPclLoader::addLayerFromInputCloud(const std::string& layer) {
  if (workingGridMap_.getSize().prod() == 0) throw std::runtime_error("grid_map 几何尚未初始化");
  // 保留上游的“格内欧氏聚类→最低簇均值”流程。
  preprocessGridMapCells();
  workingGridMap_.add(layer);
  grid_map::Matrix& gridMapData = workingGridMap_.get(layer);
  const unsigned int gridSize = static_cast<unsigned int>(workingGridMap_.getSize().prod());
#ifdef GRID_MAP_PCL_OPENMP_FOUND
  omp_set_num_threads(std::max(1, static_cast<int>(params_.num_threads)));
#pragma omp parallel for schedule(dynamic, 10)
#endif
  for (int linear = 0; linear < static_cast<int>(gridSize); ++linear) {
    processGridMapCell(static_cast<unsigned int>(linear), &gridMapData);
  }
}

void GridMapPclLoader::processGridMapCell(const unsigned int linearGridMapIndex, grid_map::Matrix* gridMapData) {
  const grid_map::Index index(
      grid_map::getIndexFromLinearIndex(linearGridMapIndex, workingGridMap_.getSize()));
  const Pointcloud::Ptr points = getPointcloudInsideGridMapCellBorder(index);
  if (!points || points->size() < params_.min_points_per_cell ||
      points->size() > params_.max_points_per_cell) {
    return;
  }
  auto& clusterHeights = clusterHeightsWithingGridMapCell_[index(0)][index(1)];
  std::vector<NativeClusterEvidence> evidence;
  calculateElevationFromPointsInsideGridMapCell(points, clusterHeights, evidence);
  if (clusterHeights.empty()) {
    (*gridMapData)(index(0), index(1)) = std::numeric_limits<float>::quiet_NaN();
    return;
  }
  const auto selected = params_.use_max_height
      ? std::max_element(clusterHeights.begin(), clusterHeights.end())
      : std::min_element(clusterHeights.begin(), clusterHeights.end());
  const std::size_t selected_index = static_cast<std::size_t>(selected - clusterHeights.begin());
  (*gridMapData)(index(0), index(1)) = *selected;
  selectedClusterEvidence_[index(0)][index(1)] = evidence[selected_index];
}

void GridMapPclLoader::calculateElevationFromPointsInsideGridMapCell(
    Pointcloud::ConstPtr cloud, std::vector<float>& heights,
    std::vector<NativeClusterEvidence>& evidence) const {
  heights.clear();
  evidence.clear();
  const std::vector<Pointcloud::Ptr> clusters = pointcloudProcessor_.extractClusterCloudsFromPointcloud(cloud);
  heights.reserve(clusters.size());
  evidence.reserve(clusters.size());
  for (const Pointcloud::Ptr& cluster : clusters) {
    if (!cluster || cluster->empty()) continue;
    double sum = 0.0;
    NativeClusterEvidence item;
    item.min_height = std::numeric_limits<float>::infinity();
    item.max_height = -std::numeric_limits<float>::infinity();
    for (const Point& point : cluster->points) {
      sum += point.z;
      item.min_height = std::min(item.min_height, point.z);
      item.max_height = std::max(item.max_height, point.z);
    }
    item.mean_height = static_cast<float>(sum / static_cast<double>(cluster->size()));
    item.points = static_cast<unsigned int>(cluster->size());
    item.valid = true;
    heights.push_back(item.mean_height);
    evidence.push_back(item);
  }
}

GridMapPclLoader::Pointcloud::Ptr GridMapPclLoader::getPointcloudInsideGridMapCellBorder(
    const grid_map::Index& index) const {
  if (index.x() < 0 || index.y() < 0 ||
      index.x() >= static_cast<int>(pointcloudWithinGridMapCell_.size()) ||
      index.y() >= static_cast<int>(pointcloudWithinGridMapCell_[index.x()].size())) {
    return Pointcloud::Ptr();
  }
  return pointcloudWithinGridMapCell_[index.x()][index.y()];
}

void GridMapPclLoader::setParameters(const grid_map_pcl::NativeParameters& parameters) {
  if (!std::isfinite(parameters.resolution) || parameters.resolution <= 0.0 ||
      !std::isfinite(parameters.cluster_tolerance) || parameters.cluster_tolerance <= 0.0 ||
      parameters.cluster_min_points == 0 || parameters.min_points_per_cell == 0 ||
      parameters.max_points_per_cell < parameters.min_points_per_cell) {
    throw std::invalid_argument("grid_map 参数无效");
  }
  params_ = parameters;
  // 上游 setParameters 只更新 loader，本适配同步给 PCL 处理器。
  pointcloudProcessor_.setParameters(params_);
}

void GridMapPclLoader::savePointCloudAsPcdFile(const std::string& filename) const {
  if (workingCloud_) grid_map_pcl::PointcloudProcessor::savePointCloudAsPcdFile(filename, *workingCloud_);
}

void GridMapPclLoader::preprocessGridMapCells() {
  allocateSpaceForCloudsInsideCells();
  dispatchWorkingCloudToGridMapCells();
}

void GridMapPclLoader::allocateSpaceForCloudsInsideCells() {
  const unsigned int dimX = static_cast<unsigned int>(workingGridMap_.getSize().x());
  const unsigned int dimY = static_cast<unsigned int>(workingGridMap_.getSize().y());
  pointcloudWithinGridMapCell_.assign(dimX, std::vector<Pointcloud::Ptr>(dimY));
  clusterHeightsWithingGridMapCell_.assign(dimX, std::vector<std::vector<float>>(dimY));
  selectedClusterEvidence_.assign(dimX, std::vector<NativeClusterEvidence>(dimY));
  // 只建立空指针槽位，避免全图百万个空格各分配一个 PointCloud。
}

void GridMapPclLoader::dispatchWorkingCloudToGridMapCells() {
  if (!workingCloud_) return;
  for (const Point& point : workingCloud_->points) {
    grid_map::Index index;
    // 上游未检查返回值；边界点不在地图内时必须跳过。
    if (!workingGridMap_.getIndex(grid_map::Position(point.x, point.y), index)) continue;
    Pointcloud::Ptr& cell = pointcloudWithinGridMapCell_[index.x()][index.y()];
    if (!cell) cell.reset(new Pointcloud());
    cell->push_back(point);
  }
}

}  // namespace grid_map
