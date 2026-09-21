/*
 * PointcloudProcessor.cpp
 *
 * Created on: Nov 21, 2019
 * Author: Edo Jelavic, ETH Zurich Robotic Systems Lab
 *
 * 原文件来自 ANYbotics/grid_map cdd0ea25724723302fa7c1a2e30e3fb8b0a578f4，
 * BSD-3-Clause，适配说明见 third_party/README.md。
 */

#include "grid_map_pcl/PointcloudProcessor.hpp"

#include <pcl/common/transforms.h>
#include <pcl/conversions.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/segmentation/extract_clusters.h>

#include <Eigen/Geometry>

namespace grid_map {
namespace grid_map_pcl {

using Pointcloud = PointcloudProcessor::Pointcloud;

Pointcloud::Ptr PointcloudProcessor::removeOutliersFromInputCloud(Pointcloud::ConstPtr inputCloud) const {
  pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
  sor.setInputCloud(inputCloud);
  sor.setMeanK(params_.outlier_mean_k);
  sor.setStddevMulThresh(params_.outlier_stddev);
  Pointcloud::Ptr filteredCloud(new Pointcloud());
  sor.filter(*filteredCloud);
  return filteredCloud;
}

std::vector<Pointcloud::Ptr> PointcloudProcessor::extractClusterCloudsFromPointcloud(
    Pointcloud::ConstPtr inputCloud) const {
  std::vector<pcl::PointIndices> clusterIndices = extractClusterIndicesFromPointcloud(inputCloud);
  std::vector<Pointcloud::Ptr> clusterClouds;
  clusterClouds.reserve(clusterIndices.size());
  for (const auto& indicesSet : clusterIndices) {
    clusterClouds.push_back(makeCloudFromIndices(indicesSet.indices, inputCloud));
  }
  return clusterClouds;
}

// 保留上游的 PCL EuclideanClusterExtraction。
std::vector<pcl::PointIndices> PointcloudProcessor::extractClusterIndicesFromPointcloud(
    Pointcloud::ConstPtr inputCloud) const {
  pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
  tree->setInputCloud(inputCloud);
  std::vector<pcl::PointIndices> clusterIndices;
  pcl::EuclideanClusterExtraction<pcl::PointXYZ> extraction;
  extraction.setClusterTolerance(params_.cluster_tolerance);
  extraction.setMinClusterSize(params_.cluster_min_points);
  extraction.setMaxClusterSize(params_.cluster_max_points);
  extraction.setSearchMethod(tree);
  extraction.setInputCloud(inputCloud);
  extraction.extract(clusterIndices);
  return clusterIndices;
}

Pointcloud::Ptr PointcloudProcessor::makeCloudFromIndices(const std::vector<int>& indices,
                                                           Pointcloud::ConstPtr inputCloud) {
  Pointcloud::Ptr cloud(new Pointcloud());
  cloud->points.reserve(indices.size());
  for (const int index : indices) cloud->points.push_back(inputCloud->points[static_cast<std::size_t>(index)]);
  cloud->is_dense = true;
  return cloud;
}

Pointcloud::Ptr PointcloudProcessor::downsampleInputCloud(Pointcloud::ConstPtr inputCloud) const {
  pcl::VoxelGrid<pcl::PointXYZ> voxelGrid;
  voxelGrid.setInputCloud(inputCloud);
  const auto& voxelSize = params_.voxel_size;
  voxelGrid.setLeafSize(static_cast<float>(voxelSize.x()), static_cast<float>(voxelSize.y()),
                        static_cast<float>(voxelSize.z()));
  Pointcloud::Ptr downsampledCloud(new Pointcloud());
  voxelGrid.filter(*downsampledCloud);
  return downsampledCloud;
}

void PointcloudProcessor::savePointCloudAsPcdFile(const std::string& filename, const Pointcloud& cloud) {
  pcl::PCDWriter writer;
  pcl::PCLPointCloud2 pointCloud2;
  pcl::toPCLPointCloud2(cloud, pointCloud2);
  writer.write(filename, pointCloud2, Eigen::Vector4f::Zero(), Eigen::Quaternionf::Identity(), false);
}

Pointcloud::Ptr PointcloudProcessor::applyRigidBodyTransformation(Pointcloud::ConstPtr inputCloud) const {
  Eigen::Affine3f transform = Eigen::Affine3f::Identity();
  transform.translation() = params_.translation.cast<float>();
  transform.rotate(Eigen::AngleAxisf(static_cast<float>(params_.rpy_intrinsic.x()), Eigen::Vector3f::UnitX()));
  transform.rotate(Eigen::AngleAxisf(static_cast<float>(params_.rpy_intrinsic.y()), Eigen::Vector3f::UnitY()));
  transform.rotate(Eigen::AngleAxisf(static_cast<float>(params_.rpy_intrinsic.z()), Eigen::Vector3f::UnitZ()));
  Pointcloud::Ptr transformedCloud(new Pointcloud());
  pcl::transformPointCloud(*inputCloud, *transformedCloud, transform);
  return transformedCloud;
}

}  // namespace grid_map_pcl
}  // namespace grid_map
