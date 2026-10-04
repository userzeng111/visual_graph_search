#pragma once

#include "pcdnav/model/point_cloud.hpp"
#include "pcdnav/model/ground.hpp"
#include "pcdnav/model/options.hpp"

namespace pcdnav {

CloudPtr voxelDownsample(const CloudPtr& in,double leaf);
CloudPtr removeIsolatedPoints(const CloudPtr& in,double radius,int min_neighbors,CloudPtr& rejected,
                             int threads=0,std::vector<int>* kept_indices=nullptr);
void filterNonGroundPoints(GroundResult& ground,const PipelineOptions& options);

} // namespace pcdnav
