// ======================================================================================
// Copyright 2017 State Key Laboratory of Remote Sensing Science, 
// Institute of Remote Sensing Science and Engineering, Beijing Normal University

// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at

//     http://www.apache.org/licenses/LICENSE-2.0

// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
// ======================================================================================

#include "c2cdist.h"
#include <cmath>
#include <cstdint>


void c2cdist::calCloud2CloudDist(Cloth           & cloth,
                                 csf::PointCloud & pc,
                                 std::vector<int>& groundIndexes,
                                 std::vector<int>& offGroundIndexes) {
    groundIndexes.resize(0);
    offGroundIndexes.resize(0);

    const int maxCol = cloth.num_particles_width - 1;
    const int maxRow = cloth.num_particles_height - 1;
    const int pointCount = static_cast<int>(pc.size());
    std::vector<std::uint8_t> is_ground(pc.size(), 0);
#ifdef CSF_USE_OPENMP
#pragma omp parallel for schedule(static) num_threads(processing_threads_) if(processing_threads_ > 1 && pointCount >= 1024)
#endif
    for (int point_index = 0; point_index < pointCount; ++point_index) {
        const std::size_t i = static_cast<std::size_t>(point_index);

        double pc_x = pc[i].x;
        double pc_z = pc[i].z;

        double deltaX = pc_x - cloth.origin_pos.f[0];
        double deltaZ = pc_z - cloth.origin_pos.f[2];

        int col0 = int(deltaX / cloth.step_x);
        int row0 = int(deltaZ / cloth.step_y);

        // Points on the last cloth row/column (or just past it due to
        // floating-point rounding of the grid size) would otherwise make
        // col0+1 / row0+1 index past particles. getParticle() is unchecked.
        if (col0 < 0) {
            col0 = 0;
        } else if (col0 > maxCol) {
            col0 = maxCol;
        }

        if (row0 < 0) {
            row0 = 0;
        } else if (row0 > maxRow) {
            row0 = maxRow;
        }

        int col1 = col0 + 1;
        int row1 = row0;
        int col2 = col0 + 1;
        int row2 = row0 + 1;
        int col3 = col0;
        int row3 = row0 + 1;

        if (col1 > maxCol) {
            col1 = maxCol;
            col2 = maxCol;
        }

        if (row2 > maxRow) {
            row2 = maxRow;
            row3 = maxRow;
        }

        double subdeltaX = (deltaX - col0 * cloth.step_x) / cloth.step_x;
        double subdeltaZ = (deltaZ - row0 * cloth.step_y) / cloth.step_y;

        double fxy
            = cloth.getParticle(col0, row0)->pos.f[1] * (1 - subdeltaX) * (1 - subdeltaZ) +
              cloth.getParticle(col3, row3)->pos.f[1] * (1 - subdeltaX) * subdeltaZ +
              cloth.getParticle(col2, row2)->pos.f[1] * subdeltaX * subdeltaZ +
              cloth.getParticle(col1, row1)->pos.f[1] * subdeltaX * (1 - subdeltaZ);
        double height_var = fxy - pc[i].y;

        if (std::fabs(height_var) < class_treshold) {
            is_ground[i] = 1;
        }
    }
    for (int point_index = 0; point_index < pointCount; ++point_index) {
        if (is_ground[static_cast<std::size_t>(point_index)] != 0) {
            groundIndexes.push_back(point_index);
        } else {
            offGroundIndexes.push_back(point_index);
        }
    }
}
