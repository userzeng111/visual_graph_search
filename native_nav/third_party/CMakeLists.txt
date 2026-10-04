# 固定上游版本的最小原生构建。主工程在 pcdnav_build_options 建立后再包含本文件。
set(PCDNAV_GRID_MAP_CORE_SOURCES
    grid_map/src/BufferRegion.cpp
    grid_map/src/CubicInterpolation.cpp
    grid_map/src/GridMap.cpp
    grid_map/src/GridMapMath.cpp
    grid_map/src/Polygon.cpp
    grid_map/src/SubmapGeometry.cpp
    grid_map/src/iterators/CircleIterator.cpp
    grid_map/src/iterators/EllipseIterator.cpp
    grid_map/src/iterators/GridMapIterator.cpp
    grid_map/src/iterators/LineIterator.cpp
    grid_map/src/iterators/PolygonIterator.cpp
    grid_map/src/iterators/SlidingWindowIterator.cpp
    grid_map/src/iterators/SpiralIterator.cpp
    grid_map/src/iterators/SubmapIterator.cpp
)

add_library(pcdnav_grid_map STATIC
    ${PCDNAV_GRID_MAP_CORE_SOURCES}
    grid_map/src/GridMapPclLoader.cpp
    grid_map/src/PointcloudProcessor.cpp
)
target_include_directories(pcdnav_grid_map PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/grid_map/include
    ${PCL_INCLUDE_DIRS}
)
target_compile_definitions(pcdnav_grid_map PRIVATE
    _USE_MATH_DEFINES
    EIGEN_FUNCTORS_PLUGIN="grid_map_core/eigen_plugins/FunctorsPlugin.hpp"
    EIGEN_DENSEBASE_PLUGIN="grid_map_core/eigen_plugins/DenseBasePlugin.hpp"
)
target_link_libraries(pcdnav_grid_map PUBLIC pcdnav_build_options pcl_common pcl_filters pcl_search pcl_segmentation pcl_io
    PRIVATE FLANN::FLANN)

set(PCDNAV_CSF_SOURCES
    csf/src/c2cdist.cpp
    csf/src/Cloth.cpp
    csf/src/Constraint.cpp
    csf/src/CSF.cpp
    csf/src/Particle.cpp
    csf/src/point_cloud.cpp
    csf/src/Rasterization.cpp
    csf/src/XYZReader.cpp
)
add_library(pcdnav_csf STATIC ${PCDNAV_CSF_SOURCES})
target_include_directories(pcdnav_csf PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/csf/src)
target_link_libraries(pcdnav_csf PUBLIC pcdnav_build_options)

# CSF 仅并行点坐标转换与逐点分类，线程数由每个 CSF 实例持有。
# 布料迭代与约束保持串行；原生输出实例默认为单线程。
option(PCDNAV_CSF_ENABLE_OPENMP "为 CSF 启用 OpenMP" ${PCDNAV_ENABLE_OPENMP})
if(PCDNAV_CSF_ENABLE_OPENMP AND PCDNAV_ENABLE_OPENMP AND OpenMP_CXX_FOUND)
  target_compile_definitions(pcdnav_csf PRIVATE CSF_USE_OPENMP)
  target_link_libraries(pcdnav_csf PRIVATE OpenMP::OpenMP_CXX)
elseif(PCDNAV_CSF_ENABLE_OPENMP)
  message(STATUS "CSF 未启用 OpenMP，按串行执行")
endif()
