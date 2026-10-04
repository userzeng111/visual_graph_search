cmake_minimum_required(VERSION 3.16)
project(pcdnav LANGUAGES CXX)

option(PCDNAV_BUILD_APPLICATION "构建后端、文件IO及CLI应用；关闭时仅构建独立算法" ON)
option(PCDNAV_ENABLE_VTK "构建VTK视图；PCL文件IO可能仍有其自身的VTK依赖" ON)
option(PCDNAV_ENABLE_OPENMP "为自实现地面分离启用 OpenMP" ON)
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/PcdNavSetup.cmake)

if(PCDNAV_ENABLE_OPENMP)
  find_package(OpenMP QUIET)
endif()

add_library(pcdnav_algorithms STATIC
    src/algorithms/point_cloud.cpp
    src/algorithms/local_ground.cpp
    src/algorithms/ground_geometry.cpp
    src/algorithms/costmap.cpp
    src/algorithms/planning/collision.cpp
    src/algorithms/planning/search.cpp
    src/algorithms/planning/waypoint_planner.cpp)
target_include_directories(pcdnav_algorithms PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(pcdnav_algorithms PUBLIC pcdnav_build_options pcl_common
    PRIVATE pcl_filters pcl_search pcl_segmentation FLANN::FLANN)
if(PCDNAV_ENABLE_OPENMP AND OpenMP_CXX_FOUND)
  target_link_libraries(pcdnav_algorithms PUBLIC OpenMP::OpenMP_CXX)
elseif(PCDNAV_ENABLE_OPENMP)
  message(STATUS "未找到 OpenMP，自定义并行阶段将退回串行")
endif()

add_library(pcdnav_controllers STATIC src/controllers/point_cloud_pipeline.cpp)
target_link_libraries(pcdnav_controllers PUBLIC pcdnav_algorithms)

# 兼容原有消费者；内部目标只连接实际需要的层。
add_library(pcdnav_core INTERFACE)
target_link_libraries(pcdnav_core INTERFACE pcdnav_controllers)

if(PCDNAV_BUILD_APPLICATION)
  add_subdirectory(third_party)
  add_library(pcdnav_adapters STATIC
      src/backends/ground_backends.cpp
      src/backends/native_output.cpp
      src/io/pcd_io.cpp
      src/io/native_export.cpp
      src/io/ui_export.cpp
      src/io/cli.cpp
      src/io/embedded_protocol.cpp)
  target_link_libraries(pcdnav_adapters PUBLIC pcdnav_algorithms
      PRIVATE pcdnav_grid_map pcdnav_csf pcl_io)
  target_sources(pcdnav_controllers PRIVATE
      src/controllers/pipeline_controller.cpp
      src/controllers/embedded_session.cpp)
  target_link_libraries(pcdnav_controllers PRIVATE pcdnav_adapters)
  target_link_libraries(pcdnav_core INTERFACE pcdnav_adapters)

  add_executable(pcdnav_cli apps/pcdnav_cli.cpp)
  target_link_libraries(pcdnav_cli PRIVATE pcdnav_controllers pcdnav_adapters)
  if(PCDNAV_ENABLE_VTK)
    add_library(pcdnav_vtk_view STATIC
        src/views/vtk/vtk_view.cpp)
    target_include_directories(pcdnav_vtk_view PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_link_libraries(pcdnav_vtk_view PUBLIC pcdnav_build_options pcl_common
        PRIVATE ${VTK_LIBRARIES})
    target_link_libraries(pcdnav_cli PRIVATE pcdnav_vtk_view)
    target_link_libraries(pcdnav_core INTERFACE pcdnav_vtk_view)
    target_compile_definitions(pcdnav_cli PRIVATE PCDNAV_HAS_VTK=1)
    vtk_module_autoinit(TARGETS pcdnav_vtk_view pcdnav_cli MODULES ${VTK_LIBRARIES})
  endif()
endif()

include(CTest)
if(BUILD_TESTING)
  add_test(NAME architecture_boundaries COMMAND ${CMAKE_COMMAND}
      -DPCDNAV_SOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
      -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_architecture_boundaries.cmake)
  foreach(name ground planner noise)
    add_executable(test_${name} tests/test_${name}.cpp)
    target_link_libraries(test_${name} PRIVATE pcdnav_algorithms)
    add_test(NAME ${name} COMMAND test_${name})
  endforeach()
  target_link_libraries(test_noise PRIVATE FLANN::FLANN)
  target_link_libraries(test_ground PRIVATE pcdnav_controllers)
  if(PCDNAV_BUILD_APPLICATION)
    foreach(name adapter native_output parallel ui_export)
      add_executable(test_${name} tests/test_${name}.cpp)
      target_link_libraries(test_${name} PRIVATE pcdnav_adapters)
      add_test(NAME ${name} COMMAND test_${name})
    endforeach()
    foreach(name pipeline_session embedded_session)
      add_executable(test_${name} tests/test_${name}.cpp)
      target_link_libraries(test_${name} PRIVATE pcdnav_controllers)
      add_test(NAME ${name} COMMAND test_${name})
    endforeach()
    # 原生结果测试同时对照上游实现，不向算法消费者暴露上游头。
    target_link_libraries(test_native_output PRIVATE pcdnav_grid_map pcdnav_csf)
    add_test(NAME cli COMMAND ${CMAKE_COMMAND}
        -DCLI=$<TARGET_FILE:pcdnav_cli> -DWORK=${CMAKE_BINARY_DIR}/test_artifacts
        -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_cli.cmake)
  endif()
endif()
