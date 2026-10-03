cmake_minimum_required(VERSION 3.16)
project(pcdnav LANGUAGES CXX)

include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/PcdNavSetup.cmake)
add_subdirectory(third_party)

option(PCDNAV_ENABLE_OPENMP "为自实现地面分离启用 OpenMP" ON)
if(PCDNAV_ENABLE_OPENMP)
  find_package(OpenMP QUIET)
endif()

add_library(pcdnav_core STATIC
    src/core.cpp
    src/ground_backends.cpp
    src/native_output.cpp
    src/planner.cpp
    src/vtk_view.cpp
    src/export_ui.cpp
)
target_include_directories(pcdnav_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${PCL_INCLUDE_DIRS}
)
target_link_libraries(pcdnav_core PUBLIC
    pcdnav_build_options
    pcdnav_grid_map
    pcdnav_csf
    ${PCL_LIBRARIES}
    ${VTK_LIBRARIES}
)
if(PCDNAV_ENABLE_OPENMP AND OpenMP_CXX_FOUND)
  target_link_libraries(pcdnav_core PUBLIC OpenMP::OpenMP_CXX)
elseif(PCDNAV_ENABLE_OPENMP)
  message(STATUS "未找到 OpenMP，自定义并行阶段将退回串行")
endif()
target_include_directories(pcdnav_core PUBLIC ${VTK_INCLUDE_DIRS})

add_executable(pcdnav_cli apps/pcdnav_cli.cpp)
target_link_libraries(pcdnav_cli PRIVATE pcdnav_core)

# VTK 自动初始化（VTK 9）
vtk_module_autoinit(
    TARGETS pcdnav_core pcdnav_cli
    MODULES ${VTK_LIBRARIES}
)

include(CTest)
if(BUILD_TESTING)
  foreach(name ground planner adapter native_output noise)
    add_executable(test_${name} tests/test_${name}.cpp)
    target_link_libraries(test_${name} PRIVATE pcdnav_core)
    add_test(NAME ${name} COMMAND test_${name})
  endforeach()
  add_executable(test_parallel tests/test_parallel.cpp)
  target_link_libraries(test_parallel PRIVATE pcdnav_core)
  add_test(NAME parallel COMMAND test_parallel)
  add_test(NAME cli COMMAND ${CMAKE_COMMAND}
    -DCLI=$<TARGET_FILE:pcdnav_cli> -DWORK=${CMAKE_BINARY_DIR}/test_artifacts
    -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_cli.cmake)
endif()
