cmake_minimum_required(VERSION 3.16)
project(pcdnav LANGUAGES CXX)

include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/PcdNavSetup.cmake)

add_library(pcdnav_core STATIC
    src/core.cpp
    src/vtk_view.cpp
    src/export_ui.cpp
)
target_include_directories(pcdnav_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${PCL_INCLUDE_DIRS}
)
target_link_libraries(pcdnav_core PUBLIC
    pcdnav_build_options
    ${PCL_LIBRARIES}
    ${VTK_LIBRARIES}
)
target_include_directories(pcdnav_core PUBLIC ${VTK_INCLUDE_DIRS})

add_executable(pcdnav_cli apps/pcdnav_cli.cpp)
target_link_libraries(pcdnav_cli PRIVATE pcdnav_core)

# VTK 自动初始化（VTK 9）
vtk_module_autoinit(
    TARGETS pcdnav_core pcdnav_cli
    MODULES ${VTK_LIBRARIES}
)
