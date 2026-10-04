include_guard(GLOBAL)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")

# 与 BoxSegement 同源：PCL 1.12.1 及其附带 Boost
set(PCL_ROOT "D:/DevTools/PCL 1.12.1" CACHE PATH "PCL 1.12.1 安装根目录")
set(PCL_DIR "${PCL_ROOT}/cmake" CACHE PATH "PCL 配置目录")
set(BOOST_ROOT "${PCL_ROOT}/3rdParty/Boost" CACHE PATH "PCL 附带 Boost")
set(Boost_DIR "${BOOST_ROOT}/lib/cmake/Boost-1.78.0" CACHE PATH "BoostConfig 目录")
set(Boost_NO_SYSTEM_PATHS ON CACHE BOOL "")
set(VTK_DIR "${PCL_ROOT}/3rdParty/VTK/lib/cmake/vtk-9.1" CACHE PATH "VTK 配置目录")

# PCL 1.12的segmentation经features/2d可选寻找VTK；算法不使用该可选功能。
# 仅在算法组件发现期间关闭它，随后恢复，文件IO和项目视图按各自需要发现依赖。
set(_pcdnav_previous_disable_vtk "${CMAKE_DISABLE_FIND_PACKAGE_VTK}")
set(CMAKE_DISABLE_FIND_PACKAGE_VTK TRUE)
find_package(PCL 1.12 REQUIRED COMPONENTS common filters search segmentation)
if(_pcdnav_previous_disable_vtk STREQUAL "")
    unset(CMAKE_DISABLE_FIND_PACKAGE_VTK)
else()
    set(CMAKE_DISABLE_FIND_PACKAGE_VTK "${_pcdnav_previous_disable_vtk}")
endif()
unset(_pcdnav_previous_disable_vtk)
if(PCDNAV_BUILD_APPLICATION)
    find_package(PCL 1.12 REQUIRED COMPONENTS io)
    if(PCDNAV_ENABLE_VTK)
        find_package(VTK REQUIRED)
    endif()
endif()

add_library(pcdnav_build_options INTERFACE)
target_compile_features(pcdnav_build_options INTERFACE cxx_std_17)
target_compile_definitions(pcdnav_build_options INTERFACE
    NOMINMAX _CRT_SECURE_NO_WARNINGS)
if(MSVC)
    target_compile_options(pcdnav_build_options INTERFACE /utf-8 /W3)
endif()
