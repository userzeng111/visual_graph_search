if(NOT DEFINED PCDNAV_SOURCE_DIR)
  message(FATAL_ERROR "需要提供 PCDNAV_SOURCE_DIR")
endif()

file(GLOB_RECURSE view_files
    "${PCDNAV_SOURCE_DIR}/src/views/*.cpp"
    "${PCDNAV_SOURCE_DIR}/include/pcdnav/views/*.hpp")
foreach(file IN LISTS view_files)
  file(READ "${file}" contents)
  if(contents MATCHES "pcdnav/algorithms/planning\\.hpp|pcdnav/core\\.hpp|(^|[^A-Za-z0-9_])(planWaypoints|checkWaypoints)[ \t\r\n]*\\(")
    message(FATAL_ERROR "视图层越界依赖路径规划：${file}")
  endif()
endforeach()

file(GLOB_RECURSE model_files
    "${PCDNAV_SOURCE_DIR}/include/pcdnav/model/*.hpp")
foreach(file IN LISTS model_files)
  file(READ "${file}" contents)
  if(contents MATCHES "#include[ \t]*[<\"]pcdnav/(controllers|backends|io|views)/")
    message(FATAL_ERROR "模型层不得反向依赖控制器、后端、IO或视图：${file}")
  endif()
endforeach()

file(GLOB_RECURSE algorithm_files
    "${PCDNAV_SOURCE_DIR}/src/algorithms/*.cpp"
    "${PCDNAV_SOURCE_DIR}/src/algorithms/*.hpp"
    "${PCDNAV_SOURCE_DIR}/include/pcdnav/algorithms/*.hpp")
foreach(file IN LISTS algorithm_files)
  file(READ "${file}" contents)
  if(contents MATCHES "#include[ \t]*[<\"]pcdnav/core\\.hpp[>\"]")
    message(FATAL_ERROR "算法层不得包含 core 聚合头：${file}")
  endif()
  if(contents MATCHES "#include[ \t]*[<\"]pcdnav/(controllers|backends|io|views)/")
    message(FATAL_ERROR "算法层不得反向依赖控制器、后端、IO或视图：${file}")
  endif()
endforeach()

message(STATUS "视图/算法架构边界检查通过")
