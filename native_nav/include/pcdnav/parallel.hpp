#pragma once

#include <algorithm>
#include <stdexcept>
#include <thread>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace pcdnav {

inline int processingThreadCount(int requested) {
  if (requested < 0 || requested > 64) {
    throw std::invalid_argument("并行线程数必须在 0 到 64 之间");
  }
#ifdef _OPENMP
  if (omp_in_parallel()) return 1;
  if (requested > 0) return requested;
  const unsigned int hardware = std::thread::hardware_concurrency();
  return static_cast<int>(std::min(8U, std::max(1U, hardware)));
#else
  (void)requested;
  return 1;
#endif
}

}  // namespace pcdnav
