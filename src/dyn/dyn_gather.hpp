// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// The column sweeps of the dycore (KCoefW, KMuTCol, KWSolve, KWW) in chunks of kGatherLevels levels: a chunk's loads
// first, then its arithmetic (each statement the one of the level loop, with the same operands in the same order),
// then its stores, so the loads of several levels are in flight together instead of one memory round trip per
// level. Only in the builds that round every operation on its own (CPPWRF_LOCAL_ROUNDING, core/precision.hpp): there
// a value kept in a register has the bits it would have after a store and a reload. The fast CUDA FP32 build keeps
// the level loops. CPPWRF_DYN_GATHER=0 selects the level loops at run time (read once); tests set it directly.
#include <atomic>
#include <cstdlib>

namespace cppwrf::dyn {

inline constexpr int kGatherLevels = 8;

}  // namespace cppwrf::dyn

// the loops over a chunk's levels unrolled (the chunk's arrays in registers)
#if defined(__CUDACC__) || defined(__HIPCC__)
#define CPPWRF_GATHER_UNROLL _Pragma("unroll")
#else
#define CPPWRF_GATHER_UNROLL _Pragma("GCC unroll 8")
#endif

namespace cppwrf::dyn {

inline std::atomic<int>& dyn_gather_flag() {
  static std::atomic<int> f{[] {
    const char* e = std::getenv("CPPWRF_DYN_GATHER");
    return (e && e[0] == '0') ? 0 : 1;
  }()};
  return f;
}
inline bool dyn_gather() { return dyn_gather_flag().load(std::memory_order_relaxed) != 0; }
inline void set_dyn_gather(bool on) { dyn_gather_flag().store(on ? 1 : 0, std::memory_order_relaxed); }

}  // namespace cppwrf::dyn
