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

// The acoustic step's value-neutral forms (dyn/small_step.cpp), one bit each, all on by default; read once from the
// environment (CPPWRF_SS_<NAME>=0 turns one off), tests set them directly:
//  kSsSkipLastPRho : RK3 runs no calc_p_rho after a stage's last substep (its p, al, pm1 are overwritten before any
//                    read: calc_p_rho_phi after the scalars, the next stage's first calc_p_rho); not with a vm dump
//  kSsPRhoLoadFirst: calc_p_rho loads all its inputs before its first store (builds with CPPWRF_LOCAL_ROUNDING)
//  kSsMsfRatio     : msfux/msfuy, msfvy/msfvx (advance_uv) and 1/msfty (advance_w) computed once per stage by
//                    small_step_prep instead of at every point and substep (CPPWRF_LOCAL_ROUNDING)
//  kSsCoefRatio    : advance_w's c2a*rdnw/(c1h*mut+c2h) computed once per stage by small_step_prep
//                    (CPPWRF_LOCAL_ROUNDING)
enum SsOpt : int { kSsSkipLastPRho = 1, kSsPRhoLoadFirst = 2, kSsMsfRatio = 4, kSsCoefRatio = 8 };
inline constexpr int kSsDefault = kSsSkipLastPRho | kSsPRhoLoadFirst | kSsMsfRatio | kSsCoefRatio;
inline std::atomic<int>& ss_opt_flags() {
  static std::atomic<int> f{[] {
    int v = kSsDefault;
    const struct { const char* env; int bit; } sw[] = {{"CPPWRF_SS_SKIP_LAST_PRHO", kSsSkipLastPRho},
                                                       {"CPPWRF_SS_PRHO_LOADFIRST", kSsPRhoLoadFirst},
                                                       {"CPPWRF_SS_MSF_RATIO", kSsMsfRatio},
                                                       {"CPPWRF_SS_COEF_RATIO", kSsCoefRatio}};
    for (const auto& s : sw) {
      const char* e = std::getenv(s.env);
      if (e && e[0] == '0') v &= ~s.bit;
      else if (e && e[0] == '1') v |= s.bit;
    }
    return v;
  }()};
  return f;
}
inline bool ss_opt(int bit) { return (ss_opt_flags().load(std::memory_order_relaxed) & bit) != 0; }
inline void set_ss_opt(int bits) { ss_opt_flags().store(bits, std::memory_order_relaxed); }

}  // namespace cppwrf::dyn
